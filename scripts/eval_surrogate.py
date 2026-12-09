"""Vergleicht im schnellen Surrogat-Env: Oracle, klassischer Regler, (optional) trainiertes PPO-Modell.

Aufruf:
  python3 eval_surrogate.py                      # nur Oracle + Baseline
  python3 eval_surrogate.py /pfad/modell.zip     # zusaetzlich PPO-Modell
  N=5000 python3 eval_surrogate.py ...
"""
import math
import os
import sys
import numpy as np

from goalkeeper_planner.goalkeeper_surrogate_env import GoalkeeperSurrogateEnv
from goalkeeper_planner.goalkeeper_common import SLIDE_LIMIT, STEP_DT


def wilson(k, n, z=1.96):
    if n == 0:
        return 0.0, 0.0
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h


class OraclePolicy:
    """Kennt das Schussziel aus Step 0 und faehrt mit maximaler Rate dorthin (obere Schranke)."""
    def reset(self, env):
        self.env = env

    def act(self, obs):
        return np.array([np.clip(self.env.shot.y_goal / SLIDE_LIMIT, -1, 1)], dtype=np.float32)


class ClassicalPolicy:
    """Nur Wahrnehmung: Kamera -> Weltpunkte -> Regression -> Landepunkt -> hinfahren."""
    def reset(self, env):
        self.env = env
        self.pts = []   # (t, x, y, z)

    def act(self, obs):
        env = self.env
        nx, ny, nr, vis = env.last_det
        if vis and nr > 0:
            bx, by, bz = env.cam.unproject(nx, ny, nr, getattr(env, "s_cam", env.s))
            self.pts.append((env.t, bx, by, bz))
        if len(self.pts) < 3:
            return np.array([0.0], dtype=np.float32)
        P = np.array(self.pts[-6:])
        t, x, y = P[:, 0], P[:, 1], P[:, 2]
        # x(t) linear -> Ankunftszeit an der Torebene
        cx = np.polyfit(t, x, 1)
        vx = cx[0]
        x_goal = env.cam.cam_x
        if vx < 5.0:
            t_arr = 0.7
        else:
            t_arr = float(np.clip((x_goal - np.polyval(cx, t[-1])) / vx + t[-1], 0.45, 1.0))
        deg = 2 if len(P) >= 5 else 1
        cy = np.polyfit(t, y, deg)
        y_hat = float(np.clip(np.polyval(cy, t_arr), -SLIDE_LIMIT, SLIDE_LIMIT))
        return np.array([y_hat / SLIDE_LIMIT], dtype=np.float32)


class ModelPolicy:
    def __init__(self, path):
        from stable_baselines3 import PPO
        self.model = PPO.load(path, device="cpu")

    def reset(self, env):
        pass

    def act(self, obs):
        a, _ = self.model.predict(obs, deterministic=True)
        return a


def run(policy, n, seed=1234):
    env = GoalkeeperSurrogateEnv()
    outcomes = {"saved": 0, "goal": 0, "missed": 0}
    errs = []
    for i in range(n):
        obs, _ = env.reset(seed=seed + i)
        policy.reset(env)
        while True:
            obs, r, term, trunc, info = env.step(policy.act(obs))
            if term or trunc:
                break
        o = info.get("outcome", "goal")
        outcomes[o if o in outcomes else "goal"] += 1
        errs.append(info.get("dist", np.nan))
    shots = sum(outcomes.values())
    lo, hi = wilson(outcomes["saved"], shots)
    return outcomes["saved"] / shots * 100, lo * 100, hi * 100, float(np.nanmean(errs)), outcomes


if __name__ == "__main__":
    n = int(os.environ.get("N", "2000"))
    policies = [("Oracle (kennt Ziel)", OraclePolicy()), ("Klassischer Regler", ClassicalPolicy())]
    if len(sys.argv) > 1:
        policies.append((f"PPO {os.path.basename(sys.argv[1])}", ModelPolicy(sys.argv[1])))
    print(f"{n} Schuesse pro Policy (Surrogat-Env)\n")
    for name, pol in policies:
        rate, lo, hi, err, oc = run(pol, n)
        print(f"{name:28s} Save Rate {rate:5.1f}%  (95%-KI {lo:4.1f}-{hi:4.1f})  mittl. Abstand {err:4.2f} m  {oc}")
