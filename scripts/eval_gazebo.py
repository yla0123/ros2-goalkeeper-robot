"""Auswertung in Gazebo (ersetzt eval_v4.py). Ein Schuss pro Episode, mit Konfidenzintervall.

  python3 eval_gazebo.py ~/mie1075_ws/rl_models_v5/surrogate/surrogate_final.zip
  N=100 python3 eval_gazebo.py <modell.zip>
Voraussetzung: Gazebo + Bridge + (gepatchter) penalty_shooter laufen.
"""
import math
import os
import sys
import numpy as np
from stable_baselines3 import PPO
from goalkeeper_planner.goalkeeper_rl_env import GoalkeeperRLEnv


def wilson(k, n, z=1.96):
    if n == 0:
        return 0.0, 0.0
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h


def main():
    model_path = os.path.expanduser(sys.argv[1])
    n_ep = int(os.environ.get("N", "100"))
    model = PPO.load(model_path, device="cpu")
    env = GoalkeeperRLEnv(max_steps=25, catch_radius_y=0.40)

    outcomes, rews, dists, yerrs, srcs = {}, [], [], [], {}
    for ep in range(n_ep):
        obs, _ = env.reset()
        ep_rew, info = 0.0, {}
        while True:
            action, _ = model.predict(obs, deterministic=True)
            obs, rew, term, trunc, info = env.step(action)
            ep_rew += rew
            if term or trunc:
                break
        out = info.get("outcome", "timeout")
        outcomes[out] = outcomes.get(out, 0) + 1
        rews.append(ep_rew)
        if "dist" in info:
            dists.append(info["dist"]); yerrs.append(info["y_err"])
            srcs[info["y_source"]] = srcs.get(info["y_source"], 0) + 1
        print(f"Ep {ep+1:03d}/{n_ep} | {out:8s} | target_y={info.get('target_y', float('nan')):5.2f} "
              f"| slide@T={info.get('s_eval', float('nan')):5.2f} | dist={info.get('dist', float('nan')):4.2f} "
              f"| rew={ep_rew:6.2f}")
    env.close()

    shots = sum(outcomes.get(k, 0) for k in ("saved", "goal", "missed"))
    saved = outcomes.get("saved", 0)
    lo, hi = wilson(saved, shots)
    print(f"\nOutcomes: {outcomes}")
    print(f"Save Rate: {saved/max(shots,1)*100:.1f}%  (95%-KI {lo*100:.1f}-{hi*100:.1f}, n={shots})")
    print(f"Mean Reward {np.mean(rews):.2f} +/- {np.std(rews):.2f} | mittl. Abstand Keeper-Ball {np.mean(dists):.2f} m")
    print(f"Ballbahn gemessen vs. Shooter-Ziel: mittl. |y_err| = {np.mean(np.abs(yerrs)):.2f} m  Quellen: {srcs}")
    print("(Wenn |y_err| gross ist, stimmt das Ballmodell im Surrogat nicht mit Gazebo ueberein.)")


if __name__ == "__main__":
    main()
