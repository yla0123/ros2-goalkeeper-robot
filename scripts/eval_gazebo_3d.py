#!/usr/bin/env python3
"""Gazebo evaluation with the real goal criterion (no extra process).

  N=100 TAG=A python3 eval_gazebo_3d.py <model.zip>
Goal = ball centre passes the keeper plane (max ball x > GOAL_X + 0.20 after the shot).
The old y-only outcome of the environment is reported for comparison.
"""
import csv
import math
import os
import sys
import time

import numpy as np
import rclpy
from stable_baselines3 import PPO

from goalkeeper_planner.goalkeeper_common import BALL_X0, GOAL_X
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
    model = PPO.load(os.path.expanduser(sys.argv[1]), device="cpu")
    n_ep = int(os.environ.get("N", "100"))
    tag = os.environ.get("TAG", "run")
    margin = float(os.environ.get("GOAL_MARGIN", "0.20"))
    env = GoalkeeperRLEnv(max_steps=25, catch_radius_y=0.40)
    n = env._node

    rows = []
    for ep in range(n_ep):
        obs, _ = env.reset()
        while True:
            action, _ = model.predict(obs, deterministic=True)
            obs, rew, term, trunc, info = env.step(action)
            if term or trunc:
                break
        y_out = info.get("outcome", "timeout")

        # let the ball fly on, so a goal can be told from a save
        t_end, w0 = n.now_s(), time.time()
        while n.now_s() - t_end < 0.8 and time.time() - w0 < 3.0:
            rclpy.spin_once(n, timeout_sec=0.02)

        shot = n.shot or {}
        t0 = n.shot_rx_time
        armed, mx, cnt = False, None, 0
        for (t, x, y, z) in list(n.track):
            if t < t0 - 0.2:
                continue
            if not armed:
                # ignore a ball still lying in the net until the new one is on the spot
                if x < BALL_X0 + 1.5:
                    armed = True
                else:
                    continue
            cnt += 1
            mx = x if mx is None else max(mx, x)
        goal = None if mx is None else bool(mx > GOAL_X + margin)
        ty = float(shot.get("target_y", float("nan")))
        rows.append(dict(ep=ep + 1, target_y=ty, y_outcome=y_out, goal=goal,
                         max_x=mx, samples=cnt))
        res = "n/a  " if goal is None else ("GOAL " if goal else "SAVED")
        print(f"Ep {ep + 1:03d}/{n_ep} | y-only {y_out:7s} | real {res} | "
              f"target_y={ty:+.2f} | max_x={'nan' if mx is None else f'{mx:.2f}'} | samples={cnt}")

    valid = [r for r in rows if r["goal"] is not None]
    k3 = sum(1 for r in valid if not r["goal"])
    ky = sum(1 for r in rows if r["y_outcome"] == "saved")
    lo, hi = wilson(k3, len(valid))
    ylo, yhi = wilson(ky, len(rows))
    print("\n==== SUMMARY ====")
    print(f"Real outcome (ball passes keeper plane): {k3}/{len(valid)} saved = "
          f"{100 * k3 / max(len(valid), 1):.1f} %  (95 % CI {100 * lo:.1f}-{100 * hi:.1f})")
    print(f"y-only criterion (env):                   {ky}/{len(rows)} saved = "
          f"{100 * ky / len(rows):.1f} %  (95 % CI {100 * ylo:.1f}-{100 * yhi:.1f})")
    for a, b in [(0, 1), (1, 2), (2, 3), (3, 99)]:
        sel = [r for r in valid if a <= abs(r["target_y"]) < b]
        if sel:
            s = sum(1 for r in sel if not r["goal"])
            print(f"  |target_y| {a}-{b if b < 99 else 'inf'} m: {s}/{len(sel)} saved")
    print(f"mean ball samples per shot: {np.mean([r['samples'] for r in rows]):.1f} "
          f"(low values = overloaded simulation)")
    mxs = np.array([r["max_x"] for r in valid])
    flags = np.array([r["goal"] for r in valid])
    print("max_x saved:", np.round(np.sort(mxs[~flags]), 2)[:10], "...")
    print("max_x goals:", np.round(np.sort(mxs[flags]), 2)[:10], "...")
    path = f"eval3d_{tag}.csv"
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("CSV:", path)


if __name__ == "__main__":
    main()
