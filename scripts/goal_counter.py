#!/usr/bin/env python3
"""Count real goals per penalty in demo mode.

Goal = ball centre passes the keeper plane (max ball x > GOAL_X + goal_margin).
The old y-only criterion (|ball y - slide| <= catch_zone) is logged for comparison.
"""
import csv
import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage

from goalkeeper_planner.goalkeeper_common import BALL_X0, GOAL_X
from goalkeeper_planner.intercept import keeper_blocks


def wilson(k, n, z=1.96):
    if n == 0:
        return float('nan'), float('nan')
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return c - h, c + h


class GoalCounter(Node):
    def __init__(self):
        super().__init__('goal_counter')
        self.declare_parameter('n_shots', 30)
        self.declare_parameter('goal_margin', 0.20)
        self.declare_parameter('catch_zone', 0.40)
        self.declare_parameter('csv', 'goal_counter.csv')
        self.n_shots = int(self.get_parameter('n_shots').value)
        self.margin = float(self.get_parameter('goal_margin').value)
        self.catch = float(self.get_parameter('catch_zone').value)
        self.csv_path = str(self.get_parameter('csv').value)

        self.slide = 0.0
        self.tilt = 0.0
        self.cur = None
        self.rows = []
        self.done = False

        self.create_subscription(TFMessage, '/world/goalkeeper_world/dynamic_pose/info',
                                 self._on_pose, 10)
        self.create_subscription(Float64MultiArray, '/penalty_shooter/shot_info',
                                 self._on_shot, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint, 10)
        self.create_timer(0.05, self._tick)
        self.get_logger().info(
            f'Goal counter ready: {self.n_shots} shots, goal if max ball x > {GOAL_X + self.margin:.2f}')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_joint(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name == 'tilt_joint':
                self.tilt = float(pos)
            elif name == 'slide_joint' and not hasattr(self, '_have_chassis'):
                self.slide = float(pos)

    def _on_shot(self, msg):
        d = list(msg.data)
        if len(d) < 5:
            return
        sid = int(d[0])
        if self.cur is not None:
            if self.cur['id'] == sid:
                return
            self._finalize(self.cur)
        if self.done:
            return
        self.cur = dict(id=sid, ty=d[1], tz=d[2], T=d[3], curve=d[4], t0=self._now(),
                        armed=False, max_x=-1e9, arr=None)

    def _on_pose(self, msg):
        # Same parsing as goalkeeper_rl_env: robot links are relative to the model (x=0),
        # everything else with |x| > 0 is the ball; the chassis (x=0, z=0) gives the real slide.
        named, heuristic, chassis_y = None, None, None
        for tf in msg.transforms:
            t = tf.transform.translation
            bx, by, bz = float(t.x), float(t.y), float(t.z)
            if 'ball' in (tf.child_frame_id or '').lower():
                if named is None or bx > named[0]:
                    named = (bx, by, bz)
                continue
            if abs(bx) < 1e-3:
                if abs(bz) < 1e-3 and (chassis_y is None or abs(by) > abs(chassis_y)):
                    chassis_y = by
                continue
            if abs(bx - GOAL_X) < 1e-6 and abs(by) < 1e-6 and abs(bz) < 1e-6:
                continue
            if -2.0 <= bx <= 30.0 and (heuristic is None or bx > heuristic[0]):
                heuristic = (bx, by, bz)
        if chassis_y is not None:
            self._have_chassis = True
            self.slide = chassis_y
        ball = named if named is not None else heuristic
        if ball is None or self.cur is None:
            return
        x, y, z = ball
        c = self.cur
        if not c['armed']:
            # Ignore a ball still lying in the net from the previous shot until the new one is on the spot
            if x < BALL_X0 + 1.5:
                c['armed'] = True
            else:
                return
        c['max_x'] = max(c['max_x'], x)
        if c['arr'] is None and x >= GOAL_X - 0.3:
            c['arr'] = dict(y=y, z=z, slide=self.slide, tilt=self.tilt)

    def _tick(self):
        c = self.cur
        if c is not None and self._now() - c['t0'] > c['T'] + 2.5:
            self._finalize(c)

    def _finalize(self, c):
        self.cur = None
        if not c['armed']:
            self.get_logger().warn(f"shot {c['id']}: ball never seen on the spot - skipped")
            return
        goal = c['max_x'] > GOAL_X + self.margin
        a = c['arr']
        c['geo'] = None if a is None else bool(keeper_blocks(a['y'], a['z'], a['slide'], a['tilt']))
        y_saved = None if a is None else abs(a['y'] - a['slide']) <= self.catch
        row = dict(id=c['id'], target_y=c['ty'], target_z=c['tz'], curve=c['curve'],
                   ball_y=None if a is None else a['y'], ball_z=None if a is None else a['z'],
                   slide=None if a is None else a['slide'], tilt=None if a is None else a['tilt'],
                   max_x=c['max_x'], goal=goal, y_saved=y_saved, geo_saved=c['geo'])
        self.rows.append(row)
        if a is not None:
            where = (f"ball@plane y={a['y']:+.2f} z={a['z']:.2f} slide={a['slide']:+.2f} "
                     f"tilt={a['tilt']:+.2f}")
        else:
            where = 'ball never reached the plane'
        geo = c['geo']
        ys = {True: 'y-only: saved', False: 'y-only: missed', None: 'y-only: n/a'}[y_saved]
        self.get_logger().info(
            f"#{len(self.rows)} shot {c['id']} target_y={c['ty']:+.2f} | {where} | "
            f"max_x={c['max_x']:.2f} -> {'GOAL' if goal else 'SAVED'} ({ys}; geometry: {geo})")
        if len(self.rows) >= self.n_shots:
            self.summary()
            self.done = True

    def summary(self):
        n = len(self.rows)
        if n == 0:
            print('No shots recorded.')
            return
        saved = sum(1 for r in self.rows if not r['goal'])
        lo, hi = wilson(saved, n)
        print('\n==== SUMMARY ====')
        print(f'Real outcome: {saved}/{n} saved = {100 * saved / n:.1f} % '
              f'(95 % CI {100 * lo:.0f}-{100 * hi:.0f} %)')
        ys = [r['y_saved'] for r in self.rows if r['y_saved'] is not None]
        if ys:
            print(f'y-only criterion (|y - slide| <= {self.catch} m): '
                  f'{sum(ys)}/{len(ys)} = {100 * sum(ys) / len(ys):.1f} %')
        gs = [r['geo_saved'] for r in self.rows if r['geo_saved'] is not None]
        if gs:
            print(f'geometry model (keeper outline vs ball at plane): {sum(gs)}/{len(gs)} = {100 * sum(gs) / len(gs):.1f} %')
        for lo_b, hi_b in [(0, 1), (1, 2), (2, 3), (3, 99)]:
            sel = [r for r in self.rows if lo_b <= abs(r['target_y']) < hi_b]
            if sel:
                s = sum(1 for r in sel if not r['goal'])
                print(f'  |target_y| {lo_b}-{hi_b if hi_b < 99 else "inf"} m: {s}/{len(sel)} saved')
        tilted = [r for r in self.rows if r['tilt'] is not None and abs(r['tilt']) > 0.3]
        if tilted:
            s = sum(1 for r in tilted if not r['goal'])
            print(f'  shots with |tilt| > 0.3 rad at arrival: {s}/{len(tilted)} saved')
        mx = np.array([r['max_x'] for r in self.rows])
        print(f'max_x of saved shots: {np.round(sorted(mx[[not r["goal"] for r in self.rows]]), 2)}')
        print(f'max_x of goals:       {np.round(sorted(mx[[r["goal"] for r in self.rows]]), 2)}')
        with open(self.csv_path, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(self.rows[0].keys()))
            w.writeheader()
            w.writerows(self.rows)
        print(f'CSV written: {self.csv_path}')


def main():
    rclpy.init()
    node = GoalCounter()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.summary()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
