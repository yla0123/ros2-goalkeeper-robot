"""Gazebo-Env (v5): 1 Episode = 1 Schuss, synchronisiert ueber den Penalty-Shooter-Service.

Aenderungen gegenueber v4:
  * Env loest den Schuss selbst aus (/penalty_shooter/shoot) und bekommt Schussdaten
    (/penalty_shooter/shot_info) -> keine unsynchronisierten Episoden mehr.
  * Episode endet exakt, wenn der Ball die Torebene erreicht (Flugzeit aus shot_info).
  * Action 1D: absolute Zielposition des Schlittens. Tilt bleibt auf 0.
  * Observation/Reward kommen aus goalkeeper_common (identisch zum Surrogat).
  * Zeit ueber Node-Clock (optional Sim-Zeit: GK_USE_SIM_TIME=1).

Umgebungsvariablen:
  GK_USE_SIM_TIME=1   Sim-Zeit statt Wall-Zeit (setzt voraus, dass /clock gebridged ist)
  GK_SLIDE_VMAX=4.0   max. Schlittengeschwindigkeit des virtuellen Modells (in Surrogat gleich setzen!)
  GK_LOG_OBS=/pfad/obs_log.csv   schreibt Obs + Ballpose pro Step (fuer check_camera_model.py)
"""
import math
import os
import time
from collections import deque

import cv2
import gymnasium as gym
from gymnasium import spaces
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_msgs.msg import Float64, Float64MultiArray
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from goalkeeper_planner.goalkeeper_common import (
    CameraModel, ObsBuilder, RewardFn, SLIDE_LIMIT, SLIDE_VMAX, STEP_DT, OBS_DIM, GOAL_X,
    keeper_move, interp_keeper, judge,
)


_CAM = CameraModel()


class _RLBridgeNode(Node):
    def __init__(self, use_sim_time=False):
        super().__init__(
            'goalkeeper_rl_bridge',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, bool(use_sim_time))],
        )
        self.real_slide = 0.0         # echte Schlittenposition (Chassis-Pose aus Gazebo)
        self.slide_pos = 0.0          # virtuelles, ratenbegrenztes Keepermodell (wie im Surrogat)
        self._latest_bgr = None
        self.track = deque(maxlen=3000)   # (t, x, y, z) des Balls
        self.shot = None                  # dict aus /penalty_shooter/shot_info
        self.shot_rx_time = 0.0

        self.create_subscription(Image, '/goalkeeper/camera/image', self._on_image, 10)
        self.create_subscription(
            TFMessage, '/world/goalkeeper_world/dynamic_pose/info', self._on_dynamic_pose_info, 10)
        self.create_subscription(Float64MultiArray, '/penalty_shooter/shot_info', self._on_shot_info, 10)
        self.slide_pub = self.create_publisher(Float64, '/goalkeeper/slide_target', 10)
        self.tilt_pub = self.create_publisher(Float64, '/goalkeeper/tilt_target', 10)
        self._shoot_cli = self.create_client(Trigger, '/penalty_shooter/shoot')

    # ------------------------------------------------------------- Zeit
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait_clock(self, duration):
        """Wartet `duration` Sekunden Node-Zeit (Sim- oder Wall-Zeit), mit Wall-Sicherheitstimeout."""
        t_end = self.now_s() + duration
        wall_end = time.monotonic() + max(2.0, duration * 100.0)
        while self.now_s() < t_end and time.monotonic() < wall_end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def spin_until(self, pred, timeout_wall):
        t_end = time.monotonic() + timeout_wall
        while time.monotonic() < t_end:
            if pred():
                return True
            rclpy.spin_once(self, timeout_sec=0.01)
        return pred()

    # ------------------------------------------------------------- Callbacks
    def _on_shot_info(self, msg: Float64MultiArray):
        d = list(msg.data)
        if len(d) < 5:
            return
        self.shot = {'id': int(d[0]), 'target_y': d[1], 'target_z': d[2], 'T': d[3], 'curve': d[4]}
        self.shot_rx_time = self.now_s()

    def _on_dynamic_pose_info(self, msg: TFMessage):
        # Link-Posen des Roboters sind relativ zum Modell (x=0); das Roboter-Modell steht bei x=10.
        # Alles andere (|x|>0) ist der Ball. Das Chassis (x=0, z=0) liefert die ECHTE Schlittenposition.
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
            self.real_slide = chassis_y
        ball = named if named is not None else heuristic
        if ball is not None:
            self.track.append((self.now_s(), ball[0], ball[1], ball[2]))

    def _on_image(self, msg: Image):
        if msg.height <= 0 or msg.width <= 0 or len(msg.data) == 0:
            return
        img = np.frombuffer(msg.data, dtype=np.uint8)
        channels = max(1, len(msg.data) // (msg.height * msg.width))
        try:
            frame = img.reshape((msg.height, msg.width, channels))
        except ValueError:
            return
        if msg.encoding in ('rgb8', 'rgba8'):
            self._latest_bgr = cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR if channels == 4 else cv2.COLOR_RGB2BGR)
        elif msg.encoding in ('bgr8', 'bgra8'):
            # BUGFIX: cv2.COLOR_BGR2BGR existiert nicht
            self._latest_bgr = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR) if channels == 4 else frame.copy()
        else:
            self._latest_bgr = frame.copy()

    # ------------------------------------------------------------- Aktoren
    def publish_slide(self, target):
        self.slide_pub.publish(Float64(data=float(np.clip(target, -SLIDE_LIMIT, SLIDE_LIMIT))))
        self.tilt_pub.publish(Float64(data=0.0))

    def reset_keeper(self):
        self.slide_pos = 0.0
        self.publish_slide(0.0)

    def wait_keeper_centered(self, tol=0.05, timeout_sim=4.0):
        """Wartet, bis der ECHTE Schlitten in der Mitte steht (sonst sieht die mitfahrende Kamera schief)."""
        t0 = self.now_s()
        wall_end = time.monotonic() + 20.0
        last_pub = -1.0
        while time.monotonic() < wall_end and self.now_s() < t0 + timeout_sim:
            if self.now_s() - last_pub > 0.25:
                self.publish_slide(0.0)
                last_pub = self.now_s()
            if abs(self.real_slide) <= tol and self.now_s() - t0 > 0.1:
                return True
            rclpy.spin_once(self, timeout_sec=0.01)
        return abs(self.real_slide) <= tol

    def request_shot(self):
        if not self._shoot_cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('Service /penalty_shooter/shoot nicht verfuegbar (Shooter-Patch eingebaut und gestartet?)')
        self._shoot_cli.call_async(Trigger.Request())

    # ------------------------------------------------------------- Wahrnehmung
    def detect(self):
        """GK_OBS_SOURCE=projected: Ballpose -> CameraModel (ohne echte Kamera, 1 Step Latenz)."""
        if os.environ.get('GK_OBS_SOURCE', 'camera') != 'projected':
            return self._detect_ball()
        t_ref = self.now_s() - 0.06
        for p_ in reversed(self.track):
            if p_[0] <= t_ref:
                return _CAM.project((p_[1], p_[2], p_[3]), self.slide_pos)
        return 0.0, 0.0, 0.0, False

    def _detect_ball(self):
        if self._latest_bgr is None:
            return 0.0, 0.0, 0.0, False
        h, w, _ = self._latest_bgr.shape
        hsv = cv2.cvtColor(self._latest_bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([0, 0, 150], np.uint8), np.array([180, 85, 255], np.uint8))
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best_score, best_det = 0.0, None
        for cnt in contours:
            area = cv2.contourArea(cnt)
            perim = cv2.arcLength(cnt, True)
            if area < 12.0 or perim <= 1e-5:
                continue
            circ = 4.0 * math.pi * area / (perim * perim)
            (cx, cy), radius = cv2.minEnclosingCircle(cnt)
            if circ < 0.58 or not (2.5 <= radius <= 35.0):
                continue
            score = circ * area
            if score > best_score:
                best_score = score
                best_det = (
                    float((cx / max(1.0, w * 0.5)) - 1.0),
                    float(1.0 - (cy / max(1.0, h * 0.5))),
                    float(radius / max(1.0, min(w, h) * 0.5)),
                )
        return (best_det[0], best_det[1], best_det[2], True) if best_det else (0.0, 0.0, 0.0, False)

    # ------------------------------------------------------------- Ground Truth
    def estimate_y_goal(self, fallback):
        """y des Balls an der Torebene aus der gemessenen Bahn (Polynom ueber die letzten Meter).
        Fallback: das vom Shooter berechnete Ziel."""
        pts = [p for p in self.track if GOAL_X - 3.5 <= p[1] <= GOAL_X + 0.05]
        if len(pts) < 2:
            return fallback, 'analytic'
        xs = np.array([p[1] for p in pts])
        ys = np.array([p[2] for p in pts])
        if np.ptp(xs) < 0.3:
            return fallback, 'analytic'
        deg = 2 if len(pts) >= 6 else 1
        try:
            y = float(np.polyval(np.polyfit(xs, ys, deg), GOAL_X))
        except Exception:
            return fallback, 'analytic'
        if not np.isfinite(y) or abs(y - fallback) > 2.0:
            return fallback, 'analytic'
        return y, 'measured'


class GoalkeeperRLEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, step_dt=STEP_DT, max_steps=25, catch_radius_y=0.40, slide_vmax=None, reward_fn=None):
        super().__init__()
        self.step_dt = float(step_dt)
        self.max_steps = int(max_steps)
        self.catch = float(catch_radius_y)
        self.vmax = float(slide_vmax if slide_vmax is not None else os.environ.get('GK_SLIDE_VMAX', SLIDE_VMAX))
        self.reward_fn = reward_fn or RewardFn(catch_radius=self.catch)
        if not rclpy.ok():
            rclpy.init()
        use_sim = os.environ.get('GK_USE_SIM_TIME', '0') == '1'
        self._node = _RLBridgeNode(use_sim_time=use_sim)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(1,), dtype=np.float32)
        self.observation_space = spaces.Box(-5.0, 5.0, shape=(OBS_DIM,), dtype=np.float32)
        self.builder = ObsBuilder()
        self._last_id = -1
        self._episode = 0
        self._step_count = 0
        self._a_prev = 0.0
        self._t_kick = 0.0
        self._el_prev = 0.0
        self._shot = None
        self._log = None
        log_path = os.environ.get('GK_LOG_OBS', '').strip()
        if log_path:
            self._log = open(log_path, 'w')
            self._log.write('episode,step,elapsed,bx,by,bz,slide,nx,ny,nr,vis\n')
        # evtl. schon laufende alte Schuesse ignorieren
        self._node.wait_clock(0.3)
        if self._node.shot is not None:
            self._last_id = self._node.shot['id']

    # ------------------------------------------------------------------
    def _log_row(self, elapsed, det):
        if self._log is None:
            return
        b = self._node.track[-1] if self._node.track else (0, float('nan'), float('nan'), float('nan'))
        self._log.write(f"{self._episode},{self._step_count},{elapsed:.4f},{b[1]:.4f},{b[2]:.4f},{b[3]:.4f},"
                        f"{self._node.slide_pos:.4f},{det[0]:.5f},{det[1]:.5f},{det[2]:.5f},{int(det[3])}\n")
        self._log.flush()

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        n = self._node
        self._episode += 1
        self._step_count = 0
        self._a_prev = 0.0
        self.builder.reset()
        n.reset_keeper()
        n.track.clear()
        n.wait_keeper_centered()

        got = False
        for _attempt in range(2):
            n.request_shot()
            got = n.spin_until(lambda: n.shot is not None and n.shot['id'] > self._last_id, timeout_wall=10.0)
            if got:
                break
        if not got:
            raise RuntimeError('Kein shot_info vom Penalty-Shooter erhalten (Ball-Reset haengt?)')

        self._shot = dict(n.shot)
        self._last_id = self._shot['id']
        self._t_kick = n.shot_rx_time
        self._el_prev = 0.0
        n.track.clear()   # nur Bahn dieses Schusses

        det = n.detect()
        obs = self.builder.build(det, n.slide_pos, 0.0)
        self._log_row(0.0, det)
        return obs, {'target_y': self._shot['target_y']}

    def step(self, action):
        n = self._node
        a = float(np.clip(np.asarray(action, dtype=np.float32).reshape(-1)[0], -1.0, 1.0))
        self._step_count += 1
        s_prev = n.slide_pos

        n.publish_slide(a * SLIDE_LIMIT)
        n.wait_clock(self.step_dt)

        elapsed = n.now_s() - self._t_kick
        dt_eff = float(np.clip(elapsed - self._el_prev, 1e-3, 3.0 * self.step_dt))
        n.slide_pos = keeper_move(n.slide_pos, a * SLIDE_LIMIT, dt_eff, self.vmax)

        T = self._shot['T']
        y_shape = self._shot['target_y']          # Privileged Info NUR fuer den Reward
        outcome, dist = None, None
        info = {'outcome': 'in_flight', 'slide_pos': n.slide_pos, 'tilt_pos': 0.0}
        terminated = elapsed >= T
        if terminated:
            s_eval = interp_keeper(s_prev, n.slide_pos, self._el_prev, elapsed, T)
            y_meas, src = n.estimate_y_goal(y_shape)
            outcome, dist = judge(y_meas, s_eval, self.catch)
            info.update(outcome=outcome, dist=dist, s_eval=s_eval, y_goal=y_meas, y_source=src,
                        target_y=y_shape, y_err=y_meas - y_shape)
        truncated = (not terminated) and self._step_count >= self.max_steps
        if truncated:
            info['outcome'] = 'timeout'

        reward = self.reward_fn(y_shape, s_prev, n.slide_pos, self._a_prev, a, outcome, dist)
        self._a_prev = a
        self._el_prev = elapsed

        det = n.detect()
        obs = self.builder.build(det, n.slide_pos, min(elapsed, 1.0))
        self._log_row(elapsed, det)
        return obs, float(reward), terminated, truncated, info

    def close(self):
        if self._log is not None:
            self._log.close()
        try:
            self._node.destroy_node()
        except Exception:
            pass
