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
  (v6) Observation, Reward und Auswertung benutzen die ECHTE Schlittenposition (Chassis-Pose aus Gazebo).
  GK_DETECTOR=depth|hsv   Ballerkennung (Standard: Tiefen-Vordergrund)
  GK_OBS_SOURCE=projected   Ballpose statt Kamera (Diagnose)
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
        self.real_hist = deque(maxlen=4000)   # (t, y) der echten Schlittenposition
        self.slide_pos = 0.0          # virtuelles, ratenbegrenztes Keepermodell (wie im Surrogat)
        self._latest_bgr = None
        self._depth_hist = deque(maxlen=10)   # (t, Tiefenbild in m)
        self._depth_ref = None
        self.track = deque(maxlen=3000)   # (t, x, y, z) des Balls
        self.shot = None                  # dict aus /penalty_shooter/shot_info
        self.shot_rx_time = 0.0

        self.create_subscription(Image, '/goalkeeper/camera/image', self._on_image, 10)
        self.create_subscription(Image, '/goalkeeper/camera/depth_image', self._on_depth, 10)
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
            self.real_hist.append((self.now_s(), chassis_y))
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
        if __import__("os").environ.get("GK_TILT_EXTERNAL", "0") != "1":
            self.tilt_pub.publish(Float64(data=0.0))

    def reset_keeper(self):
        self.slide_pos = 0.0
        self.publish_slide(0.0)

    def real_at(self, t):
        """Echte Schlittenposition zum Zeitpunkt t (lineare Interpolation des Verlaufs)."""
        if not self.real_hist:
            return self.real_slide
        ts = np.array([p[0] for p in self.real_hist])
        ys = np.array([p[1] for p in self.real_hist])
        return float(np.interp(t, ts, ys))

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
    def _on_depth(self, msg: Image):
        if msg.height <= 0 or msg.width <= 0 or len(msg.data) == 0:
            return
        try:
            if msg.encoding == '32FC1':
                d = np.frombuffer(msg.data, dtype=np.float32).reshape((msg.height, msg.width))
            elif msg.encoding == '16UC1':
                d = np.frombuffer(msg.data, dtype=np.uint16).reshape((msg.height, msg.width)).astype(np.float32) * 0.001
            else:
                return
        except ValueError:
            return
        self._depth_hist.append((self.now_s(), d.copy()))

    def capture_reference(self, t_ref):
        """Hintergrund-Tiefenbild: neuestes Bild vor t_ref (Ball ruht noch, Schlitten steht in der Mitte)."""
        self._depth_ref = None
        for t, d in reversed(self._depth_hist):
            if t <= t_ref:
                self._depth_ref = d
                return True
        if self._depth_hist:
            self._depth_ref = self._depth_hist[0][1]
        return False

    def _detect_depth(self):
        """Ballerkennung ueber Tiefen-Vordergrund (Ball ist naeher als der Hintergrund), unabhaengig von der Ballfarbe."""
        if not self._depth_hist or self._depth_ref is None:
            return 0.0, 0.0, 0.0, False
        d, ref = self._depth_hist[-1][1], self._depth_ref
        if d.shape != ref.shape:
            return 0.0, 0.0, 0.0, False
        h, w = d.shape
        valid_c = np.isfinite(d) & (d > 0)
        valid_r = np.isfinite(ref) & (ref > 0)
        with np.errstate(invalid='ignore'):
            fg = (valid_c & valid_r & ((ref - d) > 0.1)) | (valid_c & ~valid_r)
        mask = fg.astype(np.uint8) * 255
        n, _labels, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
        best = None
        for i in range(1, n):
            x, y, bw, bh, area = [int(v) for v in stats[i]]
            if area < 3 or area > 0.08 * w * h or bw == 0 or bh == 0:
                continue
            if not 0.6 <= bw / bh <= 1.6:
                continue
            if area / float(bw * bh) < 0.5:      # Kreis ~0.78, Quadrat 1.0
                continue
            if best is None or area > best[0]:
                best = (area, float(cents[i][0]), float(cents[i][1]))
        if best is None:
            return 0.0, 0.0, 0.0, False
        area, cx, cy = best
        radius = math.sqrt(area / math.pi)
        return (float(cx / (w * 0.5) - 1.0), float(1.0 - cy / (h * 0.5)),
                float(radius / (min(w, h) * 0.5)), True)

    def detect(self):
        """GK_OBS_SOURCE=projected: Ballpose -> CameraModel (ohne echte Kamera, 1 Step Latenz)."""
        if os.environ.get('GK_OBS_SOURCE', 'camera') != 'projected':
            if os.environ.get('GK_DETECTOR', 'depth') == 'depth':
                return self._detect_depth()
            return self._detect_ball()
        t_ref = self.now_s() - 0.06
        for p_ in reversed(self.track):
            if p_[0] <= t_ref:
                return _CAM.project((p_[1], p_[2], p_[3]), self.real_at(p_[0]))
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
            self._log.write('episode,step,elapsed,bx,by,bz,slide,nx,ny,nr,vis,real_slide\n')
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
                        f"{self._node.slide_pos:.4f},{det[0]:.5f},{det[1]:.5f},{det[2]:.5f},{int(det[3])},{self._node.real_slide:.4f}\n")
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
        n.capture_reference(n.shot_rx_time - 0.08)

        det = n.detect()
        n.slide_pos = n.real_slide
        obs = self.builder.build(det, n.real_slide, 0.0)
        self._log_row(0.0, det)
        return obs, {'target_y': self._shot['target_y']}

    def step(self, action):
        n = self._node
        a = float(np.clip(np.asarray(action, dtype=np.float32).reshape(-1)[0], -1.0, 1.0))
        self._step_count += 1
        s_prev = n.real_slide                      # echte Position (Chassis) vor dem Schritt

        n.publish_slide(a * SLIDE_LIMIT)
        n.wait_clock(self.step_dt)

        elapsed = n.now_s() - self._t_kick
        n.slide_pos = n.real_slide                 # echte Position nach dem Schritt

        T = self._shot['T']
        y_shape = self._shot['target_y']          # Privileged Info NUR fuer den Reward
        outcome, dist = None, None
        info = {'outcome': 'in_flight', 'slide_pos': n.slide_pos, 'tilt_pos': 0.0}
        terminated = elapsed >= T
        if terminated:
            s_eval = n.real_at(self._t_kick + T)      # echter Schlitten, wenn der Ball die Torebene erreicht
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
        obs = self.builder.build(det, n.real_slide, min(elapsed, 1.0))
        self._log_row(elapsed, det)
        return obs, float(reward), terminated, truncated, info

    def close(self):
        if self._log is not None:
            self._log.close()
        try:
            self._node.destroy_node()
        except Exception:
            pass
