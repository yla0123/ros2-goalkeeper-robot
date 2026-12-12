"""Shared Gazebo perception, joint feedback, and commands for the RL policy."""

from collections import deque
import math
import os

import cv2
from geometry_msgs.msg import PoseStamped
import numpy as np
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64

from goalkeeper_rl.goalkeeper_common import CameraModel, SLIDE_LIMIT
from goalkeeper_rl.topics import BALL_POSE_TOPIC, SLIDE_TARGET_TOPIC, TILT_TARGET_TOPIC


_CAM = CameraModel()


class GazeboKeeperIO(Node):
    def __init__(self, node_name, *, use_sim_time, external_tilt):
        super().__init__(
            node_name,
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, bool(use_sim_time))],
        )
        self.real_slide = 0.0
        self.real_tilt = 0.0
        self.real_hist = deque(maxlen=4000)   # (t, y) der echten Schlittenposition
        self.slide_pos = 0.0
        self._latest_bgr = None
        self._depth_hist = deque(maxlen=10)   # (t, Tiefenbild in m)
        self._depth_ref = None
        self.track = deque(maxlen=3000)   # (t, x, y, z) des Balls

        self.create_subscription(Image, '/goalkeeper/camera/image', self._on_image, qos_profile_sensor_data)
        self.create_subscription(Image, '/goalkeeper/camera/depth_image', self._on_depth, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)
        self.create_subscription(PoseStamped, BALL_POSE_TOPIC, self._on_ball_pose, 10)
        self.slide_pub = self.create_publisher(Float64, SLIDE_TARGET_TOPIC, 1)
        self.tilt_pub = None if external_tilt else self.create_publisher(Float64, TILT_TARGET_TOPIC, 1)

    def observation_source_ready(self):
        if os.environ.get('GK_OBS_SOURCE') == 'projected':
            return bool(self.track)
        if os.environ.get('GK_DETECTOR', 'depth') == 'depth':
            return bool(self._depth_hist)
        return self._latest_bgr is not None

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_joint_state(self, msg: JointState):
        for joint, position in zip(msg.name, msg.position):
            if not math.isfinite(position):
                continue
            if joint == 'slide_joint':
                self.real_slide = position
                self.real_hist.append((self.now_s(), position))
            elif joint == 'tilt_joint':
                self.real_tilt = position

    def _on_ball_pose(self, msg: PoseStamped):
        p = msg.pose.position
        self.track.append((self.now_s(), p.x, p.y, p.z))

    def publish_slide(self, target):
        self.slide_pub.publish(Float64(data=float(np.clip(target, -SLIDE_LIMIT, SLIDE_LIMIT))))

    def reset_keeper(self):
        self.slide_pos = 0.0
        self.publish_slide(0.0)
        if self.tilt_pub is not None:
            self.tilt_pub.publish(Float64(data=0.0))

    def real_at(self, t):
        """Echte Schlittenposition zum Zeitpunkt t (lineare Interpolation des Verlaufs)."""
        if not self.real_hist:
            return self.real_slide
        ts = np.array([p[0] for p in self.real_hist])
        ys = np.array([p[1] for p in self.real_hist])
        return float(np.interp(t, ts, ys))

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
