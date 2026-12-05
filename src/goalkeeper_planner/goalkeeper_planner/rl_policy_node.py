import math
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64
from stable_baselines3 import PPO


class RLPolicyNode(Node):
    def __init__(self):
        super().__init__('rl_policy_node')

        default_model = str(Path.home() / 'mie1075_ws' / 'rl_models' / 'goalkeeper_ppo_final.zip')
        self.declare_parameter('model_path', default_model)
        self.declare_parameter('control_rate', 16.67)

        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        control_rate = float(self.get_parameter('control_rate').get_parameter_value().double_value)

        self.slide_min, self.slide_max = -3.55, 3.55
        self.tilt_min, self.tilt_max = -1.0, 1.0

        self.model = PPO.load(model_path, device='cpu')
        self.get_logger().info(f'Loaded PPO model from: {model_path}')

        self.latest_frame = None
        self.slide_pos = 0.0
        self.tilt_pos = 0.0
        self.prev_nx = 0.0
        self.prev_ny = 0.0
        self.prev_action = np.zeros(2, dtype=np.float32)

        self.lower_hsv = np.array([0, 0, 140], dtype=np.uint8)
        self.upper_hsv = np.array([180, 90, 255], dtype=np.uint8)

        self.create_subscription(Image, '/goalkeeper/camera/image', self._image_cb, 10)
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 10)
        self.slide_pub = self.create_publisher(Float64, '/goalkeeper/slide_target', 10)
        self.tilt_pub = self.create_publisher(Float64, '/goalkeeper/tilt_target', 10)

        period = 1.0 / max(control_rate, 1.0)
        self.create_timer(period, self._step_cb)

    def _image_cb(self, msg: Image) -> None:
        if msg.encoding != 'rgb8':
            return
        self.latest_frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            (msg.height, msg.width, 3)
        ).copy()

    def _joint_cb(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            lname = name.lower()
            if 'slide' in lname:
                self.slide_pos = float(pos)
            elif 'tilt' in lname:
                self.tilt_pos = float(pos)

    def _detect_ball(self):
        if self.latest_frame is None:
            return 0.0, 0.0, 0.0, False

        frame = self.latest_frame
        h, w, _ = frame.shape
        frame_bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        frame_hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(frame_hsv, self.lower_hsv, self.upper_hsv)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        best_score = -1.0
        for cnt in contours:
            area = cv2.contourArea(cnt)
            peri = cv2.arcLength(cnt, True)
            if peri <= 1e-6 or area <= 0.0:
                continue
            circ = 4.0 * math.pi * area / (peri * peri)
            (cx, cy), radius = cv2.minEnclosingCircle(cnt)
            if not (2.5 <= radius <= 45.0) or circ < 0.55:
                continue
            score = circ * area
            if score > best_score:
                best_score = score
                best = (cx, cy, radius)

        if best is None:
            return 0.0, 0.0, 0.0, False

        cx, cy, radius = best
        norm_x = (cx - (w / 2.0)) / (w / 2.0)
        norm_y = ((h / 2.0) - cy) / (h / 2.0)
        norm_r = min(radius / 30.0, 1.0)
        return float(norm_x), float(norm_y), float(norm_r), True

    def _step_cb(self) -> None:
        nx, ny, nr, vis = self._detect_ball()
        dnx = nx - self.prev_nx if vis else 0.0
        dny = ny - self.prev_ny if vis else 0.0
        self.prev_nx = nx if vis else 0.0
        self.prev_ny = ny if vis else 0.0

        obs = np.array([
            nx, ny, nr, 1.0 if vis else 0.0,
            dnx, dny,
            self.slide_pos / self.slide_max,
            self.tilt_pos / self.tilt_max,
            self.prev_action[0],
            self.prev_action[1],
        ], dtype=np.float32)

        action, _ = self.model.predict(obs, deterministic=True)
        act = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        self.prev_action = act.copy()

        slide_target = float(np.clip(act[0] * self.slide_max, self.slide_min, self.slide_max))
        tilt_target = float(np.clip(act[1] * self.tilt_max, self.tilt_min, self.tilt_max))

        s_msg = Float64()
        s_msg.data = slide_target
        t_msg = Float64()
        t_msg.data = tilt_target
        self.slide_pub.publish(s_msg)
        self.tilt_pub.publish(t_msg)


def main(args=None):
    rclpy.init(args=args)
    node = RLPolicyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
