"""Run PPO inference on kicks announced by the workspace penalty shooter."""

import argparse
import json
from pathlib import Path

from gymnasium.spaces import Box
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from stable_baselines3 import PPO
from std_msgs.msg import String

from goalkeeper_rl.gazebo_io import GazeboKeeperIO
from goalkeeper_rl.goalkeeper_common import OBS_DIM, SLIDE_LIMIT, STEP_DT, T_MAX, ObsBuilder
from goalkeeper_rl.topics import PENALTY_KICK_TOPIC


class PolicyRunner(GazeboKeeperIO):
    def __init__(self, model, *, external_tilt):
        super().__init__('rl_policy', use_sim_time=True, external_tilt=external_tilt)
        self._model = model
        self._builder = ObsBuilder()
        self._last_kick_ns = -1
        self._shot = None
        self._ran_policy = False
        self._saw_ball = False
        self.completed = 0
        self.create_subscription(String, PENALTY_KICK_TOPIC, self._on_kick, 10)
        self._policy_timer = self.create_timer(STEP_DT, self._step, autostart=False)

    def _on_kick(self, msg):
        try:
            info = json.loads(msg.data)
            shot_id, kick_ns = info['shot_id'], info['kick_time_ns']
            if type(shot_id) is not int or type(kick_ns) is not int or kick_ns < 0:
                raise ValueError('expected shot_id and kick_time_ns as integers')
        except (KeyError, TypeError, ValueError) as exc:
            self.get_logger().warning(f'Ignoring invalid kick notification on {PENALTY_KICK_TOPIC}: {exc}')
            return

        kick_time = kick_ns * 1e-9
        if kick_ns <= self._last_kick_ns or self.now_s() - kick_time >= T_MAX:
            return

        self._last_kick_ns = kick_ns
        self._shot = shot_id, kick_time
        self._builder.reset()
        self._ran_policy = False
        self._saw_ball = False
        self.reset_keeper()
        self._policy_timer.reset()
        self._step()

    def _step(self):
        if self._shot is None:
            return
        shot_id, kick_time = self._shot
        elapsed = self.now_s() - kick_time
        if elapsed >= T_MAX:
            self._policy_timer.cancel()
            self._shot = None
            self.reset_keeper()
            if self._ran_policy:
                self.completed += 1
                visibility = 'ball detected' if self._saw_ball else 'ball not detected'
                self.get_logger().info(f'Shot {shot_id} complete, {visibility}, slide {self.real_slide:+.2f} m')
            else:
                self.get_logger().warning(f'Shot {shot_id} skipped while waiting for sensors or rl_control')
            return

        if (elapsed < 0.0 or not self.real_hist or not self.observation_source_ready()
                or self.slide_pub.get_subscription_count() == 0):
            return
        if not self._ran_policy:
            self.capture_reference(kick_time - 0.08)
            self._ran_policy = True
        detection = self.detect()
        self._saw_ball = self._saw_ball or detection[3]
        obs = self._builder.build(detection, self.real_slide, elapsed)
        action, _ = self._model.predict(obs, deterministic=True)
        self.publish_slide(float(action[0]) * SLIDE_LIMIT)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-path', type=Path, required=True)
    parser.add_argument('--shots', type=int, default=0, help='Number of processed shots, or 0 to keep running')
    parser.add_argument('--external-tilt', choices=['true', 'false'], default='false')
    args = parser.parse_args()
    if args.shots < 0:
        parser.error('--shots must be zero or a positive integer')

    model_path = args.model_path.expanduser()
    model = PPO.load(model_path, device='cpu')
    if (model.observation_space != Box(-5.0, 5.0, shape=(OBS_DIM,), dtype=np.float32)
            or model.action_space != Box(-1.0, 1.0, shape=(1,), dtype=np.float32)):
        parser.error('checkpoint must use the nine-value observation and one slide action')

    rclpy.init()
    node = PolicyRunner(model, external_tilt=args.external_tilt == 'true')
    try:
        node.get_logger().info(f'Loaded {model_path}. Waiting for kicks on {PENALTY_KICK_TOPIC}.')
        while rclpy.ok() and (args.shots == 0 or node.completed < args.shots):
            rclpy.spin_once(node, timeout_sec=0.25)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
