"""Forward the RL slide and tilt targets to Gazebo's joint controller."""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from goalkeeper_rl.goalkeeper_common import SLIDE_LIMIT
from goalkeeper_rl.intercept import TILT_LIMIT
from goalkeeper_rl.topics import SLIDE_TARGET_TOPIC, TILT_TARGET_TOPIC, TRAJECTORY_TOPIC


class RLControl(Node):
    def __init__(self):
        super().__init__('rl_control')
        self._targets = [0.0, 0.0]
        self._trajectory = self.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 1)
        self.create_subscription(Float64, SLIDE_TARGET_TOPIC, self._slide_target, 1)
        self.create_subscription(Float64, TILT_TARGET_TOPIC, self._tilt_target, 1)

    def _slide_target(self, msg):
        self._publish_target(0, msg.data, SLIDE_LIMIT)

    def _tilt_target(self, msg):
        self._publish_target(1, msg.data, TILT_LIMIT)

    def _publish_target(self, joint, value, limit):
        if not math.isfinite(value):
            return
        self._targets[joint] = max(-limit, min(limit, value))
        point = JointTrajectoryPoint(positions=self._targets)
        # Apply the step target on the next physics update. The URDF PID drives the motion.
        point.time_from_start.nanosec = 1_000_000
        self._trajectory.publish(JointTrajectory(
            joint_names=['slide_joint', 'tilt_joint'], points=[point],
        ))


def main(args=None):
    rclpy.init(args=args)
    node = RLControl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
