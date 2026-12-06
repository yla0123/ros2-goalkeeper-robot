import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PointStamped

class Planner(Node):

    def __init__(self):
        super().__init__('planner')

        self._num_frames = 5
        self._shot_gap = 0.5

        self._trajectory = []
        self._last_timestamp = None
        self._shot_id = 0

        self._ball_subscriber = self.create_subscription(PointStamped, '/goalkeeper/ball_position',
            self._ball_callback, qos_profile_sensor_data)

        self.get_logger().info('Planner started')

    def _ball_callback(self, msg):

        # Convert ROS timestamp to seconds
        timestamp = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

        # Ignore duplicate timestamps
        if timestamp == self._last_timestamp:
            return

        # Detect a new shot or simulation clock reset
        if (self._last_timestamp is None
            or timestamp - self._last_timestamp > self._shot_gap
            or timestamp < self._last_timestamp
        ):
            self._trajectory.clear()
            self._shot_id += 1

            self.get_logger().info(
                f'New shot detected: {self._shot_id}'
            )

        self._last_timestamp = timestamp

        # Only collect the first N measurements
        if len(self._trajectory) >= self._num_frames:
            return

        self._trajectory.append([timestamp, msg.point.x, msg.point.y, msg.point.z])

        # Once we have enough measurements, predict
        if len(self._trajectory) == self._num_frames:
            self._predict()

    def _predict(self):

        trajectory = np.array(self._trajectory)

        # Convert timestamps to relative time
        trajectory[:, 0] -= trajectory[0, 0]

        self.get_logger().info(
            f'Shot {self._shot_id}: collected trajectory'
            f'\n{trajectory}'
        )

def main(args=None):
    rclpy.init(args=args)
    node = Planner()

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