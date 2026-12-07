import json
import math
import uuid

from pathlib import Path
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import String
from geometry_msgs.msg import PointStamped, PoseStamped


class DataCollector(Node):

    def __init__(self):
        super().__init__('data_collector')

        self._goal_x = 10.0
        self._shot_info = None
        self._run_id = uuid.uuid4().hex

        self._camera_buffer = deque(maxlen=1000)
        self._ground_truth_buffer = deque(maxlen=2000)

        self._saved_shots = 0

        # Maximum duration of a valid shot
        self._max_shot_duration = 1.2

        # Dataset location
        self._dataset_path = (Path.home() / 'mie1075_ws' / 'dataset' / 'dataset_extra.jsonl')

        self._dataset_path.parent.mkdir(parents=True, exist_ok=True)

        self._shot_subscriber = self.create_subscription(String, '/goalkeeper/shot_info',
            self._shot_callback,10)

        self._camera_subscriber = self.create_subscription(PointStamped, '/goalkeeper/ball_position',
            self._camera_callback, qos_profile_sensor_data)

        self._ground_truth_subscriber = self.create_subscription(PoseStamped, 
            '/model/soccer_ball/pose', self._ground_truth_callback, qos_profile_sensor_data)

        self.get_logger().info('Data collector started')


    def _get_timestamp(self, stamp):

        return stamp.sec * 10**9 + stamp.nanosec

    def _camera_callback(self, msg):

        timestamp = self._get_timestamp(msg.header.stamp)

        x = msg.point.x
        y = msg.point.y
        z = msg.point.z

        if all(math.isfinite(p) for p in (x, y, z)):
            self._camera_buffer.append([timestamp, x, y, z])

    def _ground_truth_callback(self, msg):

        timestamp = self._get_timestamp(msg.header.stamp)

        x = msg.pose.position.x
        y = msg.pose.position.y
        z = msg.pose.position.z

        if all(math.isfinite(p) for p in (x, y, z)):
            self._ground_truth_buffer.append([timestamp, x, y, z])

    def _shot_callback(self, msg):

        info = json.loads(msg.data)

        # Save the previous shot
        if self._shot_info is not None:
            self._save_shot(info['kick_time_ns'])

        # Record the new shot
        self._shot_info = info

        self.get_logger().info(f"Collecting shot {info['shot_id']}")

    def _extract_trajectory(self, buffer, start_ns, end_ns):

        trajectory = {}

        for timestamp, x, y, z in buffer:
            if start_ns <= timestamp < end_ns:

                t = (timestamp - start_ns) * 1e-9 
                trajectory[timestamp] = [t, x, y, z] 

        return [trajectory[t] for t in sorted(trajectory)]

    def _get_goal_crossing(self, trajectory):
        # the ball will not necessarily be sampled at exactly x=10
        # so we calculate it using linear interpolation

        for p1, p2 in zip(trajectory[:-1], trajectory[1:]):

            t1, x1, y1, z1 = p1
            t2, x2, y2, z2 = p2

            # Reject large sampling gaps
            if not 0 < t2 - t1 <= 0.1:
                continue

            if x1 < self._goal_x <= x2:

                alpha = ((self._goal_x - x1) / (x2 - x1))

                goal_y = y1 + alpha * (y2 - y1)
                goal_z = z1 + alpha * (z2 - z1)
                goal_t = t1 + alpha * (t2 - t1)

                return goal_t, goal_y, goal_z

        return None

    def _save_shot(self, next_shot_ns):

        info = self._shot_info
        start_ns = info['kick_time_ns']

        end_ns = min(next_shot_ns, start_ns + int(self._max_shot_duration * 1e9))

        # Extract camera measurements
        camera_trajectory = self._extract_trajectory(self._camera_buffer, start_ns, end_ns)

        # Extract ground truth measurements
        ground_truth_trajectory = self._extract_trajectory(self._ground_truth_buffer, start_ns,     end_ns)

        crossing = self._get_goal_crossing(ground_truth_trajectory)

        # Reject shots without a valid label
        if crossing is None:

            self.get_logger().warning(f"Shot {info['shot_id']}: No goal crossing")
            return

        goal_t, goal_y, goal_z = crossing

        # Keep only observations before goal crossing
        camera_trajectory = [p for p in camera_trajectory if p[0] < goal_t]

        # Reject shots with insufficient measurements
        if len(camera_trajectory) < 5:

            self.get_logger().warning(f"Shot {info['shot_id']}: Not enough frames")
            return

        # Create one training sample
        record = {
            'run_id': self._run_id,
            'shot_id': info['shot_id'],
            'trajectory': camera_trajectory,
            'goal_position': [goal_y, goal_z],
            'crossing_time': goal_t
        }

        with open(self._dataset_path, 'a') as file:

            file.write(json.dumps(record) + '\n')

        self._saved_shots += 1

        self.get_logger().info(
            f"Saved shot {info['shot_id']} | "
            f"Frames: {len(camera_trajectory)} | "
            f"Goal: ({goal_y:.3f}, {goal_z:.3f}) | "
            f"Total saved: {self._saved_shots}"
        )


def main(args=None):

    rclpy.init(args=args)

    node = DataCollector()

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