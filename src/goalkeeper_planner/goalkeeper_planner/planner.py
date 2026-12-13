import numpy as np
import torch
import json
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import String
from geometry_msgs.msg import PointStamped
from goalkeeper_planner.model import TrajectoryGRU

class Planner(Node):

    def __init__(self):
        super().__init__('planner')

        # Load the trained model
        default_model_path = (Path.home()/'mie1075_ws'/'src'/'goalkeeper_planner'/'models'/'gru_300shots_5frames.pt')
        self.declare_parameter('model_path', str(default_model_path))
        model_path = self.get_parameter('model_path').value
        checkpoint = torch.load(model_path, map_location='cpu', weights_only=True)
        self._model = TrajectoryGRU(input_size=checkpoint['input_size'], hidden_size=checkpoint['hidden_size'])
        self._model.load_state_dict(checkpoint['model_state_dict'])
        self._model.eval()

        self._input_mean = checkpoint['input_mean']
        self._input_std  = checkpoint['input_std']
        self._num_frames = checkpoint['num_frames']
        self.get_logger().info(f'Loaded model: {model_path}')
        self.get_logger().info(f'Input frames: {self._num_frames}')

        self._trajectory = []
        self._last_timestamp = None
        self._shot_id = 0
        self._kick_time_ns = None

        self._ball_subscriber = self.create_subscription(PointStamped, '/goalkeeper/ball_position',
            self._ball_callback, qos_profile_sensor_data)
        self._shot_subscriber = self.create_subscription(String, '/goalkeeper/shot_info', 
            self._shot_callback, 10)
        self._target_publisher = self.create_publisher(PointStamped, '/goalkeeper/target_position',
            10)
        self.get_logger().info('Planner started')

    def _shot_callback(self, msg):

        info = json.loads(msg.data)

        self._shot_id = info['shot_id']
        self._kick_time_ns = info['kick_time_ns']
        self._trajectory.clear()
        self._last_timestamp = None

        self.get_logger().info(f'New shot: {self._shot_id}')

    def _ball_callback(self, msg):

        # Wait for a new shot
        if self._kick_time_ns is None:
            return
        
        # Ignore detections after making a prediction
        if len(self._trajectory) >= self._num_frames:
            return

        timestamp_ns = (msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)

        # Reject observations before the kick
        if timestamp_ns < self._kick_time_ns:
            return

        # Reject observations more than 1 second after kick
        if timestamp_ns - self._kick_time_ns > 1_000_000_000:
            return

        # Reject duplicate or out-of-order observations
        if (self._last_timestamp is not None
            and timestamp_ns <= self._last_timestamp):
            return

        self._last_timestamp = timestamp_ns

        timestamp = timestamp_ns * 1e-9

        self._trajectory.append([timestamp, msg.point.x, msg.point.y, msg.point.z])

        # Once we have enough measurements, predict
        if len(self._trajectory) == self._num_frames:
            self._predict()

    def _predict(self):

        trajectory = np.array(self._trajectory, dtype=np.float32)

        # Remove timestamps
        positions = trajectory[:, 1:]

        # Convert to tensor and add batch dimension
        model_input = torch.tensor(positions, dtype=torch.float32).unsqueeze(0)

        # Normalize
        model_input = (model_input - self._input_mean) / self._input_std

        # Predict goal crossing position
        with torch.inference_mode():
            prediction = self._model(model_input)

        goal_y, goal_z = prediction[0].tolist()

        self.get_logger().info(
            f'Shot {self._shot_id} | '
            f'Predicted goal: '
            f'({goal_y:.3f}, {goal_z:.3f})'
        )

        # Publish target position
        msg = PointStamped()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'

        msg.point.x = 10.0
        msg.point.y = goal_y
        msg.point.z = goal_z

        self._target_publisher.publish(msg)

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