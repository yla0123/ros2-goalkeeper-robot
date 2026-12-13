"""Run a bounded evaluation using the workspace penalty shooter's shot physics."""

import json

from geometry_msgs.msg import PointStamped
from penalty_shooter.shooter_node import PenaltyShooter
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from std_srvs.srv import Trigger


class EvaluationShooter(PenaltyShooter):
    def __init__(self):
        super().__init__()
        self._startup_timer.cancel()

        self._shot_count = self.declare_parameter('shot_count', 100).value
        if self._shot_count < 1:
            raise ValueError('shot_count must be positive')
        seed = self.get_parameter('random_seed').value
        if not 0 <= seed < 2**63:
            raise ValueError('random_seed must be a nonnegative 64-bit integer')
        if seed in (42, 43):
            raise ValueError('Seeds 42 and 43 were used for the GRU training datasets')

        oracle = self.declare_parameter('oracle', False).value
        self._oracle_target = None
        if oracle:
            self._oracle_target = self.create_publisher(
                PointStamped, '/goalkeeper/target_position', 10,
            )
        self._evaluation_info = self.create_publisher(
            String, '/goalkeeper_evaluation/shot_info', 10,
        )
        self._started = False
        self.create_service(Trigger, '/goalkeeper_evaluation/start', self._start_evaluation)

    def _start_evaluation(self, _request, response):
        if self._started:
            response.success = True
            response.message = 'Evaluation already started'
            return response
        if self.get_clock().now().nanoseconds == 0:
            response.message = 'Waiting for the Gazebo simulation clock'
            return response
        if not self._delete_client.service_is_ready() or not self._spawn_client.service_is_ready():
            response.message = 'Waiting for the Gazebo remove and create services'
            return response
        if self._oracle_target is not None and self._oracle_target.get_subscription_count() == 0:
            response.message = 'Waiting for the controller to subscribe to the oracle target'
            return response

        self._started = True
        self._start_shooting()
        response.success = True
        response.message = 'Evaluation started'
        return response

    def generate_shot(self):
        self._sampled_shot = super().generate_shot()
        return self._sampled_shot

    def generate_curve_accel(self):
        self._curve_accel = super().generate_curve_accel()
        return self._curve_accel

    def _publish_shot_info(self):
        # The original shooter announces the kick before publishing the ball wrench.
        # In simulation time, both messages use the clock value from this callback.
        stamp = self.get_clock().now()
        super()._publish_shot_info()
        x, y, z, flight_time = self._sampled_shot
        self._evaluation_info.publish(String(data=json.dumps({
            'shot_id': self._shot_id,
            'kick_time_ns': stamp.nanoseconds,
            'target_x': x,
            'target_y': y,
            'target_z': z,
            'flight_time': flight_time,
            'curve_accel': self._curve_accel,
        })))
        if self._oracle_target is not None:
            target = PointStamped()
            target.header.stamp = stamp.to_msg()
            target.header.frame_id = 'world'
            target.point.x, target.point.y, target.point.z = x, y, z
            self._oracle_target.publish(target)

    def _reset_after_shot(self):
        if self._shot_id < self._shot_count:
            super()._reset_after_shot()
        else:
            # Keep the last ball in play while the evaluator finishes scoring it.
            self._reset_timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    try:
        shooter = EvaluationShooter()
        try:
            rclpy.spin(shooter)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            shooter.destroy_node()
    finally:
        rclpy.try_shutdown()
