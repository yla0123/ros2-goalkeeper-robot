"""Fire one Gazebo penalty on demand using the surrogate's shot distribution."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, EntityWrench
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

from goalkeeper_rl.goalkeeper_common import BALL_X0, BALL_Y0, BALL_Z0, sample_shot
from goalkeeper_rl.topics import SHOOT_SERVICE, SHOT_INFO_TOPIC


WORLD = '/world/goalkeeper_world'
BALL_NAME = 'soccer_ball'
BALL_MASS = 0.43  # kg, from the shared soccer ball SDF
PHYSICS_STEP = 0.001  # seconds, from the shared world SDF


class RLShooter(Node):
    def __init__(self):
        super().__init__('rl_shooter')
        seed = self.declare_parameter('random_seed', 44).value
        self._rng = np.random.default_rng(seed)
        self._kick_delay = self.declare_parameter('kick_delay', 0.5).value
        if not np.isfinite(self._kick_delay) or self._kick_delay <= 0.0:
            raise ValueError('kick_delay must be a positive duration')

        sim_share = Path(get_package_share_directory('goalkeeper_sim'))
        self._ball_sdf = (sim_share / 'models' / BALL_NAME / 'model.sdf').read_text()
        self._delete = self.create_client(DeleteEntity, f'{WORLD}/remove')
        self._spawn = self.create_client(SpawnEntity, f'{WORLD}/create')
        self._impulse = self.create_publisher(EntityWrench, f'{WORLD}/wrench', 10)
        self._curve = self.create_publisher(EntityWrench, f'{WORLD}/wrench/persistent', 10)
        self._clear = self.create_publisher(Entity, f'{WORLD}/wrench/clear', 10)
        self._shot_info = self.create_publisher(Float64MultiArray, SHOT_INFO_TOPIC, 10)
        self._ball_link = Entity(name=f'{BALL_NAME}::ball_link', type=Entity.LINK)

        self._shot_id = 0
        self._busy = False
        self._phase_timer = None
        self._pending = None
        self._service_timeout = self.create_timer(
            3.0, self._expire_request, clock=Clock(clock_type=ClockType.STEADY_TIME),
            autostart=False,
        )
        self.create_service(Trigger, SHOOT_SERVICE, self._request_shot)

    def _request_shot(self, _request, response):
        if self._busy:
            response.message = 'A shot is already in progress'
            return response
        if not self._delete.service_is_ready() or not self._spawn.service_is_ready():
            response.message = 'Gazebo ball remove/create services are unavailable'
            return response
        if self.get_clock().now().nanoseconds == 0:
            response.message = 'Waiting for the Gazebo simulation clock'
            return response

        self._busy = True
        self._clear.publish(self._ball_link)
        request = DeleteEntity.Request(entity=Entity(name=BALL_NAME, type=Entity.MODEL))
        response.success = self._call_gazebo(self._delete, request, self._ball_removed)
        response.message = 'Shot accepted' if response.success else 'Could not request ball reset'
        return response

    def _call_gazebo(self, client, request, callback):
        try:
            future = client.call_async(request)
        except Exception as exc:
            self._busy = False
            self.get_logger().error(f'{client.srv_name}: {exc}')
            return False
        self._pending = (client, future)
        self._service_timeout.reset()
        future.add_done_callback(lambda completed: self._gazebo_response(completed, callback))
        return True

    def _gazebo_response(self, future, callback):
        if self._pending is None or future is not self._pending[1]:
            return
        client, _ = self._pending
        self._pending = None
        self._service_timeout.cancel()
        try:
            result = future.result()
        except Exception as exc:
            self._busy = False
            self.get_logger().error(f'{client.srv_name}: {exc}')
            return
        callback(result)

    def _expire_request(self):
        self._service_timeout.cancel()
        if self._pending is not None:
            client, future = self._pending
            self._pending = None
            client.remove_pending_request(future)
            self._busy = False
            self.get_logger().error(f'Timed out waiting for {client.srv_name}')

    def _after(self, delay, callback):
        def fire():
            self.destroy_timer(self._phase_timer)
            self._phase_timer = None
            callback()

        self._phase_timer = self.create_timer(delay, fire)

    def _ball_removed(self, _result):
        # Gazebo can queue the removal. Allow a few steps before reusing the model name.
        # A failed removal can also mean the ball was absent after an earlier reset failure.
        self._after(0.1, self._spawn_ball)

    def _spawn_ball(self):
        request = SpawnEntity.Request()
        factory = request.entity_factory
        factory.name = BALL_NAME
        factory.sdf = self._ball_sdf
        factory.allow_renaming = False
        factory.pose.position.x = BALL_X0
        factory.pose.position.y = BALL_Y0
        factory.pose.position.z = BALL_Z0
        factory.pose.orientation.w = 1.0
        self._call_gazebo(self._spawn, request, self._ball_spawned)

    def _ball_spawned(self, result):
        if result.success:
            self._after(self._kick_delay, self._kick)
        else:
            self._busy = False
            self.get_logger().error('Gazebo failed to spawn the ball')

    def _wrench(self, force_x, force_y, force_z):
        msg = EntityWrench(entity=self._ball_link)
        msg.wrench.force.x = float(force_x)
        msg.wrench.force.y = float(force_y)
        msg.wrench.force.z = float(force_z)
        return msg

    def _kick(self):
        shot = sample_shot(self._rng)
        self._impulse.publish(self._wrench(*(BALL_MASS * v / PHYSICS_STEP for v in shot.vel)))
        if shot.curve_accel:
            self._curve.publish(self._wrench(0.0, BALL_MASS * shot.curve_accel, 0.0))
        self._shot_id += 1
        self._shot_info.publish(Float64MultiArray(data=[
            float(self._shot_id), shot.target_y, shot.target_z, shot.flight_time, shot.curve_accel,
        ]))
        self._after(shot.flight_time, self._finish_shot)

    def _finish_shot(self):
        self._clear.publish(self._ball_link)
        self._busy = False


def main(args=None):
    rclpy.init(args=args)
    node = RLShooter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
