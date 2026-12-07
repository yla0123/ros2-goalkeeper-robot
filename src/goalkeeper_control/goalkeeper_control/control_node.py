import math
import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import PointStamped

class GoalkeeperControl(Node):

    def __init__(self):
        super().__init__('goalkeeper_control')

        # Current target joint positions
        self._slide_target = 0.0
        self._tilt_target = 0.0

        # Allowed joint ranges
        self._slide_min = -3.55
        self._slide_max = 3.55
        self._tilt_min = -1.0
        self._tilt_max = 1.0

        # Joint velocity limits
        self._slide_velocity = 4.0
        self._tilt_velocity = 6.5

        # Robot geometry
        self._pivot_height = 0.22
        self._blocking_margin = 0.10
        self._rectangle_vertices = [(-0.25, 0.0), ( 0.25, 0.0), ( 0.25, 1.13), (-0.25, 1.13)]
        self._diamond_vertices = [( 0.0, 1.03), ( 0.725, 1.48), ( 0.0, 1.93), (-0.725, 1.48)]
        self._panels = [self._rectangle_vertices, self._diamond_vertices]

        # Receive desired joint targets
        # self.create_subscription(Float64, '/goalkeeper/slide_target', self._slide_callback, 10)
        # self.create_subscription(Float64, '/goalkeeper/tilt_target', self._tilt_callback, 10)

        self.create_subscription(PointStamped, 'goalkeeper/target_position', self._target_callback, 10)
        self._trajectory_publisher = self.create_publisher(JointTrajectory, '/model/goalkeeper_robot/joint_trajectory', 10)

        # Move the robot back to initial
        self._return_timer = self.create_timer(1.5, self._return_to_neutral)
        self._return_timer.cancel()

        self.get_logger().info('Goalkeeper control node started')

    def _slide_callback(self, msg):
        self._return_timer.cancel()
        self._slide_target = max(self._slide_min, min(msg.data, self._slide_max))
        self._publish_command()


    def _tilt_callback(self, msg):
        self._return_timer.cancel()
        self._tilt_target = max(self._tilt_min, min(msg.data, self._tilt_max))
        self._publish_command()

    def _target_callback(self, msg):

        target_y = msg.point.y
        target_z = msg.point.z

        # Reject invalid predictions
        if not all(math.isfinite(v) for v in (target_y, target_z)):
            return

        self.get_logger().info(
            f'Ball target: '
            f'y={target_y:.3f}, z={target_z:.3f}'
        )

        # Calculate optimal joint targets
        (self._slide_target, self._tilt_target) = self._calculate_joint_targets(target_y, target_z)

        self._publish_command()
        self._return_timer.reset()


    def _rotate_panel(self, vertices, theta):

        c = math.cos(theta)
        s = math.sin(theta)

        # Rotate around the tilt joint and translate vertically to the pivot height
        return [(u * c - v * s, self._pivot_height + u * s + v * c) for u, v in vertices]


    def _get_blocking_interval(self, vertices, target_z):

        intersections = []

        # Iterate through polygon edges
        for i in range(len(vertices)):

            y1, z1 = vertices[i]
            y2, z2 = vertices[(i + 1) % len(vertices)]

            # Handle horizontal edges
            if abs(z2 - z1) < 1e-9:
                if abs(target_z - z1) < 1e-9:
                    intersections.extend([y1, y2])
                continue

            # Check whether the edge crosses target height
            if min(z1, z2) <= target_z <= max(z1, z2):
                alpha = ((target_z - z1) / (z2 - z1))
                y = y1 + alpha * (y2 - y1)
                intersections.append(y)

        # Panel cannot reach the target height
        if len(intersections) < 2:
            return None

        return min(intersections), max(intersections)


    def _calculate_joint_targets(self, target_y, target_z):

        best_cost = (float('inf'), float('inf'), float('inf'))
        best_solution = None

        # Search 201 candidate tilt angles
        # Resolution: 0.01 rad
        for i in range(-100, 101):

            theta = i * 0.01
            if not self._tilt_min <= theta <= self._tilt_max:
                continue

            # Rotate both panels
            rotated_panels = [self._rotate_panel(panel, theta) for panel in self._panels]

            # Reject configurations penetrating the ground
            if any(z < 0.0
                for panel in rotated_panels
                for y, z in panel
            ):
                continue

            # Evaluate rectangle and diamond separately
            for panel in rotated_panels:

                interval = self._get_blocking_interval(panel, target_z)

                if interval is None:
                    continue

                y_min, y_max = interval

                # Add a margin from the panel edges
                margin = min(self._blocking_margin, (y_max - y_min) / 2)

                d_min = target_y - y_max + margin
                d_max = target_y - y_min - margin

                # Apply slide joint limits
                d_min = max(d_min, self._slide_min)
                d_max = min(d_max, self._slide_max)

                if d_min > d_max:
                    continue

                # Choose the slide position closest to zero
                d = max(d_min, min(0.0, d_max))

                # Estimate joint movement times
                slide_time = (abs(d) / self._slide_velocity)

                tilt_time = (abs(theta) / self._tilt_velocity)

                # Both joints move simultaneously
                movement_time = max(slide_time, tilt_time)

                # Minimize movement time.
                # Prefer smaller rotations and translations when estimated movement times are equal.
                cost = (movement_time, abs(theta), abs(d))

                if cost < best_cost:
                    best_cost = cost
                    best_solution = (d, theta)

        # Fallback when no valid configuration exists
        if best_solution is None:
            self.get_logger().warning('No feasible blocking configuration')
            d = max(self._slide_min, min(target_y, self._slide_max))
            return d, 0.0

        self.get_logger().info(f'Estimated movement time: {best_cost[0]:.3f} s')

        return best_solution

    def _return_to_neutral(self):
        self._return_timer.cancel()
        self._slide_target = 0.0
        self._tilt_target = 0.0
        self._publish_command()
        self.get_logger().info('Returning to neutral position')

    def _publish_command(self):

        msg = JointTrajectory()
        msg.joint_names = ['slide_joint', 'tilt_joint']

        point = JointTrajectoryPoint()
        point.positions = [self._slide_target, self._tilt_target]

        # Give the controller 1 second to reach the target
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 250_000_000
        msg.points.append(point)
        self._trajectory_publisher.publish(msg)

        self.get_logger().info(
            f'Command: slide={self._slide_target:.2f} m, '
            f'tilt={self._tilt_target:.2f} rad'
        )


def main(args=None):

    rclpy.init(args=args)

    node = GoalkeeperControl()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()