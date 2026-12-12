"""Landing-point prediction + side dive: camera.py 3D ball measurements -> slide + tilt.

States:
  WAIT   after a shot: ignore the rolling / bouncing ball until it lies on the penalty
         spot again or has disappeared (respawn) for 0.5 s
  ARMED  waiting for the kick (start state: before the first kick camera.py has the ball
         in its background and does not report it)
  TRACK  ball is flying: update the physics fit on every measurement, plan at rate_hz
  then   return_delay s after the predicted arrival: back to the centre, tilt 0 -> WAIT

No privileged information is used (no shot_info): the kick is detected from the
measurements themselves, the kick time is estimated by the fit.

control_slide:=true   the node also drives the slide to the predicted landing point
control_slide:=false  "dive only": another node (e.g. an RL policy) owns /goalkeeper_rl/slide_target;
                      this node listens to that command and only plans the tilt around it

The control node turns every message into a new trajectory, so targets are only sent when they
change (deadband) plus a slow keep-alive.

Topics:
  in   /goalkeeper_rl/ball_position (geometry_msgs/PointStamped, from the RL camera)
       /joint_states (slide/tilt position and velocity)
       /goalkeeper_rl/slide_target (only with control_slide:=false)
  out  /goalkeeper_rl/slide_target (only with control_slide:=true), /goalkeeper_rl/tilt_target
       /goalkeeper_rl/predicted_landing (PointStamped: x = arrival time [s], y/z = landing point)
"""
from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from goalkeeper_rl.goalkeeper_common import BALL_X0
from goalkeeper_rl.intercept import InterceptPlanner, ShotEstimator, keeper_blocks
from goalkeeper_rl.topics import (
    BALL_POSITION_TOPIC, PREDICTED_LANDING_TOPIC, SLIDE_TARGET_TOPIC, TILT_TARGET_TOPIC,
)


class Interceptor(Node):
    def __init__(self):
        super().__init__('interceptor')
        self.declare_parameter('rate_hz', 100.0)
        self.declare_parameter('control_slide', True)
        self.declare_parameter('dive_lead', 0.35)       # s before arrival from which a dive may be commanded
        self.declare_parameter('curve_after', 0.05)     # s of flight before the curve term may be used
        self.declare_parameter('return_delay', 0.5)     # s after arrival before re-centering
        self.declare_parameter('enable_dive', True)
        self.declare_parameter('deadband', 0.01)        # m / rad: smaller target changes are not sent
        self.declare_parameter('keepalive', 0.25)       # s: resend unchanged targets this often
        self.declare_parameter('max_gap', 0.2)          # s: larger gap between points before a kick -> restart
        self.max_gap = float(self.get_parameter('max_gap').value)

        self.control_slide = bool(self.get_parameter('control_slide').value)
        self.est = ShotEstimator(curve_after=float(self.get_parameter('curve_after').value))
        self.planner = InterceptPlanner(dive_lead=float(self.get_parameter('dive_lead').value),
                                        enable_dive=bool(self.get_parameter('enable_dive').value))
        self.return_delay = float(self.get_parameter('return_delay').value)
        self.deadband = float(self.get_parameter('deadband').value)
        self.keepalive = float(self.get_parameter('keepalive').value)

        self.state = 'ARMED'
        self.estimate = None
        self.slide_pos = self.slide_vel = 0.0
        self.tilt_pos = 0.0
        self.ext_slide_target = 0.0     # slide command of another node (control_slide:=false)
        self._first_pred_logged = False
        self._dive_logged = False
        self._at_hit = None             # keeper state when the ball reaches the goal plane
        self._last_meas = None          # node time of the last measurement
        self._track_start = 0.0
        self._sent = {'slide': None, 'tilt': None}
        self._sent_time = {'slide': -1e9, 'tilt': -1e9}

        self.create_subscription(PointStamped, BALL_POSITION_TOPIC, self._ball_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 10)
        if self.control_slide:
            self.slide_pub = self.create_publisher(Float64, SLIDE_TARGET_TOPIC, 10)
        else:
            self.slide_pub = None
            self.create_subscription(Float64, SLIDE_TARGET_TOPIC, self._ext_slide_cb, 10)
        self.tilt_pub = self.create_publisher(Float64, TILT_TARGET_TOPIC, 10)
        self.pred_pub = self.create_publisher(PointStamped, PREDICTED_LANDING_TOPIC, 10)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self._tick)
        self.get_logger().info(
            'Interceptor started (%s), waiting for the ball on the penalty spot'
            % ('slide + dive' if self.control_slide else 'dive only, slide from another node'))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _joint_cb(self, msg):
        vel = list(msg.velocity) if len(msg.velocity) == len(msg.name) else [0.0] * len(msg.name)
        for name, pos, v in zip(msg.name, msg.position, vel):
            if name == 'slide_joint':
                self.slide_pos, self.slide_vel = float(pos), float(v)
            elif name == 'tilt_joint':
                self.tilt_pos = float(pos)

    def _ext_slide_cb(self, msg):
        self.ext_slide_target = float(msg.data)

    def _ball_cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9   # exposure time
        x, y, z = msg.point.x, msg.point.y, msg.point.z
        self._last_meas = self._now()
        at_spot = abs(x - BALL_X0) < 0.3 and abs(y) < 0.3

        if self.state == 'WAIT' and at_spot:
            self.state = 'ARMED'
            self.est.reset()
            return
        if self.state == 'ARMED':
            if at_spot:
                return
            # a kick gives a measurement every frame; older single points (ball lost by the
            # camera, previous shot) must not be fitted together with the next kick
            if self.est.pts and t - self.est.pts[-1][0] > self.max_gap:
                self.est.reset()
            self.est.add(t, x, y, z)
            if self.est.kicked:
                self.state = 'TRACK'
                self._track_start = self._now()
                self._first_pred_logged = self._dive_logged = False
                self._at_hit = None
                self.get_logger().info('Kick detected')
        elif self.state == 'TRACK':
            self.est.add(t, x, y, z)
        if self.state == 'TRACK':
            est = self.est.estimate()
            if est is not None:
                self.estimate = est
                self._publish_prediction(est)
                if not self._first_pred_logged:
                    self._first_pred_logged = True
                    self.get_logger().info(
                        f"First prediction {t - est['t0']:.3f} s after kick: "
                        f"y={est['y_goal']:.2f} z={est['z_goal']:.2f} "
                        f"(arrival in {est['t_hit'] - t:.2f} s)")

    def _publish_prediction(self, est):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.point.x = est['t_hit']
        msg.point.y = est['y_goal']
        msg.point.z = est['z_goal']
        self.pred_pub.publish(msg)

    def _send(self, key, pub, value, now):
        if pub is None:
            return
        last = self._sent[key]
        if last is None or abs(value - last) > self.deadband or now - self._sent_time[key] > self.keepalive:
            pub.publish(Float64(data=float(value)))
            self._sent[key], self._sent_time[key] = value, now

    def _publish(self, slide, tilt, now):
        self._send('slide', self.slide_pub, slide, now)
        self._send('tilt', self.tilt_pub, tilt, now)

    def _tick(self):
        now = self._now()
        if self.state == 'WAIT' and (self._last_meas is None or now - self._last_meas > 0.5):
            self.state = 'ARMED'                         # ball deleted / respawned
            self.est.reset()
        if self.state == 'TRACK' and self.estimate is None and now - self._track_start > 0.5:
            self.get_logger().warn('Kick detection without a valid fit - ignoring')
            self.state = 'WAIT'
            self.est.reset()
        if self.state != 'TRACK' or self.estimate is None:
            self._publish(0.0, 0.0, now)
            return
        est = self.estimate
        if self._at_hit is None and now >= est['t_hit']:
            self._at_hit = (self.slide_pos, self.tilt_pos)
        if now > est['t_hit'] + self.return_delay:
            s, th = self._at_hit if self._at_hit else (self.slide_pos, self.tilt_pos)
            covered = keeper_blocks(est['y_goal'], est['z_goal'], s, th)
            self.get_logger().info(
                f"Shot done ({est['model']} fit, {est['n']} pts): landing y={est['y_goal']:.2f} "
                f"z={est['z_goal']:.2f}; keeper at arrival slide={s:.2f} tilt={th:.2f} "
                f"-> {'covered' if covered else 'NOT covered'} (keeper geometry vs prediction)")
            self.state, self.estimate = 'WAIT', None
            self.est.reset()
            self._publish(0.0, 0.0, now)
            return
        ext = None if self.control_slide else self.ext_slide_target
        slide, tilt, slide_at_hit = self.planner.command(est, self.slide_pos, self.slide_vel, now, ext)
        if tilt != 0.0 and not self._dive_logged:
            self._dive_logged = True
            self.get_logger().info(
                f"Dive: tilt {tilt:+.2f} rad, {est['t_hit'] - now:.2f} s before arrival "
                f"(landing y={est['y_goal']:.2f} z={est['z_goal']:.2f}, slide expected at {slide_at_hit:.2f})")
        self._publish(slide, tilt, now)


def main(args=None):
    rclpy.init(args=args)
    node = Interceptor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
