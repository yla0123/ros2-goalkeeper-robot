from collections import deque
import math

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, JointState
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge

from message_filters import Subscriber
from message_filters import ApproximateTimeSynchronizer

# Camera mount (URDF): robot at x=10, camera_joint xyz="-0.40 0 1.20" on keeper_chassis,
# looking in -x. The camera rides on the slide, so its world y is the slide position.
CAMERA_X = 9.6
CAMERA_Z = 1.2
BALL_RADIUS = 0.11


class Camera(Node):

    def __init__(self):
        super().__init__('camera')

        self.declare_parameter('show_image', True)
        self.declare_parameter('show_every', 1)   # display every n-th frame (raise for a fast camera)
        self._show_image = bool(self.get_parameter('show_image').value)
        self._show_every = max(1, int(self.get_parameter('show_every').value))
        self._frame_count = 0

        self._bridge = CvBridge()

        self._rgb_subscriber = Subscriber(self, Image,
            '/goalkeeper/camera/image',
            qos_profile=qos_profile_sensor_data
        )

        self._depth_subscriber = Subscriber(self, Image,
            '/goalkeeper/camera/depth_image',
            qos_profile=qos_profile_sensor_data
        )

        # Synchronize rgb camera and depth camera by timestamp
        # (both come from the same RGB-D sensor with identical stamps; slop < half a 120 Hz frame)
        self._sync = ApproximateTimeSynchronizer(
            [self._rgb_subscriber, self._depth_subscriber],
            queue_size=10,
            slop=0.004
        )

        self._position_publisher = self.create_publisher(PointStamped,
            '/goalkeeper/ball_position',
            qos_profile=qos_profile_sensor_data
        )

        # Lateral camera position = slide joint position
        self._slide_pos = 0.0
        self._slide_hist = deque(maxlen=1000)    # (stamp, slide) for the exposure-time lookup
        self.create_subscription(JointState, '/joint_states', self._joint_callback, 10)

        self._sync.registerCallback(self._image_callback)
        self.get_logger().info('Camera started')

        # Background = farthest valid depth seen so far per pixel (NaN = never valid).
        # Robust against an empty first frame and against the ball being in the first frame.
        self._reference_depth = None
        self._fg_count = None        # consecutive foreground frames per pixel
        self.declare_parameter('absorb_frames', 20)   # 1 s at 20 Hz
        self._absorb_frames = max(1, int(self.get_parameter('absorb_frames').value))
        self._depth_threshold = 0.1  # meters
        self._image_width = 320
        self._image_height = 240
        self._horizontal_fov = 1.047

        self._fx = self._image_width / (2 * math.tan(self._horizontal_fov / 2))
        self._fy = self._fx

        self._cx = self._image_width / 2
        self._cy = self._image_height / 2

    def _joint_callback(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name == 'slide_joint':
                self._slide_pos = float(pos)
                t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                self._slide_hist.append((t, float(pos)))

    def _slide_at(self, t):
        """Slide (= camera) position when the image was taken. An image is ~50 ms old when it is
        processed (20 Hz); the slide moves up to 4 m/s, so the latest position would shift the ball
        by up to 0.2 m towards where the keeper is going (Gazebo: landing points ~10 % too wide)."""
        if not self._slide_hist:
            return self._slide_pos
        ts = [p[0] for p in self._slide_hist]
        if t >= ts[-1] or ts[-1] - ts[0] <= 0.0:
            return self._slide_hist[-1][1]
        return float(np.interp(t, ts, [p[1] for p in self._slide_hist]))

    def _image_callback(self, rgb_msg, depth_msg):
        self._frame_count += 1
        show = self._show_image and self._frame_count % self._show_every == 0
        frame = (self._bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8').copy()
                 if show else None)
        depth = self._bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        depth = np.asarray(depth, dtype=np.float32)

        mask = self._get_foreground_mask(depth)
        detection = self._depth_ball_detect(mask)

        if detection is not None:
            x, y, w, h = detection
            u = x + w // 2
            v = y + h // 2
            z = self._get_ball_depth(depth, u, v)

            if z is not None:
                # The depth image sees the FRONT surface of the ball -> ball centre is one radius further
                z_center = z + BALL_RADIUS
                # Pixel coordinates -> camera coordinates
                xc, yc, zc = self._pixel_to_camera(u, v, z_center)
                # Camera coordinates -> world coordinates
                stamp = depth_msg.header.stamp.sec + depth_msg.header.stamp.nanosec * 1e-9
                xw, yw, zw = self._camera_to_world(xc, yc, zc, self._slide_at(stamp))

                self._publish_position(xw, yw, zw, depth_msg.header.stamp)
                label = f'Ball: {z:.2f} m'
            else:
                label = 'Ball: invalid depth'

            if show:
                cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.putText(frame, label, (x, max(y - 8, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                            (0, 255, 0), 1)

        if show:
            cv2.imshow('Goalkeeper Camera', frame)
            cv2.waitKey(1)

    def _hsv_ball_detect(self, frame):
        # Alternative colour-based detector (currently unused)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # White masks
        lower = (0, 0, 110)
        upper = (179, 60, 255)
        mask = cv2.inRange(hsv, lower, upper)
        return self._best_round_blob(mask)

    def _depth_ball_detect(self, mask):
        return self._best_round_blob(mask)

    def _best_round_blob(self, mask):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        candidates = []
        for contour in contours:
            # Area filtering
            area = cv2.contourArea(contour)
            if area < 3:
                continue

            # Aspect ratio filtering
            x, y, w, h = cv2.boundingRect(contour)
            aspect_ratio = w / h

            # the detect area should look like square
            if not 0.6 <= aspect_ratio <= 1.6:
                continue

            # Circularity filtering
            perimeter = cv2.arcLength(contour, True)

            if perimeter == 0:
                continue

            circularity = 4 * math.pi * area / perimeter**2

            if circularity < 0.5:
                continue

            candidates.append(contour)

        if not candidates:
            return None

        ball = max(candidates, key=cv2.contourArea)

        return cv2.boundingRect(ball)

    def _get_ball_depth(self, depth, u, v):

        h, w = depth.shape

        # Extract a 3x3 region around the ball center
        region = depth[
            max(0, v - 1):min(h, v + 2),
            max(0, u - 1):min(w, u + 2)
        ]

        # Remove invalid depth values
        valid = region[np.isfinite(region) & (region > 0)]

        if valid.size == 0:
            return None

        return float(np.median(valid))

    def _get_foreground_mask(self, depth):

        valid_current = np.isfinite(depth) & (depth > 0)
        current = np.where(valid_current, depth, np.nan)

        if self._reference_depth is None:
            self._reference_depth = current
            return np.zeros(depth.shape, dtype=np.uint8)

        reference = self._reference_depth
        valid_reference = np.isfinite(reference)

        foreground = np.zeros(depth.shape, dtype=bool)

        # Case 1: Both current and reference have valid depth -> object in front of background
        both_valid = valid_current & valid_reference
        foreground[both_valid] = (
            reference[both_valid] - depth[both_valid] > self._depth_threshold
        )

        # Case 2: An object appears where there was no surface
        foreground |= valid_current & ~valid_reference

        # Update the background (farthest depth seen) only where nothing is in front of it.
        # Pixels with no valid background (beyond the field / near the horizon) must NOT take the
        # depth of a passing ball: otherwise these pixels slowly fill with old ball depths and later
        # balls at a similar distance are no longer foreground (Gazebo, 20 Hz: after ~10 shots the
        # ball was lost right after the kick). Something that stays in front for absorb_frames
        # frames (e.g. a new static object) is absorbed.
        if self._fg_count is None or self._fg_count.shape != foreground.shape:
            self._fg_count = np.zeros(foreground.shape, dtype=np.int32)
        self._fg_count = np.where(foreground, self._fg_count + 1, 0)
        update = ~foreground | (self._fg_count >= self._absorb_frames)
        self._reference_depth = np.where(update, np.fmax(reference, current), reference)

        # Convert boolean array into OpenCV binary mask
        mask = foreground.astype(np.uint8) * 255
        return mask

    def _pixel_to_camera(self, u, v, depth):
        x = (u - self._cx) * depth / self._fx
        y = (v - self._cy) * depth / self._fy
        z = depth

        return x, y, z

    def _camera_to_world(self, x, y, z, slide):
        # Camera looks in -x: optical axis -> -x, image right -> +y, image down -> -z
        world_x = CAMERA_X - z
        world_y = slide + x
        world_z = CAMERA_Z - y

        return world_x, world_y, world_z

    def _publish_position(self, x, y, z, stamp):
        msg = PointStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'world'

        msg.point.x = float(x)
        msg.point.y = float(y)
        msg.point.z = float(z)

        self._position_publisher.publish(msg)

    def destroy_node(self):
        if self._show_image:
            cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = Camera()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
