import math
import cv2
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64


class BallDetectorNode(Node):

  def __init__(self):
    super().__init__('ball_detector')

    self.image_sub = self.create_subscription(
        Image,
        '/goalkeeper/camera/image',
        self._image_callback,
        10,
    )
    self.ball_pub = self.create_publisher(
        PointStamped, '/goalkeeper/ball/image_point', 10
    )
    self.slide_pub = self.create_publisher(
        Float64, '/goalkeeper/slide_target', 10
    )
    self.tilt_pub = self.create_publisher(
        Float64, '/goalkeeper/tilt_target', 10
    )

    # Weißer Ball (auch mit leichter Schattierung in Gazebo)
    self.lower_hsv = np.array([0, 0, 140], dtype=np.uint8)
    self.upper_hsv = np.array([180, 90, 255], dtype=np.uint8)

    # Filter für 320x240, damit große Flächen (z. B. ~173 px) rausfliegen
    self.min_radius_px = 2.0
    self.max_radius_px = 45.0
    self.min_circularity = 0.55

    self.gain_slide = 2.5
    self.gain_tilt = 0.6
    self.slide_min, self.slide_max = -3.55, 3.55
    self.tilt_min, self.tilt_max = -1.0, 1.0

    self.get_logger().info('Ball detector node started')

  def _clamp(self, val: float, lo: float, hi: float) -> float:
    return max(lo, min(val, hi))

  def _image_callback(self, msg: Image) -> None:
    self.get_logger().info(
        f'Frame: enc={msg.encoding}, {msg.width}x{msg.height}',
        throttle_duration_sec=2.0,
    )

    if msg.encoding != 'rgb8':
      self.get_logger().warn(
          f'Unexpected encoding: {msg.encoding}', throttle_duration_sec=5.0
      )
      return

    frame_rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(
        (msg.height, msg.width, 3)
    )
    frame_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
    frame_hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(frame_hsv, self.lower_hsv, self.upper_hsv)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    contours, _ = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )
    if not contours:
      self.get_logger().info(
          'No contours in white mask', throttle_duration_sec=2.0
      )
      return

    best_candidate = None
    best_score = -1.0
    largest_info = None

    for cnt in contours:
      area = cv2.contourArea(cnt)
      perimeter = cv2.arcLength(cnt, True)
      if perimeter <= 1e-6 or area <= 0.0:
        continue

      circularity = 4.0 * math.pi * area / (perimeter * perimeter)
      ((cx, cy), radius) = cv2.minEnclosingCircle(cnt)

      if largest_info is None or radius > largest_info[2]:
        largest_info = (cx, cy, radius, circularity)

      if not (self.min_radius_px <= radius <= self.max_radius_px):
        continue
      if circularity < self.min_circularity:
        continue

      score = circularity * area
      if score > best_score:
        best_score = score
        best_candidate = (cx, cy, radius)

    if best_candidate is None:
      if largest_info is not None:
        dcx, dcy, dr, dcirc = largest_info
        self.get_logger().info(
            f'No match (n={len(contours)}): largest at ({dcx:.1f}, {dcy:.1f}), '
            f'r={dr:.1f}px, circ={dcirc:.2f}',
            throttle_duration_sec=2.0,
        )
      return

    cx, cy, radius = best_candidate

    half_w = msg.width / 2.0
    half_h = msg.height / 2.0
    norm_x = (half_w - cx) / half_w
    norm_y = (half_h - cy) / half_h

    slide_val = self._clamp(
        self.gain_slide * norm_x, self.slide_min, self.slide_max
    )
    tilt_val = self._clamp(
        self.gain_tilt * norm_y, self.tilt_min, self.tilt_max
    )

    self.get_logger().info(
        f'BALL DETECTED: x={cx:.1f}, y={cy:.1f}, r={radius:.1f}px -> '
        f'slide={slide_val:.2f}, tilt={tilt_val:.2f}',
        throttle_duration_sec=0.5,
    )

    pt_msg = PointStamped()
    pt_msg.header = msg.header
    pt_msg.point.x = float(cx)
    pt_msg.point.y = float(cy)
    pt_msg.point.z = float(radius)
    self.ball_pub.publish(pt_msg)

    slide_msg = Float64()
    slide_msg.data = float(slide_val)
    self.slide_pub.publish(slide_msg)

    tilt_msg = Float64()
    tilt_msg.data = float(tilt_val)
    self.tilt_pub.publish(tilt_msg)


def main(args=None):
  rclpy.init(args=args)
  node = BallDetectorNode()
  try:
    rclpy.spin(node)
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()