import cv2
import numpy as np
from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class BallDetectorNode(Node):

  def __init__(self):
    super().__init__('ball_detector')

    self.image_sub = self.create_subscription(
        Image,
        '/goalkeeper/camera/image',
        self._image_callback,
        qos_profile_sensor_data,
    )
    self.ball_pub = self.create_publisher(PointStamped, '/goalkeeper/ball/image_point', 10)

    # Beispiel-HSV-Bereich für einen weißen/hellen Fußball (bei Bedarf im Live-Bild nachjustieren)
    self.lower_hsv = np.array([0, 0, 180], dtype=np.uint8)
    self.upper_hsv = np.array([180, 60, 255], dtype=np.uint8)
    self.min_radius_px = 3.0

  def _image_callback(self, msg: Image) -> None:
    if msg.encoding != 'rgb8':
      self.get_logger().warn(f'Unerwartetes Encoding: {msg.encoding}', throttle_duration_sec=5.0)
      return

    frame_rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
    frame_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
    frame_hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)

    mask = cv2.inRange(frame_hsv, self.lower_hsv, self.upper_hsv)
    mask = cv2.erode(mask, None, iterations=1)
    mask = cv2.dilate(mask, None, iterations=2)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
      return

    largest = max(contours, key=cv2.contourArea)
    ((cx, cy), radius) = cv2.minEnclosingCircle(largest)

    if radius < self.min_radius_px:
      return

    out = PointStamped()
    out.header = msg.header
    # x, y: Pixelkoordinaten im 320x240-Bild; z: geschätzter Radius in Pixeln als Proxy für Nähe
    out.point.x = float(cx)
    out.point.y = float(cy)
    out.point.z = float(radius)
    self.ball_pub.publish(out)


def main(args=None):
  rclpy.init(args=args)
  node = BallDetectorNode()
  try:
    rclpy.spin(node)
  finally:
    node.destroy_node()
    rclpy.shutdown()
    