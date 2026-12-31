"""Publish RC car visibility and image coordinates from a single camera."""

import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool


class RcCarMarker(Node):

    def __init__(self):
        super().__init__('rc_car_marker')
        self.marker_id = self.declare_parameter('marker_id', 0).value
        if not 0 <= self.marker_id < 50:
            raise ValueError('marker_id must be between 0 and 49 for DICT_4X4_50')
        compressed = self.declare_parameter('compressed', False).value
        device = self.declare_parameter('video_device', '').value
        self.bridge = CvBridge()
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = (
            cv2.aruco.ArucoDetector(self.dictionary)
            if hasattr(cv2.aruco, 'ArucoDetector') else None
        )
        self.visible_pub = self.create_publisher(Bool, 'rc_car_visible', 1)
        self.pixel_pub = self.create_publisher(PointStamped, 'rc_car_pixel', 1)
        self.capture = None
        if device:
            self.capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
            if not self.capture.isOpened():
                self.capture.release()
                raise ValueError(f'Could not open {device}')
            self.image_pub = self.create_publisher(Image, 'image', qos_profile_sensor_data)
            self.create_timer(0.1, self.on_capture)
        else:
            self.create_subscription(
                CompressedImage if compressed else Image, 'image', self.on_image,
                qos_profile_sensor_data,
            )

    def on_capture(self):
        ok, image = self.capture.read()
        if not ok:
            self.get_logger().warning('Webcam frame unavailable', throttle_duration_sec=5.0)
            return
        msg = self.bridge.cv2_to_imgmsg(image, 'bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'webcam_optical_frame'
        self.image_pub.publish(msg)
        self.on_image(msg)

    def on_image(self, msg):
        now = self.get_clock().now()
        stamp = Time.from_msg(msg.header.stamp, clock_type=now.clock_type)
        if stamp.nanoseconds == 0 or not -0.25 <= (now - stamp).nanoseconds / 1e9 <= 1.0:
            return
        try:
            if isinstance(msg, CompressedImage):
                gray = self.bridge.compressed_imgmsg_to_cv2(msg, 'mono8')
            else:
                gray = self.bridge.imgmsg_to_cv2(msg, 'mono8')
            if self.detector is None:
                corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary)
            else:
                corners, ids, _ = self.detector.detectMarkers(gray)
        except (CvBridgeError, cv2.error) as exc:
            self.get_logger().warning(f'Invalid camera image: {exc}', throttle_duration_sec=5.0)
            return

        matches = [] if ids is None else np.flatnonzero(ids.ravel() == self.marker_id)
        self.visible_pub.publish(Bool(data=len(matches) > 0))
        if len(matches) != 1:
            return

        # The intersection of the diagonals is the projected marker center.
        vertices = np.column_stack((corners[matches[0]].reshape(4, 2), np.ones(4)))
        center = np.cross(
            np.cross(vertices[0], vertices[2]), np.cross(vertices[1], vertices[3]),
        )
        if abs(center[2]) < 1e-9:
            return
        pixel = PointStamped()
        pixel.header = msg.header
        pixel.point.x, pixel.point.y = (float(value) for value in center[:2] / center[2])
        self.pixel_pub.publish(pixel)


def main():
    rclpy.init()
    node = None
    try:
        node = RcCarMarker()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if node.capture is not None:
                node.capture.release()
            node.destroy_node()
        rclpy.try_shutdown()
