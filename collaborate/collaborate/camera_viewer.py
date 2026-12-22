#!/usr/bin/env python3
"""Simple OpenCV viewer for a ROS 2 camera topic.

Usage:
  python3 camera_viewer.py --ros-args -p topic:=/j100_0953/sensors/camera_0/color/image
  python3 camera_viewer.py --ros-args -p topic:=/j100_0953/sensors/camera_0/color/compressed

Topics ending in '/compressed' are decoded as sensor_msgs/CompressedImage,
everything else as sensor_msgs/Image. Press 'q' or Esc in the window to quit.
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge


class CameraViewer(Node):
    def __init__(self):
        super().__init__('camera_viewer')
        self.topic = self.declare_parameter('topic', '/j100_0953/sensors/camera_0/color/image').value
        self.bridge = CvBridge()
        self.frame = None

        if self.topic.endswith('/compressed'):
            self.create_subscription(CompressedImage, self.topic,
                                     self.compressed_cb, qos_profile_sensor_data)
        else:
            self.create_subscription(Image, self.topic,
                                     self.image_cb, qos_profile_sensor_data)
        self.get_logger().info(f'Viewing {self.topic}')

    def image_cb(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge failed: {e}', throttle_duration_sec=2.0)
            return
        enc = msg.encoding.lower()
        if enc == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif enc in ('16uc1', 'mono16', '32fc1'):  # depth images: normalize for display
            img = np.nan_to_num(img.astype(np.float32))
            img = cv2.normalize(img, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
            img = cv2.applyColorMap(img, cv2.COLORMAP_JET)
        self.frame = img

    def compressed_cb(self, msg):
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if img is not None:
            self.frame = img


def main():
    rclpy.init()
    node = CameraViewer()
    window = node.topic
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if node.frame is not None:
                cv2.imshow(window, node.frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()