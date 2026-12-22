#!/usr/bin/env python3
"""
Live HoloLens 2 long-throw depth -> level virtual depth image for
depthimage_to_laserscan (same processing as hololens_run_to_scan, but straight
from the device instead of a saved run).

Uses the hl2ss copy in project_hl2ss/codes (the version matching the HoloLens
app used by write_max_*.py). Only one client can hold the long-throw stream,
so do not run save_depth_scan.py / write_max_stream_si_depth.py at the same
time.

Published (same as the replay node):
  hololens/depth, hololens/depth_cameraInfo, hololens/depth_points,
  hololens/odom, TF odom -> hololens (+ static hololens -> hololens_depth_optical)

Parameters:
  hl2ss_path   folder containing hl2ss.py / hl2ss_3dcv.py
               (default /home/mayooran/Documents/project_hl2ss/codes)
  host         HoloLens IP; empty = read <hl2ss_path>/ip_address.txt
  plus min_height, max_height, min_range, max_range, hfov_deg, image_width,
  image_height, publish_tf, publish_points, odom_frame, base_frame,
  optical_frame  (see hololens_run_to_scan.py)
"""

import os
import sys
import time
import threading

import numpy as np

from hololens_ros2_bridge.hololens_run_to_scan import (
    camera_pose_ros, depth_to_world_ros, level_virtual_depth)


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image, CameraInfo, PointCloud2
    from sensor_msgs_py import point_cloud2
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from std_msgs.msg import Header
    from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
    import math

    class HololensLiveScan(Node):
        def __init__(self):
            super().__init__('hololens_live_scan')
            p = self.declare_parameter
            hl2ss_path = p('hl2ss_path', '/home/mayooran/Documents/project_hl2ss/codes').value
            host = p('host', '').value
            self.min_h = float(p('min_height', -1.4).value)
            self.max_h = float(p('max_height', 0.3).value)
            self.min_range = float(p('min_range', 0.3).value)
            self.max_range = float(p('max_range', 6.0).value)
            self.hfov = float(p('hfov_deg', 100.0).value)
            self.width = int(p('image_width', 400).value)
            self.height = int(p('image_height', 5).value)
            self.publish_tf = bool(p('publish_tf', True).value)
            self.publish_points = bool(p('publish_points', True).value)
            self.odom_frame = p('odom_frame', 'odom').value
            self.base_frame = p('base_frame', 'hololens').value
            self.optical_frame = p('optical_frame', 'hololens_depth_optical').value

            sys.path.insert(0, hl2ss_path)
            import hl2ss
            import hl2ss_3dcv
            self.hl2ss = hl2ss

            if not host:
                with open(os.path.join(hl2ss_path, 'ip_address.txt')) as f:
                    host = f.read().split('\n')[0].strip()
            self.host = host
            self.port = hl2ss.StreamPort.RM_DEPTH_LONGTHROW

            self.get_logger().info(f'Downloading long-throw calibration from {host} ...')
            calib = hl2ss.download_calibration_rm_depth_longthrow(host, self.port)
            xy1, scale, _ = hl2ss_3dcv.rm_depth_registration(
                calib.uv2xy, calib.scale, calib.extrinsics, calib.intrinsics, calib.extrinsics)
            self.xy1 = xy1.astype(np.float32)
            self.depth_scale = scale.astype(np.float32)
            self.cam_to_rig = np.linalg.inv(calib.extrinsics)

            self.depth_pub = self.create_publisher(Image, 'hololens/depth', 10)
            self.info_pub = self.create_publisher(CameraInfo, 'hololens/depth_cameraInfo', 10)
            self.points_pub = self.create_publisher(PointCloud2, 'hololens/depth_points', 10)
            self.odom_pub = self.create_publisher(Odometry, 'hololens/odom', 10)
            self.tf_br = TransformBroadcaster(self)
            self.static_br = StaticTransformBroadcaster(self)
            self._publish_static_optical()

            self._lock = threading.Lock()
            self._latest = None
            self._running = True
            self._frames = 0
            self._thread = threading.Thread(target=self._receive, daemon=True)
            self._thread.start()
            self.create_timer(0.02, self._process)
            self.create_timer(5.0, self._report)

        # -- device side -----------------------------------------------------
        def _receive(self):
            hl2ss = self.hl2ss
            while self._running and rclpy.ok():
                client = hl2ss.rx_decoded_rm_depth_longthrow(
                    self.host, self.port, hl2ss.ChunkSize.RM_DEPTH_LONGTHROW,
                    hl2ss.StreamMode.MODE_1, hl2ss.PngFilterMode.Paeth)
                try:
                    client.open()
                    self.get_logger().info('Long-throw stream connected.')
                    while self._running and rclpy.ok():
                        data = client.get_next_packet()
                        with self._lock:
                            self._latest = data
                except Exception as e:
                    if self._running:
                        self.get_logger().warn(f'Depth stream error: {e}; reconnecting in 2 s')
                        time.sleep(2.0)
                finally:
                    try:
                        client.close()
                    except Exception:
                        pass

        # -- ROS side ----------------------------------------------------------
        def _process(self):
            with self._lock:
                data, self._latest = self._latest, None
            if data is None or data.payload is None or data.payload.depth is None:
                return
            if data.pose is None or not self.hl2ss.is_valid_pose(data.pose):
                self.get_logger().warn('Invalid pose, skipping frame', throttle_duration_sec=2.0)
                return

            c2w = self.cam_to_rig @ data.pose
            raw = np.asarray(data.payload.depth)
            cam_pos, yaw = camera_pose_ros(c2w)
            pts = depth_to_world_ros(raw, c2w, self.xy1, self.depth_scale, 4090,
                                     self.min_range, self.max_range)
            img, fx, cx, cy, band_pts = level_virtual_depth(
                pts, cam_pos, yaw, self.min_h, self.max_h, self.width, self.height,
                self.hfov, self.min_range, self.max_range)

            stamp = self.get_clock().now().to_msg()
            self._publish_pose(stamp, cam_pos, yaw, math)
            self._publish_depth(stamp, img, fx, cx, cy)
            if self.publish_points and band_pts.size:
                header = Header(stamp=stamp, frame_id=self.odom_frame)
                self.points_pub.publish(
                    point_cloud2.create_cloud_xyz32(header, band_pts[::4].astype(np.float32)))
            self._frames += 1

        def _report(self):
            self.get_logger().info(f'{self._frames / 5.0:.1f} depth frames/s published')
            self._frames = 0

        def _publish_static_optical(self):
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.base_frame
            t.child_frame_id = self.optical_frame
            t.transform.rotation.x = -0.5
            t.transform.rotation.y = 0.5
            t.transform.rotation.z = -0.5
            t.transform.rotation.w = 0.5
            self.static_br.sendTransform(t)

        def _publish_pose(self, stamp, pos, yaw, math):
            qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
            if self.publish_tf:
                t = TransformStamped()
                t.header.stamp = stamp
                t.header.frame_id = self.odom_frame
                t.child_frame_id = self.base_frame
                t.transform.translation.x = float(pos[0])
                t.transform.translation.y = float(pos[1])
                t.transform.translation.z = float(pos[2])
                t.transform.rotation.z = qz
                t.transform.rotation.w = qw
                self.tf_br.sendTransform(t)
            o = Odometry()
            o.header.stamp = stamp
            o.header.frame_id = self.odom_frame
            o.child_frame_id = self.base_frame
            o.pose.pose.position.x = float(pos[0])
            o.pose.pose.position.y = float(pos[1])
            o.pose.pose.position.z = float(pos[2])
            o.pose.pose.orientation.z = qz
            o.pose.pose.orientation.w = qw
            self.odom_pub.publish(o)

        def _publish_depth(self, stamp, img, fx, cx, cy):
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = self.optical_frame
            msg.height, msg.width = img.shape
            msg.encoding = '16UC1'
            msg.is_bigendian = False
            msg.step = msg.width * 2
            msg.data = img.tobytes()
            self.depth_pub.publish(msg)

            info = CameraInfo()
            info.header = msg.header
            info.width, info.height = msg.width, msg.height
            info.distortion_model = 'plumb_bob'
            info.d = [0.0] * 5
            info.k = [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [fx, 0.0, cx, 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            self.info_pub.publish(info)

        def stop(self):
            self._running = False

    rclpy.init(args=args)
    node = HololensLiveScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
