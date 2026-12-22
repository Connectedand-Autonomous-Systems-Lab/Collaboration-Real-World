#!/usr/bin/env python3
"""
Replay a saved HoloLens 2 run (from project_hl2ss save_depth_scan.py) as ROS 2
topics that depthimage_to_laserscan turns into a meaningful 2D scan.

Why not feed the raw depth PNGs straight to depthimage_to_laserscan?
  - HL2 long-throw pixels are radial distance along a distorted ray, not
    pinhole z-depth.
  - The depth camera is tilted ~15-25 deg down and the head pitches/rolls, so
    "the centre row" is not a horizontal slice of the room.

What this node does per frame:
  1. raw depth -> camera-frame XYZ using the saved calibration (xy1, depth_scale)
  2. camera -> world with the saved per-frame pose (C2W), converted to ROS
     axes (x forward, y left, z up). HoloLens world is gravity aligned.
  3. keep points inside a height band relative to the headset
     (default: 1.4 m below .. 0.3 m above the depth camera)
  4. render them into a *virtual, level* pinhole depth image (16UC1, mm) whose
     centre rows hold the closest obstacle per column, plus a matching
     CameraInfo with no distortion
  5. publish TF odom -> hololens (position + yaw only, i.e. a 2D base frame)
     and hololens -> hololens_depth_optical (static, optical convention)

Then run depthimage_to_laserscan with output_frame = hololens (see
launch/hololens_run_scan.launch.py).

Published topics:
  hololens/depth              sensor_msgs/Image       virtual level depth, 16UC1 mm
  hololens/depth_cameraInfo   sensor_msgs/CameraInfo  matching pinhole intrinsics
  hololens/depth_points       sensor_msgs/PointCloud2 band points in odom (optional)
  hololens/odom               nav_msgs/Odometry       same pose as the TF
  tf                          odom -> hololens

Parameters (ros2 run ... --ros-args -p name:=value):
  run_dir           path to run folder (contains data_depth_<sensor>.csv)
  sensor            longthrow | ahat                       (default longthrow)
  rate              replay speed factor, 1.0 = real time   (default 1.0)
  loop              restart at the end                      (default false)
  min_height        band bottom, m, relative to depth cam  (default -1.4)
  max_height        band top,    m, relative to depth cam  (default  0.3)
  min_range/max_range  m                                   (default 0.3 / 6.0)
  hfov_deg          virtual camera horizontal FOV          (default 100)
  image_width       virtual image width (= scan beams)     (default 400)
  image_height      virtual image rows (centre rows filled)(default 5)
  publish_tf        publish odom -> hololens               (default true)
  publish_points    publish PointCloud2 for rviz           (default true)
  odom_frame, base_frame, optical_frame                    frame names

Do not run tf_publisher.py at the same time (it also publishes odom -> hololens).
"""

import os
import math
import time

import numpy as np
import pandas as pd
import cv2

# HoloLens world (x right, y up, -z forward) -> ROS (x forward, y left, z up)
R_HL_TO_ROS = np.array([[0.0, 0.0, -1.0],
                        [-1.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0]])


# ----------------------------------------------------------------------------
# ROS-independent core (kept separate so it can be tested offline)
# ----------------------------------------------------------------------------

class RunData:
    def __init__(self, run_dir, sensor='longthrow'):
        self.run_dir = os.path.expanduser(run_dir)
        self.sensor = sensor
        self.depth_dir = os.path.join(self.run_dir, f'depth_{sensor}')
        calib = os.path.join(self.depth_dir, 'calibration')

        csv_path = os.path.join(self.run_dir, f'data_depth_{sensor}.csv')
        if not os.path.isfile(csv_path):
            raise FileNotFoundError(f'{csv_path} not found')
        self.xy1 = np.load(os.path.join(calib, 'xy1.npy')).astype(np.float32)
        self.depth_scale = np.load(os.path.join(calib, 'depth_scale.npy')).astype(np.float32)

        df = pd.read_csv(csv_path)
        df = df[df['Valid pose'] == True]  # noqa: E712
        self.frames = df['Depth frame'].to_numpy()
        self.timestamps = df['Timestamp'].to_numpy(dtype=np.int64)  # 100 ns ticks
        cols = [f'C2W {i},{j}' for i in range(4) for j in range(4)]
        self.c2w = df[cols].to_numpy(dtype=np.float64).reshape(-1, 4, 4)
        self.invalid_raw = 4090 if sensor == 'longthrow' else 0xFFFF

    def __len__(self):
        return len(self.frames)

    def load_depth(self, k):
        path = os.path.join(self.depth_dir, 'depth', f'{self.frames[k]}.png')
        return cv2.imread(path, cv2.IMREAD_UNCHANGED)


def camera_pose_ros(c2w):
    """Depth camera position and yaw in the ROS world frame."""
    pos = R_HL_TO_ROS @ c2w[3, :3]
    fwd = R_HL_TO_ROS @ c2w[2, :3]          # camera +z axis in world
    yaw = math.atan2(fwd[1], fwd[0])
    return pos, yaw


def depth_to_world_ros(raw, c2w, xy1, depth_scale, invalid_raw, min_range, max_range):
    """Raw HL depth image -> Nx3 points in ROS world (odom) frame."""
    valid = (raw > 0) & (raw < invalid_raw)
    z = raw.astype(np.float32) / depth_scale
    pts = xy1[valid] * z[valid][:, None]
    r = np.linalg.norm(pts, axis=1)
    keep = (r >= min_range) & (r <= max_range)
    pts = pts[keep]
    world_hl = pts @ c2w[:3, :3] + c2w[3, :3]   # hl2ss row-vector convention
    return world_hl @ R_HL_TO_ROS.T


def level_virtual_depth(points_world, cam_pos, yaw, min_h, max_h,
                        width, height, hfov_deg, min_range, max_range):
    """
    Project band points into a level pinhole depth image (uint16 mm).
    Returns (image, fx, cx, cy, band_points_world).
    """
    d = points_world - cam_pos
    c, s = math.cos(-yaw), math.sin(-yaw)
    x_l = c * d[:, 0] - s * d[:, 1]          # forward
    y_l = s * d[:, 0] + c * d[:, 1]          # left
    z_l = d[:, 2]                            # up

    horiz = np.hypot(x_l, y_l)
    band = ((z_l >= min_h) & (z_l <= max_h) & (x_l > 0.05)
            & (horiz >= min_range) & (horiz <= max_range))
    x_l, y_l = x_l[band], y_l[band]

    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    cx = (width - 1) / 2.0
    cy = (height - 1) / 2.0

    zbuf = np.full(width, np.inf, dtype=np.float32)
    if x_l.size:
        u = np.round(fx * (-y_l) / x_l + cx).astype(np.int64)
        inside = (u >= 0) & (u < width)
        np.minimum.at(zbuf, u[inside], x_l[inside].astype(np.float32))

    row = np.where(np.isfinite(zbuf), np.round(zbuf * 1000.0), 0).astype(np.uint16)
    image = np.repeat(row[None, :], height, axis=0)
    return image, fx, cx, cy, points_world[band]


# ----------------------------------------------------------------------------
# ROS 2 node
# ----------------------------------------------------------------------------

def main(args=None):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image, CameraInfo, PointCloud2
    from sensor_msgs_py import point_cloud2
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from std_msgs.msg import Header
    from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

    class HololensRunToScan(Node):
        def __init__(self):
            super().__init__('hololens_run_to_scan')
            p = self.declare_parameter
            self.run_dir = p('run_dir', '/home/mayooran/Documents/temp/run1').value
            self.sensor = p('sensor', 'longthrow').value
            self.rate = float(p('rate', 1.0).value)
            self.loop = bool(p('loop', False).value)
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

            self.data = RunData(self.run_dir, self.sensor)
            if len(self.data) == 0:
                raise RuntimeError('no frames with a valid pose in this run')
            self.get_logger().info(
                f'Loaded {len(self.data)} {self.sensor} frames from {self.data.run_dir}')

            self.depth_pub = self.create_publisher(Image, 'hololens/depth', 10)
            self.info_pub = self.create_publisher(CameraInfo, 'hololens/depth_cameraInfo', 10)
            self.points_pub = self.create_publisher(PointCloud2, 'hololens/depth_points', 10)
            self.odom_pub = self.create_publisher(Odometry, 'hololens/odom', 10)
            self.tf_br = TransformBroadcaster(self)
            self.static_br = StaticTransformBroadcaster(self)
            self._publish_static_optical()

            self.k = 0
            self.t0_wall = None
            self.t0_rec = None
            self.timer = self.create_timer(0.005, self._tick)

        def _publish_static_optical(self):
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.base_frame
            t.child_frame_id = self.optical_frame
            # optical (z fwd, x right, y down) relative to base (x fwd, y left, z up)
            t.transform.rotation.x = -0.5
            t.transform.rotation.y = 0.5
            t.transform.rotation.z = -0.5
            t.transform.rotation.w = 0.5
            self.static_br.sendTransform(t)

        def _tick(self):
            if self.k >= len(self.data):
                if not self.loop:
                    self.get_logger().info('End of run.', once=True)
                    return
                self.k = 0
                self.t0_wall = None

            rec_t = self.data.timestamps[self.k] * 1e-7
            now = time.monotonic()
            if self.t0_wall is None:
                self.t0_wall, self.t0_rec = now, rec_t
            if (rec_t - self.t0_rec) / max(self.rate, 1e-6) > now - self.t0_wall:
                return  # not due yet

            k = self.k
            self.k += 1
            raw = self.data.load_depth(k)
            if raw is None:
                self.get_logger().warn(f'missing depth image for frame {self.data.frames[k]}')
                return

            c2w = self.data.c2w[k]
            cam_pos, yaw = camera_pose_ros(c2w)
            pts = depth_to_world_ros(raw, c2w, self.data.xy1, self.data.depth_scale,
                                     self.data.invalid_raw, self.min_range, self.max_range)
            img, fx, cx, cy, band_pts = level_virtual_depth(
                pts, cam_pos, yaw, self.min_h, self.max_h, self.width, self.height,
                self.hfov, self.min_range, self.max_range)

            stamp = self.get_clock().now().to_msg()
            self._publish_pose(stamp, cam_pos, yaw)
            self._publish_depth(stamp, img, fx, cx, cy)
            if self.publish_points and band_pts.size:
                header = Header(stamp=stamp, frame_id=self.odom_frame)
                self.points_pub.publish(
                    point_cloud2.create_cloud_xyz32(header, band_pts[::4].astype(np.float32)))

        def _publish_pose(self, stamp, pos, yaw):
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

    rclpy.init(args=args)
    node = HololensRunToScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
