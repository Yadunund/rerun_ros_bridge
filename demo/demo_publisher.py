#!/usr/bin/env python3
# Copyright 2026 Yadunund Vijay
# SPDX-License-Identifier: Apache-2.0
"""A small simulated warehouse that publishes every topic type the bridge displays.

A differential-drive robot drives a loop between shelves. Its sensors are raycast
against the same world: a 16-ring 3D lidar (PointCloud2), a planar LaserScan, and an
RGB and depth camera on a panning mount. It also publishes the robot description, TF,
joint states, an occupancy map, a rolling local costmap, odometry, a planned path, a
goal, an AMCL-style pose with covariance, markers and diagnostics.

Needs only rclpy and numpy.
"""

import math

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import (
    Point, PoseStamped, PoseWithCovarianceStamped, Quaternion, TransformStamped)
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan, PointCloud2, PointField
from std_msgs.msg import ColorRGBA, String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

# The world, in the map frame: a 12 m x 8 m room. Boxes are (min xyz, max xyz, rgb).
WALL = 0.15
ROOM_X, ROOM_Y, WALL_H = 12.0, 8.0, 2.0
BOXES = [
    # Walls.
    ((-WALL, -WALL, 0.0), (ROOM_X + WALL, 0.0, WALL_H), (0.80, 0.80, 0.78)),
    ((-WALL, ROOM_Y, 0.0), (ROOM_X + WALL, ROOM_Y + WALL, WALL_H), (0.80, 0.80, 0.78)),
    ((-WALL, 0.0, 0.0), (0.0, ROOM_Y, WALL_H), (0.72, 0.74, 0.78)),
    ((ROOM_X, 0.0, 0.0), (ROOM_X + WALL, ROOM_Y, WALL_H), (0.72, 0.74, 0.78)),
    # Shelves.
    ((3.0, 2.2, 0.0), (5.0, 2.8, 1.6), (0.90, 0.45, 0.15)),
    ((3.0, 5.2, 0.0), (5.0, 5.8, 1.6), (0.15, 0.55, 0.85)),
    ((7.0, 2.2, 0.0), (9.0, 2.8, 1.6), (0.20, 0.70, 0.35)),
    ((7.0, 5.2, 0.0), (9.0, 5.8, 1.6), (0.85, 0.25, 0.45)),
    # Crates.
    ((5.6, 7.0, 0.0), (6.4, 7.7, 0.8), (0.75, 0.60, 0.35)),
    ((0.4, 3.4, 0.0), (1.0, 4.6, 0.6), (0.75, 0.60, 0.35)),
]
# Pillars: (x, y, radius, height, rgb).
CYLINDERS = [(6.0, 4.0, 0.3, WALL_H, (0.55, 0.55, 0.60)), (10.7, 4.0, 0.3, WALL_H, (0.55, 0.55, 0.60))]

BOX_MIN = np.array([b[0] for b in BOXES])
BOX_MAX = np.array([b[1] for b in BOXES])
BOX_RGB = np.array([b[2] for b in BOXES])
CYL = np.array([c[:4] for c in CYLINDERS])
CYL_RGB = np.array([c[4] for c in CYLINDERS])

# The robot's route: a rounded rectangle around the shelves, driven at SPEED.
ROUTE_X0, ROUTE_X1, ROUTE_Y0, ROUTE_Y1, ROUTE_R = 1.6, 10.4, 1.3, 6.7, 1.2
SPEED = 0.7
WHEEL_RADIUS = 0.08
LASER_Z = 0.42
CAMERA_XYZ = (0.22, 0.0, 0.32)

URDF = """<?xml version="1.0"?>
<robot name="demo_bot">
  <material name="body"><color rgba="0.15 0.35 0.75 1"/></material>
  <material name="dark"><color rgba="0.12 0.12 0.12 1"/></material>
  <material name="sensor"><color rgba="0.95 0.75 0.10 1"/></material>
  <link name="base_link">
    <visual><origin xyz="0 0 0.16"/><geometry><box size="0.56 0.40 0.18"/></geometry>
      <material name="body"/></visual>
  </link>
  <link name="wheel_left_link">
    <visual><origin rpy="1.5708 0 0"/><geometry><cylinder radius="0.08" length="0.05"/></geometry>
      <material name="dark"/></visual>
  </link>
  <joint name="wheel_left_joint" type="continuous">
    <parent link="base_link"/><child link="wheel_left_link"/>
    <origin xyz="0 0.23 0.08"/><axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_right_link">
    <visual><origin rpy="1.5708 0 0"/><geometry><cylinder radius="0.08" length="0.05"/></geometry>
      <material name="dark"/></visual>
  </link>
  <joint name="wheel_right_joint" type="continuous">
    <parent link="base_link"/><child link="wheel_right_link"/>
    <origin xyz="0 -0.23 0.08"/><axis xyz="0 1 0"/>
  </joint>
  <link name="laser">
    <visual><geometry><cylinder radius="0.06" length="0.08"/></geometry><material name="dark"/></visual>
  </link>
  <joint name="laser_joint" type="fixed">
    <parent link="base_link"/><child link="laser"/><origin xyz="0.0 0 {laser_z}"/>
  </joint>
  <link name="mast">
    <visual><origin xyz="0 0 0.06"/><geometry><cylinder radius="0.025" length="0.12"/></geometry>
      <material name="dark"/></visual>
  </link>
  <joint name="mast_joint" type="fixed">
    <parent link="base_link"/><child link="mast"/><origin xyz="{cx} 0 0.25"/>
  </joint>
  <link name="camera_link">
    <visual><geometry><box size="0.05 0.12 0.05"/></geometry><material name="sensor"/></visual>
  </link>
  <joint name="camera_pan_joint" type="revolute">
    <parent link="mast"/><child link="camera_link"/><origin xyz="0 0 {cz_rel}"/>
    <axis xyz="0 0 1"/><limit lower="-1.0" upper="1.0" effort="1" velocity="1"/>
  </joint>
  <link name="camera_optical_frame"/>
  <joint name="camera_optical_joint" type="fixed">
    <parent link="camera_link"/><child link="camera_optical_frame"/>
    <origin rpy="-1.5708 0 -1.5708"/>
  </joint>
</robot>
""".format(laser_z=LASER_Z, cx=CAMERA_XYZ[0], cz_rel=CAMERA_XYZ[2] - 0.25)


def yaw_quaternion(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def route_polyline(step=0.05):
    """Points along the rounded-rectangle route, with their headings and arc lengths."""
    x0, x1, y0, y1, r = ROUTE_X0, ROUTE_X1, ROUTE_Y0, ROUTE_Y1, ROUTE_R
    corners = [(x1 - r, y0 + r, -math.pi / 2), (x1 - r, y1 - r, 0.0),
               (x0 + r, y1 - r, math.pi / 2), (x0 + r, y0 + r, math.pi)]
    straights = [((x0 + r, y0), (x1 - r, y0)), ((x1, y0 + r), (x1, y1 - r)),
                 ((x1 - r, y1), (x0 + r, y1)), ((x0, y1 - r), (x0, y0 + r))]
    pts = []
    for (a, b), (cx, cy, a0) in zip(straights, corners):
        n = max(2, int(math.dist(a, b) / step))
        for i in range(n):
            f = i / n
            pts.append((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])))
        n = max(2, int(r * math.pi / 2 / step))
        for i in range(n):
            ang = a0 + (math.pi / 2) * i / n
            pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    pts = np.array(pts)
    seg = np.linalg.norm(np.diff(pts, axis=0, append=pts[:1]), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    nxt = np.roll(pts, -1, axis=0)
    yaw = np.arctan2(nxt[:, 1] - pts[:, 1], nxt[:, 0] - pts[:, 0])
    return pts, yaw, s, float(seg.sum())


def raycast(origin, dirs, max_range):
    """Distance along each unit ray to the first surface, and the colour and shade there."""
    n = dirs.shape[0]
    with np.errstate(divide='ignore', invalid='ignore'):
        inv = 1.0 / dirs
        t1 = (BOX_MIN[None] - origin) * inv[:, None]
        t2 = (BOX_MAX[None] - origin) * inv[:, None]
    tmin = np.minimum(t1, t2)
    tmax = np.maximum(t1, t2)
    tmin = np.nan_to_num(tmin, nan=-np.inf)
    tmax = np.nan_to_num(tmax, nan=np.inf)
    near = tmin.max(axis=2)
    far = tmax.min(axis=2)
    face = tmin.argmax(axis=2)
    hit = (near <= far) & (far > 0) & (near > 0)
    t_box = np.where(hit, near, np.inf)
    best_box = t_box.argmin(axis=1)
    t = t_box[np.arange(n), best_box]
    rgb = BOX_RGB[best_box]
    # Faces facing along x, y or z are shaded differently, as if lit from above.
    shade = np.array([0.80, 0.62, 1.0])[face[np.arange(n), best_box]]

    # Pillars: a ray against an upright cylinder.
    dx, dy = dirs[:, 0], dirs[:, 1]
    a = dx * dx + dy * dy
    for (cx, cy, r, h), crgb in zip(CYL, CYL_RGB):
        ox, oy = origin[0] - cx, origin[1] - cy
        b = 2 * (ox * dx + oy * dy)
        c = ox * ox + oy * oy - r * r
        disc = b * b - 4 * a * c
        with np.errstate(invalid='ignore', divide='ignore'):
            tc = (-b - np.sqrt(disc)) / (2 * a)
        z = origin[2] + tc * dirs[:, 2]
        ok = (disc > 0) & (tc > 0) & (z >= 0) & (z <= h) & (tc < t)
        t = np.where(ok, tc, t)
        rgb = np.where(ok[:, None], crgb, rgb)
        px = origin[0] + tc * dx - cx
        shade = np.where(ok, 0.6 + 0.4 * np.clip(px / r, -1, 1) ** 2, shade)

    # The floor, as 1 m tiles.
    with np.errstate(divide='ignore', invalid='ignore'):
        tf = -origin[2] / dirs[:, 2]
    floor = (dirs[:, 2] < 0) & (tf < t)
    tf_floor = np.where(floor, tf, 0.0)
    fx = origin[0] + tf_floor * dirs[:, 0]
    fy = origin[1] + tf_floor * dirs[:, 1]
    tile = (np.floor(fx) + np.floor(fy)) % 2
    floor_rgb = np.where(tile[:, None] > 0, (0.42, 0.43, 0.46), (0.50, 0.51, 0.54))
    t = np.where(floor, tf, t)
    rgb = np.where(floor[:, None], floor_rgb, rgb)
    shade = np.where(floor, 1.0, shade)
    t = np.where(t > max_range, np.inf, t)
    return t, rgb, shade


class DemoWorld(Node):

    def __init__(self):
        super().__init__('demo_world')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        sensor = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.description_pub = self.create_publisher(String, '/robot_description', latched)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 100)
        self.tf_static_pub = self.create_publisher(TFMessage, '/tf_static', latched)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.costmap_pub = self.create_publisher(OccupancyGrid, '/local_costmap/costmap', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/lidar/points', sensor)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', sensor)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.amcl_pub = self.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/markers', 10)
        self.image_pub = self.create_publisher(Image, '/camera/image_raw', sensor)
        self.depth_pub = self.create_publisher(Image, '/camera/depth/image_raw', sensor)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', sensor)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)

        self.route, self.route_yaw, self.route_s, self.route_len = route_polyline()
        self.start = self.get_clock().now()
        self.rng = np.random.default_rng(7)

        # The camera: 320x200 with an 80 degree horizontal field of view.
        self.cam_w, self.cam_h = 320, 200
        self.fx = self.fy = self.cam_w / 2 / math.tan(math.radians(40))
        self.cx, self.cy = self.cam_w / 2, self.cam_h / 2
        u, v = np.meshgrid(np.arange(self.cam_w) + 0.5, np.arange(self.cam_h) + 0.5)
        # Optical frame: x right, y down, z forward. Converted to the robot convention
        # (x forward, y left, z up) for raycasting.
        x = (u - self.cx) / self.fx
        y = (v - self.cy) / self.fy
        rays = np.stack([np.ones_like(x), -x, -y], axis=-1).reshape(-1, 3)
        self.cam_rays = rays / np.linalg.norm(rays, axis=1, keepdims=True)
        self.cam_forward = rays[:, 0] / np.linalg.norm(rays, axis=1)

        # The lidar: 16 rings from -15 to +15 degrees, 0.5 degree azimuth steps.
        elev = np.radians(np.linspace(-15, 15, 16))
        azim = np.radians(np.arange(0, 360, 0.5))
        el, az = np.meshgrid(elev, azim, indexing='ij')
        self.lidar_rays = np.stack(
            [np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=-1).reshape(-1, 3)
        self.scan_angles = np.radians(np.arange(-180, 180, 0.5))

        self.publish_static()
        self.create_timer(1 / 30, self.on_motion)
        self.create_timer(1 / 10, self.on_lidar)
        self.create_timer(1 / 10, self.on_camera)
        self.create_timer(1 / 2, self.on_planning)
        self.create_timer(1.0, self.on_slow)

    def elapsed(self):
        return (self.get_clock().now() - self.start).nanoseconds * 1e-9

    def pose(self, t=None):
        """The robot's x, y, yaw and distance travelled at time t."""
        t = self.elapsed() if t is None else t
        s = (SPEED * t) % self.route_len
        i = int(np.searchsorted(self.route_s, s, side='right') - 1)
        x, y = self.route[i]
        return float(x), float(y), float(self.route_yaw[i]), SPEED * t

    def pan(self, t):
        return 0.6 * math.sin(0.45 * t)

    def stamp_header(self, msg, frame):
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame
        return msg

    def transform(self, parent, child, xyz, q):
        t = TransformStamped()
        self.stamp_header(t, parent)
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
        t.transform.rotation = q
        return t

    def publish_static(self):
        self.description_pub.publish(String(data=URDF))
        # What robot_state_publisher would send for the fixed joints, plus map -> odom.
        self.tf_static_pub.publish(TFMessage(transforms=[
            self.transform('map', 'odom', (0.0, 0.0, 0.0), yaw_quaternion(0.0)),
            self.transform('base_link', 'laser', (0.0, 0.0, LASER_Z), yaw_quaternion(0.0)),
            self.transform('base_link', 'mast', (CAMERA_XYZ[0], 0.0, 0.25), yaw_quaternion(0.0)),
            self.transform('camera_link', 'camera_optical_frame', (0.0, 0.0, 0.0),
                           Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5)),
        ]))
        self.map_pub.publish(self.occupancy_map())

    def occupancy_map(self):
        res, ox, oy = 0.05, -0.5, -0.5
        w, h = int((ROOM_X + 1.0) / res), int((ROOM_Y + 1.0) / res)
        xs = ox + (np.arange(w) + 0.5) * res
        ys = oy + (np.arange(h) + 0.5) * res
        gx, gy = np.meshgrid(xs, ys)
        grid = np.full((h, w), -1, dtype=np.int8)
        inside = (gx > -WALL) & (gx < ROOM_X + WALL) & (gy > -WALL) & (gy < ROOM_Y + WALL)
        grid[inside] = 0
        for (x0, y0, _), (x1, y1, _), _ in BOXES:
            grid[(gx >= x0) & (gx <= x1) & (gy >= y0) & (gy <= y1)] = 100
        for cx, cy, r, _ in CYL:
            grid[(gx - cx) ** 2 + (gy - cy) ** 2 <= r * r] = 100
        msg = self.stamp_header(OccupancyGrid(), 'map')
        msg.info.resolution = res
        msg.info.width, msg.info.height = w, h
        msg.info.origin.position.x, msg.info.origin.position.y = ox, oy
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.flatten().tolist()
        return msg

    def obstacle_distance(self, px, py):
        """Distance from each point to the nearest obstacle footprint."""
        d = np.full(px.shape, np.inf)
        for (x0, y0, _), (x1, y1, _), _ in BOXES:
            dx = np.maximum(np.maximum(x0 - px, 0), px - x1)
            dy = np.maximum(np.maximum(y0 - py, 0), py - y1)
            d = np.minimum(d, np.hypot(dx, dy))
        for cx, cy, r, _ in CYL:
            d = np.minimum(d, np.maximum(np.hypot(px - cx, py - cy) - r, 0))
        return d

    def on_motion(self):
        t = self.elapsed()
        x, y, yaw, travelled = self.pose(t)
        wheel = travelled / WHEEL_RADIUS
        pan = self.pan(t)
        wrapped = math.atan2(math.sin(wheel), math.cos(wheel))
        self.tf_pub.publish(TFMessage(transforms=[
            self.transform('odom', 'base_link', (x, y, 0.0), yaw_quaternion(yaw)),
            self.transform('base_link', 'wheel_left_link', (0.0, 0.23, 0.08),
                           Quaternion(x=0.0, y=math.sin(wheel / 2), z=0.0, w=math.cos(wheel / 2))),
            self.transform('base_link', 'wheel_right_link', (0.0, -0.23, 0.08),
                           Quaternion(x=0.0, y=math.sin(wheel / 2), z=0.0, w=math.cos(wheel / 2))),
            self.transform('mast', 'camera_link', (0.0, 0.0, CAMERA_XYZ[2] - 0.25),
                           yaw_quaternion(pan)),
        ]))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['camera_pan_joint', 'wheel_left_joint', 'wheel_right_joint']
        js.position = [pan, wrapped, wrapped]
        js.velocity = [0.6 * 0.45 * math.cos(0.45 * t), SPEED / WHEEL_RADIUS, SPEED / WHEEL_RADIUS]
        self.joint_pub.publish(js)

        odom = self.stamp_header(Odometry(), 'odom')
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation = yaw_quaternion(yaw)
        odom.twist.twist.linear.x = SPEED
        self.odom_pub.publish(odom)

    def on_lidar(self):
        x, y, yaw, _ = self.pose()
        c, s = math.cos(yaw), math.sin(yaw)
        rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        origin = np.array([x, y, LASER_Z])

        dist, _, _ = raycast(origin, self.lidar_rays @ rot.T, 15.0)
        ok = np.isfinite(dist)
        dist = dist[ok] + self.rng.normal(0, 0.01, ok.sum())
        pts = (self.lidar_rays[ok] * dist[:, None]).astype(np.float32)
        height = pts[:, 2:3] + LASER_Z
        data = np.hstack([pts, height.astype(np.float32)])
        cloud = self.stamp_header(PointCloud2(), 'laser')
        cloud.height, cloud.width = 1, data.shape[0]
        cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate(['x', 'y', 'z', 'intensity'])]
        cloud.point_step, cloud.row_step = 16, 16 * data.shape[0]
        cloud.is_dense = True
        cloud.data = data.tobytes()
        self.cloud_pub.publish(cloud)

        dirs = np.stack([np.cos(self.scan_angles), np.sin(self.scan_angles),
                         np.zeros_like(self.scan_angles)], axis=1)
        ranges, _, _ = raycast(origin, dirs @ rot.T, 12.0)
        scan = self.stamp_header(LaserScan(), 'laser')
        scan.angle_min, scan.angle_max = float(self.scan_angles[0]), float(self.scan_angles[-1])
        scan.angle_increment = float(self.scan_angles[1] - self.scan_angles[0])
        scan.range_min, scan.range_max = 0.1, 12.0
        scan.ranges = np.where(np.isfinite(ranges), ranges, np.inf).astype(np.float32).tolist()
        self.scan_pub.publish(scan)

    def on_camera(self):
        t = self.elapsed()
        x, y, yaw, _ = self.pose(t)
        heading = yaw + self.pan(t)
        c, s = math.cos(heading), math.sin(heading)
        rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        cam = np.array([x + math.cos(yaw) * CAMERA_XYZ[0], y + math.sin(yaw) * CAMERA_XYZ[0],
                        CAMERA_XYZ[2]])
        dist, rgb, shade = raycast(cam, self.cam_rays @ rot.T, 20.0)
        hit = np.isfinite(dist)
        fog = np.exp(-np.where(hit, dist, 0) / 18.0)[:, None]
        colour = rgb * shade[:, None] * fog + (1 - fog) * 0.85
        # Above the walls: a pale sky, brighter towards the horizon.
        sky = np.clip(0.95 - 0.5 * self.cam_rays[:, 2:3], 0, 1) * np.array([0.75, 0.85, 1.0])
        colour = np.where(hit[:, None], colour, sky)
        img = (np.clip(colour, 0, 1) * 255).astype(np.uint8).reshape(self.cam_h, self.cam_w, 3)
        depth = np.where(hit, dist * self.cam_forward, np.nan).astype(np.float32)

        stamp = self.get_clock().now().to_msg()
        for pub, enc, arr, step in [(self.image_pub, 'rgb8', img, self.cam_w * 3),
                                    (self.depth_pub, '32FC1', depth, self.cam_w * 4)]:
            msg = Image()
            msg.header.stamp, msg.header.frame_id = stamp, 'camera_optical_frame'
            msg.height, msg.width, msg.encoding, msg.step = self.cam_h, self.cam_w, enc, step
            msg.data = arr.tobytes()
            pub.publish(msg)
        info = CameraInfo()
        info.header.stamp, info.header.frame_id = stamp, 'camera_optical_frame'
        info.width, info.height = self.cam_w, self.cam_h
        info.k = [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy, 0.0, 0.0, 1.0]
        info.p = [self.fx, 0.0, self.cx, 0.0, 0.0, self.fy, self.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        self.info_pub.publish(info)

    def on_planning(self):
        t = self.elapsed()
        x, y, yaw, travelled = self.pose(t)
        # The next 5 m of the route as the plan, its end as the goal.
        path = self.stamp_header(Path(), 'map')
        for ds in np.arange(0.0, 5.0, 0.1):
            px, py, pyaw, _ = self.pose(t + ds / SPEED)
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x, p.pose.position.y = px, py
            p.pose.orientation = yaw_quaternion(pyaw)
            path.poses.append(p)
        self.plan_pub.publish(path)
        goal = self.stamp_header(PoseStamped(), 'map')
        goal.pose = path.poses[-1].pose
        self.goal_pub.publish(goal)

        amcl = self.stamp_header(PoseWithCovarianceStamped(), 'map')
        noise = self.rng.normal(0, 0.03, 2)
        amcl.pose.pose.position.x, amcl.pose.pose.position.y = x + noise[0], y + noise[1]
        amcl.pose.pose.orientation = yaw_quaternion(yaw)
        sx = 0.05 + 0.04 * (1 + math.sin(0.3 * t))
        sy = 0.03 + 0.02 * (1 + math.cos(0.4 * t))
        cov = [0.0] * 36
        cov[0], cov[7], cov[1], cov[6], cov[35] = sx, sy, 0.01, 0.01, 0.02
        amcl.pose.covariance = cov
        self.amcl_pub.publish(amcl)

        # A rolling 5 m local costmap around the robot, inflated around obstacles.
        res, size = 0.05, 100
        ox, oy = round(x / res) * res - size * res / 2, round(y / res) * res - size * res / 2
        cs = ox + (np.arange(size) + 0.5) * res
        rs = oy + (np.arange(size) + 0.5) * res
        gx, gy = np.meshgrid(cs, rs)
        d = self.obstacle_distance(gx, gy)
        cost = np.where(d <= 0.0, 100, np.where(d < 0.3, 99, 98 * np.exp(-1.5 * (d - 0.3))))
        cost = np.clip(cost, 0, 100).astype(np.int8)
        cm = self.stamp_header(OccupancyGrid(), 'map')
        cm.info.resolution, cm.info.width, cm.info.height = res, size, size
        cm.info.origin.position.x, cm.info.origin.position.y, cm.info.origin.position.z = ox, oy, 0.01
        cm.info.origin.orientation.w = 1.0
        cm.data = cost.flatten().tolist()
        self.costmap_pub.publish(cm)

    def on_slow(self):
        t = self.elapsed()
        markers = MarkerArray()
        # Shelves and crates as cubes, pillars as cylinders.
        for i, ((x0, y0, z0), (x1, y1, z1), rgb) in enumerate(BOXES[4:]):
            m = self.stamp_header(Marker(), 'map')
            m.ns, m.id, m.type, m.action = 'obstacles', i, Marker.CUBE, Marker.ADD
            m.pose.position = Point(x=(x0 + x1) / 2, y=(y0 + y1) / 2, z=(z0 + z1) / 2)
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = x1 - x0, y1 - y0, z1 - z0
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
            markers.markers.append(m)
        for i, ((cx, cy, r, h), rgb) in enumerate(zip(CYL, CYL_RGB)):
            m = self.stamp_header(Marker(), 'map')
            m.ns, m.id, m.type, m.action = 'pillars', i, Marker.CYLINDER, Marker.ADD
            m.pose.position = Point(x=float(cx), y=float(cy), z=float(h) / 2)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2 * float(r)
            m.scale.z = float(h)
            m.color = ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=1.0)
            markers.markers.append(m)
        for i, ((x0, y0, z0), (x1, y1, z1), rgb) in enumerate(BOXES[4:8]):
            m = self.stamp_header(Marker(), 'map')
            m.ns, m.id, m.type, m.action = 'shelf_labels', i, Marker.SPHERE, Marker.ADD
            m.pose.position = Point(x=(x0 + x1) / 2, y=(y0 + y1) / 2, z=z1 + 0.25)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.25
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
            markers.markers.append(m)
        dock = self.stamp_header(Marker(), 'map')
        dock.ns, dock.id, dock.type, dock.action = 'zones', 0, Marker.LINE_STRIP, Marker.ADD
        dock.pose.orientation.w = 1.0
        dock.scale.x = 0.04
        dock.color = ColorRGBA(r=0.1, g=0.9, b=0.4, a=1.0)
        dock.points = [Point(x=px, y=py, z=0.02) for px, py in
                       [(10.8, 0.3), (11.8, 0.3), (11.8, 1.3), (10.8, 1.3), (10.8, 0.3)]]
        markers.markers.append(dock)
        heading = self.stamp_header(Marker(), 'map')
        heading.ns, heading.id, heading.type, heading.action = 'dock', 1, Marker.ARROW, Marker.ADD
        heading.points = [Point(x=11.3, y=1.6, z=0.02), Point(x=11.3, y=1.0, z=0.02)]
        heading.scale.x, heading.scale.y, heading.scale.z = 0.05, 0.12, 0.15
        heading.color = ColorRGBA(r=0.1, g=0.9, b=0.4, a=1.0)
        markers.markers.append(heading)
        self.marker_pub.publish(markers)

        battery = 25.2 - 0.004 * t
        diag = self.stamp_header(DiagnosticArray(), '')
        diag.status = [
            DiagnosticStatus(level=DiagnosticStatus.OK, name='battery', message='discharging',
                             values=[KeyValue(key='voltage', value=f'{battery:.2f}'),
                                     KeyValue(key='percentage', value=f'{100 * (battery - 21) / 4.2:.0f}')]),
            DiagnosticStatus(
                level=DiagnosticStatus.WARN if int(t) % 20 >= 15 else DiagnosticStatus.OK,
                name='lidar', message='high packet loss' if int(t) % 20 >= 15 else 'ok',
                values=[KeyValue(key='rate_hz', value='10.0')]),
        ]
        self.diag_pub.publish(diag)


def main():
    rclpy.init()
    node = DemoWorld()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
