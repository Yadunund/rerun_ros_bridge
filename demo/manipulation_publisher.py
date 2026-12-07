#!/usr/bin/env python3
# Copyright 2026 Yadunund Vijay
# SPDX-License-Identifier: Apache-2.0
"""A simulated tabletop pick-and-place cell that publishes what a manipulation stack would.

A five-axis arm with a parallel gripper picks coloured cubes off a table and drops them
into a bin, one after another, and respawns them when the table is clear. Two RGB-D
cameras are raycast against the same scene: one overlooking the table, one on the wrist.
It publishes the robot description, TF and joint states, both cameras' colour, depth and
intrinsics, the overhead camera's coloured point cloud, the planning scene and detections
as markers, the grasp pose, the estimated object pose with covariance, the planned tool
path, the tool pose as odometry (drawn as a trail) and the task state as text.

Needs only rclpy and numpy.
"""

import math

from geometry_msgs.msg import (
    Point, PoseStamped, PoseWithCovarianceStamped, Quaternion, TransformStamped)
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2, PointField
from std_msgs.msg import ColorRGBA, String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

# The arm, in metres: base to shoulder, upper arm, forearm, wrist to hand, hand to the
# point between the fingertips (the tool centre point).
BASE_H, SHOULDER_H, UPPER, FORE, WRIST, TCP = 0.10, 0.05, 0.35, 0.30, 0.06, 0.085
GRIP_OPEN, CUBE = 0.09, 0.045
APPROACH_Z = 0.20

# The table top is z = 0, the arm stands at the origin.
TABLE_MIN, TABLE_MAX = np.array([-0.45, -0.85, -0.04]), np.array([0.95, 0.85, 0.0])
BIN_CENTRE, BIN_INNER, BIN_WALL, BIN_H = np.array([0.10, 0.44]), 0.17, 0.012, 0.07
CUBE_COLOURS = {'red': (0.86, 0.20, 0.18), 'green': (0.20, 0.70, 0.30),
                'blue': (0.20, 0.42, 0.88), 'yellow': (0.95, 0.78, 0.15)}
ARM_RGB, DARK_RGB = (0.80, 0.82, 0.86), (0.20, 0.21, 0.23)
LIGHT = np.array([0.35, -0.45, 1.0]) / np.linalg.norm([0.35, -0.45, 1.0])

# The overhead camera, looking at the middle of the table from the front right.
SCENE_CAM_POS, SCENE_CAM_TARGET = np.array([1.00, -0.62, 0.72]), np.array([0.30, 0.08, 0.05])
# The wrist camera on the hand, tilted back towards the fingertips.
WRIST_CAM_XYZ, WRIST_CAM_PITCH = (0.075, 0.0, -0.035), -0.55

# Pick-and-place phases and how long each takes, in seconds.
PHASES = [('approach', 1.6), ('descend', 0.8), ('grasp', 0.5), ('lift', 0.8),
          ('transfer', 1.8), ('lower', 0.6), ('release', 0.4), ('retreat', 0.6)]

URDF = """<?xml version="1.0"?>
<robot name="demo_arm">
  <material name="arm"><color rgba="{arm} 1"/></material>
  <material name="dark"><color rgba="{dark} 1"/></material>
  <material name="accent"><color rgba="0.95 0.55 0.10 1"/></material>
  <link name="base_link">
    <visual><origin xyz="0 0 0.05"/><geometry><cylinder radius="0.08" length="0.10"/></geometry>
      <material name="dark"/></visual>
  </link>
  <link name="link1">
    <visual><origin xyz="0 0 0.025"/><geometry><cylinder radius="0.065" length="0.05"/></geometry>
      <material name="arm"/></visual>
  </link>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/><origin xyz="0 0 {base_h}"/>
    <axis xyz="0 0 1"/><limit lower="-3.1" upper="3.1" effort="50" velocity="2"/>
  </joint>
  <link name="link2">
    <visual><origin xyz="0 0 {upper_half}"/><geometry><cylinder radius="0.045" length="{upper}"/></geometry>
      <material name="arm"/></visual>
    <visual><origin rpy="1.5708 0 0"/><geometry><cylinder radius="0.055" length="0.11"/></geometry>
      <material name="accent"/></visual>
  </link>
  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="link2"/><origin xyz="0 0 {shoulder_h}"/>
    <axis xyz="0 1 0"/><limit lower="-2.0" upper="2.0" effort="50" velocity="2"/>
  </joint>
  <link name="link3">
    <visual><origin xyz="0 0 {fore_half}"/><geometry><cylinder radius="0.038" length="{fore}"/></geometry>
      <material name="arm"/></visual>
    <visual><origin rpy="1.5708 0 0"/><geometry><cylinder radius="0.048" length="0.10"/></geometry>
      <material name="accent"/></visual>
  </link>
  <joint name="joint3" type="revolute">
    <parent link="link2"/><child link="link3"/><origin xyz="0 0 {upper}"/>
    <axis xyz="0 1 0"/><limit lower="-2.6" upper="2.6" effort="30" velocity="2"/>
  </joint>
  <link name="link4">
    <visual><origin xyz="0 0 {wrist_half}"/><geometry><cylinder radius="0.032" length="{wrist}"/></geometry>
      <material name="dark"/></visual>
  </link>
  <joint name="joint4" type="revolute">
    <parent link="link3"/><child link="link4"/><origin xyz="0 0 {fore}"/>
    <axis xyz="0 1 0"/><limit lower="-3.1" upper="3.1" effort="10" velocity="3"/>
  </joint>
  <link name="hand">
    <visual><origin xyz="0 0 0.015"/><geometry><box size="0.05 0.15 0.03"/></geometry>
      <material name="dark"/></visual>
  </link>
  <joint name="joint5" type="revolute">
    <parent link="link4"/><child link="hand"/><origin xyz="0 0 {wrist}"/>
    <axis xyz="0 0 1"/><limit lower="-3.1" upper="3.1" effort="10" velocity="3"/>
  </joint>
  <link name="finger_left">
    <visual><origin xyz="0 0.0075 0.065"/><geometry><box size="0.022 0.015 0.07"/></geometry>
      <material name="dark"/></visual>
  </link>
  <joint name="finger_left_joint" type="prismatic">
    <parent link="hand"/><child link="finger_left"/>
    <axis xyz="0 1 0"/><limit lower="0" upper="0.05" effort="20" velocity="0.2"/>
  </joint>
  <link name="finger_right">
    <visual><origin xyz="0 -0.0075 0.065"/><geometry><box size="0.022 0.015 0.07"/></geometry>
      <material name="dark"/></visual>
  </link>
  <joint name="finger_right_joint" type="prismatic">
    <parent link="hand"/><child link="finger_right"/>
    <axis xyz="0 -1 0"/><limit lower="0" upper="0.05" effort="20" velocity="0.2"/>
  </joint>
  <link name="tool_center"/>
  <joint name="tool_center_joint" type="fixed">
    <parent link="hand"/><child link="tool_center"/><origin xyz="0 0 {tcp}"/>
  </joint>
  <link name="wrist_camera_optical_frame">
    <visual><origin xyz="0 0 -0.012"/><geometry><box size="0.03 0.06 0.025"/></geometry>
      <material name="accent"/></visual>
  </link>
  <joint name="wrist_camera_joint" type="fixed">
    <parent link="hand"/><child link="wrist_camera_optical_frame"/>
    <origin xyz="{wcx} {wcy} {wcz}" rpy="0 {wcp} 0"/>
  </joint>
</robot>
""".format(arm=' '.join(map(str, ARM_RGB)), dark=' '.join(map(str, DARK_RGB)),
           base_h=BASE_H, shoulder_h=SHOULDER_H, upper=UPPER, upper_half=UPPER / 2,
           fore=FORE, fore_half=FORE / 2, wrist=WRIST, wrist_half=WRIST / 2, tcp=TCP,
           wcx=WRIST_CAM_XYZ[0], wcy=WRIST_CAM_XYZ[1], wcz=WRIST_CAM_XYZ[2], wcp=WRIST_CAM_PITCH)


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def quaternion(r):
    """A rotation matrix as a geometry_msgs Quaternion."""
    w = math.sqrt(max(0.0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = math.sqrt(max(0.0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2
    y = math.sqrt(max(0.0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2
    z = math.sqrt(max(0.0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2
    x = math.copysign(x, r[2, 1] - r[1, 2])
    y = math.copysign(y, r[0, 2] - r[2, 0])
    z = math.copysign(z, r[1, 0] - r[0, 1])
    return Quaternion(x=x, y=y, z=z, w=w)


def smooth(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * (3 - 2 * s)


def inverse_kinematics(p, yaw):
    """Joint angles that put the tool centre at p, pointing down, closing across `yaw`."""
    j1 = math.atan2(p[1], p[0])
    r = math.hypot(p[0], p[1])
    dx, dz = r, p[2] + WRIST + TCP - BASE_H - SHOULDER_H
    d = min(math.hypot(dx, dz), UPPER + FORE - 1e-6)
    cos_j3 = (d * d - UPPER * UPPER - FORE * FORE) / (2 * UPPER * FORE)
    j3 = math.acos(max(-1.0, min(1.0, cos_j3)))
    j2 = math.atan2(dx, dz) - math.atan2(FORE * math.sin(j3), UPPER + FORE * math.cos(j3))
    j4 = math.pi - j2 - j3
    # The fingers close along the hand's y axis; a cube looks the same every quarter turn.
    j5 = j1 - yaw
    j5 = (j5 + math.pi / 4) % (math.pi / 2) - math.pi / 4
    return np.array([j1, j2, j3, j4, j5])


def forward_kinematics(q):
    """World poses (rotation, position) of link2, link3, link4 and the hand."""
    r1 = rot_z(q[0])
    p2 = np.array([0, 0, BASE_H + SHOULDER_H])
    r2 = r1 @ rot_y(q[1])
    p3 = p2 + r2 @ [0, 0, UPPER]
    r3 = r2 @ rot_y(q[2])
    p4 = p3 + r3 @ [0, 0, FORE]
    r4 = r3 @ rot_y(q[3])
    p5 = p4 + r4 @ [0, 0, WRIST]
    r5 = r4 @ rot_z(q[4])
    return {'link2': (r2, p2), 'link3': (r3, p3), 'link4': (r4, p4), 'hand': (r5, p5)}


def sphere_mask(origins, dirs, centre, radius):
    """Rays that pass within `radius` of `centre`, ahead of their origin. Either the
    origins or the directions may be a single vector."""
    oc = centre - origins
    along = np.sum(oc * dirs, axis=-1)
    dist2 = np.sum(oc * oc, axis=-1) - along * along
    return (dist2 <= radius * radius) & (along > -radius)


def box_hit(origins, dirs, centre, rot, half):
    """Ray-box (slab) intersection in the box's frame: distance and outward normal."""
    o = (origins - centre) @ rot
    d = dirs @ rot
    with np.errstate(divide='ignore', invalid='ignore'):
        inv = 1.0 / d
        t1 = (-half - o) * inv
        t2 = (half - o) * inv
    tmin = np.nan_to_num(np.minimum(t1, t2), nan=-np.inf)
    tmax = np.nan_to_num(np.maximum(t1, t2), nan=np.inf)
    near, far = tmin.max(axis=1), tmax.min(axis=1)
    t = np.where((near <= far) & (near > 1e-4), near, np.inf)
    axis = tmin.argmax(axis=1)
    sign = -np.sign(d[np.arange(len(d)), axis])
    return t, rot[:, axis].T * sign[:, None]


class Scene:
    """Oriented boxes and capsules, raycast together. Each primitive is tested only
    against the rays that pass its bounding sphere."""

    def __init__(self):
        self.prims = []   # (kind, params, bounding centre, bounding radius, rgb)
        # Primitives added from here on belong to the robot, and are filtered from point clouds.
        self.robot_from = None

    def box(self, centre, rot, size, rgb):
        centre, half = np.asarray(centre, float), np.asarray(size, float) / 2
        self.prims.append(('box', (centre, rot, half), centre, float(np.linalg.norm(half)), rgb))

    def capsule(self, a, b, radius, rgb):
        a, b = np.asarray(a, float), np.asarray(b, float)
        self.prims.append(('capsule', (a, b, radius), (a + b) / 2,
                           float(np.linalg.norm(b - a) / 2 + radius), rgb))

    def hit(self, kind, params, origins, dirs):
        if kind == 'box':
            return box_hit(origins, dirs, *params)
        return capsule_hit_many(origins, dirs, *params)

    def cast(self, origin, dirs):
        """Distance along each ray to the first hit, and the surface's colour and normal there."""
        n = dirs.shape[0]
        t = np.full(n, np.inf)
        rgb = np.zeros((n, 3))
        normal = np.zeros((n, 3))
        self.hit_prim = np.full(n, -1)
        for i, (kind, params, centre, radius, colour) in enumerate(self.prims):
            idx = np.flatnonzero(sphere_mask(origin, dirs, centre, radius))
            if idx.size == 0:
                continue
            tk, nk = self.hit(kind, params, np.broadcast_to(origin, (idx.size, 3)), dirs[idx])
            closer = tk < t[idx]
            sel = idx[closer]
            t[sel] = tk[closer]
            normal[sel] = nk[closer]
            rgb[sel] = colour
            self.hit_prim[sel] = i
        return t, rgb, normal

    def shadowed(self, points, skip):
        """Points from which the light is blocked, by any primitive other than those in skip."""
        out = np.zeros(len(points), bool)
        dirs = np.broadcast_to(LIGHT, points.shape)
        for i, (kind, params, centre, radius, _) in enumerate(self.prims):
            if i in skip:
                continue
            idx = np.flatnonzero(sphere_mask(points, LIGHT, centre, radius) & ~out)
            if idx.size == 0:
                continue
            tk, _ = self.hit(kind, params, points[idx], dirs[idx])
            out[idx[np.isfinite(tk)]] = True
        return out

    def render(self, origin, dirs):
        """Shaded colour, with shadows and a dark backdrop, and the hit distance."""
        t, rgb, normal = self.cast(origin, dirs)
        hit = np.isfinite(t)
        lambert = np.clip(normal @ LIGHT, 0.0, 1.0)
        lit = np.flatnonzero(hit & (lambert > 0))
        shadow = np.zeros(len(t), bool)
        if lit.size:
            points = origin + dirs[lit] * t[lit, None] + normal[lit] * 1e-3
            # The table and the floor below it (the first two primitives) shade nothing
            # that faces the light.
            shadow[lit] = self.shadowed(points, skip={0, 1})
        light = 0.38 + 0.62 * lambert * np.where(shadow, 0.25, 1.0)
        colour = rgb * light[:, None]
        backdrop = np.array([0.16, 0.17, 0.20]) + 0.10 * np.clip(dirs[:, 2:3], 0, 1)
        colour = np.where(hit[:, None], colour, backdrop)
        return colour, t


def capsule_hit_many(origins, dirs, a, b, rad):
    dirs = np.broadcast_to(dirs, origins.shape)
    ba = b - a
    oa = origins - a
    baba = ba @ ba
    bard = dirs @ ba
    baoa = oa @ ba
    rdoa = np.einsum('ij,ij->i', dirs, oa)
    oaoa = np.einsum('ij,ij->i', oa, oa)
    qa = baba - bard * bard
    qb = baba * rdoa - baoa * bard
    qc = baba * oaoa - baoa * baoa - rad * rad * baba
    h = qb * qb - qa * qc
    t = np.full(len(origins), np.inf)
    ok = h >= 0
    with np.errstate(invalid='ignore', divide='ignore'):
        tb = (-qb - np.sqrt(np.where(ok, h, 0))) / qa
    y = baoa + tb * bard
    body = ok & (y > 0) & (y < baba) & (tb > 1e-4)
    t = np.where(body, tb, t)
    # The end caps.
    for end in (a, b):
        oc = origins - end
        bq = np.einsum('ij,ij->i', dirs, oc)
        cq = np.einsum('ij,ij->i', oc, oc) - rad * rad
        hq = bq * bq - cq
        tq = -bq - np.sqrt(np.where(hq >= 0, hq, 0))
        cap = (hq >= 0) & (tq > 1e-4) & (tq < t) & ~body
        t = np.where(cap, tq, t)
    p = origins + dirs * np.where(np.isfinite(t), t, 0)[:, None]
    s = np.clip(((p - a) @ ba) / baba, 0, 1)
    nrm = p - (a + s[:, None] * ba)
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-9)
    return t, nrm


class Camera:

    def __init__(self, width, height, hfov_deg):
        self.w, self.h = width, height
        self.f = width / 2 / math.tan(math.radians(hfov_deg / 2))
        u, v = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
        rays = np.stack([(u - width / 2) / self.f, (v - height / 2) / self.f,
                         np.ones_like(u)], axis=-1).reshape(-1, 3)
        self.forward = 1.0 / np.linalg.norm(rays, axis=1)
        self.rays = rays * self.forward[:, None]   # unit rays in the optical frame

    def info(self, stamp, frame):
        msg = CameraInfo()
        msg.header.stamp, msg.header.frame_id = stamp, frame
        msg.width, msg.height = self.w, self.h
        c = (self.w / 2, self.h / 2)
        msg.k = [self.f, 0.0, c[0], 0.0, self.f, c[1], 0.0, 0.0, 1.0]
        msg.p = [self.f, 0.0, c[0], 0.0, 0.0, self.f, c[1], 0.0, 0.0, 0.0, 1.0, 0.0]
        msg.distortion_model = 'plumb_bob'
        msg.d = [0.0] * 5
        return msg


def look_at(eye, target):
    """The optical-frame rotation (x right, y down, z forward) of a camera at eye."""
    f = (target - eye) / np.linalg.norm(target - eye)
    right = np.cross(f, [0, 0, 1])
    right /= np.linalg.norm(right)
    down = np.cross(f, right)
    return np.stack([right, down, f], axis=1)


class ManipulationWorld(Node):

    def __init__(self):
        super().__init__('manipulation_world')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        sensor = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.description_pub = self.create_publisher(String, '/robot_description', latched)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 100)
        self.tf_static_pub = self.create_publisher(TFMessage, '/tf_static', latched)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.cams = {}
        for name in ('scene_camera', 'wrist_camera'):
            self.cams[name] = (
                self.create_publisher(Image, f'/{name}/color/image_raw', sensor),
                self.create_publisher(Image, f'/{name}/depth/image_raw', sensor),
                self.create_publisher(CameraInfo, f'/{name}/color/camera_info', sensor))
        self.cloud_pub = self.create_publisher(PointCloud2, '/scene_camera/points', sensor)
        self.marker_pub = self.create_publisher(MarkerArray, '/planning_scene', 10)
        self.detection_pub = self.create_publisher(MarkerArray, '/detections', 10)
        self.grasp_pub = self.create_publisher(PoseStamped, '/grasp_pose', 10)
        self.object_pub = self.create_publisher(PoseWithCovarianceStamped, '/object_pose', 10)
        self.plan_pub = self.create_publisher(Path, '/planned_path', 10)
        self.tool_pub = self.create_publisher(Odometry, '/tool_pose', 10)
        self.task_pub = self.create_publisher(String, '/task_state', 10)

        self.rng = np.random.default_rng(3)
        self.scene_cam = Camera(256, 192, 52)
        self.wrist_cam = Camera(256, 192, 80)
        self.scene_rot = look_at(SCENE_CAM_POS, SCENE_CAM_TARGET)
        self.cycle_start = 0.0
        self.placed = 0
        self.spawn_cubes()
        self.q = inverse_kinematics(np.array([0.35, 0.0, APPROACH_Z]), 0.0)
        self.tool = np.array([0.35, 0.0, APPROACH_Z])
        self.width = GRIP_OPEN
        self.phase = 'approach'
        self.start = self.get_clock().now()
        self.begin_cycle(0.0)

        self.publish_static()
        self.create_timer(1 / 30, self.on_motion)
        self.create_timer(1 / 5, self.on_scene_camera)
        self.create_timer(1 / 5, self.on_wrist_camera)
        self.create_timer(1 / 5, self.on_perception)

    # --- the task ---------------------------------------------------------------------

    def elapsed(self):
        return (self.get_clock().now() - self.start).nanoseconds * 1e-9

    def spawn_cubes(self):
        """Four cubes at random, non-overlapping spots on the table, in front of the arm."""
        self.cubes = []
        for name, rgb in CUBE_COLOURS.items():
            for _ in range(100):
                xy = np.array([self.rng.uniform(0.32, 0.58), self.rng.uniform(-0.32, 0.12)])
                if all(np.linalg.norm(xy - c['pos'][:2]) > 0.1 for c in self.cubes):
                    break
            self.cubes.append({'name': name, 'rgb': rgb, 'yaw': float(self.rng.uniform(-0.8, 0.8)),
                               'pos': np.array([xy[0], xy[1], CUBE / 2]), 'state': 'table'})
        self.placed = 0

    def bin_slot(self, i):
        off = (BIN_INNER / 2 - CUBE / 2 - 0.008) * np.array([[-1, -1], [1, -1], [-1, 1], [1, 1]])[i % 4]
        return np.array([BIN_CENTRE[0] + off[0], BIN_CENTRE[1] + off[1], 0.01 + CUBE / 2])

    def begin_cycle(self, t):
        """Plans the next pick and place: tool waypoints for every phase."""
        left = [c for c in self.cubes if c['state'] == 'table']
        if not left:
            self.spawn_cubes()
            left = self.cubes
        self.target = min(left, key=lambda c: c['pos'][1])
        self.cycle_start = t
        grasp = self.target['pos'].copy()
        above = grasp + [0, 0, APPROACH_Z - grasp[2]]
        drop = self.bin_slot(self.placed) + [0, 0, 0.05]
        above_drop = drop + [0, 0, APPROACH_Z - drop[2]]
        yaw0, yaw1 = self.target['yaw'], 0.0
        start = self.tool.copy()
        self.legs = {
            'approach': (start, above, yaw0, 'open', True),
            'descend': (above, grasp, yaw0, 'open', False),
            'grasp': (grasp, grasp, yaw0, 'closing', False),
            'lift': (grasp, above, yaw0, 'closed', False),
            'transfer': (above, above_drop, (yaw0, yaw1), 'closed', True),
            'lower': (above_drop, drop, yaw1, 'closed', False),
            'release': (drop, drop, yaw1, 'opening', False),
            'retreat': (drop, above_drop, yaw1, 'open', False),
        }

    def leg_point(self, phase, s):
        a, b, yaw, _, arc = self.legs[phase]
        s = smooth(s)
        p = a + (b - a) * s
        if arc:
            p = p + [0, 0, 0.08 * math.sin(math.pi * s)]
        if isinstance(yaw, tuple):
            yaw = yaw[0] + (yaw[1] - yaw[0]) * s
        return p, yaw

    def step_task(self, t):
        """Moves the arm along the plan; returns the current phase."""
        local = t - self.cycle_start
        for phase, dur in PHASES:
            if local < dur:
                break
            local -= dur
        else:
            if self.target['state'] == 'carried':
                self.target['state'] = 'bin'
                self.target['pos'] = self.bin_slot(self.placed)
                self.placed += 1
            self.begin_cycle(t)
            return self.step_task(t)
        s = local / dict(PHASES)[phase]
        self.tool, yaw = self.leg_point(phase, s)
        grip = self.legs[phase][3]
        self.width = {'open': GRIP_OPEN, 'closed': CUBE,
                      'closing': GRIP_OPEN + (CUBE - GRIP_OPEN) * smooth(s),
                      'opening': CUBE + (GRIP_OPEN - CUBE) * smooth(s)}[grip]
        self.q = inverse_kinematics(self.tool, yaw)
        if phase in ('lift', 'transfer', 'lower') or (phase == 'grasp' and s > 0.9):
            self.target['state'] = 'carried'
        if self.target['state'] == 'carried':
            self.target['pos'] = self.tool.copy()
            self.target['yaw'] = self.q[0] - self.q[4]
        if phase == 'release' and s > 0.5 and self.target['state'] == 'carried':
            self.target['state'] = 'bin'
            self.target['pos'] = self.bin_slot(self.placed)
            self.placed += 1
        self.phase = phase
        return phase

    # --- the scene ---------------------------------------------------------------------

    def build_scene(self, links=True):
        """The scene; without `links`, only the hand and fingers of the arm."""
        scene = Scene()
        scene.box((TABLE_MIN + TABLE_MAX) / 2, np.eye(3), TABLE_MAX - TABLE_MIN, (0.62, 0.50, 0.38))
        scene.box((0.25, 0.0, -0.80), np.eye(3), (6.0, 6.0, 0.02), (0.32, 0.33, 0.36))
        for c, size, rgb in self.bin_parts():
            scene.box(c, np.eye(3), size, rgb)
        for cube in self.cubes:
            scene.box(cube['pos'], rot_z(cube['yaw']), (CUBE, CUBE, CUBE), cube['rgb'])
        poses = forward_kinematics(self.q)
        scene.robot_from = len(scene.prims)
        if links:
            scene.capsule((0, 0, 0.0), (0, 0, BASE_H), 0.08, DARK_RGB)
            scene.capsule((0, 0, BASE_H), (0, 0, BASE_H + SHOULDER_H), 0.065, ARM_RGB)
            scene.capsule(poses['link2'][1], poses['link3'][1], 0.045, ARM_RGB)
            scene.capsule(poses['link3'][1], poses['link4'][1], 0.038, ARM_RGB)
            scene.capsule(poses['link4'][1], poses['hand'][1], 0.032, DARK_RGB)
            r5, p5 = poses['hand']
            scene.box(p5 + r5 @ [0, 0, 0.015], r5, (0.05, 0.15, 0.03), DARK_RGB)
        r5, p5 = poses['hand']
        for side in (1, -1):
            centre = p5 + r5 @ [0, side * (self.width / 2 + 0.0075), 0.065]
            scene.box(centre, r5, (0.022, 0.015, 0.07), DARK_RGB)
        return scene

    def bin_parts(self):
        bx, by = BIN_CENTRE
        outer = BIN_INNER + 2 * BIN_WALL
        rgb = (0.12, 0.52, 0.58)
        yield (bx, by, 0.005), (outer, outer, 0.01), rgb
        for sx, sy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            off = (BIN_INNER + BIN_WALL) / 2
            size = (BIN_WALL, outer, BIN_H) if sx else (outer, BIN_WALL, BIN_H)
            yield (bx + sx * off, by + sy * off, BIN_H / 2), size, rgb

    # --- publishing --------------------------------------------------------------------

    def header(self, msg, frame):
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame
        return msg

    def transform(self, parent, child, xyz, rot):
        t = self.header(TransformStamped(), parent)
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
            float(v) for v in xyz)
        t.transform.rotation = quaternion(rot)
        return t

    def publish_static(self):
        self.description_pub.publish(String(data=URDF))
        self.tf_static_pub.publish(TFMessage(transforms=[
            self.transform('world', 'base_link', (0, 0, 0), np.eye(3)),
            self.transform('world', 'scene_camera_optical_frame', SCENE_CAM_POS, self.scene_rot),
            # What robot_state_publisher would send for the arm's fixed joints.
            self.transform('hand', 'tool_center', (0, 0, TCP), np.eye(3)),
            self.transform('hand', 'wrist_camera_optical_frame', WRIST_CAM_XYZ,
                           rot_y(WRIST_CAM_PITCH)),
        ]))

    def on_motion(self):
        t = self.elapsed()
        phase = self.step_task(t)
        q, half = self.q, self.width / 2
        self.tf_pub.publish(TFMessage(transforms=[
            self.transform('base_link', 'link1', (0, 0, BASE_H), rot_z(q[0])),
            self.transform('link1', 'link2', (0, 0, SHOULDER_H), rot_y(q[1])),
            self.transform('link2', 'link3', (0, 0, UPPER), rot_y(q[2])),
            self.transform('link3', 'link4', (0, 0, FORE), rot_y(q[3])),
            self.transform('link4', 'hand', (0, 0, WRIST), rot_z(q[4])),
            self.transform('hand', 'finger_left', (0, half, 0), np.eye(3)),
            self.transform('hand', 'finger_right', (0, -half, 0), np.eye(3)),
        ]))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5',
                   'finger_left_joint', 'finger_right_joint']
        js.position = [float(v) for v in q] + [half, half]
        self.joint_pub.publish(js)

        r5, p5 = forward_kinematics(q)['hand']
        tool = self.header(Odometry(), 'world')
        tool.child_frame_id = 'tool_center'
        tool.pose.pose.position = Point(x=float(self.tool[0]), y=float(self.tool[1]),
                                        z=float(self.tool[2]))
        # The arrow points along the approach direction, the hand's z axis.
        tool.pose.pose.orientation = quaternion(r5 @ rot_y(-math.pi / 2))
        self.tool_pub.publish(tool)

        state = (f'phase: {phase}\ntarget: {self.target["name"]}_cube\n'
                 f'gripper_width_mm: {1000 * self.width:.0f}\n'
                 f'placed: {self.placed} / {len(self.cubes)}\n'
                 f'tool_xyz: [{self.tool[0]:.3f}, {self.tool[1]:.3f}, {self.tool[2]:.3f}]')
        self.task_pub.publish(String(data=state))

    def publish_camera(self, name, frame, origin, rot, cam, scene, cloud=False):
        dirs = cam.rays @ rot.T
        colour, dist = scene.render(origin, dirs)
        robot = scene.hit_prim >= scene.robot_from
        noise = self.rng.normal(0, 0.012, colour.shape)
        img = (np.clip(colour + noise, 0, 1) * 255).astype(np.uint8).reshape(cam.h, cam.w, 3)
        depth = np.where(np.isfinite(dist) & (dist < 3.0), dist * cam.forward, np.nan)
        depth = depth.astype(np.float32)
        stamp = self.get_clock().now().to_msg()
        image_pub, depth_pub, info_pub = self.cams[name]
        for pub, enc, arr, step in [(image_pub, 'rgb8', img, cam.w * 3),
                                    (depth_pub, '32FC1', depth, cam.w * 4)]:
            msg = Image()
            msg.header.stamp, msg.header.frame_id = stamp, frame
            msg.height, msg.width, msg.encoding, msg.step = cam.h, cam.w, enc, step
            msg.data = arr.tobytes()
            pub.publish(msg)
        info_pub.publish(cam.info(stamp, frame))
        if cloud:
            # Self-filtered, as a robot_self_filter would: points on the arm are dropped.
            self.publish_cloud(stamp, frame, cam, np.where(robot, np.nan, depth).astype(np.float32),
                               img)

    def publish_cloud(self, stamp, frame, cam, depth, img):
        """The depth image back-projected in the camera frame, coloured, every other pixel."""
        z = depth.reshape(cam.h, cam.w)[::2, ::2]
        rays = cam.rays.reshape(cam.h, cam.w, 3)[::2, ::2]
        xyz = rays / rays[..., 2:3] * z[..., None]
        rgb = img[::2, ::2].astype(np.uint32)
        packed = (rgb[..., 0] << 16) | (rgb[..., 1] << 8) | rgb[..., 2]
        data = np.empty(z.shape, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
        data['x'], data['y'], data['z'], data['rgb'] = xyz[..., 0], xyz[..., 1], xyz[..., 2], packed
        msg = PointCloud2()
        msg.header.stamp, msg.header.frame_id = stamp, frame
        msg.height, msg.width = z.shape
        msg.fields = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                      PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                      PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                      PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1)]
        msg.point_step, msg.row_step = 16, 16 * z.shape[1]
        msg.is_dense = False
        msg.data = data.tobytes()
        self.cloud_pub.publish(msg)

    def on_scene_camera(self):
        self.publish_camera('scene_camera', 'scene_camera_optical_frame', SCENE_CAM_POS,
                            self.scene_rot, self.scene_cam, self.build_scene(), cloud=True)

    def on_wrist_camera(self):
        r5, p5 = forward_kinematics(self.q)['hand']
        rot = r5 @ rot_y(WRIST_CAM_PITCH)
        origin = p5 + r5 @ np.array(WRIST_CAM_XYZ)
        # The camera is mounted on the hand: of the arm, it sees only the fingers.
        self.publish_camera('wrist_camera', 'wrist_camera_optical_frame', origin, rot,
                            self.wrist_cam, self.build_scene(links=False))

    def on_perception(self):
        t = self.elapsed()
        markers = MarkerArray()

        def marker(ns, i, kind, frame='world'):
            m = self.header(Marker(), frame)
            m.ns, m.id, m.type, m.action = ns, i, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        # The planning scene: table, bin and the cubes as collision objects.
        table = marker('scene', 0, Marker.CUBE)
        centre, size = (TABLE_MIN + TABLE_MAX) / 2, TABLE_MAX - TABLE_MIN
        table.pose.position = Point(x=float(centre[0]), y=float(centre[1]), z=float(centre[2]))
        table.scale.x, table.scale.y, table.scale.z = (float(v) for v in size)
        table.color = ColorRGBA(r=0.62, g=0.50, b=0.38, a=1.0)
        markers.markers.append(table)
        for i, (c, s, rgb) in enumerate(self.bin_parts()):
            m = marker('bin', i, Marker.CUBE)
            m.pose.position = Point(x=float(c[0]), y=float(c[1]), z=float(c[2]))
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in s)
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
            markers.markers.append(m)
        for i, cube in enumerate(self.cubes):
            m = marker('objects', i, Marker.CUBE)
            p = cube['pos']
            m.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
            m.pose.orientation = quaternion(rot_z(cube['yaw']))
            m.scale.x = m.scale.y = m.scale.z = CUBE
            r, g, b = cube['rgb']
            m.color = ColorRGBA(r=r, g=g, b=b, a=1.0)
            markers.markers.append(m)
        self.marker_pub.publish(markers)

        # Detections: a box outline and a label per cube still on the table.
        detections = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        detections.markers.append(clear)
        for i, cube in enumerate(c for c in self.cubes if c['state'] == 'table'):
            score = 0.93 + 0.05 * math.sin(3 * t + i)
            corners = self.box_corners(cube['pos'], cube['yaw'], CUBE + 0.012)
            outline = marker('boxes', i, Marker.LINE_LIST)
            outline.scale.x = 0.003
            outline.color = ColorRGBA(r=0.2, g=1.0, b=0.45, a=1.0)
            for a, b in [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4),
                         (0, 4), (1, 5), (2, 6), (3, 7)]:
                outline.points += [Point(x=float(corners[a][0]), y=float(corners[a][1]),
                                         z=float(corners[a][2])),
                                   Point(x=float(corners[b][0]), y=float(corners[b][1]),
                                         z=float(corners[b][2]))]
            detections.markers.append(outline)
            label = marker('labels', i, Marker.TEXT_VIEW_FACING)
            p = cube['pos']
            label.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]) + 0.06)
            label.scale.z = 0.03
            label.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            label.text = f'{cube["name"]}_cube {score:.2f}'
            detections.markers.append(label)
        self.detection_pub.publish(detections)

        # The grasp pose: the arrow points along the approach, straight down onto the cube.
        target = self.target
        grasp = self.header(PoseStamped(), 'world')
        g = target['pos'] if target['state'] == 'table' else self.legs['descend'][1]
        grasp.pose.position = Point(x=float(g[0]), y=float(g[1]), z=float(g[2]) + 0.10)
        grasp.pose.orientation = quaternion(rot_z(target['yaw']) @ rot_y(math.pi / 2))
        self.grasp_pub.publish(grasp)

        # The estimated object pose, with a position uncertainty that shrinks on approach.
        est = self.header(PoseWithCovarianceStamped(), 'world')
        noise = self.rng.normal(0, 0.003, 2)
        p = target['pos']
        est.pose.pose.position = Point(x=float(p[0] + noise[0]), y=float(p[1] + noise[1]),
                                       z=float(p[2]))
        est.pose.pose.orientation = quaternion(rot_z(target['yaw']))
        spread = 0.00004 + 0.0003 * min(1.0, np.linalg.norm(self.tool - p) / 0.4)
        cov = [0.0] * 36
        cov[0], cov[7], cov[1], cov[6], cov[35] = spread, 0.6 * spread, 0.0002, 0.0002, 0.01
        est.pose.covariance = cov
        self.object_pub.publish(est)

        # The plan: the tool's path through every phase of this pick and place.
        path = self.header(Path(), 'world')
        for phase, _ in PHASES:
            for s in np.linspace(0, 1, 12):
                p, _ = self.leg_point(phase, s)
                ps = PoseStamped()
                ps.header = path.header
                ps.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
        self.plan_pub.publish(path)

    @staticmethod
    def box_corners(centre, yaw, size):
        h = size / 2
        r = rot_z(yaw)
        pts = []
        for z in (-h, h):
            for x, y in ((-h, -h), (h, -h), (h, h), (-h, h)):
                pts.append(centre + r @ [x, y, z])
        return pts


def main():
    rclpy.init()
    node = ManipulationWorld()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
