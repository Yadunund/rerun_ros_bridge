# rerun_ros_bridge

[![CI](https://github.com/Yadunund/rerun_ros_bridge/actions/workflows/ci.yml/badge.svg)](https://github.com/Yadunund/rerun_ros_bridge/actions/workflows/ci.yml)

**See your ROS 2 robot in [Rerun](https://rerun.io), in a browser tab or the native viewer, and record
it straight into a training-ready dataset.** One C++ composable node replaces RViz for viewing
and the rosbag-then-convert step for robot learning.

![The manipulation demo: an arm picks cubes into a bin, with its URDF moved by TF, a self-filtered RGB-D point cloud, detections with labels, the grasp pose, the estimated object pose with covariance, the planned tool path and tool trail, wrist and scene cameras with depth, joint plots and the task state](docs/media/manipulation.gif)

```bash
pixi run demo          # the pick-and-place cell above, in your browser at http://localhost:9090
pixi run demo-mobile   # a warehouse robot with lidar, maps, costmaps and a navigation plan
```

One command on Linux (x86-64, arm64) or macOS (Apple Silicon): [pixi](https://pixi.sh) brings
ROS 2 Lyrical and Rerun, so nothing needs to be installed system-wide.

## Why

- **Datasets without conversion.** Record manipulation episodes as the robot runs: wrist and
  scene cameras, depth, point clouds, joint states, TF and task state land in one `.rrd` file,
  on one timeline, as Arrow columns that Rerun's dataframe API reads straight into tables.
  There is no bag to convert afterwards.
- **RViz, in a browser.** URDF robot models moved by TF, RGB-D point clouds, cameras projected
  into 3D, depth, detections and other markers, grasp and object poses with covariance,
  planned paths, joint plots, laser scans, maps and costmaps. Any number of web or native
  viewers connect at any time, from any machine.
- **Always-on dashboards.** `mode: live` keeps only the newest frame of each sensor, so a viewer
  left open on a running robot stays flat in memory.
- **Zero-copy from your cameras.** Load it into the same container as your image publishers
  with intra-process communication, and frames reach it by pointer.
- **Cheap to rate-limit.** Frames above a topic's logging rate are dropped while still
  serialized in the middleware, so they cost no deserialization.
- **Configured, not coded.** ROS parameters choose what is logged and where. Any message type,
  including your own, can be shown as text through runtime introspection.

Successor to Rerun's archived
[cpp-example-ros2-bridge](https://github.com/rerun-io/cpp-example-ros2-bridge); see
[how they compare](docs/architecture.md#where-it-comes-from).

## What it shows

<table>
  <tr>
    <td width="50%"><img src="docs/media/manipulation_closeup.gif" alt="Manipulation close-up: the gripper descends onto a detected cube, with detection boxes and labels, the grasp arrow, the object pose covariance, the planned tool path and the tool trail"></td>
    <td width="50%"><img src="docs/media/mobile_closeup.gif" alt="Mobile close-up: the robot model moved by TF, a 16-ring lidar cloud coloured by height, the laser scan, the rolling local costmap over the map, the plan and odometry trail, the AMCL covariance ellipse and the camera frustum"></td>
  </tr>
  <tr>
    <td align="center"><code>pixi run demo</code>: pick and place</td>
    <td align="center"><code>pixi run demo-mobile</code>: warehouse navigation</td>
  </tr>
</table>

| ROS type | Rerun archetype | Notes |
|---|---|---|
| `sensor_msgs/Image` | `Image` / `DepthImage` | rgb8, bgr8, rgba8, bgra8, mono8, mono16, 16UC1 (mm), 32FC1 (m) |
| `sensor_msgs/CompressedImage` | `EncodedImage` / `EncodedDepthImage` | JPEG/PNG passed through; 16-bit and float PNGs (`16UC1`, `mono16`, `32FC1`, `compressedDepth`) as depth |
| `sensor_msgs/CameraInfo` (`camera_info_topics`) | `Pinhole` on the image entity | intrinsics follow the logged image size; the camera frame is the header frame, with ROS optical axes (x right, y down, z forward) |
| `sensor_msgs/JointState` | `Scalars` per joint | |
| `sensor_msgs/PointCloud2` (`spatial_topics`) | `Points3D` | colours from a packed `rgb`/`rgba` field, else `intensity` through the turbo colormap; rate-limited and optionally strided |
| `sensor_msgs/LaserScan` (`spatial_topics`) | `Points3D` | one point per valid beam in the scan frame; NaN, infinite and out-of-range (`range_min`/`range_max`) ranges are skipped; rate-limited |
| `nav_msgs/Odometry` (`spatial_topics`) | `Arrows3D` at `<entity>`, `LineStrips3D` at `<entity>/trail` | the arrow is the pose of the child frame in the message's frame, pointing along its +x; the trail keeps the most recent positions and restarts if the frame changes; rate-limited |
| `geometry_msgs/PoseStamped` (`spatial_topics`) | `Arrows3D` | an arrow at the pose along its +x |
| `geometry_msgs/PoseWithCovarianceStamped` (`spatial_topics`) | `Arrows3D` at `<entity>`, `Ellipsoids3D` at `<entity>/covariance` | the ellipse is the `covariance_sigma` contour of the x/y position covariance, centred on the pose and flat in the xy plane |
| `nav_msgs/OccupancyGrid` (`spatial_topics`) | `GridMap` | ROS cell values, posed at the grid origin; Rerun's `Costmap` colormap on topics named `*costmap*` or listed in `grid_map_costmap_topics`, the RViz map colormap otherwise; every message is re-logged (rate-limited by `grid_map_rate_hz`), so rolling costmaps follow their origin. Not supported: `map_msgs/OccupancyGridUpdate` (publish full costmaps, e.g. Nav2 `always_send_full_costmap: true`) |
| `nav_msgs/Path` (`spatial_topics`) | `LineStrips3D` | an empty path clears the entity |
| `visualization_msgs/Marker`, `MarkerArray` (`spatial_topics`) | `Arrows3D`, `Boxes3D`, `Ellipsoids3D`, `Cylinders3D`, `LineStrips3D`, `Points3D`, `Mesh3D`, `Asset3D` | markers of a topic are batched into one entity per archetype group and frame (`<entity>/cubes`, `/lines`, ...), addressed by `ns`/`id` for DELETE and DELETEALL; `lifetime` is ignored |
| `std_msgs/String` robot description (`robot_description_topic`) | URDF via Rerun's importer | meshes resolved through the ROS environment; logged once, static |
| `tf2_msgs/TFMessage` on `/tf`, `/tf_static` (`log_tf`) | `Transform3D` with `parent_frame` / `child_frame` | moves the imported robot; static transforms the URDF already defines are skipped; `tf_frame_prefix` is dropped from frame ids so a `robot_state_publisher` `frame_prefix` still matches the URDF's link names |
| any type (`text_topics`) | `TextLog` (append) or `TextDocument` (latest, as a YAML block) | type discovered at runtime; a message whose only field is a string, such as `std_msgs/String`, is shown as that text |

## Record or watch live

The `mode` parameter picks what the bridge is for.

| | `mode: record` (default) | `mode: live` |
|---|---|---|
| For | datasets, debugging after the fact, scrubbing back | monitoring a running robot, an always-open dashboard |
| What is logged | every frame on the `ros_time` timeline | sensor and state data as static: each frame replaces the previous one |
| Viewer memory | grows with the data rate, up to the viewer's memory limit | flat |
| `.rrd` file (`save_rrd`) | the full recording | only the last frame of each entity |
| Suggested `server_memory_limit` | `64MiB` (the default) | `16MiB` or `0` |

### Recording for robot learning

Point the bridge at your topics, set `save_rrd: true`, and it writes every topic it logs to
`recording_dir/recording_<unix time>.rrd` while the robot runs. Images, depth, point clouds, joint
states, TF, odometry and any message rendered as text land in one file, already converted to
Rerun archetypes, on one timeline, as Arrow columns. Rerun's dataframe API reads that file
directly into tables (one row per time, one column per entity component) for training code, so
the usual path of recording a rosbag and converting it to a tabular format disappears.

The file receives exactly what the viewer receives, so set the rates and sizes to what the dataset
needs rather than what a viewer needs:

```yaml
/**:
  ros__parameters:
    mode: record
    save_rrd: true
    recording_dir: /data/episodes
    serve_grpc: false          # a recorder with no viewer; leave true to watch while recording
    image_rate_hz: 30.0
    image_max_width: 0         # keep full resolution
    joint_states_rate_hz: 0.0  # every message
    tf_rate_hz: 0.0
```

To watch a robot live while also recording it, run two bridges: one with `mode: live` for the
viewer, and one like the above for the file.

## The demos

Two simulated worlds in [`demo/`](demo) publish what real stacks publish, with their sensors
raycast against the same scene. Each starts the bridge configured for it and a web viewer, and
doubles as a reference configuration.

### Pick and place (`pixi run demo`)

A five-axis arm with a parallel gripper picks four cubes off a table into a bin, and respawns
them when the table is clear ([`manipulation_publisher.py`](demo/manipulation_publisher.py),
[`manipulation.yaml`](demo/manipulation.yaml)):

| Topic | Type | Shown as |
|---|---|---|
| `/robot_description`, `/tf`, `/tf_static`, `/joint_states` | URDF, TF, `JointState` | the arm and fingers moved by TF, and a plot of every joint |
| `/wrist_camera/*`, `/scene_camera/*` | `Image` (rgb8, 32FC1), `CameraInfo` | wrist and overhead colour and depth views, and both frustums in 3D |
| `/scene_camera/points` | `PointCloud2` (packed `rgb`) | the overhead RGB-D cloud, self-filtered so the arm is not in it |
| `/planning_scene`, `/detections` | `MarkerArray` | table, bin and cubes; detection boxes with class and score labels |
| `/grasp_pose`, `/object_pose` | `PoseStamped`, `PoseWithCovarianceStamped` | the approach arrow, and the estimated object pose with its uncertainty |
| `/planned_path`, `/tool_pose` | `Path`, `Odometry` | the tool's planned path for the whole pick and place, and its trail |
| `/task_state` | `std_msgs/String` | the current phase, target and gripper width |

### Warehouse navigation (`pixi run demo-mobile`)

A differential-drive robot drives a loop between shelves
([`mobile_publisher.py`](demo/mobile_publisher.py), [`mobile.yaml`](demo/mobile.yaml)):

![The mobile demo: a warehouse robot with its URDF, TF, 3D lidar, laser scan, map, local costmap, plan, odometry, markers, camera, depth image, joint plot and diagnostics](docs/media/mobile.gif)

| Topic | Type | Shown as |
|---|---|---|
| `/robot_description`, `/tf`, `/tf_static` | URDF, TF | the robot model, wheels and camera pan moved by TF |
| `/lidar/points` | `PointCloud2` (16 rings, `intensity` = height) | points coloured by height |
| `/scan` | `LaserScan` | points in the laser frame |
| `/map`, `/local_costmap/costmap` | `OccupancyGrid` | the map, and a rolling costmap in the costmap colormap |
| `/odom`, `/plan`, `/goal_pose`, `/amcl_pose` | odometry, path, poses | arrow and trail, line strip, arrows and a covariance ellipse |
| `/markers` | `MarkerArray` | shelves, pillars, labels and a docking zone |
| `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info` | `Image` (rgb8, 32FC1), `CameraInfo` | camera and depth views, and a frustum in 3D |
| `/joint_states`, `/diagnostics` | `JointState`, `DiagnosticArray` | a joint plot, and the latest diagnostics as YAML |

Each layout comes from [`demo/demo_blueprint.py`](demo/demo_blueprint.py), written to a blueprint
file at startup and passed as `blueprint_file`.

## Use it on your robot

From this repository, with your robot's topics on the same ROS 2 network:

```bash
pixi run example   # the bridge with config/example.yaml; edit the topic lists to match yours
pixi run viewer    # in another terminal: web viewer at http://localhost:9090
```

Every topic list, rate and size is a ROS parameter: see [Parameters](docs/parameters.md).

To use it in your own ROS 2 workspace, clone it there and build. It needs the Rerun C++ SDK
(the `rerun_sdk` CMake package, for example `librerun-sdk` from conda-forge).

```bash
colcon build --packages-select rerun_ros_bridge
```

Load it into an existing container next to your camera:

```xml
<load_composable_node target="my_container">
  <composable_node pkg="rerun_ros_bridge" plugin="rerun_ros_bridge::RerunBridge" name="rerun_bridge">
    <param from="$(find-pkg-share my_robot)/config/rerun_bridge.yaml" />
    <extra_arg name="use_intra_process_comms" value="true" />
  </composable_node>
</load_composable_node>
```

Include the viewer next to it:

```xml
<include file="$(find-pkg-share rerun_ros_bridge)/launch/viewer.launch.xml">
  <arg name="viewer" value="web" />  <!-- web (http://<host>:9090), native, or none -->
</include>
```

Or run the bridge standalone with a viewer:

```bash
ros2 launch rerun_ros_bridge rerun_bridge.launch.xml params_file:=my_params.yaml blueprint_file:=my_layout.rbl viewer:=native
```

### Layout

The viewer layout comes from a Rerun blueprint file (`blueprint_file`), sent to every viewer that
connects. Create one with Rerun's Python blueprint API (`rerun.blueprint.Blueprint(...).save(application_id, path)`)
or save it from the viewer. The file's application id must match the bridge's `application_id`.
Without one, Rerun arranges views automatically.

## Documentation

- [Parameters](docs/parameters.md): every parameter, with defaults.
- [Architecture](docs/architecture.md): the data path from subscription to viewer, and why a
  composable node.
- [Performance and sizing](docs/performance.md): bandwidth, rate limits, slow viewers, late
  viewers, batching and recording.

## Tests

```bash
pixi run test   # or: colcon test --packages-select rerun_ros_bridge
```

CI runs it from the lockfile on Linux x86-64, Linux arm64 and macOS arm64.

## License

Apache-2.0.
