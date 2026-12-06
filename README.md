# rerun_ros_bridge

[![CI](https://github.com/Yadunund/rerun_ros_bridge/actions/workflows/ci.yml/badge.svg)](https://github.com/Yadunund/rerun_ros_bridge/actions/workflows/ci.yml)

A generic ROS 2 → [Rerun](https://rerun.io) bridge, written in C++ as a composable node. It
shows a robot's topics in the web or native Rerun viewer, where you would otherwise use RViz.

![The demo: a warehouse robot with its URDF, TF, 3D lidar, laser scan, map, local costmap, plan, odometry, markers, camera, depth image, joint plot and diagnostics](docs/media/demo.gif)

- **Zero-copy from your cameras.** Load it into the same container as your image publishers
  with intra-process communication, and frames reach it by pointer instead of being serialised.
- **Records robot data straight to `.rrd`.** Rerun's `.rrd` is a columnar, Arrow-based format
  with every topic on one timeline, so a recording is ready for robot-learning pipelines as
  it is written: no rosbag to record, and no bag-to-table conversion afterwards.
- **Record or watch live.** `mode: record` keeps every frame for scrubbing and datasets;
  `mode: live` keeps only the newest frame per entity, so a viewer left open for hours stays
  flat in memory. Either way, the stock web or native viewer connects over gRPC.
- **Configured, not coded.** Everything it logs is chosen by ROS parameters (topic → entity
  path). Any message type can be logged as text, including application types the bridge was
  never compiled against.
- **Cheap to rate-limit.** Images, point clouds and laser scans above their logging rate are
  dropped while still serialized in the middleware, so they cost no deserialization.

Built and tested with ROS 2 Lyrical and the Rerun C++ SDK 0.37 on Linux (x86-64, arm64) and
macOS (arm64), and used with `rmw_zenoh`.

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

In `record` mode with `save_rrd: true`, the bridge writes every topic it logs to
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

## Background

This picks up where Rerun's archived
[cpp-example-ros2-bridge](https://github.com/rerun-io/cpp-example-ros2-bridge) left off. That example
showed how to convert ROS 2 messages with Rerun's C++ API: a standalone node that discovered
topics of supported types, mapped them to entity paths from a YAML file, and spawned a native
viewer. Rerun now points ROS users to its own docs, so the example is archived.

This bridge keeps the idea (convert in C++, log with the SDK) and changes how it runs:

| | cpp-example-ros2-bridge (archived) | rerun_ros_bridge |
|---|---|---|
| Process model | standalone node | composable node, intra-process with your publishers |
| Viewer connection | spawns a native viewer | in-process gRPC server; web or native viewers connect, any number, any time |
| Recording | none in the node (save from the viewer) | `.rrd` file sink, alongside the live stream or as a headless recorder |
| What to log | every discovered topic of a supported type, plus a YAML mapping | explicit topic lists in ROS parameters |
| Unknown message types | not logged | logged as text via runtime introspection |
| Images | converted per message | rate-limited per topic (dropped frames are never deserialized), optionally downscaled; row padding and big-endian handled |
| Time | header stamps, on a `timestamp` timeline | one `ros_time` timeline from the node clock; follows `/clock` with `use_sim_time` |
| TF and robot model | TF only | URDF via Rerun's importer, moved by TF |
| Point clouds | supported | supported, with laser scans, grid maps, paths and markers |
| Odometry, poses | supported | odometry as an arrow and trail; poses with a covariance ellipse |
| IMU | supported | not yet |
| Rerun SDK | 0.23, fetched at build time | 0.37 from the environment (`GrpcServerSink`, `FileSink`) |
| Other dependencies | OpenCV, yaml-cpp | none beyond ROS 2 and the Rerun SDK |
| ROS 2 | Humble | Lyrical |

## Architecture

```mermaid
flowchart LR
  subgraph container["Component container (one process, intra-process comms)"]
    PUB["your publishers<br/>(camera drivers, ...)"]
    subgraph bridge["RerunBridge node"]
      SUBS["subscriptions<br/>one callback group each;<br/>rate-limited sensors taken when due"]
      IMG["image conversion<br/>encoding table · row padding ·<br/>endianness · stride downscale"]
      SPA["spatial conversion<br/>clouds · scans · grids · paths ·<br/>odometry · poses · markers"]
      TF["robot model and TF<br/>URDF importer · named frames"]
      TXT["message → YAML<br/>runtime introspection"]
      REC["RecordingStream<br/>ros_time from node clock"]
      GRPC["GrpcServerSink<br/>bounded buffer"]
      FILE["FileSink<br/>(optional)"]
    end
  end
  OTHER["topics from other processes"]
  PUB -- "shared_ptr, no copy" --> SUBS
  OTHER -- "rmw (DDS / Zenoh)" --> SUBS
  SUBS --> IMG & SPA & TF & TXT
  SUBS -- "joint states" --> REC
  IMG & SPA & TF & TXT --> REC
  REC --> GRPC & FILE
  GRPC -- "gRPC: Arrow chunks in protobuf" --> VIEW["Rerun viewer<br/>web (rerun --serve-web) or native"]
  FILE --> RRD[(".rrd")]
```

### Data path

1. **Subscribe.** Every topic except `text_topics` has a typed subscription, so the middleware
   deserializes straight into the message. Each subscription gets its own callback group, and
   the standalone executable spins the callback-group events executor with one thread per group
   (`RERUN_BRIDGE_THREADS` overrides the count), so a slow image conversion never delays joint
   states. Image, camera info and joint state topics use sensor-data QoS; discovered topics
   follow their publishers' QoS (below).
   - **Rate-limited sensors are taken, not delivered.** Images, compressed images, point clouds
     and laser scans with a rate limit keep one message in their subscription's queue. A message
     that arrives once the topic is due is taken at once (the middleware's new-message event
     starts a one-shot timer); one that arrives sooner is taken by a timer that fires a period
     after the last take. The middleware holds messages serialized until they are taken, so
     frames that arrive between takes replace each other there and are never deserialized. A 30 Hz camera logged at 5 Hz costs five deserializations a second, not
     thirty. With `use_intra_process_comms` (frames already arrive by pointer) or a rate of `0`,
     every message reaches a callback and the limit drops it there.
2. **Convert.**
   - `sensor_msgs/Image`: the encoding decides colour or depth, channels and datatype. Rows are
     copied individually (so `step` padding is dropped), multi-byte data is byte-swapped when
     big-endian, and frames wider than `image_max_width` are downscaled by an integer stride.
     Images are rate-limited per topic (`image_rate_hz`) before they are deserialized.
   - `sensor_msgs/CompressedImage`: JPEG and PNG bytes are passed through without decoding;
     single-channel 16-bit and float PNGs (including `compressedDepth`) are logged as depth.
   - `sensor_msgs/JointState`: one scalar series per joint.
   - Spatial types (`spatial_topics`): point clouds, laser scans, occupancy grids, paths, odometry, poses and markers are
     found in the graph by type, subscribed with a typed subscription once the type is known,
     and logged as Rerun archetypes together with a `CoordinateFrame` naming their ROS frame,
     so the transform tree places them. Marker poses are applied to the geometry before logging.
   - Any other type (`text_topics`): the node looks up the topic's type in the graph, loads its
     introspection typesupport at runtime, subscribes with a generic (serialized)
     subscription, and renders each message as YAML. Topics are retried every second until
     they appear.
   - Discovered subscriptions copy their publishers' QoS: reliable only when every publisher
     is, transient-local only when every publisher is, so latched and best-effort topics both
     match and a latched topic's current value arrives on subscribe.
3. **Time.** Before each log call the recording's `ros_time` timeline is set from the node's
   clock. With `use_sim_time` that follows `/clock` and is shown as elapsed time; otherwise it is
   wall-clock time, shown as dates. Using one clock at receipt keeps all streams on one timeline
   even when publishers stamp with different clocks.
4. **Log.** The Rerun SDK batches logged data into Arrow chunks.
5. **Sink.**
   - `GrpcServerSink` runs a gRPC server inside the node. Every connected viewer receives the
     chunks as Arrow IPC inside protobuf messages. The server keeps a bounded backlog
     (`server_memory_limit`, oldest dropped first), so a viewer that connects late still
     sees recent history, and with `playback_newest_first` it receives live data before that
     history. Any origin may connect, so a web viewer served from another port works.
   - `FileSink` writes the same stream to `recording_<unix time>.rrd` in `recording_dir` when
     `save_rrd` is true.

### Why a composable node

Image data dominates. In a separate process every frame is serialised by the publisher,
carried by the middleware and deserialised by the bridge before Rerun encodes it again. In the
same container with `use_intra_process_comms: true`, the publisher's message is handed to the
bridge as a shared pointer, so the only copy left is the packing into Rerun's buffer (which also
applies padding removal and downscaling).

## Supported topics

![Close-up: the robot model moved by TF, a 16-ring lidar cloud coloured by height, the laser scan, the rolling local costmap over the map, the plan and odometry trail, the AMCL covariance ellipse, the camera frustum with its image, and shelf markers](docs/media/closeup.gif)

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
| any type (`text_topics`) | `TextLog` (append) or `TextDocument` (latest, as a YAML block) | type discovered at runtime |

## Quick start

With [pixi](https://pixi.sh), the repository brings its own ROS 2 and Rerun:

```bash
pixi run demo      # the demo robot below, with a web viewer at http://localhost:9090
pixi run test      # build and run the unit tests
pixi run example   # start the bridge with config/example.yaml
pixi run viewer    # in another terminal: web viewer at http://localhost:9090
```

### Demo

`pixi run demo` starts a small simulated warehouse ([`demo/`](demo)), the bridge configured for
it, and a web viewer. A differential-drive robot drives a loop between shelves; its sensors are
raycast against the same world. It publishes every type the bridge displays, so the demo
doubles as a reference configuration:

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

The layout comes from [`demo/demo_blueprint.py`](demo/demo_blueprint.py), written to a blueprint
file at startup and passed as `blueprint_file`:

![The demo layout: the 3D world, camera and depth views, the camera pan joint plot and diagnostics](docs/media/layout.png)

CI runs `pixi run test` from the lockfile on Linux x86-64, Linux arm64 and macOS arm64.

## Usage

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

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `application_id` | `ros` | Rerun application id |
| `serve_grpc` | `true` | serve the live gRPC stream |
| `grpc_bind`, `grpc_port` | `0.0.0.0`, `9876` | where the gRPC server listens |
| `mode` | `record` | `record` keeps every frame on the timeline so the viewer can scrub back; `live` logs sensor and state data as static, so the viewer holds only the newest frame per entity (see [Record or live](#record-or-live)) |
| `flush_period` | `0.02` | seconds between the SDK's sends to the viewers and the `.rrd`; see [Performance](#performance-and-sizing) |
| `server_memory_limit` | `64MiB` | backlog kept for viewers that connect later; `0` keeps none |
| `playback_newest_first` | `true` | send a newly connected viewer live data first, then the backlog newest to oldest |
| `save_rrd`, `recording_dir` | `false`, `""` | also write an `.rrd` file into this directory |
| `image_topics`, `image_entities` | `[]` | `sensor_msgs/Image` topics and their entity paths |
| `compressed_image_topics`, `compressed_image_entities` | `[]` | `sensor_msgs/CompressedImage` topics and entity paths |
| `camera_info_topics`, `camera_info_entities` | `[]` | `sensor_msgs/CameraInfo` topics and the image entity each describes; logged as a `Pinhole` so the 3D view projects that image at its camera pose |
| `image_rate_hz` | `5.0` | logging rate per image topic; frames beyond it are never deserialized |
| `image_max_width` | `640` | downscale wider frames; `0` disables |
| `joint_states_topic`, `joint_states_entity` | `""`, `joints` | joint state topic and entity prefix |
| `robot_description_topic`, `robot_entity` | `""`, `robot` | robot description topic (latched) and where the model is logged |
| `log_tf` | `false` | log `/tf` and `/tf_static` as named transform frames |
| `blueprint_file` | `""` | a `.rbl` blueprint to send as the viewer layout |
| `text_topics`, `text_entities`, `text_modes` | `[]` | any-type topics, their entity paths, and `log` or `document` |
| `spatial_topics`, `spatial_entities` | `[]` | point cloud, laser scan, occupancy grid, path, odometry, pose and marker topics (type discovered at runtime) and their entity paths |
| `grid_map_costmap_topics` | `[]` | occupancy grid topics drawn with the costmap colormap, in addition to any topic whose name contains `costmap` |
| `pointcloud_rate_hz`, `pointcloud_stride` | `5.0`, `1` | logging rate per cloud (clouds beyond it are never deserialized), and keep only every n-th point |
| `pointcloud_max_points` | `100000` | raise the stride so no cloud logs more points than this; `0` disables |
| `path_radius` | `0.05` | line radius for paths and odometry trails, in metres |
| `laserscan_rate_hz` | `5.0` | logging rate per laser scan topic (scans beyond it are never deserialized); `0` logs every scan |
| `odometry_rate_hz`, `odometry_trail_length` | `10.0`, `500` | maximum logging rate per odometry topic, and how many positions its trail keeps (`0`: no trail) |
| `pose_arrow_length`, `pose_arrow_radius` | `0.5`, `0.02` | arrow length and shaft radius for poses and odometry, in metres |
| `covariance_sigma` | `2.0` | size of the position covariance ellipse, in standard deviations |
| `tf_rate_hz`, `joint_states_rate_hz`, `grid_map_rate_hz` | `0` (unlimited) | maximum logging rate per TF child frame, for joint states, and per grid map |
| `marker_rate_hz`, `text_rate_hz` | `0` (unlimited) | maximum rate at which a marker topic's batches are re-logged (every marker is still recorded), and per text topic (dropped before deserializing; `log` mode loses the dropped entries) |
| `relog_period` | `10.0` | seconds after which a latched topic's last message (QoS transient local, such as `/map`) and an unchanged camera pinhole are logged again, so they stay in the server's backlog; in `live` mode the view coordinates, robot model and static transforms are also logged again at this period; `0` disables |
| `default_frame` | `""` | frame for messages with an empty `header.frame_id`, as RViz uses its fixed frame |
| `camera_xyz` | `RDF` | what the `camera_info` frame's x, y, z axes point at, one letter each of U/D/R/L/F/B: `RDF` for ROS optical frames, `RUB` for USD-style camera frames |
| `tf_frame_prefix` | `""` | prefix stripped from TF and header frame ids (e.g. `robot1/`) |

See [`config/example.yaml`](config/example.yaml).

## Performance and sizing

Rerun sends every connected viewer everything the bridge logs, so the bridge's output is the
floor for what each viewer must receive, decode and hold in memory. Size it for the weakest
viewer, usually a browser tab over Wi-Fi.

- **Bytes.** A raw `rgb8` frame at `image_max_width` 640 is ~0.9 MB, so `image_rate_hz` 5 is
  ~4.6 MB/s per camera; three cameras saturate a Wi-Fi link by themselves. Publish compressed
  images (`image_transport` `republish`) and list them under `compressed_image_topics`: they
  pass through undecoded at roughly a twentieth of the size (`image_max_width` cannot apply to
  them). A point costs 12 bytes, 16 with colour; `pointcloud_max_points` (default 100000) raises
  the stride so no cloud exceeds ~1.6 MB per message, and `pointcloud_rate_hz` bounds the rate.
- **Rate limits are cheap.** Images, point clouds and laser scans beyond their rate are dropped
  while still serialized, so a low `image_rate_hz` or `pointcloud_rate_hz` saves the bridge's
  CPU as well as the viewer's bandwidth. A frame that arrives once the entity is due is logged
  at once; one that arrives sooner waits until the period is over, and a newer frame replaces it.
- **Rows.** Every logged message is a row the viewer has to compact. TF logs one row per
  transform per message and joint states one per joint, unlimited by default; on a robot with
  many frames set `tf_rate_hz` and `joint_states_rate_hz` (30 is plenty for a viewer).
  `marker_rate_hz` bounds how often a marker topic's batches are re-logged and `text_rate_hz`
  bounds text topics (in `log` mode that drops entries).
- **A stalled viewer stalls the bridge.** Rerun 0.37's gRPC server feeds all viewers through
  one bounded queue and waits for the slowest of them. When a browser tab stops reading, that
  wait backs up through the SDK into the bridge's log calls, and every subscription callback
  blocks with them. Keep the output within what the viewer can consume, keep
  `server_memory_limit` small (it is the backlog a newly connected viewer receives), and leave
  `playback_newest_first` on so a new viewer shows live data before replaying history. The
  native viewer (`viewer:=native`) handles far higher rates than the web viewer.
- **Late viewers and latched topics.** The server drops the oldest temporal data first, so a
  map published once would leave the backlog after a while and a viewer connecting later would
  never see it. A latched topic's last message, and an unchanged camera pinhole, are therefore
  logged again after `relog_period` seconds without an update. Keep `relog_period` shorter
  than the time `server_memory_limit` holds at your data rate. In `record` mode latched topics
  are not logged as static: the server keeps every static message and evicts all temporal data before any of
  them, so a costmap or SLAM map re-published as static would crowd out the cameras.
- <a id="record-or-live"></a>**Record or live** (see [Record or watch live](#record-or-watch-live)).
  In the default `record` mode every frame stays on the timeline, so the viewer's memory grows
  with the data rate until its own memory limit (`rerun --memory-limit` for the native viewer,
  the settings panel for the web viewer) drops the oldest. `mode: live` logs images, point clouds, scans, grid maps, paths, poses, odometry,
  TF, camera pinholes and text documents as static data, which replaces the previous frame on
  the same entity: the viewer holds the newest frame of each, and its memory stays flat. There
  is no history to scrub through. Joint state plots and text logs stay on the timeline, since a
  plot needs history; markers stay on it too, since deleting them relies on recursive clears. The server keeps every static message in its
  backlog, so in live mode set `server_memory_limit` small (`16MiB`, or `0` for none): a
  viewer that connects late then waits for the next frame of each topic, and `relog_period`
  brings it the map, robot model and static transforms. An `.rrd` from `save_rrd` in live mode
  holds the same static frames and opens showing only the last of each; for a full record,
  run a second bridge in `record` mode with `serve_grpc: false`.
- **Batching.** The SDK sends what has been logged in chunks every `flush_period` (0.02 s), or
  sooner once a chunk reaches 2 MiB. A frame waits up to one `flush_period` before any viewer
  receives it, so the SDK's own 0.2 s default would add 0 to 200 ms to every frame, and a
  viewer would see only the newest of the frames batched together. On a busy robot a larger
  `flush_period` (for example `0.2`) means fewer, larger chunks for the viewer, at the cost of
  that much latency. `RERUN_FLUSH_TICK_SECS` in the bridge's environment overrides it; in a
  component container the parameter applies to every Rerun stream created after the bridge.
- **Recording.** `save_rrd` writes the full stream to disk at the live rate; keep
  `recording_dir` off RAM-backed filesystems.

## Tests

```bash
colcon test --packages-select rerun_ros_bridge
```

## License

Apache-2.0.
