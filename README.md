<h1 align="center">rerun_ros_bridge</h1>

<p align="center"><b>RViz, rebuilt on Rerun. Desktop and browser.</b></p>

<p align="center">
  <a href="https://github.com/Yadunund/rerun_ros_bridge/actions/workflows/ci.yml"><img src="https://github.com/Yadunund/rerun_ros_bridge/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <img src="https://img.shields.io/badge/ROS%202-Lyrical-22314E" alt="ROS 2 Lyrical">
  <img src="https://img.shields.io/badge/Rerun-0.37-6C2BD9" alt="Rerun 0.37">
  <img src="https://img.shields.io/badge/platforms-Linux%20x86--64%20%7C%20arm64%20%7C%20macOS-555" alt="Platforms">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-Apache--2.0-blue" alt="Apache-2.0"></a>
</p>

<p align="center">
  <img src="assets/hero.gif" width="960" alt="A robot arm inserting a module and a mobile robot driving a warehouse, live in Rerun">
</p>

- 🧭 **RViz displays, natively.** 15 of RViz 2's 32 default displays drawn, from robot models and TF
  to clouds, costmaps and markers; 15 more shown partly or as live text.
- 🌐 **Desktop and browser.** Native or web viewers, any number at once, on one gRPC port.
- ⏪ **Timeline and replay.** Scrub back through everything received; record to one `.rrd` that
  Rerun's dataframe API reads as tables.

## Try it in 30 seconds

```bash
git clone https://github.com/Yadunund/rerun_ros_bridge && cd rerun_ros_bridge
pixi run demo                  # builds, then prints the link of the web viewer
VIEWER=native pixi run demo    # the same in the desktop viewer
```

[pixi](https://pixi.sh) brings ROS 2 Lyrical and Rerun; nothing is installed system-wide.
On your own robot: [Usage](docs/usage.md).

## Gallery

<table>
  <tr>
    <td align="center"><img src="assets/gallery/pointcloud.png" width="420" alt="RGB point cloud"><br>RGB point cloud of a warehouse, from a depth camera</td>
    <td align="center"><img src="assets/gallery/cameras.png" width="420" alt="Camera frustums"><br>Three wrist cameras as frustums with their live images</td>
  </tr>
  <tr>
    <td align="center"><img src="assets/gallery/costmaps.png" width="420" alt="Costmaps"><br>Global and local costmaps around the robot</td>
    <td align="center"><img src="assets/gallery/markers.png" width="420" alt="MarkerArray"><br>Controller candidate trajectories as a <code>MarkerArray</code></td>
  </tr>
</table>

## RViz vs Rerun

<p align="center"><img src="assets/rviz_vs_rerun.gif" width="960" alt="The same recording in RViz and in Rerun"></p>

| | RViz 2 | rerun_ros_bridge |
|---|---|---|
| Viewer | desktop (Qt, OpenGL) | desktop or any browser tab |
| Viewers per robot | one per process, each on the ROS network | any number, over one gRPC port |
| History | latest message (decay time on some displays) | scrub back through everything received |
| Recording | `ros2 bag`, then convert | `.rrd` written live; Arrow columns for training |
| Displays | 32 default | 15 drawn, 2 partly, 13 as text; any type as text |
| Interactive markers, goal tools | yes | no: the viewer only reads |

## Supported message types

**30 of RViz 2's 32 default displays shown: 15 drawn, 2 partly, 13 as live text.**

<table>
  <tr><th>Category</th><th>ROS message</th><th>Drawn as</th><th></th></tr>
  <tr><td>Robot model</td><td><code>robot_description</code> + <code>/tf</code></td><td>URDF meshes moved by TF frames</td><td><img src="assets/types/robot.gif" width="360" alt="robot model"></td></tr>
  <tr><td>Images and camera</td><td><code>Image</code>, <code>CompressedImage</code></td><td>images, any number of cameras</td><td><img src="assets/types/image.gif" width="360" alt="images"></td></tr>
  <tr><td>Images and camera</td><td><code>Image</code> (16UC1, 32FC1)</td><td>depth image, colormapped</td><td><img src="assets/types/depth.gif" width="360" alt="depth"></td></tr>
  <tr><td>Images and camera</td><td><code>CameraInfo</code></td><td>camera frustum with its image, in 3D</td><td><img src="assets/types/pinhole.gif" width="360" alt="camera frustums"></td></tr>
  <tr><td>Points and clouds</td><td><code>PointCloud2</code></td><td>points coloured by <code>rgb</code> or <code>intensity</code></td><td><img src="assets/types/pointcloud.gif" width="360" alt="point cloud"></td></tr>
  <tr><td>Laser and range</td><td><code>LaserScan</code></td><td>points in the scan frame</td><td><img src="assets/types/laserscan.gif" width="360" alt="laser scan"></td></tr>
  <tr><td>Maps and costmaps</td><td><code>OccupancyGrid</code></td><td>grid in the map or costmap colormap</td><td><img src="assets/types/occupancy.gif" width="360" alt="occupancy grids"></td></tr>
  <tr><td>Paths, odometry, poses</td><td><code>Path</code>, <code>Odometry</code>, <code>PoseStamped</code>, <code>PoseWithCovarianceStamped</code></td><td>plan, trail, goal arrow, covariance ellipse</td><td><img src="assets/types/nav.gif" width="360" alt="paths and poses"></td></tr>
  <tr><td>Markers</td><td><code>Marker</code>, <code>MarkerArray</code></td><td>all 12 shape types</td><td><img src="assets/types/markers.gif" width="360" alt="markers"></td></tr>
  <tr><td>Robot model</td><td><code>JointState</code></td><td>a plot per joint</td><td><img src="assets/types/joints.gif" width="360" alt="joint states"></td></tr>
  <tr><td>Diagnostics and other</td><td>any type, including your own</td><td>live YAML document or log</td><td><img src="assets/types/text.gif" width="360" alt="text"></td></tr>
</table>

<details>
<summary>Every RViz default display, by category</summary>

| Category | RViz display | Message | Bridge | Notes |
|---|---|---|---|---|
| Points and clouds | DepthCloud | `sensor_msgs/Image (depth) + CameraInfo` | 🟡 partial | depth image with a Pinhole; projected by the viewer, not coloured by RGB |
| Points and clouds | PointCloud | `sensor_msgs/PointCloud` | 📝 text | shown as YAML via text_topics |
| Points and clouds | PointCloud2 | `sensor_msgs/PointCloud2` | ✅ drawn |  |
| Images and camera | Camera | `sensor_msgs/Image + CameraInfo` | ✅ drawn | image under its Pinhole |
| Images and camera | CameraInfo | `sensor_msgs/CameraInfo` | ✅ drawn |  |
| Images and camera | Image | `sensor_msgs/Image, CompressedImage` | ✅ drawn |  |
| TF and poses | AccelStamped | `geometry_msgs/AccelStamped` | 📝 text | shown as YAML via text_topics |
| TF and poses | Axes | `a TF frame` | ❌ not yet |  |
| TF and poses | PointStamped | `geometry_msgs/PointStamped` | 📝 text | shown as YAML via text_topics |
| TF and poses | Polygon | `geometry_msgs/PolygonStamped` | 📝 text | shown as YAML via text_topics |
| TF and poses | Pose | `geometry_msgs/PoseStamped` | ✅ drawn |  |
| TF and poses | PoseArray | `geometry_msgs/PoseArray` | 📝 text | shown as YAML via text_topics |
| TF and poses | PoseWithCovariance | `geometry_msgs/PoseWithCovarianceStamped` | ✅ drawn |  |
| TF and poses | TF | `tf2_msgs/TFMessage` | ✅ drawn |  |
| TF and poses | TwistStamped | `geometry_msgs/TwistStamped` | 📝 text | shown as YAML via text_topics |
| TF and poses | Wrench | `geometry_msgs/WrenchStamped` | 📝 text | shown as YAML via text_topics |
| Markers | InteractiveMarkers | `visualization_msgs/InteractiveMarkerUpdate` | ❌ not yet | the viewer does not publish back |
| Markers | Marker | `visualization_msgs/Marker` | ✅ drawn |  |
| Markers | MarkerArray | `visualization_msgs/MarkerArray` | ✅ drawn |  |
| Paths and odometry | Odometry | `nav_msgs/Odometry` | ✅ drawn |  |
| Paths and odometry | Path | `nav_msgs/Path` | ✅ drawn |  |
| Maps and costmaps | GridCells | `nav_msgs/GridCells` | 📝 text | shown as YAML via text_topics |
| Maps and costmaps | Map | `nav_msgs/OccupancyGrid` | ✅ drawn |  |
| Laser and range | LaserScan | `sensor_msgs/LaserScan` | ✅ drawn |  |
| Laser and range | Range | `sensor_msgs/Range` | 📝 text | shown as YAML via text_topics |
| Robot model | Effort | `sensor_msgs/JointState (effort)` | 🟡 partial | joint positions are plotted, effort is not |
| Robot model | RobotModel | `robot_description` | ✅ drawn | URDF through Rerun's importer |
| Sensor data | FluidPressure | `sensor_msgs/FluidPressure` | 📝 text | shown as YAML via text_topics |
| Sensor data | Illuminance | `sensor_msgs/Illuminance` | 📝 text | shown as YAML via text_topics |
| Sensor data | RelativeHumidity | `sensor_msgs/RelativeHumidity` | 📝 text | shown as YAML via text_topics |
| Sensor data | Temperature | `sensor_msgs/Temperature` | 📝 text | shown as YAML via text_topics |
| Other | Grid | `(none)` | ✅ drawn | the 3D view's ground grid |

</details>

Per-type details and parameters: [supported types](docs/supported-types.md).

## How it works

```mermaid
flowchart LR
  T["ROS 2 topics<br/>tf · images · clouds · scans<br/>maps · markers · any type"] --> B["rerun_ros_bridge<br/>composable C++ node"]
  B -- "gRPC :9876" --> N["native viewer"]
  B -- "gRPC :9876" --> W["web viewer :9090"]
  B -- "save_rrd" --> F[(".rrd")] --> D["dataframe API"]
```

One node subscribes, converts each message to Rerun archetypes on one `ros_time` timeline, and
serves them over gRPC. Loaded beside your drivers, frames arrive by pointer. [Architecture](docs/architecture.md).

## Desktop and web

<p align="center"><img src="assets/gallery/web.png" width="720" alt="The web viewer in a browser tab: map, costmaps, plan, robot, behavior tree log and diagnostics"></p>

<table>
  <tr><th>Desktop</th><th>Browser</th></tr>
  <tr>
    <td>

```bash
pixi run example   # bridge, config/example.yaml
pixi run viewer    # native viewer
```

</td>
    <td>

```bash
pixi run example
pixi run viewer-web  # prints its link
```

</td>
  </tr>
</table>

The bridge serves viewers on the same computer only; to watch from another computer, see
[View from another computer](docs/usage.md#view-from-another-computer).

## Roadmap

- [ ] DepthCloud (`sensor_msgs/Image (depth) + CameraInfo`): depth image with a Pinhole; projected by the viewer, not coloured by RGB
- [ ] PointCloud (`sensor_msgs/PointCloud`)
- [ ] AccelStamped (`geometry_msgs/AccelStamped`)
- [ ] Axes (`a TF frame`)
- [ ] PointStamped (`geometry_msgs/PointStamped`)
- [ ] Polygon (`geometry_msgs/PolygonStamped`)
- [ ] PoseArray (`geometry_msgs/PoseArray`)
- [ ] TwistStamped (`geometry_msgs/TwistStamped`)
- [ ] Wrench (`geometry_msgs/WrenchStamped`)
- [ ] InteractiveMarkers (`visualization_msgs/InteractiveMarkerUpdate`): the viewer does not publish back
- [ ] GridCells (`nav_msgs/GridCells`)
- [ ] Range (`sensor_msgs/Range`)
- [ ] Effort (`sensor_msgs/JointState (effort)`): joint positions are plotted, effort is not
- [ ] FluidPressure (`sensor_msgs/FluidPressure`)
- [ ] Illuminance (`sensor_msgs/Illuminance`)
- [ ] RelativeHumidity (`sensor_msgs/RelativeHumidity`)
- [ ] Temperature (`sensor_msgs/Temperature`)

## Documentation

[Usage](docs/usage.md) · [Parameters](docs/parameters.md) · [Supported types](docs/supported-types.md) ·
[Recording](docs/recording.md) · [Demos](docs/demos.md) · [Architecture](docs/architecture.md) ·
[Performance](docs/performance.md) · [Known issues](docs/known-issues.md)

Successor to Rerun's archived [cpp-example-ros2-bridge](https://github.com/rerun-io/cpp-example-ros2-bridge)
([comparison](docs/architecture.md#where-it-comes-from)). Tests: `pixi run test`.

## License

Apache-2.0.
