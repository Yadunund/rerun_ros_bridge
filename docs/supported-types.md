# Supported message types

What each ROS type is logged as. The parameter in brackets lists the topics it applies to;
see [Parameters](parameters.md).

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

## Mesh files

A marker's `mesh_resource` and a URDF mesh `filename` name a file that the bridge reads and sends to
the viewers. The forms that work:

| Form | Resolved |
|---|---|
| `package://<package>/<path>` | `<prefix>/share/<package>/<path>` for each `AMENT_PREFIX_PATH` entry, the first that exists |
| `file:///<absolute path>` | that path |
| an absolute path | that path |
| a relative path | against the bridge process's working directory, not against the URDF's folder |

The bridge receives the URDF as text on a topic and logs it as `robot.urdf` without a folder of its
own. A URDF mesh with a relative `filename` loads when the bridge runs in the folder that holds the
file, and is missing, with a `Failed to load mesh` warning from Rerun's URDF importer, when it runs
anywhere else. A marker whose `mesh_resource` is a relative path behaves the same way, except that
it is skipped without a message. Use `package://` or an absolute path for meshes that must load
wherever the bridge runs.

The bridge reads whatever path a message names, so whoever can publish ROS messages to it chooses
which files it reads and sends to the viewers.
