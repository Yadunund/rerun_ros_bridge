# Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `application_id` | `ros` | Rerun application id |
| `serve_grpc` | `true` | serve the live gRPC stream |
| `grpc_bind`, `grpc_port` | `127.0.0.1`, `9876` | where the gRPC server listens; `127.0.0.1` accepts viewers on the same computer only, `0.0.0.0` every computer that can reach this one (see [View from another computer](usage.md#view-from-another-computer)) |
| `mode` | `record` | `record` keeps every frame on the timeline so the viewer can scrub back; `live` logs sensor and state data as static, so the viewer holds only the newest frame per entity (see [Record or watch live](recording.md)) |
| `flush_period` | `0.02` | seconds between the SDK's sends to the viewers and the `.rrd`; see [Batching](performance.md#batching) |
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
| `robot_collision` | `false` | also draw the URDF's `<collision>` geometry (hidden by default: collision shapes cover the visual meshes) |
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

See [`config/example.yaml`](../config/example.yaml) for a commented starting point, and
[`demo/manipulation.yaml`](../demo/manipulation.yaml) and [`demo/mobile.yaml`](../demo/mobile.yaml) for
configurations that use every display.
