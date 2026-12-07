# Demos

Two simulated worlds in [`demo/`](../demo) publish what real stacks publish, with their sensors
raycast against the same scene. Each starts the bridge configured for it and a viewer (web, or
native with `VIEWER=native`), and doubles as a reference configuration.

## Pick and place (`pixi run demo`)

A five-axis arm with a parallel gripper picks four cubes off a table into a bin, and respawns
them when the table is clear ([`manipulation_publisher.py`](../demo/manipulation_publisher.py),
[`manipulation.yaml`](../demo/manipulation.yaml)):

| Topic | Type | Shown as |
|---|---|---|
| `/robot_description`, `/tf`, `/tf_static`, `/joint_states` | URDF, TF, `JointState` | the arm and fingers moved by TF, and a plot of every joint |
| `/wrist_camera/*`, `/scene_camera/*` | `Image` (rgb8, 32FC1), `CameraInfo` | wrist and overhead colour and depth views, and both frustums in 3D |
| `/scene_camera/points` | `PointCloud2` (packed `rgb`) | the overhead RGB-D cloud, self-filtered so the arm is not in it |
| `/planning_scene`, `/detections` | `MarkerArray` | table, bin and cubes; detection boxes with class and score labels |
| `/grasp_pose`, `/object_pose` | `PoseStamped`, `PoseWithCovarianceStamped` | the approach arrow, and the estimated object pose with its uncertainty |
| `/planned_path`, `/tool_pose` | `Path`, `Odometry` | the tool's planned path for the whole pick and place, and its trail |
| `/task_state` | `std_msgs/String` | the current phase, target and gripper width |

## Warehouse navigation (`pixi run demo-mobile`)

A differential-drive robot drives a loop between shelves
([`mobile_publisher.py`](../demo/mobile_publisher.py), [`mobile.yaml`](../demo/mobile.yaml)):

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

Each layout comes from [`demo/demo_blueprint.py`](../demo/demo_blueprint.py), written to a blueprint
file at startup and passed as `blueprint_file`.
