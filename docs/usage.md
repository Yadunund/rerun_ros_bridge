# Using it in your workspace

Build it in your ROS 2 workspace. It needs the Rerun C++ SDK (the `rerun_sdk` CMake
package, for example `librerun-sdk` from conda-forge).

```bash
colcon build --packages-select rerun_ros_bridge
```

Load it into an existing container next to your camera, with intra-process communication so
images reach it by pointer:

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

## Layout

The viewer layout comes from a Rerun blueprint file (`blueprint_file`), sent to every viewer that
connects. Create one with Rerun's Python blueprint API (`rerun.blueprint.Blueprint(...).save(application_id, path)`)
or save it from the viewer. The file's application id must match the bridge's `application_id`.
Without one, Rerun arranges views automatically.
