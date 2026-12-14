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
  <arg name="viewer" value="web" />  <!-- web, native, or none -->
</include>
```

The web viewer prints its link, by default
`http://localhost:9090/?url=rerun%2Bhttp://127.0.0.1:9876/proxy`.
The part after `?url=` names the bridge's stream; without it the viewer opens empty.

Or run the bridge standalone with a viewer:

```bash
ros2 launch rerun_ros_bridge rerun_bridge.launch.xml params_file:=my_params.yaml blueprint_file:=my_layout.rbl viewer:=native
```

## Layout

The viewer layout comes from a Rerun blueprint file (`blueprint_file`), sent to every viewer that
connects. Create one with Rerun's Python blueprint API (`rerun.blueprint.Blueprint(...).save(application_id, path)`)
or save it from the viewer. The file's application id must match the bridge's `application_id`.
Without one, Rerun arranges views automatically.

## View from another computer

The bridge's stream and the web viewer listen on `127.0.0.1`, so only viewers on the robot's
computer can connect. Take `192.168.1.20` as the robot computer's address.

**Warning.** The stream has no password and no encryption, and any web page may connect to it.
Open it only on a network you trust, or use an SSH tunnel (below).

Web viewer, from a browser on another computer:

```bash
ros2 launch rerun_ros_bridge rerun_bridge.launch.xml grpc_bind:=0.0.0.0 grpc_host:=192.168.1.20 web_viewer_bind:=0.0.0.0
```

Open `http://192.168.1.20:9090/?url=rerun%2Bhttp://192.168.1.20:9876/proxy`. `grpc_bind` is the
address the bridge listens on (a `grpc_bind` in the params file takes precedence over the launch
argument), `grpc_host` the one the viewer's link names, and `web_viewer_bind` the one the web
viewer listens on.
When the bridge runs in your own container, set the bridge parameter `grpc_bind: 0.0.0.0` and
include `viewer.launch.xml` with `web_viewer_bind` set to `0.0.0.0` and `grpc_url` set to
`rerun+http://192.168.1.20:9876/proxy`.

Native viewer, on another computer: set only `grpc_bind` (as a launch argument, a parameter in the
params file, or `--ros-args -p grpc_bind:=0.0.0.0` with `ros2 run`), then run

```bash
rerun --connect rerun+http://192.168.1.20:9876/proxy
```

SSH tunnel, with the defaults kept on the robot's computer:

```bash
ssh -L 9090:127.0.0.1:9090 -L 9876:127.0.0.1:9876 user@192.168.1.20
```

Then open
`http://localhost:9090/?url=rerun%2Bhttp://127.0.0.1:9876/proxy`, or run `rerun --connect rerun+http://127.0.0.1:9876/proxy`, on
the computer you ran `ssh` on.

When the stream is served on an address that is not a loopback address, the bridge logs a warning
at start.
