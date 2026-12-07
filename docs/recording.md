# Recording and live viewing

The `mode` parameter picks what the bridge is for.

| | `mode: record` (default) | `mode: live` |
|---|---|---|
| For | datasets, debugging after the fact, scrubbing back | monitoring a running robot, an always-open dashboard |
| What is logged | every frame on the `ros_time` timeline | sensor and state data as static: each frame replaces the previous one |
| Viewer memory | grows with the data rate, up to the viewer's memory limit | flat |
| `.rrd` file (`save_rrd`) | the full recording | only the last frame of each entity |
| Suggested `server_memory_limit` | `64MiB` (the default) | `16MiB` or `0` |

## Recording for robot learning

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
