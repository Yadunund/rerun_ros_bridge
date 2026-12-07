# Performance and sizing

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
  at once; one that arrives sooner waits until the period is over, and a newer frame replaces
  it.
- **Rows.** Every logged message is a row the viewer has to compact. TF logs one row per
  transform per message and joint states one per joint, unlimited by default; on a robot with
  many frames set `tf_rate_hz` and `joint_states_rate_hz` (30 is plenty for a viewer).
  `marker_rate_hz` bounds how often a marker topic's batches are re-logged and `text_rate_hz`
  bounds text topics (in `log` mode that drops entries).
- **A stalled viewer stalls the bridge.** Rerun 0.37's gRPC server feeds all viewers through one
  bounded queue and waits for the slowest of them. When a browser tab stops reading, that wait
  backs up through the SDK into the bridge's log calls, and every subscription callback blocks
  with them. Keep the output within what the viewer can consume, keep `server_memory_limit`
  small (it is the backlog a newly connected viewer receives), and leave `playback_newest_first`
  on so a new viewer shows live data before replaying history. The native viewer
  (`viewer:=native`) handles far higher rates than the web viewer.
- **Late viewers and latched topics.** The server drops the oldest temporal data first, so a map
  published once would leave the backlog after a while and a viewer connecting later would never
  see it. A latched topic's last message, and an unchanged camera pinhole, are therefore logged
  again after `relog_period` seconds without an update. Keep `relog_period` shorter than the
  time `server_memory_limit` holds at your data rate. In `record` mode latched topics are not
  logged as static: the server keeps every static message and evicts all temporal data before
  any of them, so a costmap or SLAM map re-published as static would crowd out the cameras.
- <a id="record-or-live"></a>**Record or live** (see [Record or watch
  live](../README.md#record-or-watch-live)). In the default `record` mode every frame stays on
  the timeline, so the viewer's memory grows with the data rate until its own memory limit
  (`rerun --memory-limit` for the native viewer, the settings panel for the web viewer) drops
  the oldest. `mode: live` logs images, point clouds, scans, grid maps, paths, poses, odometry,
  TF, camera pinholes and text documents as static data, which replaces the previous frame on
  the same entity: the viewer holds the newest frame of each, and its memory stays flat. There
  is no history to scrub through. Joint state plots and text logs stay on the timeline, since a
  plot needs history; markers stay on it too, since deleting them relies on recursive clears.
  The server keeps every static message in its backlog, so in live mode set
  `server_memory_limit` small (`16MiB`, or `0` for none): a viewer that connects late then waits
  for the next frame of each topic, and `relog_period` brings it the map, robot model and static
  transforms. An `.rrd` from `save_rrd` in live mode holds the same static frames and opens
  showing only the last of each; for a full record, run a second bridge in `record` mode with
  `serve_grpc: false`.
- <a id="batching"></a>**Batching.** The SDK sends what has been logged in chunks every
  `flush_period` (0.02 s), or sooner once a chunk reaches 2 MiB. A frame waits up to one
  `flush_period` before any viewer receives it, so the SDK's own 0.2 s default would add 0 to
  200 ms to every frame, and a viewer would see only the newest of the frames batched together.
  On a busy robot a larger `flush_period` (for example `0.2`) means fewer, larger chunks for the
  viewer, at the cost of that much latency. `RERUN_FLUSH_TICK_SECS` in the bridge's environment
  overrides it; in a component container the parameter applies to every Rerun stream created
  after the bridge.
- **Recording.** `save_rrd` writes the full stream to disk at the live rate; keep
  `recording_dir` off RAM-backed filesystems.
