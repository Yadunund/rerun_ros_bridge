# Architecture

## How it runs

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

## Data path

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
     frames that arrive between takes replace each other there and are never deserialized. A
     30 Hz camera logged at 5 Hz costs five deserializations a second, not thirty. With `use_intra_process_comms` (frames already arrive by pointer) or a rate of `0`,
     every message reaches a callback and the limit drops it there.
2. **Convert.**
   - `sensor_msgs/Image`: the encoding decides colour or depth, channels and datatype. Rows are
     copied individually (so `step` padding is dropped), multi-byte data is byte-swapped when
     big-endian, and frames wider than `image_max_width` are downscaled by an integer stride.
     Images are rate-limited per topic (`image_rate_hz`) before they are deserialized.
   - `sensor_msgs/CompressedImage`: JPEG and PNG bytes are passed through without decoding;
     single-channel 16-bit and float PNGs (including `compressedDepth`) are logged as depth.
   - `sensor_msgs/JointState`: one scalar series per joint.
   - Spatial types (`spatial_topics`): point clouds, laser scans, occupancy grids, paths,
     odometry, poses and markers are found in the graph by type, subscribed with a typed subscription once the type is known,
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

## Why a composable node

Image data dominates. In a separate process every frame is serialised by the publisher,
carried by the middleware and deserialised by the bridge before Rerun encodes it again. In the
same container with `use_intra_process_comms: true`, the publisher's message is handed to the
bridge as a shared pointer, so the only copy left is the packing into Rerun's buffer (which also
applies padding removal and downscaling).

## Where it comes from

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
