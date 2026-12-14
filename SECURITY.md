# Security

## Reporting a vulnerability

Report it privately with GitHub's "Report a vulnerability" button on the repository's Security tab.

## What the bridge exposes

- It serves the stream it logs on a gRPC port, with no password and no encryption, and any web
  page may connect to it. By default it listens on `127.0.0.1` only; serving other computers is an
  explicit choice (`grpc_bind`, `web_viewer_bind`). See
  [View from another computer](docs/usage.md#view-from-another-computer).
- It reads the mesh files that marker and `robot_description` messages name and sends them to the
  viewers, so whoever can publish ROS messages to it chooses which files are read. See
  [Mesh files](docs/supported-types.md#mesh-files).
