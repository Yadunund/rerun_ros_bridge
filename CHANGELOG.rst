^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rerun_ros_bridge
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Listen for viewers on ``127.0.0.1`` by default (``grpc_bind``), and log a warning when the stream is served on another address. Set ``grpc_bind:=0.0.0.0`` to serve other computers again.
* Add the launch argument ``web_viewer_bind`` (default ``127.0.0.1``, was Rerun's ``0.0.0.0``) for the web viewer's address, and ``grpc_bind`` and ``grpc_host`` to ``rerun_bridge.launch.xml`` and the demos.
* Give the web viewer's full link in the docs: without its ``?url=`` part the viewer opens empty.
* Document which mesh path forms resolve, and that the bridge reads the files that messages name.
* Log ``sensor_msgs/LaserScan`` as ``Points3D``.
* Log ``nav_msgs/Odometry`` as an arrow plus a bounded position trail.
* Log ``geometry_msgs/PoseStamped`` and ``PoseWithCovarianceStamped`` as arrows, with a position covariance ellipse.
* Pick the ``OccupancyGrid`` colormap per topic: Rerun's costmap colormap for topics named ``*costmap*`` or listed in ``grid_map_costmap_topics``.
* Log single-channel 16-bit and float PNGs in ``sensor_msgs/CompressedImage`` (including ``compressedDepth``) as depth images.
* Take rate-limited images, compressed images, point clouds and laser scans on a timer, so messages beyond the rate are never deserialized.
* Log a latched topic's last message, and an unchanged camera pinhole, again after ``relog_period`` seconds without an update, so viewers that connect later still receive them.
* Add ``mode: live``, which logs sensor and state data as static so the viewer keeps only the newest frame per entity; ``record`` stays the default.
* Take a rate-limited message as soon as it arrives when its entity is due, rather than on the next timer tick.
* Add ``flush_period`` (default 0.02 s), the SDK's batching tick: its 0.2 s default delayed each frame by up to 200 ms and merged frames.
* Add two demos with blueprint layouts: a pick-and-place cell (``pixi run demo``) and a warehouse robot (``pixi run demo-mobile``).
* Show a message whose only field is a string, such as ``std_msgs/String``, as that text.
* Size a text marker's anchor point by its text height.
