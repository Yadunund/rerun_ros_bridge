^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rerun_ros_bridge
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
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
* Add a demo (``pixi run demo``): a simulated warehouse robot that publishes every supported type, with a blueprint layout.
