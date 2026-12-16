# ROS 2 adapter boundary

The v1 core is middleware-free. A future adapter should implement the protocols in `hamap/core/interfaces.py`:

- **`PoseProvider.pose_at(capture_timestamp)`** returns the interpolated map-frame pose at sensor capture time.
- **`DetectionSource.detections()`** yields `Detection` records with map-frame position, capture time, confidence, robot ID, body heading, speed, and local track ID.
- **`MapClient.receive_map(risk, keepout, timestamp)`** stores the latest fast and slow layers and exposes their timestamp for stale-map detection.
- **`Controller.command_velocity(vx, vy, omega)`** sends holonomic base-frame velocity commands; the real adapter owns transforms and safety interlocks.

The server remains authoritative for fusion and counter updates. Do not merge per-robot counters. Convert robot clock timestamps to server time before updating the map, and preserve raw timestamps and offsets in logs for audit.

