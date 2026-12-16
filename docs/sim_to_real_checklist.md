# Sim-to-real checklist for Smorphi units

## Sensor calibration

- Measure horizontal field of view and mounting yaw relative to the robot's forward axis.
- Measure reliable detection range and detection probability versus distance and angle.
- Measure human position error (bias and spread) at near, middle, and far range.
- Measure confidence calibration and choose `conf_min` from held-out detections.
- Measure frame rate, capture-to-server latency, jitter, and dropped-message rate.
- Test shelf occlusion and identify materials that violate the simulator's planar opaque-shelf model.
- Measure localisation error `sigma_loc`; use it when setting the cross-robot association gate.

## Clock synchronization

1. Synchronize each Raspberry Pi and the fusion host to the same chrony/NTP source.
2. Record monotonic capture time plus UTC offset estimate and synchronization uncertainty.
3. At startup and periodically, log offset and round-trip delay; flag runs exceeding the configured clock bound.
4. Interpolate map-frame robot pose at each sensor capture timestamp before transforming detections.

## Replay log format

Use newline-delimited JSON. The first object is a `header` with `rows`, `cols`, `cell_size_m`, time-bin/slot settings, map identifier, confidence/gating settings, and software/model version. Each later record contains `robot_id`, `capture_time_s`, `receive_time_s`, `clock_offset_s`, `pose` (`x_m`, `y_m`, `yaw_rad`, `pose_time_s`), `observed_cells` (grid cells covered during the bin), and a `detections` array. Each detection contains `x_map_m`, `y_map_m`, `confidence`, `heading_rad`, `speed_m_s`, and `local_track_id`. Keep raw and corrected timestamps so logs can be replayed and audited offline through `hamap/core`. `python -m hamap.experiments.replay input.jsonl replayed_map.npz` replays this format.

## Ground truth

- Preferred: overhead camera calibrated to the warehouse map with ArUco markers on people and robots.
- Alternative: motion capture with surveyed map-frame alignment.
- Report ground-truth position error and missed/false tracks; do not evaluate map error using the same detections that generated the map.
- Synchronize ground-truth and robot logs and document its uncertainty.

