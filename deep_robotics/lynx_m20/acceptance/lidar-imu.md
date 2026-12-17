# M20 Dual-LiDAR Built-in IMU (`lidar_imu`)

Read-only sensor card exposing the two RoboSense LiDAR built-in IMUs (`/LIDAR/IMU201` and `/LIDAR/IMU202`, `sensor_msgs/msg/Imu`) on `/{namespace}/state/lidar_imu` (`data/json`).

- **Non-interference**: Independent from the existing `lidar`/`lidar_rear` pointcloud cards and body `imu` (`/IMU`) card; shares the bundle's robot node and `CoreBridge` publisher lane (registered before `CoreBridge.start()`).
- **Physical assignment boundary**: Channels are identified strictly as `imu201` and `imu202` rather than assuming front/rear physical placement.
- **Per-channel validation & liveness**:
  - Subscribes with `BEST_EFFORT + VOLATILE` QoS and tracks DDS writer `endpoint_gid` sets plus liveliness callbacks.
  - Validates `orientation` (unit quaternion within `0.01`, or `null` when `orientation_covariance[0] < 0`), `angular_velocity` (rad/s), and `linear_acceleration` (m/s²) independently; preserves valid `0.0` readings and clears non-finite/invalid values to `null`.
  - Clears readings to `null` on `no_publisher`, `waiting_for_sample`, or `stale` (`> stale_after_s`, default `3.0` s).

## Acceptance checks (on M20 / M20 Pro hardware)

1. Deploy this build and add the `lidar_imu` card on Canvas. Confirm `info` returns `state: "ready"` and `topic_out: [{"topic": "/lynx_m20/state/lidar_imu", "format": "data/json"}]`.
2. Start the card and inspect both the Canvas live stream (`imu201_*` / `imu202_*` flat fields) and `query` output while the robot is stationary. Confirm publisher counts, source `frame_id`, angular velocity near `0 rad/s`, and linear acceleration magnitude near `1g` (`~9.81 m/s²`).
3. Confirm whether `/LIDAR/IMU201` and `/LIDAR/IMU202` are 6-axis (`orientation_covariance[0] = -1` -> `quat_* = null`, `data_quality = "valid"`) or 9-axis (unit quaternion), and record which physical LiDAR (front vs rear) corresponds to `201` and `202`.
4. Stop one or both LiDAR IMU publishers (or replay stale data > 3 s) and confirm the affected channel immediately reports `no_publisher` / `stale` with `null` readings while the healthy channel continues updating independently.
