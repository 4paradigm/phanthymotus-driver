# M20 Pro Localization Status (`localization_status`)

Read-only sensor card aggregating Lynx M20 Pro localization telemetry without sending localization commands or claiming unverified position validity:

- ROS 2 `/LOCATION_STATUS/MATCHING_ERROR` (`std_msgs/msg/Float64MultiArray`): filters non-finite and vendor float32-max sentinel values (`>= 3.4e38`) and reports raw values, mean and max.
- ROS 2 `/accumulate_cloud/status_code` (`std_msgs/msg/Int32`): preserves the raw integer status code without guessing enum semantics.
- Optional ROS 2 `/LOCATION_STATUS` (`drdds/msg/LocationStatus`): subscribed only if the message class is present in the runtime `drdds.msg` package; reports `message_type_unavailable` otherwise.
- Native `basic_server` cached `1002/7` `LocationStatus`: reports `status_code_raw` and finite `confidence_raw` with freshness tracking.

All sources clear stale readings after `stale_after_s` (default 3.0 s) and keep `valid_position: null` and `semantics_verified: false` until verified against localized and unlocalized states on M20 Pro hardware.

## Acceptance checks

1. Deploy this build on M20 Pro and confirm `localization_status` registers and publishes `data/json` on `/{namespace}/lynx_m20/localization_status` after Canvas `start`.
2. Call `query` and `info` while the robot is stationary and verify matching-error and accumulate status readings update with fresh ages.
3. Confirm `stop` halts stream publication without disrupting shared ROS or `basic_server` connections, and pausing telemetry transitions stale readings to `state: "stale"` with null measurements.
