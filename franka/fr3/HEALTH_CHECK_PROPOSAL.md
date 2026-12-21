# Franka FR3 Read-Only `health_check` & Arm Diagnostics Card (WIP / Draft)

> **Status**: Draft placeholder to reserve scope and align with the Franka FR3 Master before implementation. Will be replaced by full implementation, offline unit tests, and real-machine verification before marking Ready for Review.

## Scope
Add a read-only `health_check` sensor/diagnostic card for `franka/fr3` (aligned with `x-humanoid/tianyi2.0` `health_check` and `realman/rm75_6f_v` `arm_all_state` / `controller_state`):
- Reuses existing `RobotSession` / `GripperSession` and `ControllerConfiguration` (never opens extra FCI connections or commands motion).
- Reports `robot_mode`, `control_ready`, `control_error`, `current_errors`, `O_T_EE` / `tau_J`, `data_age_ms`, realtime loop stats, and Franka Hand readiness (`connected`, `homed`, `max_width`, `is_grasped`, `temperature`).
- Fails closed on stale or disconnected state (never fabricates zero readings).
