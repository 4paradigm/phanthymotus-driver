# AgileX PiPER Read-Only Effort & Motor Diagnostics Sensor Card (WIP / Draft)

> **Status**: Draft placeholder to reserve scope and align with the AgileX PiPER Master before implementation. Will be replaced by the implementation, tests, and real-machine verification before marking Ready for Review.

## Scope

Add a read-only `sensor` card (`effort_state` / `arm_force`) to `agilex/piper` that exposes native CAN telemetry already provided by `piper_sdk` without issuing any control or enable commands:

- **Joint effort & dynamics** (`GetArmHighSpdInfoMsgs().motor_1..6`): per-joint measured effort (`N·m`), motor current (`A`), and speed.
- **Gripper effort** (`GetArmGripperMsgs()`): signed gripper torque (`N·m`), opening (`mm`), and enable/fault status.
- **Motor / CAN health & collision/stall flags** (`GetArmLowSpdInfoMsgs()` + `GetArmStatus()`): bus voltage, motor/driver temperatures, `collision_status`, `stall_status`, `driver_overcurrent`, `motor_overheating`, `driver_overheating`, `voltage_too_low`, and controller error codes.
- **Freshness**: explicit `data_age_ms` and `timestamp_ms`; fail closed (report unavailable/stale rather than fabricating zeros) when CAN feedback is missing or stale.

## Architecture Plan

1. **Shared passive read path**: reuse the existing `PiperDriver` / passive snapshot path (`agilex/piper/arm.py`, `monitor_bundle.py`) — never open a second CAN handle, clear faults, or enable/move motors.
2. **Dual output**:
   - MCP `info` / `read` for on-demand LLM / operator inspection.
   - ROS2 `std_msgs/String` JSON topic (`BEST_EFFORT`, `VOLATILE`, `depth=1`) on `ros2.executor_core` (with graceful teardown before `destroy_node()`).
3. **Verification plan**:
   - Confirm live `GetArmHighSpdInfoMsgs().motor_1..6.effort` scale and responsiveness on a physical PiPER arm (idle vs gentle external push / gripper grasp).
   - Add offline unit tests covering normal telemetry, stale/missing CAN data, collision/stall flags, gripper effort, and concurrent start/stop teardown.
