# AgileX PiPER Read-Only `health_check` & CAN/Motor Diagnostics Card (WIP / Draft)

> **Status**: Draft placeholder to reserve scope and align with the AgileX PiPER Master before implementation. Will be replaced by full implementation, offline unit tests, and real-machine verification before marking Ready for Review.

## Scope
Add a read-only `health_check` sensor/diagnostic card for `agilex/piper` (aligned with `x-humanoid/tianyi2.0` `health_check`, `realman/rm75_6f_v` `robot_info` / `controller_state`, and `primebot/q1` `driver_health_check`):
- Passive read only on the shared `PiperDriver` CAN receiver (never opens a second CAN handle, enables motors, clears faults, or sends control frames).
- Reports CAN freshness (`0x2A1`/`0x2A5..0x2A7`/`0x261..0x266`), firmware version, `control_mode`, `teach_status`, per-joint enable status, motor/driver temperatures, bus voltages, `motor_faults`, gripper enable/fault status, and actionable pre-flight readiness checks.
- Fails closed on stale (> 0.5 s) or disconnected CAN feedback.
