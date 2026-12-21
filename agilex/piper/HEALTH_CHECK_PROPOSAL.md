# PiPER health_check

Run `summary` or `info` to inspect the existing driver connection. The card
never connects to CAN, queries firmware on the bus, changes mode, enables
motors or clears faults. A disconnected driver reports a blocker.

- `fresh` covers the arm frames 0x2A1, 0x2A5–0x2A7 and 0x261–0x266.
  Missing or stale (>500 ms) data leaves motor measurements unavailable.
  Gripper feedback is checked independently.
- `motors` lists J1–J6 enable flags, temperatures (°C) and voltage (V).
  Firmware is null until cached. Inspect `motor_faults` and `blockers`.
- `ready` requires fresh arm and gripper feedback, valid control mode,
  enabled motors, no reported faults, motion permission and an idle driver.
  It grants no authority to move. The movement card still performs its checks.

Physical verification pending. Compare with controller readings on a supervised
PiPER before accepting the card.
