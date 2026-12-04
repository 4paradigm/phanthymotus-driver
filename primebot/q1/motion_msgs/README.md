# Q1 native motion-state message definitions

These 14 message files were copied without field changes from the Q1 firmware's
`/robot/software/mc/share/aimdk_msgs/msg/` on 2026-11-27. They supplement the
pinned public v1.1.8.0 SDK, which contains the motion services but omits
`McCommonState` and these dependencies. The Docker build generates them within
the existing `aimdk_msgs` package; it does not replace the public service types.

The read-only `/aima/mc/common/state` subscription supplies the walking mode,
switch readiness, and moving, fallen, and lifted flags. The card displays
fields from samples received within the last 0.5 seconds.

This is a firmware interface, not an additional public SDK promise. A firmware
with an incompatible layout must be checked against its installed definitions.
