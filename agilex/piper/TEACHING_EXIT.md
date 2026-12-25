# Exit teaching and hold

`arm_control` now exposes `exit_teaching_and_hold` with the English label
**Exit teaching and hold**. It takes no parameters and participates in the same
asynchronous task, completion, Stop and feedback lifecycle as Move. Move itself
continues to reject teaching mode.

The action requires fresh, finite, in-limit joint feedback, no fault, all six
arm motors already enabled, and teaching recording/playback stopped. It queries
the firmware on the current connection and accepts recognized PiPER 1.x
versions from `S-V1.8-5` onward; older or unknown versions fail without a mode
command. Already being in CAN control returns an explicit no-op.

Before switching, joints must remain within 0.2 degrees of the initial sample
for 0.3 seconds. The latest measured six-axis pose is captured once, without
clamping, and sent with CAN / MOVE_J / position-velocity mode at 1% speed through
the existing pinned SDK. No ResetPiper, MotionCtrl_1, homing, enable, disable,
gripper or joint-zero command is part of this action.

Completion requires fresh feedback newer than the command, CAN mode, all arm
motors enabled, the controller's reached flag, and each joint within 0.5 degrees
of the captured pose continuously for 0.5 seconds. The switch/hold deadline is
5 seconds. Mode ownership loss, fault, stale feedback, changed enables or drift
above 1 degree fails the task. Stop prevents further old targets and allows
one best-effort hold at the latest measured pose only if CAN control remains
healthy and enabled. It cannot undo an already transmitted mode change or
guarantee a hold after feedback/control is lost. No failure falls back to reset.

The completion result includes the firmware, measured/target angles and maximum
observed drift. `info` and the background parameter stream expose actual task
phase/results; accepting a task is not completion.

## Teleop card (`teleop_control.exit_teaching_and_hold`)

`arm_control.exit_teaching_and_hold` remains available on `arm_control`. On the
PiPER gamepad card, start input monitoring first, then explicitly select
`teleop_control.exit_teaching_and_hold` with `workspace_clear=true` and
`take_control=true`. This synchronous operation shares the arm mutex, requires
the existing deployment motion permission (it cannot grant permission), and
requires fresh released gamepad input. In single-card dual mode both sessions
must be disarmed; specify `side: left` or `side: right` so only that arm is
switched. Start, deadman and Arm never request this switch.

It reuses the same firmware, stationary-sampling, hold, and 5-second deadline
checks above. Disarm and Stop request cancellation. A failed switch attempt
latches `stop_unconfirmed`; inspect the physical arm before clearing via Stop.
Wait for the action result and verify CAN feedback. Teleoperation remains
disarmed and requires a separate explicit Arm request.

`teleop_control.exit_teaching_and_hold` (~5.5 s bound) and dual `disarm`
(up to 2 s per arm) are intentionally synchronous manual-only actions without
`x-completion`, so operators wait for a confirmed hold before arming.
`x-manual-execution` is a driver-side metadata convention not yet enforced by
`agent-core`; callers wanting an asynchronous `x-completion` job should use
`arm_control.exit_teaching_and_hold`.

## Evidence and limits

Official ROS driver reference, pinned for review:

- [Firmware requirements](https://github.com/agilexrobotics/agx_arm_ros/blob/bc485ab8e3d25abbcd3a1b58c105be12bad5dadc/README_EN.md).
- [Seamless-mode detection and measured-joint hold](https://github.com/agilexrobotics/agx_arm_ros/blob/bc485ab8e3d25abbcd3a1b58c105be12bad5dadc/src/agx_arm_ctrl/agx_arm_ctrl/agx_arm_ctrl_single_node.py).
- Existing SDK remains `8d4dc29bd6e753066dedee235c008e90ecb2ab4a`; pyAgxArm
  source was consulted, not installed.

On 2026-10-14, a firmware information query on the isolated new slave's CAN1
returned `S-V1.9-0`. This establishes the documented version condition only.
Physical mode transition, torque continuity and position drift are **not yet
accepted on this device**. Initial physical acceptance must record before/after
joint and mode feedback and observe the actual arm; simulation is not proof of
zero movement. Keep this as a user-test candidate until that acceptance passes.

On 2026-12-23, a supervised `teleop_control.exit_teaching_and_hold` (`side=left`)
was run on Shanghai PiPER #018 (`can_a`, image `release.261223.5946198`, commit
`58c6a52`): before (`09:45:08Z`), direct CAN feedback showed
`TEACHING_MODE(0x2)`, `STOP_RECORDING(0x2)`, `NORMAL(0x0)`, all six motors
enabled, `joints=[55.02, 24.83, -57.77, -84.57, 66.19, 77.81]` deg and
`grip_mm=19.6` (with `arm(left)` at `09:44:04Z` rejected for `TEACHING_MODE`);
after the action (`09:48:03Z` `arm(left)` succeeded; `09:48:58Z` direct CAN read),
feedback showed `CAN_CTRL(0x1)`, `NORMAL(0x0)`,
`REACH_TARGET_POS_SUCCESSFULLY(0x0)`, all six motors enabled,
`joints=[55.02, 24.81, -57.76, -84.33, 66.35, 77.81]` deg and `grip_mm=19.6`
(max per-joint delta `0.24` deg on J4, no reset or disable). Because `58c6a52`
did not yet emit a driver event line inside `_exit_teaching()`, this record
relies on before/after direct CAN reads and operator confirmation
(`intent_teaching.py` is unchanged by this PR); `teaching_exit` /
`teaching_exit_failed` event logging is now emitted for future runs.

Tests: `tests/test_piper_exit_teaching.py` uses a recording SDK to cover the
contract, firmware gate, command ordering, fixed measured target, actual
completion, timeout, mode/fault/feedback/enable changes, unexpected drift,
concurrency and Stop before/after the switch.

Common agreements remain: Agent Core unchanged; only arm 1 deployed; preserve
arm 2, live-camera changes, local smoke-test.py, configuration and backups.
No automatic physical acceptance, PR push or Bot request as part of adding
this test candidate.
