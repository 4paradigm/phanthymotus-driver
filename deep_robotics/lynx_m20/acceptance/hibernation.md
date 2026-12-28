# Lynx M20 hibernation acceptance

## Scope

The `hibernation` card exposes `hibernate` and `wake`. Both actions execute
directly. Before `hibernate`, the robot must be lying down, stationary, and in
normal or assist mode.

Matching readback returns `state: success`. Errors include `reason` and `message`.
Hibernation readiness failures also list the conditions in `sleep_blockers`.
The synchronous retry window is 2 seconds. A base command re-reads
`1101/7` after startup or while the sleep interlock is set, and releases the
interlock only after observing `Sleep: 0`.

## Hardware result

- Model: M20 Pro
- Result: the author reports that the hibernation-card workflow succeeded on the
  robot, including hibernation and wake.
- Host, image revision, logs, and observed reply fields were not recorded in the
  repository. Repeat the motion, navigation, hibernation, and wake sequence on
  the latest PR revision before final merge.

## Offline checks

- The driver regression suite covers readiness, mode fallback, native payloads,
  readback retry, wake recovery, shared chassis interlocks, and lifecycle.
- `python scripts/check_service_yml.py deep_robotics/lynx_m20` passes.
