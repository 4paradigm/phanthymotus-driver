# Lynx M20 hibernation acceptance

## Scope

The `hibernation` card exposes `hibernate` and `wake`. The driver
requires the robot to already be lying down, stationary, and in normal or assist
mode before `hibernate`. It does not issue a lie-down or mode-switch command.

Hibernate preflight errors are returned in JSON with `reason`, `sleep_blockers`,
and `message`.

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
