# M20 Pro Front and rear lights

The standalone `lights` card exposes `"off"`/`"on"` dropdown switches for `front` and `rear` in `lights` and sends the existing native command 1101/2. It reports acknowledgement, rejection or an unconfirmed result and retains the vendor reply when present. The separate `lights_status` action reads the most recent 1002/5 heartbeat report, using `Items.Led.Fill.Front` and `Items.Led.Fill.Back` for the two lamp states. Missing, malformed or three-second-old feedback leaves both states null.

The vendor specifies the command and readback fields in the [Lynx M20 Software Development Manual, sections 1.2.6 and 1.3.1.3](https://www.deeprobotics.us/wp-content/uploads/2025/08/Lynx-M20-Series-Software-Development-Manual-V0.0.4-0.pdf).

## Acceptance checks

1. Deploy this build with basic_server enabled. Add the `lights` card and call `lights_status` before sending any control command.
2. With the robot stationary and approved for the test, select front-only, rear-only, then both off through the `lights` dropdowns. After each action, compare the observed lamps and a fresh `lights_status` response. Record the command reply separately.
3. Replay a heartbeat reply and a status report in one TCP read. Pause telemetry for three seconds and verify that the status becomes stale. Confirm that card start and stop send no lamp command.

## Interpreting the result

Send `{"action":"lights","front":"on","rear":"off"}` to `lights`. Both switches are required (`"on"` or `"off"`; card dropdowns default to `"off"`). The boolean `requested_front` and `requested_rear` fields record the requested switch states. Only an explicit zero `ErrorCode` acknowledges it. A missing result or timeout is unconfirmed and never triggers an automatic retry.

Read `{"action":"lights_status"}` separately. A cached sample can predate the command. Wait for a new report and compare both lamps with the robot. A failed report returns `invalid`. A disconnected session drops the cached sample and the next session starts in `waiting`.
