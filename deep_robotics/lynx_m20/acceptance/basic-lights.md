# M20 Front and rear lights

The standalone `lights` card is registered on both Lynx M20 Standard and Pro variants. Because native command 1101/2 always sets both lamps together (`{"Front": 0|1, "Back": 0|1}`) and M20 Pro firmware provides no verified lamp readback (`1002/5` returns `ErrorCode: 57347`), the card exposes two direct switch fields without an extra `action` selector:

- `front`: `"off"` or `"on"` (default `"off"`).
- `rear`: `"off"` or `"on"` (default `"off"`).

Responses preserve the native reply, distinguish five terminal states — `acknowledged` (only on explicit zero `ErrorCode`), `rejected`, `unconfirmed` (timeout, transport error, or missing result), `invalid_reply`, and `disabled` (when `basic_server.enabled` is `false`) — and always report `physical_state_confirmed: false`.

The vendor specifies command 1101/2 in the [Lynx M20 Software Development Manual, section 1.2.6](https://www.deeprobotics.us/wp-content/uploads/2025/08/Lynx-M20-Series-Software-Development-Manual-V0.0.4-0.pdf).

## Current verification status

- **Offline unit & deployment tests**: Passed. Positive `ErrorCode: 0` ack shapes in unit tests are synthetic envelopes based on the documented `PatrolDevice` structure; a live `1101/2` reply has not yet been captured on hardware (if firmware omits `ErrorCode`, `_light_reply` conservatively reports `unconfirmed` with `reason: "missing_result"`).
- **On-robot deployment & MCP discovery (M20 Pro `10.21.31.104`, `release.261217.594c7a0`)**: Verified container startup, Agent Core registration (`云深处山猫 M20 Pro`), 25-tool MCP listing, `lights` two-switch schema (`front`/`rear`, no `action` field), `lights` `info -> ready`, and removal of `lights` from `device`.
- **Live physical lamp actuation**: Pending on-site operator test (step 2 below).

## Acceptance checks (on M20 Pro hardware)

1. Deploy this build with `basic_server` enabled and add the `lights` card. Confirm the Canvas card shows only `front` and `rear` (`off`/`on`) dropdowns with no `action` dropdown, and confirm card `start`, `info`, and `stop` send no lamp commands.
2. With the robot stationary and approved for testing, execute `front="on", rear="off"`, `front="off", rear="on"`, `front="on", rear="on"`, and `front="off", rear="off"`. Visually verify both lamps after each command and record the captured raw `1101/2` reply shape alongside the reported classification.
3. Confirm the `loco` card exposes only mode and sleep actions. Lamp commands belong to the standalone `lights` card.
