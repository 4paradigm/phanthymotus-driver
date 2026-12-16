# M20 Front and rear lights

The standalone `lights` card is registered on both Lynx M20 Standard and Pro variants. Because native command 1101/2 always sets both lamps together (`{"Front": 0|1, "Back": 0|1}`) and M20 Pro firmware provides no verified lamp readback (`1002/5` returns `ErrorCode: 57347`), the card exposes two direct switch fields without an extra `action` selector:

- `front`: `"off"` or `"on"` (default `"off"`).
- `rear`: `"off"` or `"on"` (default `"off"`).

Responses preserve the native reply, distinguish `acknowledged`, `rejected`, `unconfirmed` (timeout/transport/missing result), and `invalid_reply`, and always report `physical_state_confirmed: false`.

The vendor specifies command 1101/2 in the [Lynx M20 Software Development Manual, section 1.2.6](https://www.deeprobotics.us/wp-content/uploads/2025/08/Lynx-M20-Series-Software-Development-Manual-V0.0.4-0.pdf).

## Acceptance checks (on M20 Pro hardware)

1. Deploy this build with `basic_server` enabled and add the `lights` card. Confirm the Canvas card shows only `front` and `rear` (`off`/`on`) dropdowns with no `action` dropdown, and confirm card `start`, `info`, and `stop` send no lamp commands.
2. With the robot stationary and approved for testing, execute `front="on", rear="off"`, `front="off", rear="on"`, `front="on", rear="on"`, and `front="off", rear="off"`. Visually verify both lamps after each command and confirm only an explicit zero `ErrorCode` reports `acknowledged`.
3. Confirm `device` no longer displays `lights` in its Canvas actions while legacy saved `device` calls carrying `action: "lights"` continue to route safely.
