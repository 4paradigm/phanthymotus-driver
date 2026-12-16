# M20 Front and rear lights

The standalone `lights` card is registered on both Lynx M20 Standard and Pro variants. It exposes `on` and `off` actions with a single `target` selector (`front`, `rear`, or `both`) and sends native command 1101/2 (`{"Front": 0|1, "Back": 0|1}`). It preserves the vendor reply, distinguishes acknowledgement, rejection, timeout/transport failure, and invalid reply, and never claims physical confirmation (`physical_state_confirmed: false`).

The vendor specifies command 1101/2 in the [Lynx M20 Software Development Manual, section 1.2.6](https://www.deeprobotics.us/wp-content/uploads/2025/08/Lynx-M20-Series-Software-Development-Manual-V0.0.4-0.pdf).

## Acceptance checks (on M20 Pro hardware)

1. Deploy this build with `basic_server` enabled and add the `lights` card. Confirm card `start`, `info`, and `stop` send no lamp commands.
2. With the robot stationary and approved for testing, run `on` with `target: "front"`, then `on` with `target: "rear"`, then `off` with `target: "front"`, then `off` with `target: "both"`. Confirm the physical front and rear lamps match each command and only an explicit zero `ErrorCode` reports `acknowledged`.
3. Confirm `device` no longer displays `lights` in its Canvas actions while legacy saved `device` calls carrying `action: "lights"` continue to route safely.
