# ROKAE Helios-2.1 Waist Driver

Standalone MCP actuator driver for the four-axis Helios body group. It uses the
vendor iNex SDK body path and the iNex HMI control lease; it does not replace the
read-only `rokae/helios` driver.

## Card

`waist` (actuator) handles motion, power, zeroing and rotation. `waist_state` (sensor) provides read-only status outside the actuator resource barrier.

The `waist` card also exposes yaw rotation actions `rotate` /
`rotate_relative`; use the existing `set_zero_waist` for yaw zeroing. Rotation
speed can reach `100%`, while `move_waist` / `rel_waist` remain capped at `10%`.

| Action | Parameters | Notes |
|---|---|---|
| `status` | none | read-only angles, velocity, power, mode, e-stop and control owner |
| `power_on` / `power_off` | `confirm_move=true` | body power group only |
| `move_waist` | `j1..j4`, `speed`, `confirm_move=true` | absolute degrees; omitted axes hold |
| `rel_waist` | `j1..j4`, `speed`, `confirm_move=true` | relative degrees; omitted axes hold current angle |
| `move_leg` | `height`, `speed`, `confirm_move=true` | three-motor lift: height 0-100 maps j1=-65..0, j2=130..0, j3=-65..0; j4 holds; speed up to 100% |
| `rotate` | `angle`, `speed`, `confirm_move=true` | absolute waist yaw angle; speed up to 100% |
| `rotate_relative` | `angle`, `speed`, `confirm_move=true` | relative waist yaw offset; speed up to 100% |
| `set_zero_waist` | `speed`, `confirm_move=true` | move the waist yaw axis to 0 degrees |
| `set_zero_leg` | `confirm_move=true` | move the lift to height 0 |
| `stop_motion` | none | request stop; final result comes from the original action completion |
| `start` / `stop` | none | card lifecycle only |

All card descriptions and parameter notes are in English. Each `j1..j4`
parameter is labelled with its soft-limit range, and the `move_waist` action
also shows the current joint angles; both are read from the robot on a read-only
probe (or fall back to the configured reference limits if the robot is offline).
These labels are informational only — motion still validates targets against
live controller limits at call time.

Only the actions above are supported. An unrecognised `action` returns no result,
so the MCP runtime reports it through its unsupported-action path (`-32601`) rather
than as invalid parameters. Invalid arguments to a supported action (missing
`confirm_move`, non-finite axis, out-of-range speed) still raise a parameter error
(`-32602`). This follows the driver plugin dispatch contract.

The completion timeout is sized for the bounded acquisition, motion, cleanup
and response-sent budget; `stop_motion` is an asynchronous stop request, not a
stationary confirmation. Motion validates every target against
`robot/get_soft_limits(part=BODY)` at call time. The leg-lift
interpolation endpoints are configurable through `leg_height_zero_deg` and
`leg_height_max_deg`; `waist_yaw_index` selects the axis zeroed by
`set_zero_waist`. These preset leg/zero actions still validate soft limits and
`confirm_move`; they use `preset_max_delta_deg` (default 180) instead of the
smaller `max_delta_deg` (default 20) used by absolute/relative waist moves. The example robot
reported four axes around `J1 -70..5`, `J2 -90..140`, `J3 -90..90`,
`J4 -180..90` degrees; those are observations, not constants. `move_waist` / `rel_waist` use `5..10%` speed and `max_delta_deg=20`;
`move_leg`, `rotate`, `rotate_relative`, `set_zero_waist`, and
`set_zero_leg` allow `5..100%` speed. Preset/rotation actions use
`preset_max_delta_deg` / `rotation_max_delta_deg` (default `180`). Only one
waist action runs at a time.

## Deployment

The image expects the iNex client SDK at `/opt/helios-inex-sdk` and the machine
ID at `/opt/helios-machine-id`; `deploy/service.yml` mounts them from the robot.
The image installs `aiohttp` and `PyYAML` explicitly because the base runtime
does not guarantee those Python packages for this standalone module.
MCP listens on loopback port `15752`. The deployment includes the standard
domain-42 loopback DDS profile wiring for the repository deployment contract.
The driver uses the `state_url` in `config.yaml` as its fallback and can be
overridden with the `HELIOS_STATE_URL` environment variable. The deployment
fragment no longer hardcodes the robot IP.

The card acquires the iNex HMI control lease for each motion and releases it
afterwards. It refuses to move while another HMI client owns control. Long
actions report completion to Agent Core over the CA-pinned callback and only
accept a matching `{"ok": true, "action_id": ...}` acknowledgement; a 2xx body
that rejects or misidentifies the action is retried instead of being treated as
delivered. Body collision detection and the body safety monitor are vendor
configuration; this driver does not enable them and does not provide collision
planning.

Worker commands and replies use a dedicated socket pair. Standard output and
standard error remain available for logs without descriptor replacement.

## Validation

Only read-only status was verified on the robot before this PR: body soft limits
return four axes and the card registers in Core. Waist motion, body power and
the body collision boundary were not exercised while the robot was in use.

Hardware-free regression coverage includes action validation, unsupported-action
dispatch, soft limits, active-action exclusion, cancellation and lifecycle
replies, native reply decoding, fresh feedback/unit conversion, power gating and
subprocess IPC with a fake SDK that writes diagnostic output:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=. python -m pytest tests/test_helios_waist.py -q
python scripts/check_service_yml.py rokae/helios_waist
```
