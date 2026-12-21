# ROKAE Helios-2.1 Waist Driver

Standalone MCP actuator driver for the four-axis Helios body group. It uses the
vendor iNex SDK body path. The `rokae/helios` arm controller and this driver
share one iNex HMI lease. Both declare `x-resource: arm` so ACP serializes
conflicting actions in its queue. For independent clients the lease still applies.
The first client granted control keeps it; a competing request fails without
preemption or automatic queuing. Wait for release before retrying.

## Card

`waist` (actuator) handles motion, power, zeroing, rotation and read-only status.

The `waist` card also exposes yaw rotation actions `rotate_waist_absolute` /
`rotate_waist_relative`; use the existing `home_waist_yaw` for yaw zeroing. Rotation
speed can reach `100%`, while `move_waist_absolute` / `move_waist_relative` remain capped at `10%`.

| Action | Parameters | Notes |
|---|---|---|
| `status` | none | read-only angles, velocity, power, mode, e-stop and control owner |
| `power_on` / `power_off` | `confirm_move=true` | body power group only |
| `move_waist_absolute` | `j1..j4`, `speed`, `confirm_move=true` | absolute degrees; omitted axes hold |
| `move_waist_relative` | `j1..j4`, `speed`, `confirm_move=true` | relative degrees; omitted axes hold current angle |
| `set_leg_height` | `height`, `preset_speed`, `confirm_move=true` | three-motor lift: height 0-100 maps j1=-65..0, j2=130..0, j3=-65..0; j4 holds |
| `rotate_waist_absolute` | `angle`, `preset_speed`, `confirm_move=true` | absolute waist yaw angle |
| `rotate_waist_relative` | `angle`, `preset_speed`, `confirm_move=true` | relative waist yaw offset |
| `home_waist_yaw` | `preset_speed`, `confirm_move=true` | move the waist yaw axis to 0 degrees |
| `home_leg_lift` | `preset_speed`, `confirm_move=true` | move the lift to height 0 |
| `request_stop` | none | request stop; final result comes from the original action completion |
| `start` / `stop` | none | card lifecycle only |

All card descriptions and parameter notes are in English. Each `j1..j4`
parameter is labelled with its soft-limit range, and the `move_waist_absolute` action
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
and response-sent budget; `request_stop` is an asynchronous stop request, not a
stationary confirmation. Motion validates every target against
`robot/get_soft_limits(part=BODY)` at call time. The leg-lift
interpolation endpoints are configurable through `leg_height_zero_deg` and
`leg_height_max_deg`. The four-axis body group has fixed wiring: j1..j3 are the
leg-lift motors and j4 is the waist yaw, so `home_waist_yaw` always zeroes j4.
Leg, homing and rotation presets still validate soft limits and
`confirm_move`; they use `preset_max_delta_deg` (default 180) instead of the
smaller `max_delta_deg` (default 20) used by absolute/relative waist moves. The example robot
reported four axes around `J1 -70..5`, `J2 -90..140`, `J3 -90..90`,
`J4 -180..90` degrees; those are observations, not constants. `move_waist_absolute` / `move_waist_relative` use `5..10%` speed and `max_delta_deg=20`;
`set_leg_height`, `rotate_waist_absolute`, `rotate_waist_relative`, `home_waist_yaw`, and
`home_leg_lift` allow `5..100%` speed and use `preset_max_delta_deg` (default
`180`). Only one waist action runs at a time.

Both speed fields default to 5%. The preset ceiling is a product setting:
100% requests an SDK speed factor of 1.0, not a measured physical speed.
Older clients may send `speed` instead of `preset_speed` for presets, never both.
The 180° limit allows a half-turn or a full lift stroke. It applies to travel,
not the endpoint: a yaw move from −150° to +60° is rejected (210° travel)
even when both endpoints are within the observed soft limits.

## Deployment

Set `AGENT_CORE_CA_CERT` to a readable CA bundle and use HTTPS for
`AGENT_CORE_URL`, including local runs. Startup validates both before binding
the server. Registration and native iNex communication are local to the waist driver.
The default completion budget is 230 s including feedback, limits, cancellation,
cleanup and callback retries. Compose allows 240 s for shutdown. If extending
motion timeouts, keep the shutdown grace above the advertised completion timeout.

The image expects the iNex client SDK at `/opt/helios-inex-sdk` and the machine
ID at `/opt/helios-inex-config/machine_id`. The read-only file mount requires
`/opt/inex/config/machine_id` on the host. A missing source prevents container
startup, including status and registration, rather than creating a directory
where the vendor expects a file. Provision the ID before deployment.
The image installs `aiohttp` and `PyYAML` explicitly because the base runtime
does not guarantee those Python packages for this standalone module.
MCP listens on loopback port `15752`. The deployment includes the standard
domain-42 loopback DDS profile wiring for the repository deployment contract.
Before deploying, set `HELIOS_STATE_URL` in the environment used by Compose
or its `.env` file to the verified endpoint for this robot, for example
`ws://<controller-host>:8888/ws`. Compose rejects missing or empty values.
The loopback fallback in `config.yaml` is for direct local development only.

If a completion is lost, ACP can hold the shared arm channel for the full
230 s timeout. Check the waist ACP log for the action ID before retrying.
Read-only status retains feedback with a warning when a cleanup timeout
occurs after local resources have been closed. Other cleanup failures propagate.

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

### On-robot

Verified on a ROKAE Helios-2.1 (ms-1826) with image `release.261221.2a3da6f` and
Core `release.261125.a391872`, area cleared and a physical e-stop present. Actions
were issued from the canvas; each `action_complete` was `completed`, and angles
were read from `status.angles_deg` before and after:

| Action | Observed (before → after) |
|---|---|
| `power_on` | `powered false→true`, `system_state 0→1` |
| `set_leg_height` | `[-32.5, 65, -32.5] → [-6.5, 13, -6.5]` |
| `rotate_waist_relative` | `j4 0 → 90` |
| `home_waist_yaw` | `j4 90 → 0` |
| `home_leg_lift` | `[-6.5, 13, -6.5] → [-65, 130, -65]` |
| `power_off` | `powered true→false` |

Every `status` during the run reported `not_ready=null`. These observations
cover a 90° yaw sweep, not a 180° sweep or a mid-motion interrupt on later builds.
For a new image, record the image tag, robot, measured motion before the
`on_interrupt_motion` hook, original action completion, stationary feedback,
lease release and successful subsequent action. A `request_stop` reply alone
does not verify a halt. Test lifecycle `stop`/`start` separately.
Body collision detection and the body safety monitor remain vendor configuration;
this driver does not enable them.

### Hardware-free regression

Hardware-free regression coverage includes action validation, unsupported-action
dispatch, soft limits, active-action exclusion, cancellation and lifecycle
replies, native reply decoding, fresh feedback/unit conversion, power gating and
subprocess IPC with a fake SDK that writes diagnostic output:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=. python -m pytest tests/test_helios_waist.py -q
python scripts/check_service_yml.py rokae/helios_waist
```
