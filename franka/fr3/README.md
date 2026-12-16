# Franka FR3 Driver

The ARM64 driver connects to FR3 controllers over a wired network and reads
external RealSense cameras over USB. It registers with Agent Core as
`franka-fr3-driver` on MCP port `15723`.

| Card or resource | Type | Function |
| --- | --- | --- |
| `joint_states` | Sensor | Actual seven-axis positions for monitoring and 3D visualization |
| `model` | Resource | FR3 URDF used by the skeleton renderer |
| `joint_control` | Actuator | Absolute joint targets, single-axis jog, and controlled stop |
| `gripper` | Actuator | Franka Hand opening, grasp, calibration, and stop |
| `ext_camera` | Sensor | RGB, depth, or left near-infrared from a selected RealSense |

## PNP Teach

The FR3 driver exposes `teach` with `start_trajectory`, `stop_trajectory`,
`stop_motion`, `list_trajectories`, `delete_trajectory`, `play`, `pause`,
`resume`, and `status`.
`start_trajectory` aligns the arms and automatically starts Follow.
It starts the installed vendor scripts on the PNP workstation, including
their startup movements. Both USB masters may share one workstation.
Existing canvases that reference `teleop` need to select `teach` after the
driver is updated.

| Action | Result |
| --- | --- |
| `start_trajectory` | Align the connected arms, enable Follow, and begin recording available PNP telemetry |
| `stop_trajectory` | Confirm PNP shutdown and finalize the recording when the PNP host saved frames |
| `stop_motion` | Terminate teaching or playback and verify shutdown; discard resumable playback progress |
| `list_trajectories` | List saved PNP recording folders for each arm |
| `delete_trajectory` | Delete the selected PNP recording folder while the service is stopped |
| `play` | Replay the left and/or right recording and report completion through ACP after every selected arm has finished |
| `pause` | Decelerate active playback and hold its position for resume; use `stop_motion` during startup or approach |
| `resume` | Verify the held position and continue playback |
| `status` | Read initialization, PNP service and execution state |

The driver discovers wired addresses and reads the workstation's arm configuration
during initialization. PNP credentials and the workstation service provide access
to the vendor scripts. Each arm records its measured joint state and the vendor
control target after each successful Follow step. Stop lists left-arm recordings before right-arm recordings. New frames also carry a
monotonic observation timestamp.
New recordings are stored on PNP under
`~/bc_data/teleop/franka-<side>-<local-timestamp><UTC-offset>/`, for example
`franka-left-20261119T201738+0800`. Existing recordings with fractional seconds or a `Z` suffix
remain available. Use `list_trajectories` to find each arm's recording name,
then enter it in `left_trajectory` or `right_trajectory`. Leave an arm blank
to exclude it. Two-arm playback requires both recordings on the same PNP
workstation. Both arms must pass the first-frame check before either starts
alignment. Playback begins after both have settled at their first frames. Pause becomes available once playback starts. Resume requires a
confirmed pause. Use stop_motion to end alignment or playback for all selected
arms. A fault on either arm terminates the run.
Playback uses measured arm positions and the recorded gripper command.
It follows the original frame timing. Existing recordings use their vendor
frame timestamps. Pause and resume ramp the playback rate along the same path.
Playback waits for fresh arm and gripper feedback before issuing movement
commands. It reports which backend is still starting or has failed. Before
playing, each selected arm approaches only the first recorded pose. Every
joint must be within 50 degrees of that pose before alignment can start.
The gripper target is held during approach. The arm uses the same joint
impedance controller for approach and playback. That controller holds the
start target until settling is confirmed. Tracking aborts if any joint differs from its target
by more than 90 degrees.
The card checks tighter position and velocity tolerances before reporting
a confirmed pause or completion.
Teach and playback use the same 80 mm fully open gripper target.
Teach and playback share the PNP service. Stop the current session before
starting either operation. A completed run can be replayed immediately once the
service is inactive, even if closed TCP connections are still in TIME_WAIT.
An active endpoint conflict reports its arm and port. Use only recordings
created on the trusted PNP host.

See [PNP deployment](deploy/pnp-remote/README.md).

## Requirements

- ARM64 Jetson with an ARM64 ROS 2 Humble driver image and a running Agent Core.
- FR3 on a reachable wired network with a unique IP per controller. Activate FCI
  in Desk and unlock joints before commanding arm motion.
- The image pins libfranka 0.18.1 for FCI protocol 10. System image 5.10.0 is the
  validated deployment target. See the [Franka compatibility matrix](https://frankarobotics.github.io/docs/doc/libfranka/docs/compatibility_matrix.html).
- The motion backend requires FIFO scheduling. Standard deployment selects
  `FRANKA_REALTIME_POLICY=standard` for the stock Jetson kernel. Select
  `enforce` to additionally require PREEMPT_RT.
- External USB RealSense for `ext_camera`. D435i is the validated model. Other
  RealSense devices must support the requested stream profiles.

## Build and deploy

Deploy the published driver through Agent Core, or build from the repository
root with `./build.sh franka/fr3`. For a local build without publishing:

```bash
context=$(mktemp -d)
cp -a franka/fr3/. "$context/"
cp -a common "$context/common"
docker build -t franka-fr3:local "$context"
```

For standalone Compose, put [deploy/service.yml](deploy/service.yml) under
`services:` and replace `__IMAGE__` with the selected image. Keep host networking,
DDS domain 42, the read-only DDS profile and Core CA mounts, USB device access,
and the scheduling permissions in the template. Set `FRANKA_AGENT_CORE_URL`
if the default Core URL does not match the deployment. SDK source and checksum
details are in [vendor/SOURCE.md](vendor/SOURCE.md).

## Canvas configuration

Choose a controller by model, serial, and IP in the card settings. Use
**手动输入 IP** under advanced settings if discovery does not list it. Stop the
card before changing its controller. Each card keeps its own selection.
The display frequency controls status publication and defaults to 10 Hz.

Start `joint_states` and open its skeleton stream in the monitoring dashboard.
The renderer loads `model` automatically. The instance topic is
`/franka/<card_id>/state/joints` with format `sensor/skeleton` and angles in
radians. A retained pose can be stale. Use `info` to check connection and
sample freshness.

## Shared controller configuration

With a PNP controller, **Controller Configuration** reads the left and right
arm addresses from the controller over SSH. Joint state, joint control, Franka
Hand, Teach and visual pick-and-place then take `arm: left|right` instead of an
IP, and motion is refused until the controller has confirmed the mapping.

The driver logs in only to a host whose key it already trusts. Nothing creates
that file, so put the controller's host key on the Orin before starting the
driver, under the fixed alias the driver checks:

```bash
sudo mkdir -p /opt/phanthy-motus/franka-controller-access
ssh-keyscan -t ed25519 <controller-ip> \
  | sed 's/^[^ ]*/franka-pnp-controller/' \
  | sudo tee /opt/phanthy-motus/franka-controller-access/known_hosts
```

Check the fingerprint against the controller's own
`ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub` before trusting it. Then
restart the driver and enter the SSH login on the card. The password is stored
as `0600` under `/opt/phanthy-motus/franka-ip-sync/` and is never shown again.
Leave the field empty to keep it.

Without that file the driver starts without the controller: `vision_pick_and_drop`
and `controller_configuration` are not offered, and the joint cards take a
robot IP as described above. The left/right IPs in `config.yaml` are not used
as a fallback, because they describe one installation.

## Joint control

| Action | Parameters |
| --- | --- |
| `set` | Absolute target angles in degrees. Omitted joints hold their starting position. |
| `jog` | Joint 1–7 and a signed, nonzero increment in degrees. |
| `stopmotion` | Stops the current motion and keeps the card available. |

Speed is 0.1–10 degrees/s. The driver checks target limits with a 0.01 rad
margin and rejects trajectories exceeding the 120 s motion budget. Joint
limits do not model obstacles in the workcell.

`joint_states` publishes joint feedback for monitoring.

## Franka Hand

`joint_control` and `gripper` are single-instance cards with no configuration panel.
Select `arm` and enter speed, force and other parameters directly in each action.
Without a workstation arm mapping, enter `robot_ip` in the action instead.
The first execution connects and waits up to five seconds for fresh, control-ready
feedback before submitting motion. Offline or unsafe states still reject motion.

| Action | Parameters |
| --- | --- |
| `set_position` | Total finger spacing in mm and speed in mm/s. |
| `grasp` | Expected object width, speed, force in N, and optional opening bounds. |
| `homing` | Calibrates the opening range by moving the fingers. |
| `stopmotion` | Requests a confirmed stop and may release a held object. |

The width limit is the smaller of 80 mm and the measured maximum opening.
Speed must be supplied for each opening/grasp action (range 0.1–100 mm/s). Grasp requires force (30–70 N). The `info` action reports the current and maximum opening.

## Force interaction (experimental, disabled by default)

`force_interact` is a single-instance actuator. It acts at an already aligned,
stationary pose. It neither plans a collision-free path nor identifies a person,
a secure grip, a button click or a clear jaw gap. Keep `force_interact.enabled`
off until the station, tool, payload, gravity, stiffness frame, work envelope
and independent stop have been checked. Auto-close additionally requires
`force_interact.allow_receive` and a fixture that physically excludes fingers.
Both switches are deployment settings in `config.yaml` (overridable via
`FRANKA_FORCE_INTERACT_ENABLED` and `FRANKA_FORCE_INTERACT_ALLOW_RECEIVE`
environment variables, accepting `true`/`false` or `1`/`0`). They cannot be enabled
by a tool call. Do not test auto-close with a hand in reach of the jaws.

Use `arm` with the controller configuration or `robot_ip` without it. Specify
`frame` (base or tool, frozen at admission to native control), `axis`
(+x, -x, +y, -y, +z, -z) and `timeout_s` (1–60 for the native force phase).
For contact the axis points into the surface. For transfer it is the direction
in which the person applies force to the arm. Allow time for connection,
settling and the separate Hand command (10 s timeout). ACP timeout is 110 s.

| Action | Additional inputs | Completion condition |
| --- | --- | --- |
| `press` | `force_n` 3–15, `travel_mm` 1–30, `speed_mm_s` 1–10, `hold_s` 0.1–15 | Continuous in-band hold, unload and return to the initial normal plane. |
| `wipe` | Same force, travel and speed, perpendicular `wipe_axis`, `stroke_mm` 1–50 in place of hold time | One measured straight stroke, unload and retreat at the stroke endpoint. |
| `handover_give` | None | A homed Hand holding an object opens by up to 12 mm at 10 mm/s. |
| `handover_receive` | `width_mm` 5–75, expected object width | A homed empty Hand grasps at 30 N, 10 mm/s with ±3 mm tolerance. |

Example action arguments for a fixture whose normal and clearance are already
verified in the selected frame. The installed arm base need not be upright.

```json
{"action":"press","arm":"right","frame":"base","axis":"-z","force_n":10,"travel_mm":15,"speed_mm_s":4,"hold_s":1,"timeout_s":20}
```

Contact actions (`press` and `wipe`) require PREEMPT_RT and FIFO even when
ordinary joint moves permit a standard kernel. Read-only `handover_give` and
`handover_receive` detection runs in the idle read loop and accepts a standard
kernel as long as FIFO and `control_ready` are available. All four actions reserve
both the arm and the Hand at the selected address. During contact, the driver
rejects other Hand moves, grasps and homing even if the Hand connects late.
Contact does not require a live Hand sample. Transfers require fresh Hand
feedback. Explicit stop requests remain available and may release a held
object. Readers keep their existing connections. Physical actions are never
automatically retried.

- The native controller uses the base-frame `O_F_ext_hat_K` at K. The
  [SDK definition](https://github.com/frankarobotics/libfranka/blob/0.18.1/include/franka/robot_state.h#L276-L284)
  takes robot-on-environment force as positive. External wrench estimates
  can vanish near a singularity. A Jacobian conditioning check rejects
  ill-conditioned poses. The 200 ms baseline requires a stationary contact
  point and residual force below 2 N for `press`/`wipe`, or up to 12 N steady
  payload bias for `handover_give`/`handover_receive` (always within 1 N jitter).
- Press and wipe use a nominal 1 kHz torque callback with a moving spring,
  bounded position integrals to overcome static/Coulomb friction, force ramp,
  bounded PI correction, tangential and orientation impedance, damped nullspace
  posture holding, damping, Coriolis compensation and SDK rate limiting. Tracking
  tolerance is the larger of 1 N and 15%. For `wipe`, lateral friction allowance
  scales with target normal force (`max(8 N, 0.8 * target + 2 N)`) while total
  vector force stays hard-limited at 25 N. Requested speed bounds reference motion.
  Measured Cartesian speed above 30 mm/s, raw or corrected force magnitude
  at least 25 N, excessive moment, loss of contact, joint/travel violations
  or timeout terminate the action with bounded damped torques. Automatic retreat
  is for normal completion.
- Transfers use the idle FCI read loop (tolerating jitter up to 50 ms without
  aborting; gaps over 10 ms reset the 120 ms stability window). A directional
  change of at least 3 N, total change at most 8 N, transverse change at most 2 N
  and axial variation within 1 N must persist for 120 ms. A new idle sample must
  confirm the pull within 200 ms before the Hand moves. During the separate Hand
  command the driver monitors arm telemetry at its published rate (about 30 Hz).
  The trigger thresholds do not limit gripping force. Hand feedback confirms
  jaw state only. Provide support to catch anything released or dropped.
- `info` reports the current phase, external wrench and progress, then the
  last ACP result. `force.normal_n` is baseline-corrected, `peak_n` includes
  the raw magnitude, and `work_mae_n` measures mean absolute tracking error
  during work only. `stopmotion` and interrupt hooks target the active
  command without commanding an extra release. A stopping receipt is pending
  until termination. Software STOP and estimate thresholds provide no
  safety-rated stop or guaranteed peak force. Keep independent safeguards.

Hardware-free tests from the repository root:

```bash
python3 -m pytest -q tests/test_franka_force_interact.py
c++ -std=c++17 -Wall -Wextra -Wpedantic franka/fr3/native/test_force_control.cpp -o fr3-force-test
./fr3-force-test
```

The point-mass test exercises state transitions and contact tracking against a
linear spring. A real fixture requires independent force measurements, timing
and stopping evidence under the actual payload. Check the single stroke and
release with supported test objects before considering supervised handover.

## Action feedback

Motion calls return `state=running` and a unique `action_id`. On termination,
the driver posts `completed`, `cancelled`, or `error` to `/api/acp/complete`
using the same ID. Loopback callbacks (`localhost` and numeric loopback IPs)
follow the Core example without TLS certificate verification. Remote HTTPS
callbacks require `AGENT_CORE_CA_CERT` and retain certificate/hostname verification.

Motion cards have no monitor output and do not send extra `/api/event`
notifications. Core handles the initial MCP response and the standard ACP
completion event. With intelligent control running, completion can appear in
Activity as a collector trigger or a current-turn notification; Core may
summarize successful results. The `info` action retains the full last result
and ACP delivery status. No Activity token is required by this driver.

## External RealSense camera

Select a USB serial and one channel per card. Cards on the same serial share
a capture session. A disconnected camera is retried by its original serial.
After saving a channel change, reopen the preview to subscribe to the new topic.

| Channel | Format | Data |
| --- | --- | --- |
| `rgb` | `image/jpeg` | Color image |
| `depth` | `image/depth-zlib` | Compressed uint16 distances in mm, with 0 for invalid pixels |
| `infrared` | `image/jpeg` | Left near-infrared grayscale |

Resolve the current topic and format through instance `info`. Depth is in the
native depth frame without RGB alignment. The optical frame ID identifies the
camera and channel. Timestamps use the publication clock. Check `fresh` and
`frames_published` to verify that the preview is receiving new images.

## Verification

```bash
python3 -m pytest tests/test_franka_*.py
python3 -m unittest discover -s franka/fr3/native -p 'test_*.py'
python3 scripts/check_service_yml.py franka/fr3
```

For hardware acceptance, record the image version and controller tested.
Confirm fresh joint state, the three camera channels and USB reconnect,
then verify arm and gripper motion, stop behavior, and ACP acknowledgement
with the operator monitoring the workcell.

With `motion_arm_ips` configured, each action selects the left or right arm.
Each arm accepts one in-flight action per control type. The workstation mapping
is stored under `motion_arm_ips.left` and `motion_arm_ips.right` in the driver
configuration; it is not a canvas card configuration.

## Grasp limits

Grasp requires `width_mm`, `speed_mm_s` and `force_n`; missing fields are listed
in the error before connecting to hardware. Optional `min_width_mm` and
`max_width_mm` are absolute opening bounds. A 20 mm target with bounds 18 and
22 mm is converted to SDK inner/outer tolerances of 2 mm each (total span 4 mm).
An omitted lower/upper bound uses target minus/plus 5 mm, bounded to 0–80 mm.
The limits describe acceptable grasp width, not extra move commands.
