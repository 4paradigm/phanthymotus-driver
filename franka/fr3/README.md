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
| `vision_capture` | Actuator | Save a fresh RGB JPEG or record a silent H.264 MP4 |

## Photo and video capture

Start the RGB `ext_camera` streams, then choose a camera in the photo or
record action on `vision_capture`. The menu lists only running RGB streams
with fresh frames when Core reads the tool schema. If the streams change,
use `list_cameras` to check availability and refresh the canvas after Core
updates the schema. Capture rechecks the selection and rejects a stale ID.

`vision_capture.camera_labels` maps full RealSense serials to menu titles in
display order (`top`, `left`, `right` for this installation). Update the map
when moving a camera. Unmapped cameras show their instance IDs. Routes that
share a title include their IDs to distinguish them. The value sent as
`external_instance_id` is always the instance ID.

Direct calls may omit the instance when exactly one fresh RGB source is
available. Stopping the capture card leaves the camera stream running.
With multiple fresh RGB sources, `info` reports
`ready` and asks for an explicit `external_instance_id`. An enabled card
reports `waiting_for_camera` only when no RGB source is fresh.

`capture_photo` returns the saved JPEG path after a new frame arrives.
`record_video` accepts an integer `duration_s` from 1 to the configured limit
(30 seconds by default), with a default recording of 5 seconds. It returns an
`action_id` and a planned `file_path` on admission, as on RM75. Only use the
file once ACP or `info.last_recording` reports `completed` for that action ID.
Only one video can record at a time. While completion delivery is pending,
`info.active_recording.state` is `stopping` even if `last_recording` already
contains the result. Wait for `active_recording` to clear before recording
again. A photo can be taken from the same source during recording.
`cancel` targets only the video. `stop` disables capture and reports
`stopping` while a photo or recording is still being cleaned up. Check
`info.state` for `idle` before restarting a stopped card.

The photo and video `captured_at` values use the ROS publication timestamp of
the first saved RGB frame. The camera stream has no hardware shutter timestamp.
Recording stops with an error if the input stalls for 0.5 seconds, equivalent
to three frame periods at the slowest supported RGB rate of 6 Hz. This limit
also applies when the video encoder samples fewer frames per second.

When an HTTP or HTTPS proxy is configured, the FR3 driver adds the Core
endpoint from `AGENT_CORE_URL` to its process's `no_proxy` list at startup.
Set `FRANKA_AGENT_CORE_URL` in the deployment to override the service default.
The driver preserves existing exclusions and includes the port when specified.
Custom Core endpoints must be reachable directly.

The service puts completed files in the persistent
`/opt/phanthy-motus/data/vision_capture/franka/fr3` directory. Core sees the
archive root `/opt/phanthy-motus/data/vision_capture` at
`/work/resource/vision_capture`. If Core mounts the archive elsewhere, set
`PHANTHY_CHANNEL_OUTPUT_DIR` in the **FR3 driver container** to the absolute
path visible inside Core. For example, an override of
`/mnt/archive` maps a photo to `/mnt/archive/franka/fr3/photos/<name>.jpg`.
Both media types keep their local `file_path`. A directory outside the
archive root has no known channel mapping, so the driver omits
`channel_reply_path`.

Completed files persist across driver restarts until an operator removes them.
Monitor free space on the host data volume, especially during repeated video
captures. Archive files you need before removing old completed files from
`photos/` or `videos/`. Wait for active recordings and attachment transfers
to finish and leave hidden temporary files alone.

The FR3 image installs Ubuntu's FFmpeg runtime for libx264 encoding and
ffprobe validation. The shared ROS base omits these tools. OpenCV's bundled
libraries do not supply the ffprobe CLI, and the encoder-only wheel used by
A3 also lacks ffprobe. FR3 uses ffprobe to verify the codec, dimensions,
frame count and duration before publishing a video.

The ARM64 manifests for `release.261216.4ef55b6` and `release.261216.336e8c3`
have identical digests for all 16 layers preceding the runtime package
installation. The recorded install commands differ only by the addition
of `ffmpeg`. The compressed package layer grew from 68,817,190 to
172,935,371 bytes (+99.3 MiB). This compares layers on the same base across
two builds. Package repository updates can affect the exact delta.

Both `joint_control` and `vision_capture` deliver ACP completions through the
shared `common.snapshot_archive.acp_notify` with `verify_hostname=True` and
`allow_nan=False`. That mode requires `https://` and `AGENT_CORE_CA_CERT` and
verifies the certificate hostname for named Core services; literal loopback
hosts (`localhost` or a numeric loopback address) skip the hostname check,
verify the certificate when a CA is configured, and keep the legacy unverified
path when none is. Payloads are strict JSON: non-finite numbers and non-JSON
values are rejected before sending, and the response must acknowledge the
action ID.

The default Core endpoint is `https://phanthy-motus:15678`. Both cards verify
the certificate against the mounted CA and check the hostname even though
the service maps `phanthy-motus` to loopback. Before deploying, verify that
the certificate covers the configured hostname. If it does not, use a Core
URL matching the certificate or provision a certificate with the correct
DNS subject alternative name.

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

## Action feedback

Motion calls return `state=running` and a unique `action_id`. On termination,
the driver posts `completed`, `cancelled`, or `error` to `/api/acp/complete`
using the same ID. Named HTTPS endpoints such as `phanthy-motus` require
`AGENT_CORE_CA_CERT` and hostname verification. Only `localhost` and numeric
loopback addresses skip hostname verification. They verify the certificate
when a CA is configured and retain legacy compatibility without a CA.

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
