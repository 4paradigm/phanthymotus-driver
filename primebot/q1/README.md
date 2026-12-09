# PrimeBot Q1 Explorer Bundle

`battery` is a read-only sensor card. Add **PrimeBot Q1 Explorer Bundle → battery** on the
canvas and open its data stream to see live battery readings. From driver startup the card
publishes JSON on `/primebot_q1/battery` (`data/json`) every 0.5 s.

Readings come from `/aima/hal/bms/state` (`aimdk_msgs/msg/Bms`). The `battery` object holds:

| Reading | Field | Unit |
| --- | --- | --- |
| State of charge | `percentage` | %, the BMS remaining-capacity percentage |
| Voltage, current, output power | `voltage_v`, `current_a`, `power_w` | V, A, W; negative current is discharge |
| Battery temperature | `temperature_c` | °C |
| Remaining capacity | `remaining_capacity_mah` | mAh |
| Full cycles | `cycle_count` | count |
| Cumulative cycled capacity | `cycle_total_capacity_mah` | mAh |
| Vendor status bits | `status_bits` | raw BMS bitmask |

`info` returns the card state, output topic and latest reading. `stop` and `start` pause and
resume publishing. `battery.state` is `waiting` before the first sample, `live` while the
sample is at most 5 s old and `stale` after that; `age_s` gives the sample age.

## Factory motions with `preset_postures`

In Core, add **Actuator → preset_postures** and select an action from the dropdown.
The card offers 16 upper-body gestures (including `wave` and `make_heart`), 16 full-body
routines, and four basic postures:

| Action | Q1 SDK mode |
| --- | --- |
| `lie_face_up` | `LIE_FACE_UP` (1010) |
| `lie_face_down` | `LIE_FACE_DOWN` (1009) |
| `stand_up` | `STAND_UP` (1007) |
| `store_default` | `STORE_DEFAULT` (1001) |

`status` reads the current controller mode, service availability, posture, and readiness
for each basic posture, within a 2.5-second budget. Opening the canvas sends no motion.
Each motion requires an explicit boolean `confirm=true`. Before sending it, the link
process checks the selected action's posture conditions and reconciles the controller reply
with native motion telemetry received within the past 0.5 s.

### When a motion counts as finished

An accepted motion returns `state=accepted` and an `action_id`; Core holds its ACP barrier
on that id. The motion is reported finished only when `/aima/mc/common/state` shows it:

| Action | `completed` when | `error` when |
| --- | --- | --- |
| Gestures and whole-body routines | the motion player went from PRE_PLAYING/PLAYING back to IDLE | player ERROR, a fall, no playback within 5 s, or no end within 90 s (gestures) / 240 s (routines) |
| Basic postures | the controller reports the target mode, RUNNING and `switch_ready` | the controller enters a different mode, or 60 s pass |

A motion ended by `stop_motion`, or replaced by another request on the controller, reports
`cancelled`. The SDK acknowledgement alone never completes anything. A rejected request
carries no `action_id`, so Core does not wait on it.

The card declares `x-resource` for the whole body, so Core does not dispatch another motion
card on this robot while a routine runs, and binds `on_interrupt_motion` and
`on_interrupt_all` to `stop_motion`. `stop_motion` needs no `confirm`: it ends an upper-body
animation (`DEFAULT_POS` with interrupt) or leaves the mimic mode a routine runs in. It is
not an emergency stop and the firmware may refuse it. With no motion of this card running it
sends nothing.

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. One process, `vendor_link.py`, joins the Q1's domain 0 with the SDK
profile and serves both cards: BMS readings, motion-control state and the SDK services. The
driver process itself only talks to Core on domain 42 with Core's loopback DDS profile; Fast
DDS profiles are process-wide, which is why the two never share a process. If the link
process dies it is restarted after 5 s, and no request is ever replayed.

### External Jetson Orin

Core runs on the Orin; one Orin Ethernet port is cabled directly to the Q1's motion-control
board (factory address `10.1.1.100`). Configure that port **once on the host**, as a
NetworkManager profile, so it survives reboots and stays under the host's network management:

```bash
sudo nmcli connection add type ethernet ifname <eth> con-name q1-link \
  ipv4.method manual ipv4.addresses 10.1.1.99/24 ipv4.never-default yes ipv6.method disabled
sudo nmcli connection up q1-link
```

The driver does not touch the host network and needs no extra capabilities. At startup it
asks the kernel which local address reaches `Q1_ROBOT_IP` (default `10.1.1.100`), requires
that address to sit on a directly attached wired port in the Q1's subnet, and pins the
vendor profile's `aimdk_udp_transport` to it. Without such a link (cable out, Q1 off, port
not configured) the driver still starts: both cards report that they are waiting for the Q1,
and the link is retried every 5 s. On the Q1 itself the controller address is local and the
vendor profile is used unchanged. Set `Q1_ROBOT_IP` in the Compose environment for a
controller with a different address.

The image builds the `aimdk_msgs` package of the official PrimeBot SDK v1.1.8.0 (commit
`618d995d4362f981ab5945624f8be9343c2cb68b`), downloaded from the
[PrimeBot developer site](https://dev.primebot.com/download) and checked against its SHA-256.
Build argument `Q1_SDK_URL` points to a mirror of the same ZIP. The image also compiles
the [firmware motion-state message definitions](motion_msgs/README.md) used by the action
worker. These definitions ship in the repository and require no host directory mount.

To check the raw BMS message on a host connected to the Q1 with the vendor workspace sourced:

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

See the [SDK quick start](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md)
and [interface reference](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md).

## Onboard microphone

Set `Q1_MIC_PULSE_SERVER=tcp:<Q1 address>:4713` in the driver deployment environment,
using a PulseAudio recording endpoint configured on the Q1 and reachable from the driver
container. Use the robot's actual port if different. For a driver running on the Q1, a
mounted PulseAudio socket can be configured as `unix:/path/to/pulse/native`. The card
selects the onboard `aw89403` array by default. Set `Q1_MIC_SOURCE` only if the name of
that source differs on your robot.

Add **PrimeBot Q1 Explorer Bundle → mic** on the canvas and connect the audio output to
`asr`. The card publishes `audio_msgs/msg/AudioChunk` on `/primebot_q1/mic/audio` by
default. Like `remote_mic`, it sends mono 16 kHz S16LE (`audio/pcm-16k`). It mixes
channels 5 and 6 of the Q1 array as shown in the SDK's `record_audio.py` example.

Start the card and check that `info` reports `running` and `chunks_published` increases.
Speak into the onboard microphone and confirm that `asr` transcribes the utterance.
Stop the card and check that `info` reports `idle`. Card registration alone does not
start the microphone.

## Head RGB camera

`camera_rgb` publishes JPEG frames on `/primebot_q1/camera_rgb` as `image/jpeg`
(`sensor_msgs/msg/CompressedImage`). Open the card's data stream to preview, or connect the output
to another card. The optical frame is `primebot_q1_head_camera_optical`, and timestamps record
when the driver receives each frame. This is a single-instance card. `start` schedules capture,
`stop` releases the capture device, and `info.available` indicates when frames are flowing.
`info` also reports the dimensions, target frame rate and total published frames.
Set `camera_rgb.autostart: false` to start manually.

For a single-board deployment, set `Q1_CAMERA_ISP_DEVICE` in the Compose project `.env` to the robot's V4L2 node
for `rkisp_selfpath`. Check `/sys/class/video4linux/videoN/name` and `dev` for the selected
node's name and device number before deployment. The [Compose service](deploy/service.yml)
grants read/write access to exactly that character device as `/dev/q1-camera`. Privileged mode
is disabled. The driver verifies the mapped device's kernel name before opening it. Set
`Q1_CAMERA_ISP_TCP=` and leave `Q1_CAMERA_ISP_DEVICE` empty to explicitly enable battery-only operation.

For a separate Orin running Core, run [the camera relay](deploy/camera-relay.yml) on the Q1.
Set `Q1_CAMERA_RELAY_IMAGE`, `Q1_CAMERA_ISP_DEVICE`, `Q1_CAMERA_ISP_TCP` (Q1 wired IPv4
address and port), and `Q1_CAMERA_RELAY_PEER` (Orin wired IPv4 address) in the relay Compose
environment. The standard Orin image automatically connects to the Q1 on the direct wired link
used by the SDK, on TCP port 15749. It uses `Q1_ROBOT_IP` as the robot address. Leave
`Q1_CAMERA_ISP_DEVICE` empty on Orin. Set `Q1_CAMERA_ISP_TCP` to override the relay address or port.
An explicit local device takes precedence over automatic relay selection. The relay captures
while the driver is connected.
The Orin driver publishes JPEG to its local DDS bus. To override the frame rate, set the same
`Q1_CAMERA_ISP_FPS` on both boards. Set `Q1_CAMERA_ISP_JPEG_QUALITY` on the Q1 relay.

Onboard capture defaults to 15 fps and JPEG quality 80. The GStreamer pipeline drops old raw
frames before multithreaded scaling and conversion, then encodes the 960×696 source as 640×464 JPEG.
The capture worker reads complete JPEGs and publishes them directly to DDS. Capture retries
after one second if the stream fails. Set `camera_rgb.max_width` to limit output width.
Onboard deployments can override `camera_rgb.isp_fps` and `camera_rgb.isp_jpeg_quality` via
`Q1_CAMERA_ISP_FPS` and `Q1_CAMERA_ISP_JPEG_QUALITY`. DDS uses `BEST_EFFORT` with publisher depth one.

## Tests

The unit tests for the microphone and RGB camera run without ROS or hardware. Run the full
unit suite from the repository root on Linux:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest primebot/q1/tests --ignore=primebot/q1/tests/test_battery.py
```

Two tests run inside the driver image, against local publishers on isolated domains and
never the robot: `test_battery.py` (a BMS publisher on domains 87/88, through the link
process) and `test_dds_link.py` (a fake Q1 controller on domain 93 with the SDK services and
`McCommonState` playback states: a gesture completing, a routine interrupted by
`stop_motion`, a basic posture settling):

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 /work/primebot/q1/tests/test_battery.py &&
    Q1_RUN_DDS_TESTS=1 /usr/bin/python3 /work/primebot/q1/tests/test_dds_link.py'
```
