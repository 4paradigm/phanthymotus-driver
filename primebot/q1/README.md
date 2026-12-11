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

## Walking state and odometry

Add **PrimeBot Q1 Explorer Bundle → loco_state** to see base pose, body-frame twist,
and the latest walking mode, switch readiness, movement, fall and lift flags.
The display stream is `/primebot_q1/loco/state` (`data/json`). The standard
`motus.odom/1` stream is `/primebot_q1/state/odom` (`state/odom`) and carries native
`odom → base_link` measurements. The two sources are checked independently for
freshness and the card publishes at up to 10 Hz. Replace any saved `odom` card
with `loco_state` and reconnect its display stream.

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

## Locomotion

The canvas exposes two locomotion actuators. Both use the Q1 base and return an `action_id` on acceptance. Agent Core receives the terminal result through ACP. Agent-dispatched actions that need the same base wait for completion.

| Card | Action | Input and result |
|---|---|---|
| `loco` | `move` | Body-frame `vx`, `vy` (m/s), `vyaw` (°/s) and `duration` (0.1–5 s). After translation with zero yaw rate, the result includes commanded displacement and, when odometry is available, measured displacement and per-axis error. |
| `loco_relative_move` | `move_distance` | `x_m` forward, `y_m` left, relative to the starting pose. Negative values move backward or right. Both axes can be set for diagonal travel while holding the starting heading. Straight forward travel (`x_m > 0`, `y_m = 0`) supports 0.30–1.00 m. Other translation targets support 0.10–1.00 m. |
| `loco_relative_move` | `rotate` | Signed in-place `angle_deg` (positive left, absolute range 5–180°). |

Closed-loop translation reports per-axis error and Euclidean endpoint error (`position_error_m`). Both translation cards also report the first braking zero and the distance traveled before standstill when fresh odometry is available. For pure forward and backward targets, the closed-loop card uses recent stopping distances from the same direction to decide when to brake. Rotation reports signed angular error and the optional torso IMU comparison. See the [motion limits and field procedure](移动控制验证事项.md).

### Check or stop a move from the canvas

While a motion is running, select `status` or `stop_move` on either Q1 locomotion card and click **Execute**. Both cards control the same base. The canvas calls the local driver directly through `POST /api/mcp/{mcp_id}/call`, so these controls are available while Agent Core is waiting for the original motion. Use the ID of the registered **PrimeBot Q1 Explorer Bundle** for `{mcp_id}`.

| Control | JSON request body | Expected result during motion |
|---|---|---|
| Read status | `{"tool":"loco","arguments":{"action":"status"}}` | `busy: true` and the current motion phase |
| Request a stop | `{"tool":"loco_relative_move","arguments":{"action":"stop_move"}}` | `state: "stopping"`, followed by a terminal result |

After a successful stop, the originating card reports `cancelled` to Core using the original `action_id`. The card status becomes `stopped`. An ordinary agent-issued actuator call on the occupied base goes through the ACP barrier; use the canvas control above for an immediate operator stop.

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. One process, `vendor_link.py`, joins the Q1's domain 0 with the SDK
profile for battery, walking state, and commands from the preset and locomotion cards. The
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

## Speaker

Connect the `audio/pcm-16k` output of `remote_mic`, `remote_audio` or `tts` to the
`speaker` actuator. It receives ROS 2 `audio_msgs/msg/AudioChunk` messages and
converts 16 kHz mono S16LE PCM to the 48 kHz mono S16LE format used for playback.

- `start` subscribes to the canvas-provided `input_topic`. `stop` unsubscribes,
  discards queued audio and closes the playback connection.
- `get_volume` reads the current output volume. `set_volume` takes an integer
  from 0 to 100.
- `info` reports the input topic, sample counts, dropped samples and playback
  errors. With Pulse it also reports the negotiated buffer duration.

For live input on `/remote_control/mic`, the driver uses DDS depth 2, queues up
to one legacy browser burst (eight 32 ms blocks). Frames in a burst keep their playback order, and frames more than 80 ms late for their scheduled time are dropped. With Pulse it
opens the stream before subscribing and writes as space becomes available. File
and TTS streams retain paced playback.

Onboard, the default backend sends PCM to the vendor TCP endpoint at `127.0.0.1:6001`
and uses the SDK volume services. On an external Jetson Orin connected via the wired
Ethernet link (`Q1_ROBOT_IP`), the driver automatically targets `<Q1_ROBOT_IP>:6001`
over that wired interface; set `Q1_SPEAKER_HOST` in the Compose environment or
`speaker.host` in `config.yaml` to override the playback address explicitly.
[PrimeBot SDK audio interfaces](https://github.com/PrimebotTech/primebot-q1-sdk/blob/618d995d4362f981ab5945624f8be9343c2cb68b/docs/zh/接口说明.md)

For board-local Pulse/PipeWire playback, run `pactl list short sinks` as the
board's audio user to identify the speaker. Apply the optional
[Pulse override](deploy/compose.pulse.yaml) to the host's existing Compose
project. Set `Q1_PULSE_DIR` to the directory containing the audio user's
`native` socket and `Q1_PULSE_PLAYBACK_SINK` to the selected sink name.
The override mounts the socket directory and sets `PULSE_SERVER` for the Q1
service. The container needs permission to connect to that socket.
Board-local playback uses `libpulse0` and volume control uses `pactl` from
`pulseaudio-utils`.

## Tests

The unit tests for the posture state machine, microphone capture and speaker buffering
need no ROS and run anywhere, from the repository root:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest primebot/q1/tests --ignore=primebot/q1/tests/test_battery.py
```

The DDS integration tests run inside the driver image against local publishers on isolated
domains and never the robot: `test_battery.py` (domains 87/88), `test_dds_link.py` (domain 93),
and `test_speaker.py` (MCP, `AudioChunk` playback and volume services on domains 87/88):

```bash
docker run --rm --network none --platform linux/arm64 \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 /work/primebot/q1/tests/test_battery.py &&
    Q1_RUN_DDS_TESTS=1 /usr/bin/python3 /work/primebot/q1/tests/test_dds_link.py &&
    /usr/bin/python3 -B -m unittest /work/primebot/q1/tests/test_speaker.py'
```
