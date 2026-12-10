# PrimeBot Q1 Explorer Bundle

Running the joints and expression cards from a separate Jetson, beside a stock Core, is
documented in [JETSON.md](JETSON.md).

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

## Tests

The unit tests, including the microphone capture and lifecycle tests, need no ROS and run
anywhere, from the repository root:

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

## joints card

Read-only 22-joint skeleton stream. The `model` resource serves only kinematics from an operator-installed local URDF; visual meshes are stripped. No vendor model is distributed in Git or the image.

- `joints` publishes `sensor/skeleton` at 20 Hz on `/primebot_q1/state/joints`. Joints are matched by name; `idx` is the position in the full kinematic joint list (fixed joints included, e.g. `right_shoulder_pitch_joint` = 19).
- Each frame carries `q` (rad), `dq`, `tau`, coil/motor temperature, source stamp, `source_age_s`, transport and `waiting/live/stale/error`. A frame is `live` only when the received sample and the vendor header stamp are both fresh (stamp ≤ 1.5 s old); zero/invalid stamps and republished old frames are rejected with joints withheld.
- Body attitude: the card reads the raw IMU itself and attaches a normalized wxyz quaternion, so no extra IMU card or canvas wiring is needed.

### Dual transport

Official high-level control publishes joint/IMU on iceoryx; low-level development mode publishes the same data on ROS 2. Both are listened to and the freshest source whose vendor stamp is fresh wins; a source repeating an old stamp is ignored while a healthy source exists. A failed iceoryx reader is retried every 30 s. `Q1_JOINT_TRANSPORT=iceoryx|ros2` forces one path for debugging. `Q1_JOINT_TOPIC` and `Q1_IMU_TOPIC` apply to both transports: the reader binary receives them on its command line, percent-encoded the way AimRT names an iceoryx channel.

### Runtime and build

The container needs host network/IPC/PID, uid/gid 1000 (created in the image because iceoryx resolves it), a shared `/tmp` for the RouDi socket, and the read-only model directory `/opt/phanthy-motus/models/q1`. The image builds the pinned iceoryx runtime (`v2.95.4`, commit `c616c3bd`; archive fetched from codeload and verified by SHA-256) plus the read-only subscriber, and compiles `aimdk_msgs` from the project COS SDK archive (SHA-256 checked). Compilers, headers and source trees stay in the builder stage; the runtime keeps only the four iceoryx libraries the reader resolves (binding_c, posh, hoofs, platform) and the message install; cmake files and RouDi/gateway/introspection variants are removed **in the builder stage**, before the artefacts are copied across — deleting them in a later layer would leave the bytes in the image and only add a whiteout.

### Image size

Measured on a Q1 (byte sizes from `docker image inspect`):

- pinned `ros-base`: 735,832,807 (~702 MiB)
- expression build without iceoryx: 746,918,145 (~712 MiB)
- this joints build: 750,361,357 (~716 MiB)

The joints-specific delta over the expression build is about 3.4 MB: the iceoryx runtime libraries, the reader binary and the extra runtime packages. The message workspace is shared with the battery/expression build. Compilers, headers and source trees stay in the builder stage.

### Verification

Offline tests cover joints, dual transport, deployment, reader startup, Jetson/skeleton and expression contracts. The pre-existing battery suite requires ROS/vendor messages. Prior Q1 on-device result: `state=live`, 22 joints, `transport=iceoryx`, IMU live, source age ~0.14 s. These are earlier individual-card results, not validation of this integrated image.

Not verified yet: the ROS 2 path under low-level development mode on this firmware; elbow-angle accuracy against the physical arm; full-mesh/overlay rendering (Core front-end change, not part of this driver).

## Integrated expression card

This branch integrates the joints work from #687 and expression work from #688 for joint acceptance. The default entry keeps the upstream battery, preset-posture and microphone plugins unchanged, then adds joints (with its model resource) and expression. Upstream `battery.py`, `mic.py`, `preset_postures.py`, `preset_robot.py`, `sdk_network.py`, `vendor_link.py` and their tests are not modified. The model resource is a supporting dependency for rendering joints, not a separate acceptance claim; no URDF or mesh is bundled.

`expression` uses a spawned, long-lived `aimdk_msgs/srv/PlayEmotion` client. Emotion names in the tool schema are English (`calm`, `happy`, `cute`, ...); only these names are accepted. `reset` requests calm. A synchronous `accepted` response only confirms service admission. No animation-finished event or `x-completion` is advertised. Override `Q1_EXPRESSION_SERVICE` only when a compatible vendor gateway is available.

The Dockerfile reuses the same generated vendor message workspace for all cards and keeps the upstream motion message additions. `HOME=/tmp` and `ROS_LOG_DIR=/tmp/q1-ros-log` keep ROS logging writable for deployment UID 1000, whose image account has no home directory. The canonical Core DDS bind mount remains fixed; a separate robot profile is configured via `Q1_FASTDDS_PROFILE`.

The integrated image has not been deployed or accepted. Building this branch does not update any running robot container.

The pinned `ros-base` digest (`sha256:82d45949...`) is exactly what `ros-base:latest` resolved to when this branch was prepared (verified against the registry manifest), so pinning changes reproducibility, not the base revision or image size.

### Integrated image size

Measured from the registry manifest for `release.261208.d05a922` (the build of this branch): the sum of compressed layer sizes is 264,048,960 bytes (~252 MiB); config digest `sha256:fbeb3cbaef62b57929615984789afdece694b3f57ae9412f6a7604f33e93c077`. This is the transfer size, and it was measured before the iceoryx prune moved into the builder stage, so the next build should be at or below it. The uncompressed `docker image inspect` size should be recorded on a reachable board; the earlier joints/expression numbers above remain the uncompressed reference points. Reproduce with:

```bash
TOKEN=$(curl -s 'https://bj-warehouse.tencentcloudcr.com/service/token?service=harbor-registry&scope=repository:phanthy-motus/drivers/primebot/q1:pull' | python3 -c 'import sys,json;print(json.load(sys.stdin)["token"])')
curl -s -H "Authorization: Bearer $TOKEN" -H 'Accept: application/vnd.docker.distribution.manifest.v2+json' \
  https://bj-warehouse.tencentcloudcr.com/v2/phanthy-motus/drivers/primebot/q1/manifests/release.261208.d05a922 \
  | python3 -c 'import sys,json;d=json.load(sys.stdin);print(sum(l["size"] for l in d["layers"]))'
```
