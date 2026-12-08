# PrimeBot Q1 Explorer Bundle

Jetson 板外接入与原版 Core 实时骨架说明见 [JETSON.md](JETSON.md)。新入口恢复仅运动学的 `model` 资源，不含实体 mesh，也不修改前端。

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

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. The driver uses host networking: the BMS reader runs in its own process on
DDS domain 0 with the vendor Fast DDS profile and reaches the robot network directly, while the
card publishes on domain 42 through the host's loopback profile. Core reaches the driver at
`http://localhost:15748/mcp`.

The image builds the `aimdk_msgs` package of the official PrimeBot SDK v1.1.8.0 (commit
`618d995d4362f981ab5945624f8be9343c2cb68b`), downloaded from the
[PrimeBot developer site](https://dev.primebot.com/download) and checked against its SHA-256.
Build argument `Q1_SDK_URL` points to a mirror of the same ZIP.

To check the raw BMS message on a host connected to the Q1 with the vendor workspace sourced:

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

See the [SDK quick start](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md)
and [interface reference](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md).

## Tests

`tests/test_battery.py` runs inside the driver image with a local BMS publisher on isolated
domains 87 and 88; it needs no robot. From the repository root:

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 /work/primebot/q1/tests/test_battery.py'
```

## joints card

Read-only 22-joint skeleton stream. The `model` resource serves only kinematics from an operator-installed local URDF; visual meshes are stripped. No vendor model is distributed in Git or the image.

- `joints` publishes `sensor/skeleton` at 20 Hz on `/primebot_q1/state/joints`. Joints are matched by name; `idx` is the position in the full kinematic joint list (fixed joints included, e.g. `right_shoulder_pitch_joint` = 19).
- Each frame carries `q` (rad), `dq`, `tau`, coil/motor temperature, source stamp, `source_age_s`, transport and `waiting/live/stale/error`. A frame is `live` only when the received sample and the vendor header stamp are both fresh (stamp ≤ 1.5 s old); zero/invalid stamps and republished old frames are rejected with joints withheld.
- Body attitude: the card reads the raw IMU itself and attaches a normalized wxyz quaternion, so no extra IMU card or canvas wiring is needed.

### Dual transport

Official high-level control publishes joint/IMU on iceoryx; low-level development mode publishes the same data on ROS 2. Both are listened to and the freshest source whose vendor stamp is fresh wins; a source repeating an old stamp is ignored while a healthy source exists. A failed iceoryx reader is retried every 30 s. `Q1_JOINT_TRANSPORT=iceoryx|ros2` forces one path for debugging.

### Runtime and build

The container needs host network/IPC/PID, uid/gid 1000 (created in the image because iceoryx resolves it), a shared `/tmp` for the RouDi socket, and the read-only model directory `/opt/phanthy-motus/models/q1`. The image builds the pinned iceoryx runtime (`v2.95.4`, commit `c616c3bd`; archive fetched from codeload and verified by SHA-256) plus the read-only subscriber, and compiles `aimdk_msgs` from the project COS SDK archive (SHA-256 checked). Compilers, headers and source trees stay in the builder stage; the runtime keeps only the four iceoryx libraries the reader resolves (binding_c, posh, hoofs, platform) and the message install; cmake files and RouDi/gateway/introspection variants are removed.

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

This branch integrates the joints work from #687 and expression work from #688 for joint acceptance. The default entry registers the existing battery plugin once, then joints (with its model resource) and expression. `battery.py` remains identical to upstream main. The model resource is a supporting dependency for rendering joints, not a separate acceptance claim; no URDF or mesh is bundled.

`expression` uses a spawned, long-lived `aimdk_msgs/srv/PlayEmotion` client. `play` selects an installed emotion; `reset` requests calm. A synchronous `accepted` response only confirms service admission. No animation-finished event or `x-completion` is advertised. Override `Q1_EXPRESSION_SERVICE` only when a compatible vendor gateway is available.

The Dockerfile reuses the same generated vendor message workspace for both cards. `HOME=/tmp` and `ROS_LOG_DIR=/tmp/q1-ros-log` keep ROS logging writable for deployment UID 1000, whose image account has no home directory. The canonical Core DDS bind mount remains fixed; a separate robot profile is configured via `Q1_FASTDDS_PROFILE`.

The integrated image has not been deployed or accepted. Building this branch does not update any running robot container.

The pinned `ros-base` digest (`sha256:82d45949...`) is exactly what `ros-base:latest` resolved to when this branch was prepared (verified against the registry manifest), so pinning changes reproducibility, not the base revision or image size.

### Integrated image size

Measured from the registry manifest for `release.261208.d05a922` (the build of this branch): the sum of compressed layer sizes is 264,048,960 bytes (~252 MiB); config digest `sha256:fbeb3cbaef62b57929615984789afdece694b3f57ae9412f6a7604f33e93c077`. This is the transfer size. The uncompressed `docker image inspect` size should be recorded on a reachable board; the earlier joints/expression numbers above remain the uncompressed reference points. Reproduce with:

```bash
TOKEN=$(curl -s 'https://bj-warehouse.tencentcloudcr.com/service/token?service=harbor-registry&scope=repository:phanthy-motus/drivers/primebot/q1:pull' | python3 -c 'import sys,json;print(json.load(sys.stdin)["token"])')
curl -s -H "Authorization: Bearer $TOKEN" -H 'Accept: application/vnd.docker.distribution.manifest.v2+json' \
  https://bj-warehouse.tencentcloudcr.com/v2/phanthy-motus/drivers/primebot/q1/manifests/release.261208.d05a922 \
  | python3 -c 'import sys,json;d=json.load(sys.stdin);print(sum(l["size"] for l in d["layers"]))'
```
