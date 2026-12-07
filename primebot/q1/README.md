# PrimeBot Q1 Explorer Bundle

Jetson 板外独立 expression 部署准备见 [JETSON.md](JETSON.md)。当前仅完成离线代码与配置，等待现场网络及 SDK 验证。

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

## expression card

Read-only for motion: it drives the face display through the vendor `PlayEmotion` service.

- `info` queries service readiness and lists the 33 SDK emotions without changing the screen.
- `play` plays one selected emotion once (priority 0); `reset` plays "平静" (calm) once, not a hardware reset.
- Calls are synchronous. The reply reports request admission (`accepted` requires `code=0`, `status=1`) and deliberately does not claim the animation finished. The vendor exposes no animation-complete event, so the card does **not** declare `x-completion` and does not post an ACP terminal event.
- Canvas lifecycle `start` reports `ready` and never plays; `stop` never clears the screen.

A long-lived worker holds one DDS participant and one PlayEmotion client, so service discovery happens once in the background. Before this change a fresh participant needed ~9 s to match the service, which exceeded the click budget and always timed out.

### Build

Two-stage image: the builder compiles `aimdk_msgs` from the project COS SDK archive (SHA-256 checked), the runtime keeps only the generated install and runtime ROS packages. The pinned base image digest is set in the Dockerfile.

### Verification

11 local contract tests pass (10 expression + 1 Jetson). On a Q1 after warm-up: `info` 0.05 s `ready` and `play 平静` returns `accepted` (code=0/status=1). Visual confirmation of the screen animation is still required.
