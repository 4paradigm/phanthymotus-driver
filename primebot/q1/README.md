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

## Head touch

Drag the `touch` sensor from the Q1 driver group. The monitor displays two JSON outputs.

| Topic | Data |
| --- | --- |
| `/primebot_q1/touch/raw` | Each original head single-click report from the SDK, with the vendor sensor ID, event type, sequence and timestamp. |
| `/primebot_q1/touch` | One `touch_cycle` event and an incremented count per completed contact, when an independent physical contact-level source is configured. |

On a Q1 Explorer, a 150-second observation including two physical releases yielded seven single-click reports, six roughly five seconds apart, and no release event. The vendor touch interface reports no events while idle. [Vendor touch interface](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md)

`start` returns `state=running` and accepts new touch events. `stop` pauses both outputs and returns `state=idle`. With stock firmware and the default configuration, the raw stream forwards each vendor click while the card is running. Both lifecycle responses and `info` report `data.cycle.state=unavailable` and explain the missing release input in `data.cycle.reason`. The same reason is available at `data.reason` for existing clients. Inspect `data.raw` for the raw stream's state, count and last event.

To enable release counting, set `ros.head_contact_topic` to a verified single-publisher, reliable `std_msgs/msg/Bool` topic on the vendor domain. It must report an initial released level and every contact transition in order. One low–high–low sequence counts once. A held touch, repeated high levels, or silence cannot complete a cycle. `data.published_count` and `data.last_event` describe completed cycles. Physical contact counting awaits a vendor or independent release signal on the robot.

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. The driver uses host networking: the BMS reader runs in its own process on
DDS domain 0 with the vendor Fast DDS profile and reaches the robot network directly, while the
card publishes on domain 42 through the host's loopback profile. Core reaches the driver at
`http://localhost:15748/mcp`.

The image builds the `aimdk_msgs` package of the official PrimeBot SDK v1.1.8.0 (commit
`618d995d4362f981ab5945624f8be9343c2cb68b`), downloaded from the
[PrimeBot developer site](https://dev.primebot.com/download) and checked against its SHA-256.
Build argument `Q1_SDK_URL` points to the COS mirror of the same ZIP.

Both stages use the pinned team ARM64 `ros-base` image. It provides `curl` for
the SDK download, `python3-colcon-common-extensions` and
`ros-humble-rosidl-default-generators` for interface generation, and
`ros-humble-nav-msgs` and `ros-humble-sensor-msgs` for the SDK's message
dependencies. At runtime, `python3-yaml` loads the driver configuration and
`ros-humble-rmw-fastrtps-cpp` transports the messages. The Q1 build installs
zero additional apt packages. The runtime copies the SDK install tree from the
builder with the generated Python messages, type-support libraries and vendor
DDS profile. The SDK source tree, build logs, headers and CMake exports stay
out of the runtime image.

On Docker Desktop, after unpacking the ARM64 images, `docker image inspect
--platform linux/arm64` reported a size of 1,112,737,647 bytes for the pinned
base, 1,129,434,536 bytes for the previous touch image
(`release.261203.3df794c`), and 1,122,485,358 bytes for the revised image.
That is 6,949,178 bytes smaller than the previous build on the same engine.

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
