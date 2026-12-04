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

## Motion-control board temperatures

Add `mainboard` on the canvas and open its `/primebot_q1/mainboard` data stream. Every two
seconds the card samples six Linux thermal zones on the Q1's RK3576 motion-control board.
The `mainboard` object includes the sample time in Unix milliseconds (`stamp_ms`) and the
Celsius readings `soc_c`, `bigcore_c`, `little_core_c`, `ddr_c`, `npu_c`, and `gpu_c`.
The driver identifies zones by kernel name and checks for the RK3576 TSADC device.

The sample state is `live` when all zones are readable, `partial` when some are readable,
or `unavailable` when all are missing or the driver runs off-board without the RK3576
sensor. An unavailable reading is JSON `null`. Use `info` to see the latest sample and
`stop` or `start` to pause or resume publication.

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

The Dockerfile pins the ARM64 team `ros-base` image. Its package database already
contains curl (SDK download), colcon and rosidl generators (interface build),
nav_msgs and sensor_msgs (SDK message dependencies), PyYAML (driver config), and
the Fast DDS RMW (transport). Both stages use this base with zero additional apt
packages. A custom `ROS_BASE_IMAGE` must provide the same build and runtime tools.
The runtime copies the colcon install tree, including the Python messages, ROS type
support libraries and the vendor Fast DDS profile. SDK sources, build logs, headers
and CMake exports stay out of the runtime image.

To check the raw BMS message on a host connected to the Q1 with the vendor workspace sourced:

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

See the [SDK quick start](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md)
and [interface reference](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md).

## Tests

Run `python -m unittest discover -s primebot/q1/tests -p test_mainboard.py` from the
repository root to check thermal-zone mapping, sampling and lifecycle using a temporary
thermal tree.

`tests/test_battery.py` runs inside the driver image with a local BMS publisher on isolated
domains 87 and 88; it needs no robot. From the repository root:

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 /work/primebot/q1/tests/test_battery.py'
```
