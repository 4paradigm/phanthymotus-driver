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

Add **PrimeBot Q1 Explorer Bundle → loco_state** on the canvas. The card reads
native `/odom` and `/aima/mc/common/state` on the robot DDS domain.

| Output topic | Format | Contents |
| --- | --- | --- |
| `/primebot_q1/loco/state` | `data/json` | Base pose, body-frame velocity, roll/pitch/yaw in degrees, walking mode, and motion flags |
| `/primebot_q1/state/odom` | `state/odom` | `motus.odom/1` base pose and body-frame twist |

Both outputs target 10 Hz. `info` reports freshness separately for odometry
and walking state. `stop` and `start` pause and resume both outputs. On a
canvas saved with the trial `odom` card, add `loco_state` in its place and
switch display subscriptions to `/primebot_q1/loco/state`. See the
[field measurements](里程计验证事项.md).

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. The driver uses host networking. A shared reader process
collects battery, odometry, and walking state on DDS domain 0 using the vendor
Fast DDS profile. The cards publish on domain 42 through the host's loopback
profile. Core reaches the driver at
`http://localhost:15748/mcp`.

The image builds the `aimdk_msgs` package of the official PrimeBot SDK v1.1.8.0 (commit
`618d995d4362f981ab5945624f8be9343c2cb68b`) from the [PrimeBot developer site](https://dev.primebot.com/download).
`Q1_SDK_URL` defaults to the project's COS mirror of the SDK ZIP. The build verifies
the archive's SHA-256 before generating the ROS interfaces.

To check the raw BMS message on a host connected to the Q1 with the vendor workspace sourced:

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

See the [SDK quick start](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md)
and [interface reference](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md).

## Tests

The tests run inside the driver image with local publishers on isolated DDS domains.
They cover the battery card, both walking-state outputs, and recovery after the
shared reader exits. From the repository root:

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 -m unittest discover -s /work/primebot/q1/tests -v'
```
