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

## Walking state and odometry

The read-only `loco_state` card samples the native `/odom` and motion state on the robot DDS domain. The 10 Hz display stream `/primebot_q1/loco/state` includes body pose and walking mode. The standard `/primebot_q1/state/odom` output carries `motus.odom/1` base odometry. See the [field measurements](里程计验证事项.md).

## Locomotion

The canvas exposes two locomotion actuators. Both use the Q1 base and return an `action_id` on acceptance. Agent Core receives the terminal result through ACP. Agent-dispatched actions that need the same base wait for completion.

| Card | Action | Input and result |
|---|---|---|
| `loco` | `move` | Body-frame `vx`, `vy` (m/s), `vyaw` (°/s) and `duration` (0.1–5 s). After translation with zero yaw rate, the result includes commanded displacement and, when odometry is available, measured displacement and per-axis error. |
| `loco_relative_move` | `move_distance` | `x_m` forward, `y_m` left, relative to the starting pose. Negative values move backward or right. Both axes can be set for diagonal travel while holding the starting heading. Target length is 0.10–1.00 m. |
| `loco_relative_move` | `rotate` | Signed in-place `angle_deg` (positive left, absolute range 5–180°). |

Closed-loop translation reports per-axis error and Euclidean endpoint error (`position_error_m`). Rotation reports signed angular error and the optional torso IMU comparison. See the [motion limits and field procedure](移动控制验证事项.md).

### Check or stop a move from the canvas

While a motion is running, select `status` or `stop_move` on either Q1 locomotion card and click **Execute**. Both cards control the same base. The canvas calls the local driver directly through `POST /api/mcp/{mcp_id}/call`, so these controls are available while Agent Core is waiting for the original motion. Use the ID of the registered **PrimeBot Q1 Explorer Bundle** for `{mcp_id}`.

| Control | JSON request body | Expected result during motion |
|---|---|---|
| Read status | `{"tool":"loco","arguments":{"action":"status"}}` | `busy: true` and the current motion phase |
| Request a stop | `{"tool":"loco_relative_move","arguments":{"action":"stop_move"}}` | `state: "stopping"`, followed by a terminal result |

After a successful stop, the originating card reports `cancelled` to Core using the original `action_id`. The card status becomes `stopped`. An ordinary agent-issued actuator call on the occupied base goes through the ACP barrier; use the canvas control above for an immediate operator stop.
