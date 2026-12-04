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
They cover battery and walking-state publication, shared reader recovery, timed and
relative motion, direction-specific braking, and MCP acceptance and completion. From the repository root:

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 -m unittest discover -s /work/primebot/q1/tests -v'
```

## Locomotion

The canvas exposes two locomotion actuators. Both use the Q1 base and return an `action_id` on acceptance. Agent Core receives the terminal result through ACP. Agent-dispatched actions that need the same base wait for completion.

| Card | Action | Input and result |
|---|---|---|
| `loco` | `move` | Body-frame `vx`, `vy` (m/s), `vyaw` (°/s) and `duration` (0.1–5 s). After translation with zero yaw rate, the result includes commanded displacement and, when odometry is available, measured displacement and per-axis error. |
| `loco_relative_move` | `move_distance` | `x_m` forward, `y_m` left, relative to the starting pose. Negative values move backward or right. Both axes can be set for diagonal travel while holding the starting heading. Target length is 0.10–1.00 m. |
| `loco_relative_move` | `rotate` | Signed in-place `angle_deg` (positive left, absolute range 5–180°). |

Closed-loop translation reports per-axis error and Euclidean endpoint error (`position_error_m`). Both translation cards also report the first braking zero and the distance traveled before standstill when fresh odometry is available. For pure forward and backward targets, the closed-loop card uses recent stopping distances from the same direction to decide when to brake. Rotation reports signed angular error and the optional torso IMU comparison. See the [motion limits and field procedure](移动控制验证事项.md).

### Check or stop a move from the canvas

While a motion is running, select `status` or `stop_move` on either Q1 locomotion card and click **Execute**. Both cards control the same base. The canvas calls the local driver directly through `POST /api/mcp/{mcp_id}/call`, so these controls are available while Agent Core is waiting for the original motion. Use the ID of the registered **PrimeBot Q1 Explorer Bundle** for `{mcp_id}`.

| Control | JSON request body | Expected result during motion |
|---|---|---|
| Read status | `{"tool":"loco","arguments":{"action":"status"}}` | `busy: true` and the current motion phase |
| Request a stop | `{"tool":"loco_relative_move","arguments":{"action":"stop_move"}}` | `state: "stopping"`, followed by a terminal result |

After a successful stop, the originating card reports `cancelled` to Core using the original `action_id`. The card status becomes `stopped`. An ordinary agent-issued actuator call on the occupied base goes through the ACP barrier; use the canvas control above for an immediate operator stop.
