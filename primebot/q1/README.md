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

## Action recording

Add **Actuator → action_recording** to the canvas. With the robot standing steadily,
choose **start_recording**, guide its upper body by hand, then choose
**finish_and_save_recording**. The Q1 firmware saves the recording in the same library
used by the manufacturer's app.

Open **action_recording** settings in the Core sidebar and click **检测** to
refresh **回放动作** from this robot. Select a recording, save the settings and
choose **play_recording** on the canvas. Use
**stop_playback** to request a stop. **list_recordings** also returns the library
through MCP. A successful write means the manufacturer accepted the request.
The card does not receive a completion event tied to that individual playback.
After observing a natural end, **confirm_session_ended** clears the card's local
session so you can choose another action. This command sends nothing to the robot.

The driver calls `RecordMotion`, `GetCustomMotionList` and `PlayCustomMotion` on
the vendor DDS domain. The list includes upper-body teaching resources from the
device; recordings and credentials stay on the robot. A fresh library can be empty.
Core starts the card without sending a record or play command.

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

The image also builds the App task and catalog definitions under
`recording_interfaces/` and the motion-state definitions under `motion_msgs/`.
The App request layouts match the Q1 firmware's `interface` package, including
the `TokenCommon` field. The driver uses the Q1 `mc` package layout for its
read-only motion-state checks. Compatible firmware must expose these interfaces.
The catalog is read through DDS and requires no host recordings directory mount.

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
