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

## Head RGB camera

`camera_rgb` publishes JPEG frames on `/primebot_q1/camera_rgb` as `image/jpeg`
(`sensor_msgs/msg/CompressedImage`). Open the card's data stream to preview, or connect the output
to another card. The optical frame is `primebot_q1_head_camera_optical`, and timestamps record
when the driver receives each frame. The single camera starts with the driver by default.
`start` and `stop` control capture and publishing, and `info` reports state, dimensions, target
frame rate, published frames and drops. Set `camera_rgb.autostart: false` to start manually.

The default RTSP input is `rtsp://<Q1 host>:2554/live_head_monocular_centra` and publishes at up
to 10 fps. Set `Q1_CAMERA_HOST` in the host's Compose `.env` when the Q1 is on a separate host.

For onboard deployment, set `Q1_CAMERA_ISP_DEVICE` in the same `.env` to the robot's V4L2 node
for `rkisp_selfpath`. Compose maps that single device read/write to `/dev/q1-camera`, with
privileged mode disabled. The driver checks the device identity before capture. With no ISP node
configured, the container uses RTSP and has no additional V4L2 device access.

Onboard capture defaults to 15 fps. It drops old raw frames before JPEG encoding and scales the
960×696 source to 640×464. Both modes use `camera_rgb.max_width` to limit output width. The board's
target frame rate and JPEG quality can be set through `Q1_CAMERA_ISP_FPS` and
`Q1_CAMERA_ISP_JPEG_QUALITY`. DDS uses `BEST_EFFORT` with a publisher depth of one.

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. The driver uses host networking: the BMS reader runs in its own process on
DDS domain 0 with the vendor Fast DDS profile and reaches the robot network directly, while the
card publishes on domain 42 through the host's loopback profile. Core reaches the driver at
`http://localhost:15748/mcp`.

The build downloads PrimeBot SDK v1.1.8.0 (commit `618d995d4362f981ab5945624f8be9343c2cb68b`)
from the project COS bucket and verifies its SHA-256. `Q1_SDK_URL` can point to another copy of
the same ZIP. The build stage compiles `aimdk_msgs`. The runtime image receives the installed
interfaces and includes FFmpeg for RTSP and GStreamer for onboard capture.

To check the raw BMS message on a host connected to the Q1 with the vendor workspace sourced:

```bash
timeout 5 ros2 topic echo /aima/hal/bms/state --once
```

See the [SDK quick start](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/SDK快速入门与集成指南.md)
and [interface reference](https://github.com/PrimebotTech/primebot-q1-sdk/blob/main/docs/zh/接口说明.md).

## Tests

Run the camera tests without a robot with
`PYTHONPATH=. python -m pytest primebot/q1/tests/test_camera_rgb.py` from the repository root.

`tests/test_battery.py` runs inside the driver image with a local BMS publisher on isolated
domains 87 and 88; it needs no robot. From the repository root:

```bash
docker run --rm --network none \
  -v "$PWD/primebot/q1/tests:/work/primebot/q1/tests:ro" \
  <driver image> bash -ec 'source /opt/ros/humble/setup.bash && source /q1_ws/install/setup.bash &&
    /usr/bin/python3 /work/primebot/q1/tests/test_battery.py'
```
