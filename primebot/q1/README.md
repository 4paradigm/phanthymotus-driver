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
when the driver receives each frame. This is a single-instance card. `start` schedules capture,
`stop` releases the capture device, and `info.available` indicates when frames are flowing.
`info` also reports the dimensions, target frame rate and total published frames.
Set `camera_rgb.autostart: false` to start manually.

For a single-board deployment, set `Q1_CAMERA_ISP_DEVICE` in the Compose project `.env` to the robot's V4L2 node
for `rkisp_selfpath`. Check `/sys/class/video4linux/videoN/name` and `dev` for the selected
node's name and device number before deployment. The [Compose service](deploy/service.yml)
grants read/write access to exactly that character device as `/dev/q1-camera`. Privileged mode
is disabled. The driver verifies the mapped device's kernel name before opening it. Set
`Q1_CAMERA_ISP_TCP=` and leave `Q1_CAMERA_ISP_DEVICE` empty to explicitly enable battery-only operation.

For a separate Orin running Core, run [the camera relay](deploy/camera-relay.yml) on the Q1.
Set `Q1_CAMERA_RELAY_IMAGE`, `Q1_CAMERA_ISP_DEVICE`, `Q1_CAMERA_ISP_TCP` (Q1 wired IPv4
address and port), and `Q1_CAMERA_RELAY_PEER` (Orin wired IPv4 address) in the relay Compose
environment. The standard Orin image automatically uses the relay at `10.1.1.100:15749` when its
route to the Q1 selects the wired source address `10.1.1.99`. Leave `Q1_CAMERA_ISP_DEVICE` empty
on Orin. For a different wired setup, set `Q1_CAMERA_ISP_TCP` to the relay address and port.
An explicit local device takes precedence over automatic relay selection. The relay captures
while the driver is connected.
The Orin driver publishes JPEG to its local DDS bus. To override the frame rate, set the same
`Q1_CAMERA_ISP_FPS` on both boards. Set `Q1_CAMERA_ISP_JPEG_QUALITY` on the Q1 relay.

Onboard capture defaults to 15 fps and JPEG quality 80. The GStreamer pipeline drops old raw
frames before multithreaded scaling and conversion, then encodes the 960×696 source as 640×464 JPEG.
The capture worker reads complete JPEGs and publishes them directly to DDS. Capture retries
after one second if the stream fails. Set `camera_rgb.max_width` to limit output width.
Onboard deployments can override `camera_rgb.isp_fps` and `camera_rgb.isp_jpeg_quality` via
`Q1_CAMERA_ISP_FPS` and `Q1_CAMERA_ISP_JPEG_QUALITY`. DDS uses `BEST_EFFORT` with publisher depth one.

## Deployment

Deploy from the web console, which merges [the service fragment](deploy/service.yml) into the
host's Compose file. The driver uses host networking: the BMS reader runs in its own process on
DDS domain 0 with the vendor Fast DDS profile and reaches the robot network directly, while the
card publishes on domain 42 through the host's loopback profile. Core reaches the driver at
`http://localhost:15748/mcp`.

The build downloads PrimeBot SDK v1.1.8.0 (commit `618d995d4362f981ab5945624f8be9343c2cb68b`)
from the project COS bucket and verifies its SHA-256. `Q1_SDK_URL` can point to another copy of
the same ZIP. The build stage compiles `aimdk_msgs`. The runtime image receives the installed
interfaces and includes GStreamer for onboard capture.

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
