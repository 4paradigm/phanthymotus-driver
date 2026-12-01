# Helios odometry: vendor pose and body-frame velocity

Helios `loco_state` follows the two outputs of Tianyi's card of the same name. The display
topic `/{namespace}/loco/state` carries `position`, `rpy`, `velocity`, `yaw_speed`, the frame
names, availability and both receive times. The computation topic `/{namespace}/state/odom`
carries `motus.odom/1` as `std_msgs/String` JSON.

| Data | Source | Time and frame |
|---|---|---|
| x/y and yaw | VMR SDK `odometry.odom_state` | Vendor odometry frame, metres and radians. Driver receive time goes in `pose.stamp_ms`; the vendor `timestamp_ns` is kept separately. |
| vx/vy/wz | Chassis WebSocket `UiDatagram.current_state.speed` | Body frame, m/s and rad/s. Driver receive time goes in the top-level `stamp_ms`; the chassis source time is kept separately. |

Frames are `{namespace}/odom` → `{namespace}/chassis_planar`, without a leading slash. The
standard `pose` uses z=0 and a yaw quaternion for the planar model; the display stream reports
the unmeasured z, roll and pitch as null. `pose` is null while the SDK is disconnected. Stopping
the card on the canvas only changes its lifecycle state; the driver keeps observing.

The velocity side keeps `frame=body`, `provides=["vx","vy","wz"]` and
`twist=[vx,vy,null,null,null,wz]`. A measured zero and a missing axis stay distinct. Map
localisation fields on the WebSocket are not used for `pose`, so velocity works without the
SDK. Time alignment across the two sources is not validated.

## SDK runtime

The image carries only the Python adapter. The [service fragment](deploy/service.yml) mounts
the robot's VMR SDK and the Python interpreter that matches it, read-only. The SDK runs in a
child process on that interpreter; the ROS 2 driver keeps the image's Python.

| Compose variable | Default host directory | Required inside the container |
|---|---|---|
| `HELIOS_SDK_PYTHON_DIR` | `/home/admin/helios-dev/native-odom-runtime/sdk-python` | `/opt/sdk-python/bin/python3.12` |
| `HELIOS_VMR_SDK_DIR` | `/home/admin/helios-dev/native-odom-runtime/vmr-sdk` | `/opt/vmr-sdk/lib` |

Set these variables where Compose runs when the SDK is installed elsewhere. The SDK connects
to the chassis at `192.168.0.100:9003`, set by `odometry_sdk_host`/`odometry_sdk_port` in
`config.yaml`.

Without the SDK, `loco/state` reports `pose_state=sdk_unavailable` and the standard `pose` is
null, while velocity keeps publishing. With the SDK installed but no valid pose yet, it reports
`waiting`.

See [Tianyi loco_state](../../x-humanoid/tianyi2.0/loco_state.py) and the
[odometry format](../../README_dev.md#robot-odometry-motusodom1).
