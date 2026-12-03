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

The Bot image includes the ARM64 VMR odometry client in `/opt/vmr-sdk/lib` and a dedicated
CPython 3.12.16 interpreter at `/opt/sdk-python/bin/python3.12`. The [Dockerfile](Dockerfile)
verifies both downloads against pinned SHA-256 digests. The odometry worker runs on this
interpreter while the ROS 2 driver runs on the system Python.
[VMR runtime release](https://github.com/Ls12325/phanthymotus-driver/releases/tag/helios-vmr-runtime-a3e880509086)
· [CPython runtime release](https://github.com/astral-sh/python-build-standalone/releases/tag/20261110)

Deploy the image using the Bot's **Try it** command. No SDK directory or Python installation is
required on the robot's host. The worker connects to the chassis at `192.168.0.100:9003` by
default. Set `odometry_sdk_host` and `odometry_sdk_port` in `config.yaml` if the chassis uses
another address.

In Core, `loco/state` reports `pose_state=online` when the worker receives valid x, y and yaw.
While waiting for a pose, it reports `waiting` and the standard `pose` is null. Velocity can
still arrive over the separate WebSocket.

See [Tianyi loco_state](../../x-humanoid/tianyi2.0/loco_state.py) and the
[odometry format](../../README_dev.md#robot-odometry-motusodom1).
