# ROKAE Helios-2.1 Depth Camera

Drop `camera_depth` on the canvas and choose **Head** or **Chest** in the instance settings.
Each instance publishes one camera; add two instances to see both.

| Camera | Topic | Format |
| --- | --- | --- |
| Head | `/rokae_helios/camera/depth/visual_depth` | `image/depth-zlib` |
| Chest | `/rokae_helios/camera/chest/depth/visual_depth` | `image/depth-zlib` |

Both Gemini 335Lg cameras run at 640x480, 30 Hz. The driver targets 13 fps per camera by
default and skips excess frames before compression. Each published frame contains
zlib-compressed little-endian 16UC1 millimetres at 640x480. Zero means no valid depth.
Compression uses libdeflate level 4 to reduce per-frame encode time when both streams run.
The payload can be decoded with standard zlib. DDS uses best-effort delivery with a one-frame history.
Each camera keeps its own optical frame and intrinsics. `info` leaves the intrinsics empty
when the SDK does not report them.

Capture starts when the card starts and the camera is released when it stops. A successful
`start` returns `state: running` as soon as the capture worker starts. Use `info` to check
frame availability and stream health. A position saved while running takes effect on the
next start. One camera serves one instance at a time.

## Deployment

The Helios driver image contains Orbbec SDK 2.9.3 and captures depth in the driver
container. In `config.yaml`, `depth_cameras` maps Head to GMSL2 link `gmsl2-0` and
Chest to `gmsl2-2`.
`depth_publish_fps` in `config.yaml` controls the per-camera publication rate
(integer from 1 to 30). Include this setting in any replacement configuration.
The camera capture mode remains 30 Hz.

The standard service uses read-only `/dev` and `/run/udev` mounts. The cgroup admits
the two Gemini depth, metadata and subdevice triplets: head 81:41/42/43 and
chest 81:29/30/31. The existing RGB and Tegra capture-channel rules also apply.
Keep the V4L2 allowlist restricted to these required minors and privileged mode disabled.

## Tests

```bash
python -m pytest -q tests/test_helios_depth.py
python scripts/check_service_yml.py rokae/helios
```
