# ROKAE Helios-2.1 Depth Camera

Drop `camera_depth` on the canvas and choose **Head** or **Chest** in the instance settings.
Each instance publishes one camera; add two instances to see both.

| Camera | Topic | Format |
| --- | --- | --- |
| Head | `/rokae_helios/camera/depth/visual_depth` | `image/depth-zlib` |
| Chest | `/rokae_helios/camera/chest/depth/visual_depth` | `image/depth-zlib` |

Both Gemini 335Lg cameras run at 640x480, 30 Hz. The driver publishes zlib-compressed
little-endian 16UC1 millimetres; 0 means no valid depth. Each camera keeps its own optical
frame and intrinsics; `info` leaves the intrinsics empty when the SDK does not report them.

Capture starts when the card starts and the camera is released when it stops. A position
saved while running takes effect on the next start. One camera serves one instance at a time.

## Host setup

The cameras are captured on the robot host, not in the container: the container's device
allowlist admits only the colour nodes. Two systemd services, one per camera, own the cameras
and serve frames on Unix sockets that the container mounts read-only. They only capture
while the driver is connected.

Once per robot: install Orbbec SDK 2.9.3 and the system Python 3 NumPy, read the head and
chest serial numbers in OrbbecViewer, then close the Viewer. Set `IMAGE` to the driver image,
`SDK_DIR` to the SDK directory and `CAPTURE_USER` to a non-root user that can open the
cameras.

```bash
sudo docker pull "$IMAGE"
setup=$(mktemp)
sudo docker run --rm --entrypoint cat "$IMAGE" /deploy/setup-host-depth.sh > "$setup"
sudo bash "$setup" "$IMAGE" "$SDK_DIR" "$HEAD_SERIAL" "$CHEST_SERIAL" "$CAPTURE_USER"
rm -f -- "$setup"
```

The script installs the host capture modules from that image, so **rerun it after upgrading
the driver image**. Serial numbers stay in `/etc/phanthy-motus/helios-depth/`. Check the
services with
`systemctl status motus-helios-depth-driver@head.service motus-helios-depth-driver@chest.service`.

The container joins the `video` group to reach the sockets, GID `44` by default on Jetson.
Set `HELIOS_DEPTH_SOCKET_GID` when the host uses another GID:

```bash
curl -fsSL https://motus.phanthy.com/run-pr-image.sh |
  sudo env HELIOS_DEPTH_SOCKET_GID="$(getent group video | cut -d: -f3)" bash -s -- "$IMAGE"
```

## Tests

```bash
python -m pytest -q tests/test_helios_depth.py
python scripts/check_service_yml.py rokae/helios
```
