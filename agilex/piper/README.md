# PiPER arm control and monitoring

The canvas provides **Arm control** (`arm_control`), **Joints** (`joints`),
**On camera** (`piper_camera_live`) and **Depth camera** (`piper_camera_depth`).
The three sensors are read-only. They share the existing driver lifecycle and
keep monitoring when the control card stops. No Parameters or
`state/parameters` stream is published; **Get status** returns feedback, limits,
motor state, faults, capabilities and actual task outcomes.

| Action | Input and meaning |
| --- | --- |
| Move relative | `translation_mm=[dx,dy,dz]`, along the initial measured SDK end axes; pure translation while TCP is uncalibrated |
| Move to pose | Calibrated-only `pose_mm_deg=[x,y,z,roll,pitch,yaw]`, absolute base-frame tip target |
| Set joints | Six `joints_deg`, with absolute or relative degree mode |
| Reset | Configured `intent_control.reset_joints_deg`; otherwise the official six-zero target; joint trajectory, gripper unchanged |
| Set gripper | `set_gripper_opening`, `width_mm`, effective SDK/deployment bounds, normally 0–70 mm, default 20 mm adjusted to bounds |
| Read feedback | `read_feedback`, no inputs. Returns measured opening (mm), signed torque (N·m), enable state, fault code, timestamp and sample age (ms). Missing, stale or future-dated feedback returns `unavailable`. |
| Stop | Cancel current preparation/movement and attempt a measured hold; retain motor torque |
| Get status | Passive actual feedback and per-action task/completion-delivery records |

Absolute arrays permit `null` to retain a fresh measured component and require
at least one numeric target. Relative arrays require numbers; use 0 for no
increment. Zero relative requests complete without preparation or movement.
Default speed is 1%, permitted range 1–10%; relative Move is limited to a total
10 mm translation. Inputs may be native JSON arrays or JSON-array text.
Set position, Open gripper and Close gripper are removed; old requests return an
interface-refresh error. Preserved legacy saved poses are not used for Reset.

Move remains linear. Absolute tip Pose/rotation stay hidden and rejected until
the installed TCP is physically calibrated and verified. Candidate point-to-point
stays closed until device/firmware/source/configuration-bound acceptance passes.
See [UNIFIED_CONTROL.md](UNIFIED_CONTROL.md) and
[PATH_VALIDATION.md](PATH_VALIDATION.md) for the complete contract.

Every nonzero control request uses guarded stationary-teaching exit and measured
hold before target resolution. Freshness, faults, limits, mode, enabling,
cancellation and one-task-at-a-time checks apply throughout preparation and
execution. Target rejection does not automatically clear faults, retry or change
path. Move, Pose, Set joints and Reset wait at most **60 seconds** after target
submission for actual stable arrival. Low-speed large moves can still exceed this
limit. Reset is a trajectory, not firmware reset, zero calibration or error
clearing; its target and source appear in Get status. Physical return paths and
stopping latency require separate supervised acceptance.

## MoveIt 2 motion planner

The release enables `motion_planner` with the `bundled` backend. Physical motion is disabled
by default. Check `info` for bindings and blockers. One canvas action owns the full take-control workflow: a teaching arm exits holding
its measured pose, a standby arm enters CAN control, a disabled arm enables exactly where it
stands, and an enabled arm that rests marginally outside its soft limits (or carries a stuck
controller trajectory flag) is held up to 1.5 deg inside them — the only disclosed correction,
verified arrived and idle before planning. The planned motion itself then
runs through the guarded planning and execution pipeline below.
**Collision checks cover one stock PiPER and gripper only.** Other arms, tables and attachments are outside the model.

For a USB-direct deployment, the USB-port dropdown is discovered at runtime. Every candleLight adapter visible on the mapped
USB bus is opened **once** at driver startup by the process-wide USB keeper (`usb_keeper.py`)
and its receiver is held for the process lifetime — one MODE_START per enumeration, zero
transmissions, and card handovers adopt the held handle instead of closing it. Arms therefore
keep streaming from the moment they power up while the driver runs, which is what makes the
dropdown list exactly the ports with a powered, cabled arm and keeps decisioncore calls working
without any manual recovery. Failed or stale receivers are surfaced in `info` (`usb_errors`,
`usb_keeper` health) and retried with a backoff. Never cycle opens on these adapters: their
firmware can hang in its USB interrupt on rapid MODE transitions (the host then cannot even
enumerate the device until it loses power), and dropping the bus's only ACK receiver leaves
arms in bus-off. Arm control and Joints may stay bound to a fixed serial (`PIPER_USB_CAN_SERIAL`)
or a SocketCAN interface (`PIPER_CAN_INTERFACE`); the planner picks its own adapter per action.

- Choose a responding USB port on Run or Reset. The saved value binds both topology and serial.
  An unplugged arm disappears from the dropdown within the probe interval; after reconnection
  verify wiring and refresh tools.
- Run accepts absolute XYZ in metres in `base_link`, RPY in degrees for `link6`, and speed.
  Reset targets six zero joint angles. Both reject paths exceeding
  `motion_planner.max_path_radius_deg` per joint from the start (repo default 12°, this
  deployment 60°). Long paths are also refused — before any command — when the current speed
  cannot finish them inside the execution budget, so raise the speed percentage for far targets.
- On first use the driver starts `move_group` with measured joints and gripper width. The controller
  must be idle before planning and execution. SDK interpolation uses 0.5–5°/s and 1–10% SDK speed.
  Segment times are lower bounds. MoveIt velocities and accelerations are ignored.
  A commanded endpoint requires fresh idle feedback within 0.5° for 0.5 seconds.
- Use Stop trajectory to cancel. Wait for the terminal result before starting another motion.

For a calibrated external stack, set `motion_planner.backend` to `external` in the YAML selected by
`CONFIG_PATH`. Configure `enabled`, `action_name`, `base_frame` and per-side `groups`, `end_effector_links`
and `joint_names`. Legacy configurations without a backend also use external execution.
An RPC timeout cannot confirm a stop. If acceptance or termination is unknown, all arm commands
remain blocked. Verify the external controller has stopped before restarting the driver.

## Three-view live video on ALOHA

Set `enabled` to `true` under `three_view` in the PiPER driver configuration
to expose **Three-View Live** (`piper_three_view`). The card relays three
existing `sensor_msgs/CompressedImage` JPEG streams; `three_view.sources` names
them per view (`front`, `left`, `right`), and the defaults are the ALOHA camera
bridge's `/aloha_lab/camera/{front,left,right}/jpeg`. Keep JPEG forwarding
enabled on all three source cameras.

The monitor shows `front_live`, `left_wrist_live`, and `right_wrist_live`
as soon as the driver receives frames. The three feeds use the standard
`image/jpeg` format for continuous ROS compressed images and stay live when
the canvas project is stopped. Frames older than 2 s, stamped more than 0.1 s
in the future, or not a complete JPEG are dropped; `info` reports per view how
many frames were relayed and dropped by reason, so a source on a different
clock shows up there instead of as a silently empty feed.

## Monitoring and ACP

Joints publishes the official PiPER chain at 10 Hz, with measured radians and
stale-feedback freezing. `model` returns `{"urdf":"..."}`. Finger translation is
not animated by the current Core; real opening width is available in Get status.
On camera publishes the existing JPEG topic when its configured live stream and
camera permission are enabled. Optional photo capture/import remains available.
Depth camera publishes `image/depth-zlib` on the sibling `/camera/depth` topic:
640×480 little-endian `uint16` millimetres, zero for invalid depth, at up to
15 Hz (6 Hz on USB 2). A single-frame queue keeps the newest SDK frame, and
the selected profile controls the rate. Depth uses the sensor's native
coordinates. Its `camera_info` carries the RealSense factory intrinsics once
frames arrive.

Long-running requests return a unique `action_id`; their real completed, error
or cancelled result is POSTed to Core. Receipt timeout is 90 seconds, allowing
preparation and delivery around the 60-second movement wait. Delivery checks
`ok` and matching ID, retries at most four times and records Core receipt state.
Delivery retries never repeat hardware commands; older deliveries cannot replace
newer task outcomes. Fast actions return their terminal result synchronously.
Records are bounded and in memory, not durable across driver replacement.

[Core PR #330](https://github.com/4paradigm/phanthymotus/pull/330) supplies correct
model routing, early-receipt buffering, manual-result updates and activity
presentation. The driver remains independently buildable. Use a Core containing
those fixes for the complete canvas experience. A `trigger` activity label is
presentation; Get status is a synchronous query and its completion does not
change the previous movement result.

## Build and packaging

```bash
# Native/cross ARM64 build; does not start a service or contact hardware.
bash agilex/piper/build-arm64.sh agilex-piper:arm64-local
# Existing amd64 build remains available.
bash agilex/piper/build-local.sh agilex-piper:amd64-local
```

The ARM64 production base reuses the project's pinned ROS base. The amd64 helper
selects the pinned official multi-architecture Humble base. Existing ROS/APT
packages are reused; explicit build assertions/fallback installation prevent
silently assuming dependencies exist. See [IMAGE_ACCOUNTING.md](IMAGE_ACCOUNTING.md)
for exact base digests, dependency inventory, image-layer sizes and reproducible
measurement commands. `Dockerfile.arm64-dev` requires a verified ARM64 CI base for the
operator-only source overlay; it is not the clean production release build.

PiPER SDK commit `8d4dc29bd6e753066dedee235c008e90ecb2ab4a` and SHA-256
`89dfa296331abc04b8d7ca5ebbc4dbe21bed44e521e85e8c4716a81e41305c29`
remain fixed. **SDK COS publication is deferred at the operator's request**;
[SDK_ARTIFACT.md](SDK_ARTIFACT.md) records that remaining merge finding. No ZIP,
credential or site configuration is committed.

## Device access and optional camera

`deploy/service.yml` uses host networking for host SocketCAN and loopback DDS,
with all Linux capabilities dropped and `no-new-privileges`. SocketCAN
requires the host CAN link to be available before feedback can start. The
USB-direct override below adds the USB bus and the USB character-device rule
explicitly. Camera access uses the separate camera overrides.

### Recover joint feedback after a restart

The same PiPER image supports both transports. Identify the adapter wired to
this arm and configure the matching site mode. Run on the Linux host with the
arm stationary. Both deployment commands require Python 3.9 or later.

**Host SocketCAN.** Use this mode for a host interface bound to `gs_usb`. Set
`can_interface` (or the site's `PIPER_CAN_INTERFACE` override) to the exact host
interface name. The installer also requires iproute2, systemd and udev.

```bash
ip -details link show type can
can_iface=can1  # Replace with the interface wired to this arm.
sudo python3 agilex/piper/deploy/configure_feedback.py socketcan "$can_iface"
```

At boot and on device add, the hook matches the interface and USB serial and
brings a down link up at 1,000,000 bit/s. The installer checks the link before
writing files. If verifying or starting the unit fails, it restores the files
it replaced. An already active link with incompatible settings or bus-off state
requires investigation. If the kernel assigns a different interface name,
update the driver selection and install the hook for that name.

**Linux USB direct.** Joints and Arm control share the primary adapter
selected by `PIPER_USB_CAN_SERIAL`.
The planner may select an adapter independently. Select the wired candleLight
adapter by topology port or by its known serial. Serial selection still requires
one matching adapter connected to the host.

```bash
piper_service=agilex-piper  # Replace with the site service name if different.
usb_port=1-2.3             # Replace with the verified USB topology port.
python3 agilex/piper/deploy/configure_feedback.py usb-direct "$usb_port" \
  --service "$piper_service" --output piper-usb-joints.json
# Alternatively, replace "$usb_port" with --serial "$usb_serial".
```

Keep the override with the site's Compose files. Append it to the existing
project and all current files in their original order. For a single base file:

```bash
docker compose -p "$piper_project" -f "$piper_compose" -f piper-usb-joints.json \
  config --quiet
docker compose -p "$piper_project" -f "$piper_compose" -f piper-usb-joints.json \
  up -d --no-deps --pull never "$piper_service"
```

The override binds the selected serial, clears the SocketCAN override, maps
`/dev/bus/usb` and permits USB character devices (major 189). This keeps serial
selection stable as USB device numbers change after a reboot. Missing, unusable
and duplicate serials fail validation before the output file is replaced.

#### Acceptance on each arm

1. With the arm stationary, record the host boot ID
   (`cat /proc/sys/kernel/random/boot_id`), deployed image, selected interface
   or USB adapter, and time. Keep a copy of the current site configuration.
2. Apply the configuration for the selected mode. For SocketCAN, run
   `ip -details link show dev "$can_iface"` and check for `UP` and
   `bitrate 1000000`. Check the startup service with
   `systemctl is-active "phanthy-piper-${can_iface}.service"` and
   `journalctl -b -u "phanthy-piper-${can_iface}.service" --no-pager`.
   For USB direct, check the effective service environment against the saved
   override. `PIPER_USB_CAN_SERIAL` must select the intended adapter and
   `PIPER_CAN_INTERFACE` must be empty.
3. Open the canvas Joints card and inspect the
   `/ws/bus/.../piper/state/joints` WebSocket messages in the browser's
   Network panel. Sample for five seconds. Each counted frame must have an
   increasing `timestamp_ms` and six finite `q` values for `joint1` through
   `joint6`. On a 10 Hz deployment, require at least 40 such frames and no
   gap above 500 ms. Record the count and maximum gap. Use the configured
   stream rate when setting the frame threshold for another deployment.
4. Reboot the host in the maintenance window. Verify that the boot ID changed.
   Let the site deployment start normally and repeat the mode and stream
   checks before applying any manual recovery. Both checks must pass to
   accept recovery after boot.
5. If accepting SocketCAN hotplug, separately replug only the identified USB
   adapter while the arm is idle. Confirm that a new startup service entry
   appears in the current boot journal, then repeat the link and stream
   checks. Record live USB-direct reattachment separately if the deployed image
   supports it.

Record the result per arm for initial feedback, feedback after reboot and
hotplug if exercised. Mark stale snapshots, missing joints and manual repairs
after reboot as failures for the corresponding check.

### Optional color camera

For camera-enabled deployments, merge `deploy/camera.compose.yml` into the site's
Compose configuration and set `PIPER_CAMERA_DEVICE` to the explicitly bound color
V4L2 path, matching `camera.device` in the driver configuration. For example,
a site already configured for `/dev/piper-camera-2` can use:

```bash
PIPER_CAMERA_DEVICE=/dev/piper-camera-2 docker compose \
  -f /opt/phanthy-motus/docker-compose.yml \
  -f /path/to/piper/deploy/camera.compose.yml config
```

This command only renders the configuration. Apply the reviewed configuration
through the site's normal deployment process. The override enables camera access
and maps exactly that selected path with read/write device permission. It does
not expose USB buses, other cameras or host device directories. Keep the color
serial/interface binding; generic `video-index0` may select a depth interface.
After re-enumeration to a new device number, recreate only the PiPER service to
refresh the device mapping. Broad hotplug access is deliberately not granted.

### Optional RealSense depth

Depth needs camera consent as well, so add `deploy/depth.compose.yml` on top of
`camera.compose.yml`. librealsense opens the depth interface by its current
device number, so the override maps exactly three nodes of that camera: set
`PIPER_DEPTH_VIDEO_DEVICE` (its Z16 capture node, found with
`v4l2-ctl --list-devices` and `--list-formats-ext`), `PIPER_DEPTH_METADATA_DEVICE`
(the metadata node beside it) and `PIPER_DEPTH_USB_DEVICE` (its
`/dev/bus/usb/BBB/DDD`). As with color, recreate the service after
re-enumeration. With more than one RealSense visible, set `camera.depth.serial`
to the value reported by `rs.camera_info.serial_number`. The SDK serial can
differ from the USB enumeration serial. When only one device is visible, the
serial may be omitted. Only the depth sensor is opened, so the color
V4L2 stream and photo capture keep working beside it.

Each depth interface needs one capture owner. For a camera already acquired
by a workcell RGB-D driver, use that driver's existing canvas outputs.
For direct PiPER capture, verify that the frame count and last valid frame
time reported by `piper_camera_depth` `info` keep advancing.

Image-only upgrades preserve old Compose grants. When adopting this fragment,
remove old `privileged` and `/dev:/dev` entries from the site service as well.
Existing deployments are not rewritten by a source/PR update.

On the ARM64 Jetson, an isolated container with all capabilities dropped received
a CAN frame without sending one. A second isolated container with only the exact
camera node opened it and completed V4L2 QUERYCAP without starting capture. CAN TX
was unchanged. These passive probes establish minimum access; they do not certify
camera streaming/replug, physical motion or full deployment acceptance.

## Verification and operational records

```bash
python -m pytest -q tests/test_piper_deployment.py tests/test_piper_arm64_build.py
python scripts/check_service_yml.py agilex/piper
python3 agilex/piper/deploy/diagnose.py --output readonly.json
```

The passive diagnostic reads current status/model/camera metadata; it does not
start, reconnect, prepare or move the robot. Optional photos require an explicit
request. Keep physical trajectory and Stop-latency acceptance separate from
simulated tests, image builds and passive deployment checks. Current motion
behavior, firmware limits and hardware acceptance remain documented in
[UNIFIED_CONTROL.md](UNIFIED_CONTROL.md) and the existing acceptance records.

Earlier ten-card menus, Set position and Parameters instructions are preserved
in [LEGACY_OPERATIONS.md](LEGACY_OPERATIONS.md). They are not the current public
interface. Existing legacy code and its regression coverage are retained.
