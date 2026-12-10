# AgileX Bunker Mini v2

This driver uses the USB CAN adapter (`gs_usb`) on the Jetson host. The container
entrypoint first checks the attached adapter and the running host kernel. If the
module is absent, it builds it against the matching host headers, installs it
under `/lib/modules/<kernel>/extra`, runs `depmod`, and configures module loading
and a systemd unit for reboot persistence. Each container start reapplies the
500 kbit/s CAN link configuration, including after USB re-enumeration.

The service needs host networking, root for host setup, `SYS_MODULE`,
`NET_ADMIN`, `NET_RAW`, and the host module, headers, systemd, sysfs, and D-Bus
paths listed in `deploy/service.yml`. It does not use `privileged: true`. The
startup fails with a clear error if the adapter or host system D-Bus is
unavailable. Matching kernel headers are required only when `gs_usb` must be
built because the host does not already provide it. The container calls the
host systemd manager over the mounted system D-Bus socket with `busctl`; it does
not try to run `systemctl` against the container's non-systemd PID 1.

The bootstrap runs as host-root-equivalent trusted code. Before dropping
privileges, the image has `SYS_MODULE`, writable host module and persistence
directories, and unrestricted access to the host system D-Bus socket. A
compromised image or bootstrap command can load a malicious kernel module,
replace host startup files, or request arbitrary operations from host systemd.
This is a host compromise boundary, not a sandboxed or narrowly scoped setup
interface. Only deploy a reviewed, trusted image on a host whose operator
accepts that risk. `SETUID` and `SETGID` let the entrypoint switch to the
unprivileged runtime account, and `SETPCAP` lets `setpriv` remove the bootstrap
capabilities; they are discarded before the driver starts, but this does not
reduce the bootstrap-time trust requirement.
`/lib/modules` is writable for the module and
`depmod` index, `/etc/modules-load.d` and `/etc/systemd/system` persist reboot
configuration, and `/usr/local/sbin` stores the helper called by the host unit.
`/usr/src` and `/sys` are read-only inputs (kernel headers and USB/interface
discovery); the system D-Bus mount permits host systemd manager calls. Host
networking provides the local Agent Core/DDS endpoints. The container does not
use Docker `privileged` mode, but these mounts, capabilities, and D-Bus access
still allow host-level compromise during bootstrap.
After setup, the entrypoint runs the ROS driver as UID 65534 with only ambient
`NET_RAW`, which SocketCAN needs to open raw CAN sockets. The running driver has
no `SYS_MODULE` or `NET_ADMIN` capability and cannot write the root-owned host
directories or access the root-owned system D-Bus socket. The container image
includes a compiler and kernel build helpers because a missing host `gs_usb`
module must be built against that host's matching headers; `python-can` is the
runtime SocketCAN dependency. These packages increase image size, but removing
the build tools would break the requested automatic bootstrap on hosts without
the module.

The Dockerfile's apt additions each support this bootstrap/runtime:
`build-essential` compiles `gs_usb` only when the host lacks it; `kmod` provides
`modinfo`, `modprobe`, and `depmod`; `iproute2` provides `ip` for CAN link setup
and verification; `systemd` supplies `busctl` so the container can request the
host systemd unit over D-Bus (the container itself does not run systemd); and
`util-linux` supplies `setpriv` to drop to the unprivileged driver identity.
The build depends on the deployed host's matching kernel headers, so moving the
compiler into a separate Docker build stage would not build the host-compatible
module. `python3-pip` installs the pinned `python-can` and `PyYAML` dependencies.
The `ros-base` image contract does not guarantee these utilities, so the
component installs them explicitly. `--no-install-recommends` and apt-list
cleanup limit extra packages and metadata, but these tools do increase image
size.

The CAN decoder follows the Bunker Mini 2.0 protocol tables. `motor_state`
combines chassis feedback (`0x211`), measured linear speed and steering angle
(`0x221`), and both motor high/low telemetry frames (`0x252`-`0x253`,
`0x262`-`0x263`) into flat fields, with raw fault flags and lists of active faults instead of
individual false-valued flags. `battery` publishes BMS SOC, SOH, voltage,
current, temperature and alarm/warning flags (`0x361`-`0x362`), with chassis
voltage as a fallback. The `source` field distinguishes BMS data from chassis
voltage; unavailable battery measurements are omitted. `remote_controller` exposes switch positions, stick
values and frame counter (`0x241`). No IMU frame appears in the Bunker Mini
interfaces you provided, so this driver does not advertise an `imu` card.

`odom` publishes two outputs. `state/odom` is the standard `motus.odom/1`
stream at 10 Hz, compatible with ActuCore navi. `state/odom_summary` is a flat
`data/json` snapshot at 1 Hz for the canvas monitor: it shows the latest
`speed_m_s`, `yaw_rate_deg_s`, `distance_m` (signed travel since the card
started), `heading_deg` (wheel-integrated, wrapped to ±180°), `steering_deg`,
per-side travel, feedback age and reset count. Values come from the same
bilateral pulse travel the relative-move card trusts; a counter reset or an
implausible jump restarts distance and heading from zero. In the monitor, add
the summary topic and switch its card to "最新" (KV) once; the layout remembers
the mode. The 10 Hz stream still scrolls in the log view by design.

Steering angle and wheel counters
(`0x311`) are included in the same message under `vendor`. The manual
defines wheel counters in millimeters; they are not integrated into pose. The
motion feedback does not contain yaw rate, so `wz` remains `null` rather than
being estimated from undocumented geometry.

`base_drive` exposes only a bounded `move` action and takes no `input_topic`.
`vx` is m/s and `vyaw` is degrees/s; the limits default to 1.0 m/s and 60
degrees/s. If the frontend omits either velocity argument, it defaults to zero.
The driver converts yaw rate to rad/s for the CAN command. The move action
requests CAN mode internally and verifies the feedback before motion, so callers
do not need a separate `enable_can` action.
The physical remote can still take priority; set its control switch as
described in the product manual. Motion requires fresh normal state, no critical
fault flags, and remains within configured speed limits. Software movement
permission defaults to enabled and can be disabled with
`BUNKER_MOTION_ENABLED=0`.

`bunker_servo` consumes ActuCore navi's `control/velocity` output. Connect navi's
command output to this card and connect the single `odom` output to navi's
`state/odom` input. The servo's `info` and `start` responses advertise its
`motus.control/1` descriptor for Agent Core negotiation. Its six-axis body
twist is `[vx, vy, vz, wx, wy, wz]`, in m/s and **rad/s**; only `vx` and `wz`
are supported, with the other axes pinned to zero. This stream uses rad/s even
though the human-facing `base_drive.move.vyaw` uses degrees/s.

The subscription runs in the Agent Core DDS domain with BEST_EFFORT QoS and a
one-message queue. `ControlSink` checks the schema, timestamps/observation age,
sequence/source arbitration and limits, and caps each command step to 0.1 m/s
and 0.2 rad/s. Both the sink watchdog and the CAN target lease expire after
300 ms without accepted commands. Fresh chassis state, CAN mode and critical
fault checks still apply. `pause` stops the servo while keeping its subscription;
`resume` rechecks the chassis and creates a fresh sink. `stop` removes the
subscription. A direct `base_drive.move` pauses the servo and leaves it paused
after completion; resume explicitly to let navigation take control again.
Servo start/resume is refused while a direct move is active.

No footprint or minimum usable speed has been measured on this chassis, so
the descriptor does not invent these values. The odometry reports measured
forward velocity only; navigation has no measured yaw-rate feedback.

## Wheel odometry source (`odometry_source`)

`loco_relative_move` needs absolute left/right wheel travel. There are two
sources, selected by `odometry_source` in `config.yaml`:

- `can311` — the documented `0x311` left/right track counters.
- `pulse` (shipped setting) — the motor position counters in `0x252` / `0x253`.

**Use `pulse` on firmware that does not populate `0x311`.** On the unit tested
on 2026-12-02 the `0x311` payload stayed at a constant `left=1 mm,
right=0 mm` across the whole test: while the robot drove ~0.18 m and ~0.57 m
under CAN commands, and while it was driven with the handheld remote. A full
bus capture (3436 frames) contained 595 `0x311` frames with two distinct
payloads (`0/0` and `1/0`) and no other candidate odometry frame. The card
cannot work from that feed: every move would see zero travel.

The motor counters do track real motion. On the same bus the two sides
agreed to within 1% over a measured straight line, and a pivot turn moved
them in opposite senses as expected. Two things to know:

- The gearboxes are mirrored: driving forward *increases* the right counter
  and *decreases* the left one. `left_wheel_motor` (default 3) and
  `right_wheel_motor` (default 2) name which motor feeds which side;
  `left_wheel_mm` is built from the negated left counter so that forward is
  positive on both sides.
- The manual specifies pulse counts but does not give a conversion to metres.
  The shipped `wheel_pulses_per_meter: 213973.0` retains the conversion from
  the 2026-12-02 Mini 2.0 capture. `pulse` requires a positive finite scale.

Pulse odometry publishes a pair only after new high-speed frames arrive from
both motors and timestamps it with the older frame. A signed 32-bit wrap is
handled as a normal increment; an implausible delta invalidates the pair and
increments `wheel_pulse_rebases`. An active relative action treats a changed
reset count as an error, including during stop confirmation. A new standstill
window requires fresh frames from both motors after a reset. The CAN snapshot
includes `wheel_pulse_age_ms` per side and the raw `wheel_odometry_can311`.

## loco_relative_move (closed-loop relative move)

`loco_relative_move` drives a short relative goal using only absolute
left/right wheel travel (see `odometry_source` above). The goal is a point
`(x, y)` in the starting body frame plus a signed final heading `angle`.
The sequence is fixed: rotate in place to face the point, translate along the
straight line to it, settle, then rotate to `angle` measured from the
**initial** heading, not from the translation bearing. The translation phase
holds the heading and does not steer while driving. It is an atomic motion
card, not navigation: no map, no absolute coordinates, no obstacle avoidance,
and no sideways strafe. The target chassis is **Bunker Mini 2.0** (24 V
system).

The sign of `x` chooses the translation direction once, at the start: `x >= 0`
points the nose at the point and drives forward; `x < 0` points the **rear**
at the point and reverses, so the target is still reached with `x` metres of
travel. There is no in-flight reversal: overshoot is corrected by a short
opposite move inside the same phase.

Actions:

- `move(x, y, angle)`: `x` is metres forward and `y` metres left of the
  starting pose, so the only goal on the old forward axis is `y=0`. With
  `x<0` the chassis turns its **rear** toward `(x,y)` and reverses to the
  point; reverse travel is capped by `reverse_speed_m_s`. `angle` is a signed
  cumulative turn in degrees (positive left, negative right), including
  fractional angles and turns beyond 180 degrees, always relative to the
  initial heading. An old caller may still send `direction: left/right` with
  a nonnegative angle. All inputs must be finite; a goal whose ideal travel
  time already exceeds the motion budget is refused. `x=y=angle=0` is a no-op.
  `move` returns `{"state": "moving", "action_id": ...}` and reports the
  outcome through ACP with `tool: "loco_relative_move"` (timeout 300 s). The
  returned id is a marked string, so `common/vendor_runtime.py` calls
  `response_sent()` once the MCP reply carrying that id has been written; the
  ACP terminal waits for that, and an action that fails immediately cannot
  complete before Agent Core has registered it. On runtime versions without
  the mark/hook, the gate is skipped; a 5 s fallback still delivers the
  terminal if the reply never goes out.
- `stop_move`: cancel and stop now. The outcome (`cancelled`) arrives through
  ACP. If no move is running and a fault is latched, `stop_move` confirms
  standstill from fresh feedback and then clears the fault. Interrupt hooks
  map to `stop_move`.

The card reports `completed` only when all of these hold: position within
0.02 m, heading within 5 degrees, and standstill confirmed by fresh counters
(each track moves at most 10 mm in 0.5 s while new frames keep arriving).
Translate and rotate alternate. After turning, and again after stopping, the
card re-checks the position and corrects at most twice. If the goal is still
outside tolerance, the result is `error` with `safety_reason:
position_residual` and the measured residual; it never reports a false
`completed`. Overshoot is corrected with a short move opposite the requested
travel direction, capped at 0.08 m/s by default.

The controller aims at 2 cm / 1.5 degrees. For short nonzero targets, the
axis tolerance is also capped at half the requested magnitude so the starting
pose cannot count as completion. Near the goal it never commands less than the creep
speed (`min_speed_m_s`), so it does not sit in the drive dead band. If it cannot
reach the aim band within 1.5 s while already inside the acceptance band, it
holds there. `stop_lead_s` (default 0, off) predicts how far the base coasts
after the last command.
The result includes `position_error_m`, `angle_error_deg`, `phase`, `target`,
`iterations`, `stop_confirmed_by_feedback`, `safety_reason`,
`odom_source: wheel_odometry`, `geometry_source`, `calibrated`, `wheel_track_m` and
`distance_scale`.

Safety. The control loop runs at 20 Hz with a 0.3 s CAN lease. The card
stops the base and latches a fault on any of these: stale or missing
odometry, odometry counter jump/reset, position or heading jump, sustained
overspeed, CAN watchdog cancellation (`feedback_stale`, `chassis_fault`,
`estop`, `control_mode_lost`, `lease_expired`, `can_tx_error`), or a stop
that cannot be confirmed. A latched card rejects `move` until `stop_move`
clears it. Precision and progress failures (`position_residual`, `stalled`
after 10 s without progress, `timeout` after 120 s) are reported but not
latched. `BUNKER_MOTION_ENABLED=0`, a missing CAN mode and stale chassis
state are all refused before any motion.

Arbitration. `x-resource: base` is only an Agent Core scheduling label;
it does not lock the base. Mutual exclusion comes from the driver's
active-move flag:

- A running `base_drive.move` makes `loco_relative_move.move` return busy,
  and the reverse also holds.
- `bunker_servo` is paused when a relative move starts, and it cannot start
  or resume while the move runs. Like `base_drive`, the card leaves the servo
  paused afterwards; resume it explicitly.
- Any stop (`stop_move`, `base_drive.stop`, lifecycle `stop`) halts the base,
  whichever source was driving.

Configuration is in the `loco_relative_move` block of `config.yaml`:

- `wheel_track_m: 0.47` is nominal track-center spacing derived from the
  [Bunker Mini 2.0 manual §1.2](https://kb.agilex.ai/s/agx-chassis-manual-cn-en/p/Y8C6aFpr9N):
  570 mm overall width minus 100 mm track width, assuming the outer edges of
  the tracks define the chassis width. `distance_scale` is `1.0`.
- `geometry_source: manual_nominal` allows motion without on-site calibration
  and leaves `calibrated: false` so the result identifies nominal geometry.
  Missing or invalid geometry is rejected. Existing configurations can still
  declare `calibrated: true` with a positive `wheel_track_m`.
- Unknown keys are rejected. `BUNKER_WHEEL_TRACK_M` and
  `BUNKER_DISTANCE_SCALE` are available for explicitly configured geometry.

Limitations:

- There is no IMU, so heading comes only from the track counters and drifts
  with track slip. The tilt checks never trigger. Reported residuals are
  odometry estimates, not independently measured physical error.
- Acceptance covers moves up to 2 m on flat indoor ground. 5 m, outdoor and
  low-friction runs are recorded only, not guaranteed.

Build from the repository driver build system so `common/` is included in the
Docker context. Run protocol tests with `pytest agilex/bunker-mini/tests` and the
service contract check with `python3 scripts/check_service_yml.py agilex/bunker-mini`.
