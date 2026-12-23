# ROKAE Helios-2.1 Home Driver

Standalone MCP actuator card for charging-point management and VMR auto-charging.

## Actions

- `status`: current map, localization pose, selected charging point
- `list_docks` / `get_dock`: read charging points for the current map
- `register_dock`: save the current localized pose as a charging point and select it
- `set_dock` / `delete_dock`: select or remove a charging point
- `go_home`: navigate to the dock, recognise the V block, align, reverse in and confirm charging
- `dock_here`: same final dock without navigation, for a base placed 0.3–0.6 m in front of the dock (rear facing it)
- `set_auto_redock`: enable/disable automatic re-dock after the base is pushed off a dock (opt-in)
- `cancel`: cancel the active charge task
- `set_dock_type`: select VMR `ChargeDockType` 0/1/2
- `start` / `stop`: create or clean up the VMR worker and event subscription
- `relay`: switch the VMR charging relay on/off
- `undock`: stop charging and move backward 0.1–1.5 m with an angle in -180..180 degrees
- `charger` sensor: SOC, current, voltage, `charge_arrive`, on-dock and confirmed-charge state

Docks are stored per map in a SQLite database. `go_home` first free-navigates
(`nav.async_NavigateTo`) to the dock pose, then performs the final approach into
the V block (`dock_method: vslot`, default):

1. **Recognition** (`dock_vision`, own process): the rear depth cloud is cut to
   an ROI, several lines are extracted with sequential RANSAC, and only a line
   pair forming a plausible V is accepted (included angle, both faces reaching
   the vertex, face length, fit residual, V axis along travel).  Faces are
   re-split and refit around the vertex to remove bias.  A 5-frame median is
   published as `stable` only when >=3 frames are valid and agree; the
   controller never steers on a non-stable fit.  `home.status` shows the live
   fit under `dock_vision` for calibration.
2. **Fusion** (`dock_track`): every validated frame is stamped at capture,
   transformed into the MAP frame with the localization pose of that instant
   and fused with up to 25 earlier frames (median, outlier gate, re-init on a
   consistent shift such as a relocalization).  The dock is static in the
   map, so the fused estimate has no motion lag, is ~1 mm instead of ~6 mm
   per frame (simulation), is held through occlusion in the last centimetres
   for up to 3 s, and a push shows up immediately as error because it moves
   the base pose, not the dock.  `home.status.dock_vision.fused` reports the
   number of frames and the standard error.  The direct 5-frame fit is the
   fallback when the track is not confident.
3. **Align first** (omni base, x=0): strafe and rotate until the vertex offset
   and bisector angle are inside the coarse tolerance, then insert.  An error
   that grows instead of shrinking stops the dock (`align_diverging`); flip
   `vslot_lateral_sign`/`vslot_yaw_sign` only after checking the trace.
4. **Insert**: slow reverse with 3-DOF servo and two-tier deadzones.  Sustained
   deviation before the last `vslot_commit_m`, or a stall (person/obstacle),
   ends the attempt.  At the distance cap the base waits `vslot_seat_wait_s`
   for `charge_arrive` before calling it a miss.
5. **Retry**: drive straight out `vslot_backoff_m` and repeat, up to
   `vslot_max_attempts`.

Position is tracked absolutely along the docking axis for the whole manoeuvre,
from VMR localization (when fresh and consistent) and bounded by the net
commanded reverse, so retries can never extend the `vslot_max_distance_m`
safety cap and the slow tier is a position, not a per-attempt budget.  Live
`charge_arrive` stops the base immediately; zero speed is confirmed before SDK
control is released.  `async_charge_task` is issued after the approach; VMR owns
motor enablement.

Calibration: seat the base on the dock by hand and read `dock_vision.apex_y`,
`bis` and `apex_x` from `home.status`; write them to `vslot_y_ref`,
`vslot_angle_ref` and `vslot_seat_apex_x`.  With `vslot_seat_apex_x` set, the
measured range to the block also governs speed and hard-stops overtravel.

**Dock moved by hand (tens of cm).**  `go_home` navigates to a staging pose
`nav_standoff_m` in front of the stored dock, so a moved dock is approached
head-on and stays in the camera view.  The recognition ROI covers about
±0.35 m sideways, ±0.3 m along the axis and ±10° (replayed on the 183 recorded
frames of 2026-12-23: all fitted, no detections with the block cut out).  With
`vslot_seat_apex_x` calibrated, the measured range to the block -- not the
blind `vslot_max_distance_m` -- decides how far to reverse, bounded by
`vslot_vision_max_distance_m`; a dock pushed away is reached, one pushed closer
is not rammed.  Alignment allows `vslot_align_timeout_s` for a 0.3 m strafe and
stops for good (`align_no_response`) if commanded motion does not change the
measured error within `vslot_align_response_s` (chassis not executing, or
frozen vision).  After a vision-ranged, confirmed dock the seated pose is stored
as the dock (`dock_relearn`, bounded by `dock_relearn_max_m`), so the next
`go_home` stages in front of where the dock really is.

Before aligning (and before/after a back-off) the base is commanded to zero
until localization shows it still (`vslot_settle_s`): on the robot it kept
reversing ~0.12 m for up to ~1 s after the command changed.  Divergence is
judged only once the base answers the alignment commands
(`vslot_diverge_grace_s`).  A missed V-slot dock ends the action with its real
reason; the VMR charge task is not started (`vslot_charge_on_miss: false`).

**Step alignment** (`vslot_align_mode: step`, default).  The chassis answers
raw speed commands with 0.4-2 s dead time, coasts ~1 s and ignores small or
short commands in some directions (chassis probe), so a 20 Hz servo overshoots
or stalls.  The base now measures while still, rotates in place
(`RotateInPlace`) and strafes (`moveRelative`, direction +/-90 deg) by the
measured errors with VMR's own closed loop, stops, and measures again (up to
`vslot_max_align_steps`).  A step that makes the error clearly worse stops the
dock (`align_diverging`); the first strafe is capped at 0.15 m.

Step sizing is calibrated on the robot: `moveRelative` runs ~1.5 cm long,
`RotateInPlace` ~0.7 deg long, and rotations under ~2.4 deg are unreliable, so
the bias is subtracted (lateral bias re-estimated from localization after each
strafe), small rotations use a 2.5 deg minimum, the target is 1.5 cm / 1.5 deg,
and only a strafe that localization shows going the wrong way stops the dock.
Every measurement uses only frames captured on the still base after the step.
When the step budget is used up, errors within the insert abort tolerance go
on to the insert.

**Seat safety.**  With the seat calibrated, reversing ends at the measured seat
(`vslot_seat_overtravel_m: 0`; on the robot contacts closed ~1.3 cm before it
thanks to the springs).  Arriving there without `charge_arrive` ends the dock
for good with `at_seat_no_contact` (pile off or contacts open) -- it never
pushes on or retries.  After `charge_arrive` the VMR charge task is not
started (`vslot_charge_task_when_docked: false`); success is confirmed from
the charger current (`charging_current_negative: true` on this chassis), and
"seated but no current" is reported as an unpowered pile.

Every dock run is logged to `dock_trace_dir` (default
`/var/lib/helios-home/traces/dock-<time>.jsonl`, newest 40 kept): each speed
command with phase, localization pose, dock features and errors, settle
results and attempt outcomes.  The action result names the file.

`chassis_probe.py` measures the chassis response (latency, executed speed and
sign, coasting, reverse-to-strafe transition) with the same speed interface.
It moves the base a few cm per axis; run it only supervised, see its docstring.

Perception timing: the SDK queues every 15 Hz frame while the plain-Python fit
runs at ~4 Hz.  Frames whose queue delay exceeds 0.35 s are dropped unfitted, so
the fit is always current (previously the backlog grew to several seconds and the
"latest" fit showed the dock where it was seconds earlier).  Each detection
carries its SDK capture stamp and is matched to the localization pose with the
same stamp.  The worker restarts the perception process if it exits.

Auto re-dock (`auto_redock`, default off): after a successful dock the card
watches `charge_arrive`.  If the base leaves the dock, stays within
`auto_redock_max_offset_m` of it and stops moving for `auto_redock_grace_s`, it
runs `go_home` again (at most `auto_redock_max_per_hour`).  `undock`, `cancel`,
`relay`, `stop`, a new `go_home`, a map change or moving the base farther away
disarm it.  It starts motion without a new command, so enable it only where
that is acceptable.

`go_home` requires `confirm_move=true` and localized pose health
(`localization_ok_statuses`, confidence and age limits). It does **not** gate on
`motor_enable`: the chassis reports 0 even in auto mode under the idle-guard, so
that field is not an auto-mode flag. Charger telemetry is used for charge
confirmation after motion, not as a navigation precondition.

## Deployment

The image mounts `/opt/phanthy-motus/vendor/vmr-runtime` at `/opt/vmr-runtime`
and uses its CPython 3.12 runtime for the worker. The map must be loaded,
localization valid, and a charging point registered before `go_home`.

The deployment also mounts a writable data directory for the dock database and
the Core CA certificate for ACP completion. It grants `NET_RAW` and host IPC
because the VMR runtime needs them; this was verified against the installed
full runtime. `charger` publishes on `/rokae_helios/state/charger`.

`go_home` only reports success after both a positive charging current and, by
default, `charge_arrive`/on-dock confirmation. Set `require_on_dock: false` only
if the installed pile does not report that signal.

Registration uses a driver-local CA-pinned helper (`registration.py`) and verifies
the Core certificate hostname. The service maps `phanthy-motus` to loopback and
uses `https://phanthy-motus:15678`, matching the supplied certificate CN. The
shared `common/vendor_runtime.py` remains unchanged.

This revision does not move the robot during build or tests; motion must be
validated on a cleared floor with a physical e-stop.
