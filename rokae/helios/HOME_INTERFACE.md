# ROKAE Helios-2.1 Home Card

`home` actuator card of the Helios driver (`embodied-rokae-helios`): charging-point
management and VMR auto-charging.

## Actions

- `status`: current map, localization pose, selected charging point
- `list_docks` / `get_dock`: read charging points for the current map
- `register_dock`: save the current localized pose as a charging point and select it
- `set_dock` / `delete_dock`: select or remove a charging point
- `go_home`: navigate to the dock, recognise the V block, align, reverse in and confirm charging
- `dock_here`: same final dock without navigation, for a base placed 0.3–0.9 m in front of the dock (rear facing it); waits up to `vslot_dock_here_wait_s` (15 s) for a usable V-block fit and names what the perception reported when none appears
- `set_auto_redock`: enable/disable automatic re-dock after the base is pushed off a dock (opt-in)
- `cancel`: cancel the active charge task
- `set_dock_type`: select VMR `ChargeDockType` 0/1/2
- `start` / `stop`: create or clean up the VMR worker and event subscription
- `relay`: switch the VMR charging relay on/off
- `undock`: stop charging and move backward 0.1–1.5 m with an angle in -180..180 degrees
- `status.charger`: SOC, current, voltage, `charge_arrive`, on-dock and confirmed-charge state
  (AGVInfo reader internal to the card; also reported when VMR is unavailable)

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
control is released.  `async_charge_task` is issued after the approach.

Calibration: seat the base on the dock by hand and read `dock_vision.apex_y`,
`bis` and `apex_x` from `home.status`; write them to `vslot_y_ref`,
`vslot_angle_ref` and `vslot_seat_apex_x`.  With `vslot_seat_apex_x` set, the
measured range to the block also governs speed and hard-stops overtravel.

**Dock moved by hand.**  `go_home` navigates to a staging pose
`nav_standoff_m` in front of the stored dock.  The recognition ROI covers about
±0.35 m sideways, ±0.3 m along the axis and ±10°.  With `vslot_seat_apex_x`
calibrated, the measured range to the block decides how far to reverse,
bounded by `vslot_vision_max_distance_m`.  After a vision-ranged dock the
seated pose is stored as the dock (`dock_relearn`, bounded by
`dock_relearn_max_m`).

**Alignment** (`vslot_align_mode: step`).  The base is stopped until
localization shows it still, the dock is measured from frames captured on the
still base, then the base rotates in place (`RotateInPlace`) and strafes
(`moveRelative`, +/-90 deg) by the measured errors with VMR's closed loop, and
measures again.  Step sizes subtract the measured actuator bias.  A strafe that
localization shows going away from the dock axis stops the dock
(`align_diverging`); when the step budget is used up, errors within the insert
abort tolerance go on to the insert.

**Seat.**  The first `charge_arrive` closes 1.2-2.4 cm before the calibrated
seat (spring contacts).  The base keeps reversing slowly to the measured seat
(`vslot_seat_overtravel_m`), at least `vslot_push_min_m`, and the push target
is capped at `vslot_push_max_m` past the first contact; it stops early when
pressed home.  Zero speed is commanded when the measured position reaches the
target, so the stop point can pass the target by up to one localization update
(~0.5 cm at 3 cm/s; 3.89 cm measured against the 3.5 cm target cap).
Reaching the seat without `charge_arrive` ends the dock with
`at_seat_no_contact` (pile off or contacts open), with no retry.  When seated,
the charging relay is switched on and the VMR charge task is issued at the
current pose as a trigger; its result code does not decide success -- the card
confirms charging from the measured current (`charging_current_negative: true`
on this chassis).  A missed dock ends with its real reason and does not start
the charge task.

Every dock run is logged to `dock_trace_dir`
(`/var/lib/helios-home/traces/dock-<time>.jsonl`, newest 40 kept); the action
result names the file.  On-robot measurements behind the configuration are in
[HOME_VALIDATION.md](HOME_VALIDATION.md).  `scripts/rokae_helios_chassis_probe.py`
measures the chassis response; it is a supervised development tool and is not
part of the image. It refuses to run unless the Helios driver
(`HELIOS_MCP_URL`, default `http://127.0.0.1:15747/mcp`) confirms the home card
has no active job.

Perception timing: the SDK queues every rear cloud while the plain-Python fit
runs at ~4 Hz; the perception process restarts its subscription when the queue
delay passes 2 s or no cloud arrives for 4 s.  Each detection carries its SDK
capture stamp and is matched to the localization pose with the same stamp.

Auto re-dock (`auto_redock`, default off): after a successful dock the card
watches `charge_arrive`.  If the base leaves the dock, stays within
`auto_redock_max_offset_m` of it and stops moving for `auto_redock_grace_s`, it
runs `go_home` again (at most `auto_redock_max_per_hour`).  `undock`, `cancel`,
`relay`, `stop`, a new `go_home`, a map change or moving the base farther away
disarm it.  It starts motion without a new command, so enable it only where
that is acceptable.

`go_home` requires `confirm_move=true` and localized pose health
(`localization_ok_statuses`, confidence and age limits). The card has **no**
chassis-mode or motor-enable gate of its own: `motor_enable` reads 0 even in auto
mode under the idle-guard, so it is not an auto-mode flag, and motion is left to
VMR (`async_NavigateTo`, speed control, `async_charge_task`). With the chassis
in manual mode the base does not execute the home card's motion (confirmed on
the robot). Charger telemetry is used for charge confirmation after motion,
not as a navigation precondition.

## Deployment

The Helios service mounts `/opt/phanthy-motus/vendor/vmr-runtime` at `/opt/vmr-runtime`
and the home worker uses its CPython 3.12 runtime (the image's `/opt/vmr-sdk`, used by
odometry and relative motion, lacks `robot_task`/`map_manager`/`point_cloud`).
Settings live under `home:` in `config.yaml`. The map must be loaded,
localization valid, and a charging point registered before `go_home`.

The deployment also mounts a writable data directory for the dock database and
traces (`/var/lib/helios-home`); `compose.no-arm-motion.yml` keeps both home
mounts. No extra capability or host IPC is needed: on the robot the VMR worker
(client init, localization, nav, robot_task, map_manager) and the rear
point-cloud subscription ran with `cap_drop: ALL` and private IPC, and the home
card reached `ready` with a stable V-block fit.

`go_home` only reports success after both a positive charging current and, by
default, `charge_arrive`/on-dock confirmation. Set `require_on_dock: false` only
if the installed pile does not report that signal.

ACP completion uses `common.snapshot_archive.acp_notify(require_ca_cert=True)`:
the Core certificate is verified against `AGENT_CORE_CA_CERT` and plaintext URLs
are refused. Registration is the Helios driver's.

Build and unit tests do not move the robot.  Motion was validated on the robot
with a physical e-stop; see [HOME_VALIDATION.md](HOME_VALIDATION.md).
