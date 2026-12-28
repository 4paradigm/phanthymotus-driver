# On-robot validation — ROKAE Helios-2.1 home dock

Robot: ROKAE Helios-2.1 (host `ms-1826`), map `shanghaiv7_clean`, V-block charging
pile, rear depth camera (VMR `location -2`). Operator present with a physical
e-stop for every motion run. Every run below has a per-run log
(`/var/lib/helios-home/traces/dock-*.jsonl`: commands, localization pose, dock
features, outcomes).

## 2026-12-23

### Perception (no motion)
- 183 recorded rear-camera frames (seat, base backed 0.4 m, dock moved
  ±20 cm sideways, ±20 cm along the axis, rotated both ways): V block fitted in
  183/183; 0 detections with the block cut out of the cloud.
- Seat calibration (25 frames, base seated by hand): `apex_x -0.7383`,
  `apex_y -0.0388`, `bis 92.1` → `vslot_seat_apex_x`, `vslot_y_ref`,
  `vslot_angle_ref`.
- SDK delivery: ~4.5 rear clouds/s with an empty callback; queue delay grew
  ~0.55 s/s → perception restarts its subscription at 2 s delay (verified on
  the robot: delay bounded ≤ 2 s, 100 % detections).

### Chassis response (`scripts/rokae_helios_chassis_probe.py`, 2 runs)
- Speed commands: 0.4-2 s dead time, ~1 s coasting; small left/CCW commands
  partly ignored.
- `moveRelative` ±90°: +90° = left (confirmed). Executes ~1.5 cm (up to 5 cm)
  more than commanded. `RotateInPlace`: ~0.7° more than commanded; below
  ~2.4° ignored or ~3.7°.

### go_home / dock_here (27 runs)
| Version | Runs | Result |
|---|---|---|
| ad644e0 (speed-servo alignment) | 3 | 1 seated; 2 `align_diverging` (chassis dead time) |
| a7dc1a4 (step alignment, 1:1 steps) | 11 | 2 seated; 9 `align_diverging` (steps overshoot) |
| 9302830 (calibrated steps) | 8 | 6 seated (`charge_arrive`) with final error ≤ 1.1 cm / 0.7°; 1 `align_too_far` (dock moved 0.47 m sideways); 1 stopped by the vision cap 1.3 m (needed 1.40 m) |

Measured values behind the configuration:
- Reverse distance to the seat for vision-ranged docks: 0.98-1.40 m →
  `vslot_vision_max_distance_m: 1.5`.
- Commanded/executed reverse over 16 runs: 1.02-1.35 → `vslot_cmd_cap_factor: 1.5`.
- First `charge_arrive` 1.2-2.4 cm before the calibrated seat; stopping there
  gave no charging current in 8/8 runs (contacts not pressed, charge task not
  issued) → bounded push-in to the seat (`vslot_seat_overtravel_m 0.015`,
  `vslot_push_max_m 0.035`) and relay + charge task after seating.
- Charging current is reported negative on this chassis (−8200 mA while
  charging, +1800 mA off the dock) → `charging_current_negative: true`.

Push-in on the robot (image `release.261223.48a0224`, trace
`dock-20261223-104821.jsonl`): `charge_arrive` at s = 1.230 m, push-in target
1.261 m (seat + 0.015), pushed 3.47 cm at 0.03 m/s and stopped on `target`;
`go_home` then reported `completed`, which with `require_charge_confirmation:
true` means a charging current was measured with `charge_arrive`. One run so
far; further runs extend this record.

Blind reverse after losing the V block (30 traces, 2026-12-23): in seated runs
the base reversed at most 0.19 m past the last live fused fit →
`vslot_blind_max_m: 0.35` caps reverse past the last fit; it does not bind in
any seated run.

## 2026-12-28 — merged Helios container

Same robot and pile, map `shanghai1224ex_topotest_topotest`. The home card ran
inside `embodied-rokae-helios` (images `release.261228.6feb2ac` 04:03-05:16
and `release.261228.0eccc64` 06:08-06:20, UTC). Actions were started from the
canvas; each result is the ACP completion recorded by Agent Core, and each
dock has its trace (`dock-20261228-<time>.jsonl`). Operator with a physical
e-stop present.

### go_home / dock_here (16 docks)
| Result | Runs | Traces |
|---|---|---|
| seated, `completed` | 11 | 040312, 040715, 042601, 051155, 051410, 051608, 060849, 061043, 061148, 061717, 061853 |
| `align_too_far` (dock moved ~0.65 m sideways by hand; vision followed it and the 0.6 m shift cap stopped the base) | 3 | 042709, 042820, 050949 |
| `cap_reached` after losing the block, stopped at 0.35 m by `vslot_blind_max_m` | 1 | 040525 |
| `align_timeout` x3 (first fit 35° off, block not seen again) | 1 | 061401 |

- Push-in after `charge_arrive`: 11/11 seated runs, 1.33-3.89 cm measured at
  the zero command.  The push *target* is capped at 3.5 cm past the first
  contact; the measured stop point passed the target by at most 0.45 cm
  (localization updates at ~10 Hz while reversing at 3 cm/s).  Every run ended
  on `target` with `charge_arrive` held, and every one was followed by a
  `completed` ACP result, i.e. charging current measured with
  `charge_arrive` (`require_charge_confirmation: true`).
- Blind reverse past the last fresh detection (fused track age ≤ 0.4 s):
  at most 0.24 m over all 23 seated runs of 12-23 and 12-28 →
  `vslot_blind_max_m 0.35` does not bind on a seated run.
- `dock_here` (05:13-05:16, image `6feb2ac`, fixed 5 s wait): 5 of 7 calls
  failed with "dock not recognised" right after `undock`; the other 2 seated.
  Rear fits arrive only every ~0.3-1 s at that range and perception restarts
  every ~3.7 s, so the wait is now `vslot_dock_here_wait_s: 15`.

### undock (9 runs)
`rokae_undock` completed 9/9 (04:05, 04:25, 04:26, 05:13, 05:15, 06:10,
06:11, 06:12, 06:18). Relay off first, then `moveRelative` straight away from
the dock. Displacement from the seated pose (end of a dock trace) to the start
of the next dock trace, for the pairs where that next trace began 0-2 s after
the next action was called (no navigation in between, so the undock is the
only motion):

| From → to | Forward | Lateral | Yaw |
|---|---|---|---|
| 061043 → 061148 | 1.031 m | −0.013 m | 0.2° |
| 061717 → 061853 | 1.016 m | −0.008 m | −0.1° |

Straight-line exit within the known 1.5-3 cm `moveRelative` overshoot, no
sideways drift beyond 1.3 cm, heading held within 0.5°.
Manual mode (operator-confirmed): with the chassis in manual mode the home
card's motion is not executed; the card adds no separate mode gate (see
HOME_INTERFACE.md).

### Not run on the robot
- `auto_redock` (off by default, `auto_redock: false`). Its trigger and
  limits are covered by unit tests only; it starts the same `go_home` path
  recorded above. Enable it only after an on-robot record is added here.

