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
