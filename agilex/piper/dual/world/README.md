# PiPER dual-arm world calibration

`piper_world_calibration` publishes one interactive dual-arm model and a live
numeric panel in the standard Motus monitor. The card reads two Joints streams
and three color images on the Core DDS domain. It sends no robot commands.

## Run alongside the two arms and fixed camera

Check [dual/config.yaml](../config.yaml) against the workstation. Bind the left wrist
and left Joints by physical side as viewed by the operator, likewise the
right pair. The fixed camera must see the board throughout both arm captures.
The three streams must share the host clock with the joint publishers.

Use the PiPER image and the site's existing DDS profile. From the Driver
repository root, with `PIPER_DUAL_IMAGE` set to the full PiPER image reference, run

```sh
docker compose -p piper-dual-system -f agilex/piper/deploy/dual-system.compose.yml up -d
```

The module `python3 -m agilex.piper.dual` registers **PiPER Dual-Arm System** as
`agilex-piper-dual-system-driver` on localhost port 15752. It needs no camera or CAN device mounts. For a different topic
layout, mount the edited configuration at
`/work/agilex/piper/dual/config.yaml` or set `CONFIG_PATH` to the absolute
in-container path of a mounted replacement. The normal single-arm entry point
stays unchanged. Remove just this service with the same Compose command
ending in `down`. The saved calibration stays in the host data directory.

## Canvas and monitor

Add **Dual-arm world calibration** from **PiPER Dual-Arm System** and start
the project with both Joints streams and the three color cameras. Select
each action in the card and click **执行** once.

1. **Calibration board** — click **查看数据流** and scan the QR code.
   The phone opens the [OpenCV pattern](https://cdn.jsdelivr.net/gh/opencv/opencv@4.11.0/doc/pattern.png).
   Keep all white margins visible. Lock the phone orientation and zoom,
   measure the long edge of ten squares in mm without the margins, then
   close the QR view.
2. **Calibrate cameras** — enter `width_mm`. Leave **Reuse saved** selected.
   Move the phone to different image positions, distances and tilts.
   Hold still at each position. All three cameras collect independently
   and start fitting after 8 distinct observations each.
   Watch **最新** on `world/poses` until all three intrinsics are ready.
   Tilt the phone both horizontally and vertically if the fit needs more views.
   Each successful fit is saved in `dual_cameras.json` so a restart only
   requires collecting the missing cameras.
3. **Calibrate arms** — lay the phone flat on the level table and leave
   it fixed. The front camera and the wrist being sampled must both see
   all 54 inner corners. For a new wrist fit, collect at least 9 stationary
   poses per arm. Include rotations about two nonparallel axes in the first
   6 poses. The target increases only for an arm that needs more rotation
   before the three validation poses. Both arms collect independently.
   Switch arms without clicking again. Repeating this action restarts
   both pose sets and retains all three intrinsics.
4. **Solve and validate** — each fit excludes the last three observations
   for that arm. Check `draft.holdout` for the difference between image-derived
   link 6 and forward kinematics in mm and degrees. Compare
   `draft.base_spacing_mm` with an independent measurement.
5. **Save and apply** — persist `dual_world.json` in `data_dir`. Reopen the
   stream or re-enter monitor mode to reload the fixed base transforms.
   The active world frame stays unchanged until this step.

### Repeat calibration

If the installation is unchanged, use the saved profile directly after
restart. When the bases or front camera move, display the same board at
the saved width and start at **Calibrate arms**. **Reuse if unchanged**
keeps the applied link 6 to camera transforms when the intrinsics match.
Each arm needs 6 poses, 3 to estimate the new base and 3 for validation.
Check the measured spacing and residuals again before applying.

- After moving a camera on its wrist, select **Refit wrist mounts** under
  **Calibrate arms** to estimate both mounts again using the saved intrinsics.
- When only the display width changes, enter its new value under
  **Calibrate cameras** with **Reuse saved**.
- After replacing a camera or changing focus, crop or resolution, choose
  **Refit all** under **Calibrate cameras**. Reuse requires matching input
  topics. The sampler checks image dimensions. The operator must confirm
  camera identity and wrist mounting on the same topics.

**Get status** returns both arms, draft progress and the active `profile`.
Run it or **Calibrate cameras** to return from the QR view to the skeleton,
then click **查看数据流** again. The QR does not interrupt either monitor stream.

| Topic suffix | Display |
| --- | --- |
| `world/joints` | One `sensor/skeleton` with 12 named revolute joints. Rotate and zoom in the standard viewer. |
| `world/poses` | Select **最新** for base calibration status, sample counts, input availability, both link 6 poses and J1–J6. |

Before calibration, the viewer separates the models by 700 mm for display.
The numeric panel marks this as illustrative and leaves world poses blank.
Feedback older than 0.5 s clears that arm's numbers and suspends publication
of the paired skeleton. The renderer retains its last frame.

## Transform pose

`world_from_base.left` maps left-base coordinates into world coordinates.
The origin is the midpoint of the two base origins. X follows the projected
left-to-right baseline, Z points up along the board normal and Y is Z cross X.
Positions use mm, roll/pitch/yaw use degrees with Rz(yaw) Ry(pitch) Rx(roll).
`convert` transforms a pose between world, either base, either link6 and
the three optical frames. Moving frames use current feedback.

```json
{"action":"convert","source":"left","target":"right","pose_mm_deg":[100,0,200,0,0,0]}
```

## Limits

The reported point is the URDF link6 origin. Gripper TCP calibration and
motion permissions remain independent. Verify joint zeros and the installed
URDF convention before interpreting the numbers. The holdout measures
consistency with the same board and kinematic model. It cannot establish
absolute physical accuracy. Recalibrate after changing mounts, camera modes,
arm assignments or the installed kinematic model. If glare or the distance
to the front camera prevents detection, use a larger screen or a flat print
and measure its actual width before starting a new draft.

Run `python -m pytest -q tests/test_piper_world.py` with the PiPER image's
NumPy and OpenCV versions to check frame directions, sampling, persistence,
holdout errors and monitor output without hardware.
