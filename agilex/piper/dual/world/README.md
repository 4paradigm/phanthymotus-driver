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
**Calibration board** (`calibration_board`), click **执行**, then click
**查看数据流**. Scan the QR code with your phone. It opens the public
[OpenCV pattern](https://cdn.jsdelivr.net/gh/opencv/opencv@4.11.0/doc/pattern.png)
over the phone's internet connection. Show the entire checkerboard and
white margins. Lock orientation and scale, keep the screen awake, and measure
all ten squares along the long edge in mm, excluding the margins.

Close the QR view. Run **Get status** or **New calibration** and click
**查看数据流** again for the combined skeleton. The QR stream does not
interrupt sampling or either of the two permanent monitor outputs.

| Topic suffix | Display |
| --- | --- |
| `world/joints` | One `sensor/skeleton` with 12 named revolute joints. Rotate and zoom in the standard viewer. |
| `world/poses` | Select **最新** for base calibration status, sample counts, input availability, both link6 poses and J1–J6. |

Before calibration, the viewer separates the models by 700 mm for display.
The numeric panel marks this as illustrative and leaves world poses blank.
Feedback older than 0.5 s clears that arm's numbers and suspends publication
of the paired skeleton. The renderer retains its last frame.

## Capture and verify

1. Run `begin` with the measured `width_mm`. This replaces the in-memory draft.
2. For each `view` in `front`, `left`, `right`, run `collect_lens`. Hold the
   phone still between changes of tilt, distance and image location. Collect
   at least 12 distinct samples, then run `fit` for that view. Inspect the
   reprojection RMS in pixels.
3. Lay the phone flat on the level table. Keep the phone and front camera
   fixed from this point. For each `side` in `left`, `right`, run `collect_arm`.
   The operator sets the poses. Include rotations around at least two
   nonparallel axes. The selected wrist and front must see all 54 corners.
   Stop at 13 or more distinct poses per side. Sample counts update in
   **最新**. `pause` suspends sampling and `read` returns progress. If the
   board moves, `clear_poses` resets both arm sets and keeps the intrinsics.
4. Run `solve`. For each arm OpenCV's robot-world/hand-eye solver uses all
   except the final three observations. Inspect `draft.holdout` for the
   difference between image-derived link6 and forward kinematics in mm and
   degrees per excluded pose. Check measured base spacing and orientation
   independently. `apply` saves the result to `dual_world.json` under
   `data_dir` and enables it. Reopen the stream or re-enter monitor mode
   to reload the fixed URDF mounts. Only applied results survive restart.

`profile` returns the applied intrinsics and homogeneous transforms.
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
