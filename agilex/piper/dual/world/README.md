# Dual-Arm Joints

`dual_arm_joints` displays one rotatable model and live values for both PiPER
arms. It starts in monitoring mode. To run a commissioned calibration,
select **Auto Calibrate** and click **执行** once. Open **查看数据流** for
the front camera and setup instructions. Follow the status in the monitor
even if the image panel is closed.

## Run alongside the two arms and fixed camera

Check [dual/config.yaml](../config.yaml) against the workstation. Bind the left wrist
and left Joints by physical side as viewed by the operator, likewise the
right pair. The fixed camera must see the board throughout calibration.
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

Add **Dual-Arm Joints** from **PiPER Dual-Arm System**. Keep the two Joints
and three color camera publishers running. **查看数据流** opens the model.
Use **监控 → world/poses → 最新** for live progress and the final result.

- **Auto Calibrate** uses a 200 mm checkerboard by default (A4 template
  at 100% scale). For another size enter the measured width of all ten
  squares in `width_mm`, excluding margins. This value sets the geometry
  for the current run. It leaves the saved profile unchanged until success.
  The card checks the station and guides board placement. Keep clear before
  the five-second countdown in the image and numeric streams. At the sampling
  start all three cameras must see the board. At an accepted search start
  the front camera must see it and both wrist streams must be live.
  **Finding board** shows the moving wrist, first right, then left.
  The card checks the board at both sampling starts before collecting more poses.
  The system visits the left arm's sampling points and returns
  by the same waypoints before moving the right arm. It solves and checks
  both arms and updates the saved world frame without a second save action.
- **Get Calibration Board** shows a QR code in **查看数据流**. The phone
  opens the [OpenCV pattern](https://cdn.jsdelivr.net/gh/opencv/opencv@4.11.0/doc/pattern.png).
  For screen or print, measure the long edge of the ten squares,
  excluding white margins. Leave all four margins visible.
- **Stop Calibration** cancels further waypoints and requests a stop from
  the moving arm. It also closes preview or QR mode and stops first-time camera setup.
  A stop request can take time to reach the controller. If the monitor
  reports **Stop unconfirmed**, check the controller on site. No automatic
  homing, return or recovery runs after interruption.

An uncommissioned station shows **Preview only**. It checks board visibility
without querying motion services, counting down, or saving a world pose.
Use **Stop Calibration** to return to the model. The two regular monitor
streams stay available throughout. Reopen the data stream after changing modes.

On a commissioned station, setup waits up to two minutes for the board.
A blocked view, board movement, stale frame or lost permission during the
countdown aborts the run. Clear the fault and explicitly start a new run.
Board visibility cannot confirm that the workspace is clear. Changing the
physical board requires checking its coverage on the commissioned route.
The four reference corners are always checked, regardless of the width input.

**Calibration successful** means both arms returned to their sampling starts,
all six held-out poses passed and the new profile was written. Each of the
last three poses per arm must be within 30 mm and 3 degrees of forward
kinematics. Reopen the 3D viewer to reload the fixed mounts. A failed run
leaves `dual_world.json` in place.

| Topic suffix | Display |
| --- | --- |
| `world/joints` | One `sensor/skeleton` with 12 named revolute joints. Rotate and zoom in the standard viewer. |
| `world/poses` | Select **最新** for base calibration status, sample counts, input availability, both link 6 poses and J1–J6. |

Before calibration, the viewer separates the models by 700 mm for display.
The numeric panel marks this as illustrative and leaves world poses blank.
Feedback older than 0.5 s clears that arm's numbers and suspends publication
of the paired skeleton. The renderer retains its last frame.

## Station commissioning

On first use, **Auto Calibrate** starts camera setup if intrinsics are
missing. The arms stay still. Move and tilt the board in view of each
camera. Each fit needs at least eight distinct, well-distributed views.
Completed fits persist in `dual_cameras.json`. Camera setup ends without
moving either arm. Place the board flat and start a separate run after
commissioning.

No motion route ships in the image. The station operator must validate
the complete search, sampling and return paths with empty grippers,
camera mounts, table, other arm, supports and cables in their actual
positions. Verify physical side assignments, stop response and exclusive
control on site. The operator must remain outside the workspace with an
independent stop available. Keep other motion clients idle.

The site supplies `accepted_route.json` in `data_dir` after supervised
acceptance. It is a JSON object with these fields.

| Field | Meaning |
| --- | --- |
| `accepted` | Boolean true after physical acceptance of this station and route |
| `sources` | The three camera and two Joints topic bindings from the active config |
| `front_corners_px` | Four [x, y] pairs from the reference front view, in canonical inner-corner order 0, 8, 53, 45 |
| `arms.left`, `arms.right` | Objects containing the loopback MCP `port`, USB-CAN adapter `serial` and ordered `joints_deg` arrays of six angles each. The first row is the start pose. |
| `arms.<side>.find_board_deg` | Optional approach in joint degrees. Include the search start and intermediate six-angle rows. The first sampling pose is appended automatically. Verify steps of at most 1.25 degrees per joint, including the last step. |
| `arms.<side>.empty_gripper_mm` | Optional measured opening of the empty gripper during route acceptance. Feedback must remain within 0.5 mm of this value. Without it the closed range of 0–2 mm applies. |
| `reuse_mounts` | Boolean true only for unchanged wrist mounts and an applied matching camera calibration |

Search needs an applied calibration, matching cameras and unchanged mounts.
Start both arms at the verified pair of search poses or both at the sampling poses.
The second option skips the approach. Keep the board flat, with the same
orientation as the reference. At each search step the card projects corners
from the fixed camera into the moving wrist using joint feedback. Once enough
corners should be visible it checks for nearby image features. A missing match
halts the approach. All 54 inner corners must be detected at the sampling
pose. The right wrist must retain the board while the left arm approaches.
The approach ends at the sampling start. It never searches outside the
commissioned waypoints or retraces the approach after calibration.

A new wrist fit requires at least nine poses per arm, including rotations
about two nonparallel axes before the validation poses. With saved mounts,
six poses suffice. The first three locate the base and three verify it.
For longer routes only the last three are held out. The board may shift
between runs within 20 pixels of each reference corner. During a run the
mean front-corner displacement must stay within 3 pixels.

Both independent Arm control services must be in CAN control, enabled,
idle at the accepted start within 1 degree and already permitted to move.
Verify the empty gripper openings before starting. The sequence uses
absolute Set joints at 1% SDK speed with no motion retries. It never
changes deployment permissions, switches out of teaching, commands a
gripper or opens a CAN device. Missing feedback, mode loss, controller
faults or an unexpected active task abort the run. The service relies on
the single-arm controller for stopping and does not plan around obstacles.

After changing optics, resolution, cropping or camera identity, archive
the two calibration files and the route and repeat setup. After remounting
a wrist camera, commission a full wrist fit before reusing mounts. The
operator must revalidate the route after a physical station change.

## Transform pose

`world_from_base.left` maps left-base coordinates into world coordinates.
The origin is the midpoint of the two base origins. X follows the projected
left-to-right baseline, Z points up along the board normal and Y is Z cross X.
Positions use mm, roll/pitch/yaw use degrees with Rz(yaw) Ry(pitch) Rx(roll).
The `piper_transform_pose` resource transforms a pose between world, either base, either link6 and
the three optical frames. Moving frames use current feedback.

```json
{"source":"left","target":"right","pose_mm_deg":[100,0,200,0,0,0]}
```

## Limits

The reported point is the URDF link6 origin. Gripper TCP calibration and
motion permissions remain independent. Verify joint zeros and the installed
URDF convention before interpreting the numbers. The holdout measures
consistency with the same board and kinematic model. It cannot establish
absolute physical accuracy. Recalibrate after changing mounts, camera modes,
arm assignments or the installed kinematic model. If glare or the distance
to the front camera prevents detection, use a flat 200 mm print or a display large enough to show the full pattern.

Run `python -m pytest -q tests/test_piper_world.py` with the PiPER image's
NumPy and OpenCV versions to check frame directions, sampling, persistence,
holdout errors and monitor output without hardware.
