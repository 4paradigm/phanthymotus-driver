# Teach card real-machine verification

Test dates: 2026-12-29, 2026-12-30
Robot: Cruzr Y1  
Driver images: `release.261229.47697db`, `release.261230.b7dbe32`,
`release.261230.e0c3facf`, `release.261230.f104e2e6`,
`release.261230.25dc036c`, `release.261230.e9031b90`,
`release.261230.0cab8035` (teach default-off), `release.261230.48833954`,
`release.261230.6fbf88fb`, `release.261230.85dcf7e7`,
`release.261230.eba65199`
Runtime for these tests: teach explicitly re-enabled in `/work/config.yaml` and `/work/driver.yaml`  
Motion path: board-side follow / playback / home (`/dev/shm/shm_buffer_mc_*_arm_joint_command`)

This is a manual test log. It records what was run on the robot and the
responses returned by the card and the robot services.

## Summary

Verified on the robot:

- left-arm, right-arm and both-arm board-side follow recording
- board-side playback at `1x`
- stopping a recording and stopping playback mid-motion
- board-side `home`, including `already_home` skipping
- parked-chassis safety gate
- power-off self-check while the teach card is enabled
- head-image follow, playback, and home with held-arm reporting
- physical e-stop while the left arm was moving, and recovery afterwards
- automatic factory planner re-sync after direct teach writes
- left-arm follow threshold measurement
- duplicate joint-feedback retry and a measured prediction-age budget
- pose-dependent torque-bias calibration for both arms, and follow using the table
- jam hold/resume at temporary test thresholds, plus board-session SIGTERM/SIGKILL faults

Not verified:

- motor/controller hardware fault injection
- jam at the final 50/20 Nm thresholds on the robot (covered by simulation)
- physical e-stop during follow (the recorded physical e-stop was during playback)
- a formal deploy-approval record or video
- a vendor-native planner state handoff that does not restart the arm app
- a final 5° calibration table; the recorded table uses 7.5°

## Recorded trajectories

All records below are saved on the robot and are in `recorded` state unless
noted.

| Trajectory | Arms | Points | Duration | Rate | End reason |
|---|---:|---:|---:|---:|---|
| `card-left-homefix-3` | left | 2646 | 132.254 s | 20 Hz | `stopped_by_user` |
| `card-left-fullrange-1` | left | 4339 | 216.904 s | 20 Hz | `stopped_by_user` |
| `card-right-follow-1` | right | 1385 | 69.204 s | 20 Hz | `stopped_by_user` |
| `card-both-follow-1` | both | 1257 | 62.803 s | 20 Hz | `stopped_by_user` |
| `head-left-follow-1` | left | 1779 | 88.905 s | 20 Hz | `stopped_by_user` |
| `resync-left-follow-1` | left | 649 | 32.403 s | 20 Hz | `stopped_by_user` |
| `threshold-measure-1` | left | 2391 | 119.504 s | 20 Hz | `stopped_by_user` |
| `threshold-recheck-1` | left | 3680 | 183.954 s | 20 Hz | `stopped_by_user` |
| `threshold-recheck-2` | left | 818 | 40.852 s | 20 Hz | incomplete: `joint_feedback_duplicate_or_gap` |
| `stall-retry-test` | left | 5805 | 290.211 s | 20 Hz | `stopped_by_user` |
| `duplicate-retry-test` | left | 452 | 22.552 s | 20 Hz | incomplete: `torque_prediction_stale` |
| `limit-feedback-test` | left | 1213 | 60.624 s | 20 Hz | incomplete: `joint_feedback_duplicate_or_gap` |
| `idle-feedback-test` | left | 372 | 18.56 s | 20 Hz | `stopped_by_user` |
| `self-rise-test` | left | 2977 | 148.812 s | 20 Hz | `stopped_by_user` |
| `self-rise-debug-test` | left | 1581 | 79.025 s | 19.99 Hz | `stopped_by_user` |
| `self-rise-fix-test` | left | 4509 | 225.423 s | 20 Hz | `stopped_by_user` |
| `bias-table-test` | left | 2936 | 146.765 s | 20 Hz | `stopped_by_user` |
| `card-left-homefix-2` | left | 46 | 2.252 s | 19.98 Hz | incomplete: `torque_prediction_stale` |
| `1` | left | 2028 | 101.352 s | 20 Hz | incomplete: `card_stopped` |

Incomplete records are retained as negative evidence; they were not used for
playback.

## Head image verification (2026-12-30)

Image `release.261230.b7dbe32` was deployed with teach default-off and the
runtime was then explicitly enabled. The `/work` hashes for `teach.py`,
`board_play.py`, `factory_ros.py` and `native_skills.py` matched branch head
`c1219b5f`.

- `card-both-follow-1` playback at `1x`: completed, 73.178 s, result
  `played`. During playback `info` reported
  `held = {'left': 'playing', 'right': 'playing'}`; after it finished
  `held = {}`. The following `home` reported left `0.0°`, right `0.001°`.
- `head-left-follow-1`: recorded 1779 points over 88.905 s at 20 Hz,
  `max_gap_ms=83`, `stopped_by_user`. Inspect returned `state=completed` and
  the file passed the normal checks. The follow session ran with the estop
  card polling; no `motor_query_busy`, `safety_monitor`,
  `safety_feedback_expired` or `estop_or_fault` error appeared in the driver
  log. `home` returned left `0.004°`, right `0.0°`.
- `head-left-follow-1` playback at `1x`: completed, 103.052 s, result
  `played`. During playback `held = {'left': 'playing'}`; after it finished
  `held = {}`. The following `home` returned left `0.002°`, right `0.0°`.

The card was left test-enabled after the run; the image itself remains
default-off.

## Physical e-stop (2026-12-30, `e0c3facf`)

`head-left-follow-1` was playing back the left arm when the operator pressed
the physical e-stop. The playback ended with:

```text
status=error
error=estop_or_fault_active_or_unknown
held={}
```

All 14 motors reported `control_mode=-1`; no motor error code was set. After
the operator released the e-stop, the estop sensor reported `estop=false`,
`fault=false`, but `teach home` failed with `home_failed:start_failed:
RuntimeError:arm_not_ready:left` and the motors still reported `control_mode=-1`.

The board motion stack was restarted, then the driver was restarted to
reconnect. The controls returned to `control_mode=2`, and `home` completed
with both arms `already_home`. The e-stop stop itself worked; recovery after a
physical e-stop requires the board motion stack to be restarted.

## Factory planner re-sync (2026-12-30)

After a short direct follow, the left shoulder pitch moved from `-1.32` to
`-1.397` rad and the roll from `-0.13` to `-0.1776` rad while the factory
planner still held its old state. Restarting only
`walker-motion.manipulation_robot_app-1` caused no new factory motion action
and no arm movement. A factory `avatar_downward` then succeeded, and the
following `teach home` reported both arms `already_home`; this is the
observable evidence that the arm app restart reloads the current joint state.

The automatic path was then tested on `release.261230.f104e2e6`: `teach home`
completed in 14.1 s while it restarted the arm app and wrote no
`factory-planner-stale` marker. `arm_gesture` accepted `avatar_downward`
afterwards.

## Follow threshold measurement (2026-12-30)

Three left-arm follow sessions recorded per-joint peak push, prediction age
and movement between torque answers:

| Session | Image | Cycles | Duration | Peak push | Max age | Max moved | Waiting |
|---|---|---:|---:|---:|---:|---:|---:|
| `threshold-measure-1` | `25dc036c` | 5977 | 119.5 s | 44.1 Nm | 0.782 s | 2.74° | 0 |
| `threshold-recheck-1` | `e9031b90` | 9199 | 184.0 s | 25.4 Nm | 0.896 s | 3.84° | 99 |
| `threshold-recheck-2` | `0cab8035` | 2046 | 40.9 s | 22.9 Nm | 0.618 s | 3.80° | 0 |

The first peak was on the shoulder roll (`44.1 Nm`); shoulder pitch reached
`28.6 Nm`. `overpushed_cycles` was 0 in all three sessions. With the
shoulder-pitch movement guard at 3° the second session produced 99 waiting
cycles; the guard was therefore set to 4.5° for the first five joints and
3.0° for the wrist joints. The final 4.5° run produced no waiting cycles.

The final guards are `hold_push_nm=50`, `resume_push_nm=20`,
`max_prediction_age_s=1.5`, and `max_moved_since_prediction=(4.5,4.5,4.5,
4.5,4.5,3.0,3.0)`. The hold/resume path was not triggered by these normal
pushes; the jam and fault-injection cases are recorded later. The final recording
ended incomplete with `joint_feedback_duplicate_or_gap`; its telemetry was
still captured, but the trajectory should not be used for playback.

The 50 Nm hold is the measured 44.1 Nm peak plus 13%; while force is above
20 Nm the target remains held, and it resumes only below 20 Nm. The 1.5 s
prediction-age guard bounds the age of the factory torque answer. Observed
stalls were 0.896 s in the threshold sessions, 1.02 s when the old 1.0 s guard
fired, and 1.394 s in a later completed session. While the answer is up to
1.5 s old, `max_moved_since_prediction` limits joint travel since that answer
to 4.5° (first five joints) and 3.0° (wrists); the observed movement was
3.84°.

## Prediction age and duplicate feedback (2026-12-30)

`duplicate-retry-test` ended `torque_prediction_stale` at 22.552 s. At that
time the age guard was 1.0 s; the measured age reached 1.02 s. The guard was
raised to 1.5 s to cover the measured stall; later sessions reached 1.394 s
and still recorded, including `stall-retry-test` at 290.211 s and
`self-rise-test` at 148.812 s.

The recorder now retries a repeated source timestamp for up to 100 ms; a real
gap still ends the recording. `limit-feedback-test` ended
`joint_feedback_duplicate_or_gap` before this retry. The subsequent longer
sessions above were recorded completely.

## Self-rise, hand-stop drop and pose bias (2026-12-30)

The original self-rise reproduced without a hand: at shoulder pitch about
61°, the observer prediction and effort were both about 28.3 Nm, but the
home-learned bias was still -2.94 Nm. `push = load - bias` was therefore
+2.93 Nm. The follower treated that residual as a hand push and raised the
target; because the target speed stayed non-zero, the rest-bias tare never
ran. After release the sign reversed and the target dropped.

A first mitigation retared a small residual while the arm was moving
(`self-rise-fix-test`, 225.423 s). It reduced self-rise, but the moving
estimate absorbed hand force: when the hand stopped, the over-corrected bias
became a negative push and the target dropped. That heuristic was replaced
by the static pose table below.

## Pose-dependent bias table (2026-12-30)

`calibrate_bias` moves one arm from home through a static shoulder-pitch
sweep with no hand, samples `predicted - effort` for 0.6 s at each point, and
restores the arm home. The grid is 7.5°: nine points from home to +60°
(left) or -60° (right) relative. Both arms were calibrated on
`release.261230.eba65199`; the saved table is
`/opt/phanthy-motus/data/cruzr_y1/teach/bias_table.json`.

Left shoulder-pitch bias values:

| Pitch | Bias |
|---:|---:|
| -75.6° | -3.128 Nm |
| -60.6° | -3.574 Nm |
| -45.6° | -2.774 Nm |
| -30.6° | -1.766 Nm |
| -15.6° | -0.776 Nm |

The right arm has different values (for example -5.456 Nm at home and
-6.398 Nm at +15.6°), so each arm is calibrated separately. On follow the
table is applied by current shoulder pitch; moving-retare is disabled when a
table is present. The initial rest measurement is kept as a payload/pose
offset.

`bias-table-test` then recorded 146.765 s / 2936 points at 20 Hz. The operator
reported immediate hand-following; the earlier self-rise and hand-stop drop
were not reported in this session. The table was not re-tared while moving.

A 5° grid with 1.5–2 s per-point sampling is the recommended production
calibration; it was not run. The 15° grid used earlier had up to 0.267 Nm
left / 0.199 Nm right interpolation error at omitted points, while the 7.5°
table is estimated at roughly 0.04–0.07 Nm. The home point differed by about
0.47 Nm between the two calibration runs, so repeatability and longer
sampling matter as much as grid density.

## Jam and fault injection (2026-12-30)

The final 50/20 Nm hold/resume path is covered in simulation by
`test_an_unlikely_push_holds_and_following_goes_on_without_letting_go`:
80 and 200 Nm hold the target, 30 Nm keeps it held, and 10 Nm resumes it.
Hand force alone peaked at 44.1 Nm, so the real-machine jam test used lower
thresholds.

`jam-hold-test` used hold 5 / resume 3 Nm and was too stiff: normal raising
force triggered hold immediately. It was discarded. `jam-hold-test2` used
hold 20 / resume 8 Nm. With one hand blocking and one pushing, shoulder pitch
reached -21.7 Nm: `hard=true`, target held at 62.06°. After force dropped
below 8 Nm, `hard=false` and the target resumed. The operator was still
pressing downward afterward, so the following descent was the negative push,
not a fault. The final 50/20 Nm threshold was not jammed physically; that
state machine is covered by simulation, and the real test covers the sensor
and state-machine path.

Board-session faults:

- SIGTERM to the runner (`fault-session-loss-test`): the card marked the
  recording incomplete with `hand_guiding_ended:stopped`, cleared `held`, and
  returned to ready. The arm held its last targets; no motion was commanded.
- SIGKILL to the runner (`fault-runner-kill-test`): the card returned
  `hand_guiding_stop_unconfirmed:ssh_exit:137` and kept `held={left:
  following}`. The arm stayed under position control at its last targets and
  no motion was commanded. Recovery required restarting the driver. This is
  the existing fail-closed stop-confirmation behavior.
- The physical e-stop was already verified during playback; it was not
  repeated during follow. Unit tests cover stale prediction (1.5 s), invalid
  and duplicate/gap feedback, `arm_does_not_follow`, and a slow safety monitor.
  Motor/controller hardware fault injection remains pending.

## Follow and home

### Left arm

- `card-left-homefix-3` recorded 2646 points over 132.254 s at 20 Hz.
- Playback at `1x`: `played`, backend `board`, 2646 points, 152.748 s.
- Card `home` after playback: completed; left arm returned home.

### Right arm

- `card-right-follow-1` recorded 1385 points over 69.204 s at 20 Hz.
- Card `home`: right arm moved home; left arm skipped as `already_home`;
  final deviations left `0.0°`, right `0.0°`.

### Both arms

- `card-both-follow-1` recorded 1257 points over 62.803 s at 20 Hz.
- Card `home`: both arms moved; final deviations left `0.0°`, right `0.001°`.
- Playback at `1x`: `completed`, result `played`, backend `board`, 1257
  points; observed total times included 73.659 s, 73.266 s and 73.358 s
  (the board session adds startup time to the 62.803 s recording).
- Playback to the end of the record was performed without following it with
  `home`; both arms were left at the recorded end pose for the shutdown
  self-check below. Afterwards `home` returned both arms to home with final
  deviations left `0.0°`, right `0.001°`.

## Playback cancellation

- A first cancellation at about 10 s hit the board session before the
  recorded motion began; the play action returned
  `error: playback_cancelled`, but both arms were still home. This was not
  accepted as a mid-motion test.
- A second run stopped after about 45 s, while the recording was moving:
  - play action ended with `status=error`, `result={"error":"playback_cancelled"}`
  - the following card `home` reported both arms as `arms: ["left","right"]`
    and `skipped: {}`, i.e. both arms had actually moved from home
  - final deviations left `0.0°`, right `0.001°`

## Chassis mode

- The chassis was switched with the factory `rosa.hardware.grpc.Chassis`
  service: `Park` changed it to `CHASSIS_MODE_PARKED`.
- While parked, the card `home` action passed the safety gate and completed
  with both arms skipped as `already_home`.
- The chassis was returned to `CHASSIS_MODE_AUTONOMOUS` before the later
  tests.

## Power-off self-check

The teach card was enabled and the arms were at the end pose of
`card-both-follow-1`. The operator attempted a normal power-off.

First result: the self-check did not pass. Android `logcat` showed:

```text
PowerActionViewModel: 负载检测失败: attempt=.../50
common.RemoteException: UNAVAILABLE
  at rosanext.motion.grpc.GrpcActionExecutorProxy.hasPayload
```

Root cause found on the motion board:

- `walker-task.grpc_rosa_bridge-1` had exited after a SIGSEGV in
  `rosa_bridge`.
- The container had `exit=0` and `restart=on-failure`, so it had not been
  restarted by Docker.
- `hasPayload` therefore remained unreachable and the power-off self-check
  failed after 50 retries. The arm pose was not the cause.

After restarting `walker-task.grpc_rosa_bridge-1`, its logs showed the
`ActionExecutor` gRPC service accepting client connections again. With the
card still enabled and the arms at the recorded end pose, the operator
retried power-off and reported that the self-check passed.

The bridge failure is a factory-side service crash; it is recorded here
because it affected the test result, not as a teach-card fix.

## Changes after the tested image

The 2026-12-29 runs used `release.261229.47697db`. Later commits on this
branch:

- `639928fa` removed the unsupported factory mode from the teach card
  interface.
- `1d28133a` removed the dead factory playback and internal lead-through
  paths, removed a playback-runner no-op, and updated tests and documentation.
- The current branch also changes arm-safety polling to one persistent
  actuator-state subscription and removes the now-unused lead-through exit
  exemption from the workflow gate.
- Later 2026-12-30 commits retry duplicate joint feedback, raise the measured
  prediction-age guard to 1.5 s, add the pose-dependent torque-bias table and
  its `calibrate_bias` action, and remove the temporary torque-debug telemetry.

The 2026-12-30 runs above repeated the board follow/play/home paths and the
later bias-table and retry changes on newer images.

## Factory lead-through attempt

The card previously offered `mode=lead_through`. An attempt to start the
factory tasks on the left arm showed that the task exists but the robot
firmware rejects this version:

```text
[meta_lead_through.cpp:15]: MetaLeadThrough node is created, bt_node_name:
                           lead_through_start_left_arm
[lead_through.cpp:14]: arm_name: left_arm
[lead_through.cpp:20]: robot_version: avatar_v1
[lead_through.cpp:24]: robot version is not supported
[lead_through.cpp:44]: LeadThrough init Failed
```

The corresponding stop task failed for the same reason. Motor diagnostics
remained normal (all 14 motors `control_mode=2`, no errors), and no arm
motion occurred. The card software reservation was cleared by restarting the
driver; the factory lead-through code was then removed from the teach card.

## Current safety limits and open items

- Follow limits are based on the three recorded sessions above:
  `hold_push_nm=50`, `resume_push_nm=20`, `max_prediction_age_s=1.5`, and
  `max_moved_since_prediction=(4.5,4.5,4.5,4.5,4.5,3.0,3.0)`. The normal-push
  peak was `44.1 Nm`; hold/resume was exercised on the robot at temporary
  20/8 Nm thresholds and the final 50/20 Nm path is covered by simulation.
  A physical jam at the final thresholds is still pending.
- **Before enabling the card, record a physical jam at the shipped 50/20 Nm
  thresholds.** The 20/8 Nm temporary-threshold jam exercised the sensor and
  state-machine path, but it is not a substitute for that final-threshold
  test.
- Follow uses the measured shoulder-pitch bias table when one is present. The
  current left and right tables each have nine points measured at 7.5°
  intervals. Without a table, follow falls back to the initial rest bias and
  the old moving-retare path. After changing the payload or hardware, run
  `calibrate_bias` for that arm before production use; a 5° grid with longer
  sampling is recommended for the final table.
- The teach path writes the vendor command buffer directly and bypasses the
  factory planner. After a direct teach session the driver marks the planner
  stale, restarts `walker-motion.manipulation_robot_app`, waits for it to
  reload the current joint state, and clears the marker. If that restart
  fails, the marker remains and `arm_gesture` refuses until a robot reboot.
  There is still no vendor-native planner handoff without restarting the app.
- The safety-monitor test was added for a slow `check_safety()` read: the
  recorder must end `incomplete` rather than continue. The shared arm-safety
  subscription removes the previous per-poll WebSocket/lock overlap with the
  estop card; the real-robot timing budget still needs measurement.
- If the board runner is killed abruptly (SIGKILL), the card cannot confirm
  that the session stopped: it reports
  `hand_guiding_stop_unconfirmed:ssh_exit:137` and keeps the arm held until
  the driver is restarted. The arm remains under position control at its last
  targets; this is the current fail-closed behavior.
- The card remains default-off in the image and is absent from
  `driver.yaml`; enabling it requires both the config flag and the manifest
  entry.
- The board SSH host key is recorded on first use with `ssh-keyscan` and is
  checked on later connections, but it has not been compared with an
  out-of-band robot fingerprint.
