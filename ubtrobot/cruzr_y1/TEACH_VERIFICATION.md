# Teach card real-machine verification

Test dates: 2026-12-29 (`47697db`), 2026-12-30 (`b7dbe32`)
Robot: Cruzr Y1  
Driver images: `release.261229.47697db`, `release.261230.b7dbe32` (teach default-off)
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

Not verified:

- physical e-stop while an arm is moving
- fault injection on the arm, board or chassis
- a formal deploy-approval record or video
- factory-planner state handoff after direct command-buffer writes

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
| `card-left-homefix-2` | left | 46 | 2.252 s | 19.98 Hz | incomplete: `torque_prediction_stale` |
| `1` | left | 2028 | 101.352 s | 20 Hz | incomplete: `card_stopped` |

The two incomplete records are retained as negative evidence; they were not
used for playback.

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

The board follow/play/home runners themselves were not changed after
`47697db`. The 2026-12-30 run above repeated those paths at the current head
code (`b7dbe32` image).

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

- Follow limits currently include `hold_push_nm=50`, `resume_push_nm=20`,
  shoulder-pitch prediction slack 5° and `max_prediction_age_s=2.0`. These
  values came from tuning trials and need a measured rationale/re-verification
  before they are considered final safety limits.
- The teach path writes the vendor command buffer directly and bypasses the
  factory planner. The current code now writes a persistent
  `factory-planner-stale` marker and makes `arm_gesture` refuse until a robot
  reboot; a real vendor planner handoff is still not implemented.
- The safety-monitor test was added for a slow `check_safety()` read: the
  recorder must end `incomplete` rather than continue. The shared arm-safety
  subscription removes the previous per-poll WebSocket/lock overlap with the
  estop card; the real-robot timing budget still needs measurement.
- The card remains default-off in the image and is absent from
  `driver.yaml`; enabling it requires both the config flag and the manifest
  entry.
