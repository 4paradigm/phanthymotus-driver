# PiPER garment-folding demonstration

This module records an operator-guided garment fold on one or both PiPER arms
and replays the recorded joint-space motion through the already-running driver.
It is deliberately independent of the front-camera pixel-to-base calibration:

- The sleeve grasp and fold points were outside the validated table-plane
  calibration hull, so the fold motion is captured and replayed in joint space
  instead of being generated from pixel keypoints.
- Keypoint detection and RGB-D metadata remain useful for review and for the
  wrist-camera pickup gate, but they are not a prerequisite for replay.
- The replay path never opens a second CAN connection. It only calls the active
  `arm_control` MCP runtime (`set_joints`, `set_gripper_opening`, `get_status`,
  `stop_motion`), so the driver remains the sole CAN owner and permission gate.

## Fold workflow

1. Put the garment at the fixed table position, with the arm(s) at the recorded
   start pose and grippers open.
2. Start passive capture for each arm:
   ```bash
   docker exec -it embodied-piper-dual-system bash -lc \
     'source /opt/ros/humble/setup.bash && python3 \
      /opt/phanthy-motus/data/piper_dual/garment_demo.py capture --arm A'
   ```
   Use `--arm B` for the second arm. The recorder only subscribes to the arm's
   joint-state topic and wrist JPEG topic; it never sends motion commands.
3. At the `demo>` prompt, run `start`, guide the arm to the grasp pose and mark
   `pregrasp`. Close the gripper, then `mark gripper_close` (the measured opening
   is read from `arm_control`; an explicit width such as `mark gripper_close 15`
   is accepted). Guide a small lift and `mark lifted`.
4. Guide the fold and mark `fold_start`, then `fold_end`. Open the gripper and
   `mark gripper_open`, then `mark complete`, `stop` and `quit`.
5. Keep the garment at the same pose for the other arm, if doing a two-arm
   demonstration. Record the other arm in a separate session with `--arm B`.
6. Preview or execute replay:
   ```bash
   # Preview only; writes replay_plan.json and sends no motion.
   sudo python3 /opt/phanthy-motus/data/piper_dual/garment_demo.py replay \
     /opt/phanthy-motus/data/piper_dual/garment_demos/<session> --arm A

   # Execute after clearing the workspace.
   sudo python3 /opt/phanthy-motus/data/piper_dual/garment_demo.py replay \
     /opt/phanthy-motus/data/piper_dual/garment_demos/<session> --arm A \
     --workspace-clear --operator-present --execute --speed-percent 5

   # Two arms together: synchronized approach, grip, lift, gate, fold, release.
   sudo python3 /opt/phanthy-motus/data/piper_dual/garment_demo.py replay-dual \
     --session-a <A-session> --session-b <B-session> \
     --workspace-clear --operator-present --execute --speed-percent 8
   ```

Every session stores `demo.json`, incrementally persisted `samples.jsonl` and
`events.jsonl`, plus wrist JPEG frames under `wrist_frames/`. If capture is
interrupted, rebuild `demo.json` without inventing samples:

```bash
docker exec embodied-piper-dual-system python3 \
  /opt/phanthy-motus/data/piper_dual/garment_demo.py recover <session>
```

## Wrist-camera pickup gate

After `lifted` and before any fold waypoint, the replay captures wrist frames
and runs DeepFashion2 segmentation on pre-grasp versus post-lift frames. The gate
requires clothing near the gripper region in at least three post-lift frames, at
least 12% image-area coverage, and a confidence improvement when the garment was
already visible before grasp. Ambiguous results fail closed and call
`stop_motion`; folding does not start. The result is named `likely_picked`
because this is visual evidence, not a force or tactile guarantee.

All DeepFashion2 garment labels (shirts, outwear, trousers, skirts and dresses)
are accepted so slight misclassification after lifting does not cause a false
negative. The R2 detector is pre-warmed in an isolated `--network none`
container before replay starts; pre-grasp frames are inferred during approach,
so the pause at lift is reduced to roughly two seconds. Override the image,
weights, confidence and frame counts with the CLI options shown by
`... replay --help`.

Analyze an existing session inside the R2 image:

```bash
docker run --rm --network none \
  -v /opt/phanthy-motus/data/piper_dual/garment_demo.py:/scripts/garment_demo.py:ro \
  -v /opt/phanthy-motus/models/garment:/models:ro \
  -v /opt/phanthy-motus/data/piper_dual/garment_demos/<session>:/session \
  --entrypoint python3 agilex-piper:garment-20261215-r2 \
  /scripts/garment_demo.py analyze /session \
  --weights /models/deepfashion2_yolov8s-seg.pt
```

## Replay and trajectory optimization

- RDP simplification in six-dimensional joint space (default 2 degrees per event
  segment) removes stationary waits and hand jitter while preserving key path
  corners; `--simplify-deg` controls the tolerance.
- Interpolation bounds each command to at most 12 degrees/axis by default.
- `--clamp-limits` clamps targets to the runtime's reported joint limits with a
  0.5-degree tracking margin. This is required for demonstrations where a
  manually taught J5 exceeded the software limit (PiPER J5 effective limit is
  about +/-69.9 degrees; the controller rejects or stalls larger CAN targets).
- `--speed-percent` is passed to the runtime's `set_joints` and defaults to 5.
- Gripper close accepts contact-limited closure within 3 mm of the recorded
  width (for example, closing to 3.0 mm when the target was 2.0 mm because cloth
  is in the jaws). Gripper open accepts a measured opening within 3 mm of the
  runtime limit. Other gripper errors still abort replay.
- The runtime must report motion permission, fresh fault-free feedback, an idle
  task, and a current pose within 12 degrees/axis of the demo start. On any
  failure or timeout the adapter requests `stop_motion` and never retries motion.

Example A/B station results (kept outside the repository as artifacts):

- A session: 2907 raw samples compacted to 29 keyframes; pickup gate 3/3 frames,
  confidence 0.4007.
- B session: 2316 raw samples compacted to 94 keyframes; pickup gate 3/3 frames,
  confidence 0.7167.
- Dual replay executed both arms: both gates passed, both grippers opened, and
  `complete` was reached with no controller fault.

## Compacting recorded trajectory data

Raw capture runs at about 5 Hz and can contain long waits and operator hand
jitter. Compact a completed session without losing its events or wrist evidence:

```bash
docker exec embodied-piper-dual-system python3 \
  /opt/phanthy-motus/data/piper_dual/garment_demo.py compact <session> \
  --simplify-deg 2
```

The command rewrites `samples` in `demo.json` to RDP keyframes, keeps all seven
event marks and wrist-frame metadata unchanged, and writes compacted
`samples.jsonl`. The original manifest and incremental log are preserved as
`demo.full.json.gz` and `samples.full.jsonl.gz`. Replaying an already compacted
session is supported; running `compact` again is refused so backups cannot be
overwritten.

`replay_demo()` remains the callback API for unit tests or in-process callers.
Both CLI replay paths default to preview and require explicit execution flags.
