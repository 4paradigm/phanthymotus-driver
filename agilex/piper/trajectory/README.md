# PiPER IK trajectory preview

This plugin reuses the existing PiPER runtime's passive monitor snapshot and
the upstream URDF. Enable `trajectory.enabled` in the PiPER driver configuration
to expose `piper_trajectory`. The current Shanghai test configuration binds the
physically verified left arm to `can_b` in both `can_interface` and
`trajectory.target_can_interface`, with `trajectory.target_arm: left`.
Older right-arm configurations using `trajectory.right_can_interface` remain supported.
The robot-specific binding must be reviewed before general deployment.

The `get_status` action checks the current feedback and `preview` computes
an XZ-plane figure eight relative to the measured starting pose. Preview
reports sampled joint angles and a proposed servo duration. The virtual TCP
and sampled capsule collision model require physical calibration and additional
validation before motion.

Use `execution_readiness` for an explicit list of current blockers.
`get_status` also reports joint limits and the modeled XYZ position when
feedback is valid. `preview` checks the full resampled command sequence against
the configured workcell and reports the result without submitting commands.
A ready preflight is only a software check of feedback and the static model.
Readiness reports the joint number, measured angle and effective limit for
out-of-range joints. Preview also returns sampled capsule envelopes for all
links and moving links in base-frame millimetres. These envelopes describe
the proposed model trajectory and are useful when surveying the actual cell;
they do not establish safe workspace dimensions.

The execution path is opt-in through `trajectory.execution_enabled` and
the existing driver motion permission. It uses the shared runtime operation
gate, requires an already connected and enabled arm, and does not automatically
connect, enable or switch modes. The operator must provide the measured
`workspace_mm` and `obstacles_mm` boxes (two XYZ millimetre corners per box)
in the active arm's base frame. Include the parked other arm and fixtures, and
set `table_z_mm` to the measured support surface height. Fixed base contact
with the support plane is allowed; moving link capsules are checked against
the table separately. Do not include the support plane as an obstacle box
intersecting the fixed base.
Verify the actual installed TCP and enclosure on site. The capsule proxy and
static boxes cannot detect people or a moving left arm.

Preflight with `preview`; the returned `offline_servo_timing.proposed_ms` provides
the duration to accept. The `execute` action takes the same path parameters,
`accepted_ms` and explicit `confirm_motion: true`. The worker recalculates the
plan from recent feedback, checks the time and all frames, claims the shared
driver operation, then streams joint targets at no more than 20 Hz and 1%
speed with fresh tracking feedback. A missed deadline, an invalid state or a
tracking error aborts the sequence. Poll `execution_status`; use
`cancel_execution` to stop further targets. When a command has already been
attempted, the worker attempts a measured hold where permitted and reports
`stop_unconfirmed` until the operator verifies stationary feedback.

The servo adapter prepares frames for the previously inspected 20 Hz
PiPER servo protocol. ROS loopback and dual-arm simulation code are kept in
`tests/piper_trajectory`. They are not started by the production plugin.

Run the offline regression suite from the repository root:

```sh
python -m unittest discover -s tests/piper_trajectory -t tests
```

Physical feedback, deployed collision geometry, continuous execution and
stop behavior still require robot-side validation. Keep execution disabled
until the robot master has verified the installation and stop behavior.
