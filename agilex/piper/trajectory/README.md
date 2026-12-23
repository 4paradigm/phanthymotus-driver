# PiPER IK trajectory preview

This plugin reuses the existing PiPER runtime's passive monitor snapshot and
the upstream URDF. Enable `trajectory.enabled` in the PiPER driver configuration
to expose `piper_trajectory`. Set `trajectory.right_can_interface` only after
identifying the physical right arm on site.

The `get_status` action checks the current feedback and `preview` computes
an XZ-plane figure eight relative to the measured starting pose. Preview
reports sampled joint angles and a proposed servo duration. The virtual TCP
and sampled capsule collision model require physical calibration and additional
validation before motion. The plugin has no motion command or CAN ownership.

The servo adapter prepares frames for the previously inspected 20 Hz
PiPER servo protocol. ROS loopback and dual-arm simulation code are kept in
`tests/piper_trajectory`. They are not started by the production plugin.

Run the offline regression suite from the repository root:

```sh
python -m unittest discover -s tests/piper_trajectory -t tests
```

Physical feedback, deployed collision geometry, continuous execution and
stop behavior still require robot-side validation.
