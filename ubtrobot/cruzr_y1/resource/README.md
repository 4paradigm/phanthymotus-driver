# Y1 joint-chain resource

`cruzr_y1.urdf` is the factory `avatar_v1/avatar_v1.urdf` read from
`/opt/walker/avatar_description/share/avatar_description/urdf/` in the robot's
existing motion container, with line endings normalized to LF and trailing
whitespace removed. Model parameters are unchanged. Original source SHA256:
`1e9ce42895d86d69d7a172d2a0ef1dae9f3ce2b801074973bea1c2dda4d3be42`.

It contains 19 joints. All 15 observed `/mc/joint_states` names match, including
14 arm joints and the prismatic lift. Unmeasured joints are not filled with
invented states. This checks the names and kinematic tree, not full calibration
or equivalence to every planner model: the installation also contains spherical
planning URDFs. Override `plugins.model.urdf_path` or `CRUZR_Y1_URDF_PATH` for
another verified robot revision/calibrated model.

The 40 mesh references remain unchanged. Mesh files are not distributed here;
the framework's joint-chain renderer uses URDF origins/axes and simple bones,
not those meshes. This is sufficient for joint visualization, not a complete
textured robot model. No robot recording or credentials are included.

Normalized resource SHA256: `355e27377063c44002d352c11bd558aa0bbf013de785c453be173e39cc854417`.

Like the Panther driver, skeleton samples carry stable URDF joint indices and
a source-model hash. Prismatic positions remain metres. The current frontend
skips prismatic bones. The model tool therefore returns a display-only fixed
transform at the latest measured lift position, with separate source/display
hashes, snapshot time and positions. Before the first sample it uses the source
reference pose and marks that joint as reference-only. The file here remains
authoritative and unchanged. Reload the joint diagram after lift movement;
this workaround supplies a visible trunk, not live prismatic animation, and
never turns metres into angles.


The native JointControlService ID `joint-torso-lift` maps explicitly to
`prismatic_joint` in this URDF and the factory ROS joint feed: position scale 1,
offset 0, metres. The observed native and ROS readings both measured about
0.38 m. Hardware configuration permits [-0.4, 0.43] m, while this source model
permits [-0.35, 0.4] m. Driver control uses the intersection (and any narrower
operator limits), with an independent worker guard before SetTargets. The
original URDF limits are not widened. Position/limit validation is not a
physical lift-motion or calibration acceptance test.
