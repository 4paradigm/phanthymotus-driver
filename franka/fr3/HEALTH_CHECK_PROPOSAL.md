# FR3 health_check

Use `summary` or `info` to inspect sessions already opened by joint_states,
joint_control or gripper. The card opens no FCI or Hand connections and
does not change session ownership. With PNP, only the current controller's
bound arms are reported. Without PNP, results are grouped by active robot IP.

- `robots[].arm` includes mode, control status, joint torques, end-effector
  transform, feedback age, realtime flags and sample timing when available.
  `current_errors` is libfranka's boolean fault indicator. Older readers
  and limited PNP streams may omit fields, shown as null.
- `robots[].ready` requires a connected, idle, control-ready arm with an
  explicit clear fault indicator. Top-level readiness covers all listed arms
  and is false for an empty list. It never authorizes motion.
- `robots[].hand.ready` is independent. Homing follows the existing Hand
  rule of a positive measured maximum width. Missing or stale sessions
  provide no physical readings.

Physical verification pending. Compare arm and Hand reports against the
controller and confirm that stopping the diagnostic leaves active readers intact.
