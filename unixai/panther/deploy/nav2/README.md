# Panther Nav2 rotation recovery

The Panther Nav2 MPPI configuration in the deployment target may allow
negative `vx`, so the local controller can choose reverse motion even when the
global path does not require it. The default recovery tree may also contain a
`BackUp` action.

`apply_no_reverse_policy.py` retains its legacy filename but changes the
deployed host files to a forward-first policy with limited safe reverse:

- `navigate_to_tag` and `navigate_to_pose` use the position-only
  `SmacPlanner2D` as the default planner; route mode remains unchanged.
- `FollowPath` uses `nav2_rotation_shim_controller::RotationShimController`
  with MPPI as the primary controller.
- The robot turns in place toward the path before normal follow-path control
  when the heading error exceeds about 1.15 degrees.
- `rotate_to_goal_heading` is disabled, so a matching final yaw cannot suppress
  the in-place turn toward the path direction.
- During successful path following, MPPI may reverse at no more than
  `0.10 m/s` (`vx_min: -0.10`). This supports final approaches where the goal
  is behind the robot without permitting high-speed reverse motion. MPPI
  trajectories remain subject to full-footprint collision checking.
- MPPI uses `PreferForwardCritic` with a `20.0` weight. Forward
  trajectories are preferred while the robot is more than `0.5 m` from the
  goal, with slow reverse remaining available as a final fallback.
- `PathAlignCritic.use_path_orientations` is enabled because the supervisor
  replaces SmacPlanner2D's empty orientations with the tangent of each planned
  segment. The controller therefore follows the same oriented geometry that
  was validated before `FollowPath` was sent.
- `general_goal_checker.xy_goal_tolerance` is set to `0.15 m`. Before the
  supervisor declares arrival, it rechecks the robot position against the
  target; if the final rotation drifted outside tolerance, it replans up to
  ten times.
- Lateral and diagonal motion is capped at `0.15 m/s` with
  `0.3 m/s^2` lateral acceleration.
- MPPI `CostCritic.consider_footprint` is set to `true`, so trajectories are
  checked with the configured full footprint rather than only a center-point
  approximation.
- Global and local costmap `robot_radius` values are set to `0.395 m`.
- Local and global costmap `inflation_radius` values are set to `0.47 m` so
  the planner receives a conservative centerline corridor.
- The global planning costmap uses an empty footprint, so it uses the
  `0.395 m` circular radius.
- The global planning costmap adds a separate `clearance_layer` using a
  second `InflationLayer` with `inflation_radius: 0.90` and
  `cost_scaling_factor: 1.5`. It adds ordinary traversable cost outside the
  `0.47 m` safety inflation band so the planner prefers corridor centers
  without creating new lethal cells.
- The local control costmap keeps the 0.45 m by 0.65 m rectangular footprint.
- `SmacPlanner2D.allow_unknown` is set to `false`.
- Local and global costmaps use `track_unknown_space: true`, preserving unknown
  cells as non-free space.
- The complete wrapped `BackUp` recovery branch is removed, so a planner
  failure does not invoke Nav2's standalone `BackUp` action. This does not
  disable bounded safe reverse in the `controlled_spatial` footprint escape.
- The Nav2 behavior tree clears the costmaps and performs one
  collision-checked 360-degree in-place search per goal attempt.
- If the search cannot complete because the footprint sweep is blocked, the
  recovery fails and navigation stops; it does not continue to another spin.
- After a successful search, the robot waits 3 seconds before replanning.
- The 5-second obstacle hold belongs to the `controlled_spatial` Nav2
  supervisor, not the behavior tree, so it is not applied twice.
- The supervisor owns the five-attempt obstacle episode, clears stale costmap
  data, plans and validates a new path, and then sends that path to
  `FollowPath`. It never delegates to a second Nav2 planner after validation.

## Rotation footprint

The patch sets a `0.395 m` robot radius and `0.47 m` inflation radius. The
global planning costmap uses an empty footprint, so SmacPlanner2D plans with
the circular radius. The local control costmap keeps the arms-stowed
`0.45 m by 0.65 m` rectangular footprint, so MPPI checks the actual body shape at
runtime.

The controlled-spatial driver validates every planned path and rotation sweep
against the same `0.45 m by 0.65 m` rectangular envelope. The `0.395 m` planner
radius is the rectangle's half-diagonal, so SmacPlanner2D treats the body
conservatively for every possible yaw. Physical footprint rejection uses
`collision_cost_threshold: 254`; inflated cost 253 is not treated as a solid
wall.

Review a deployment with a dry run first:

```bash
python3 deploy/nav2/apply_no_reverse_policy.py \
  --params-file /opt/ros/humble/share/unix_nav_bringup/params/mh3_nav2_params_scan.yaml \
  --behavior-tree /opt/ros/humble/share/unix_nav2_bt_navigator/behavior_trees/navigate_w_recovery_and_replanning_only_if_path_becomes_invalid_undock.xml
```

The normal host-localization installer can apply this policy as part of its
explicit deployment workflow:

```bash
sudo bash ../localization/install_host_localization.sh \
  --map-name <map_name> \
  --lidar-mode front \
  --apply-nav2-policy
```

The installer refuses to proceed unless `--apply-nav2-policy` or
`--skip-nav2-policy` is chosen explicitly. The apply path dry-runs this script
first and writes backups under
`/home/unix_ai/panther_runtime_backups/nav2_policy_<timestamp>/`.

Apply with a fresh backup directory:

```bash
python3 deploy/nav2/apply_no_reverse_policy.py \
  --params-file /opt/ros/humble/share/unix_nav_bringup/params/mh3_nav2_params_scan.yaml \
  --behavior-tree /opt/ros/humble/share/unix_nav2_bt_navigator/behavior_trees/navigate_w_recovery_and_replanning_only_if_path_becomes_invalid_undock.xml \
  --backup-dir /home/unix_ai/panther_runtime_backups/nav2_no_reverse_$(date +%Y%m%d_%H%M%S) \
  --apply
```

The behavior tree remains safety-oriented: it clears costmaps, spins, and
waits; it no longer invokes the standalone `BackUp` action. Bounded safe
reverse remains available through MPPI final approach control and the
`controlled_spatial` footprint escape. Restart the host navigation launch after
applying so the controller plugin and behavior tree are loaded again. Do not
apply this during an active goal.
