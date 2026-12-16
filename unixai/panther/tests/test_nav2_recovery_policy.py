import sys
import unittest
from pathlib import Path


sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1] / "deploy" / "nav2"),
)

from apply_no_reverse_policy import patch_behavior_tree, patch_params


PARAMS = """\
controller_server:
  ros__parameters:
    general_goal_checker:
      stateful: true
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.25
      yaw_goal_tolerance: 0.10
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      vx_max: 0.4
      vx_min: -0.4
      wy_min: -1.0
      vy_max: 0.4
      vy_min: -1.0
      vy_std: 0.3
      ay_max: 1.5
      ay_min: -1.5
      CostCritic:
        consider_footprint: false
        critical_cost: 300.0
      critics: ["ConstraintCritic", "TwirlingCritic"]
      PathAlignCritic:
        enabled: true
        use_path_orientations: true
      TwirlingCritic:
        enabled: true
        twirling_cost_power: 1
    controller_frequency: 30.0
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased_SmacPlannerLattice", "GridBased_SmacPlanner2D_Planner", "GridBased_StraightLinePlanner"]
    GridBased_SmacPlannerLattice:
      allow_unknown: true
    GridBased_SmacPlanner2D_Planner:
      allow_unknown: true
      cost_travel_multiplier: 2.0
local_costmap:
  local_costmap:
    ros__parameters:
      track_unknown_space: false
      # footprint: "legacy"
      robot_radius: 0.25
      inflation_layer:
        inflation_radius: 0.55
global_costmap:
  global_costmap:
    ros__parameters:
      track_unknown_space: false
      plugins: ["static_layer", "inflation_layer"]
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.55
      # footprint: "legacy"
      robot_radius: 0.25
"""

TREE = """\
<root>
  <PlannerSelector default_planner="GridBased_SmacPlannerLattice"/>
  <RecoveryNode number_of_retries="5" name="NavigateRecovery">
    <RoundRobin name="RecoveryActions">
      <ClearEntireCostmap name="ClearingActions" service_name="clear"/>
      <Sequence name="SpinRecoveryWithChineseLog">
        <Spin name="SpinRecovery" spin_dist="1.57"/>
      </Sequence>
      <Wait name="WaitRecovery" wait_duration="5"/>
      <Sequence name="BackUpRecoveryWithChineseLog">
        <UnixRecoveryLog message="执行倒退脱困" level="warn"/>
        <BackUp name="BackUpRecovery" backup_dist="0.30" backup_speed="0.05"/>
        <UnixRecoveryLog message="倒退动作结束" level="info"/>
      </Sequence>
    </RoundRobin>
  </RecoveryNode>
</root>
"""


class Nav2RecoveryPolicyTest(unittest.TestCase):
    def test_params_allow_slow_reverse_while_following_path(self):
        patched = patch_params(PARAMS)
        self.assertIn(
            'plugin: "nav2_rotation_shim_controller::RotationShimController"',
            patched,
        )
        self.assertIn(
            'primary_controller: "nav2_mppi_controller::MPPIController"',
            patched,
        )
        self.assertIn("rotate_to_goal_heading: false", patched)
        self.assertIn("angular_dist_threshold: 0.02", patched)
        self.assertIn("angular_disengage_threshold: 0.02", patched)
        self.assertNotIn("angular_dist_threshold: 0.1", patched)
        self.assertIn('"PreferForwardCritic", "TwirlingCritic"', patched)
        self.assertIn("PreferForwardCritic:\n", patched)
        self.assertIn("cost_weight: 20.0", patched)
        self.assertIn("threshold_to_consider: 0.5", patched)
        self.assertIn("use_path_orientations: true", patched)
        self.assertNotIn("use_path_orientations: false", patched)
        self.assertIn("cost_weight: 15.0", patched)
        self.assertIn("offset_from_furthest: 15", patched)
        self.assertIn("xy_goal_tolerance: 0.15", patched)
        self.assertNotIn("xy_goal_tolerance: 0.10", patched)
        self.assertNotIn("xy_goal_tolerance: 0.25", patched)
        self.assertIn("vx_min: -0.10", patched)
        self.assertIn(
            'planner_plugins: ["GridBased_SmacPlanner2D_Planner"]',
            patched,
        )
        self.assertIn("cost_travel_multiplier: 4.0", patched)
        planner_2d = patched.split(
            "GridBased_SmacPlanner2D_Planner:", 1)[1].split(
                "local_costmap:", 1)[0]
        self.assertIn("allow_unknown: false", planner_2d)
        self.assertNotIn("allow_unknown: true", planner_2d)
        self.assertNotIn("allow_unknown: true", patched)
        self.assertEqual(patched.count("track_unknown_space: true"), 2)
        self.assertNotIn("track_unknown_space: false", patched)
        self.assertNotIn("vx_min: 0.0", patched)
        self.assertNotIn("vx_min: -0.20", patched)
        self.assertNotIn("vx_min: -0.4", patched)
        for line in ("vy_max: 0.15", "vy_min: -0.15", "vy_std: 0.02",
                     "ay_max: 0.3", "ay_min: -0.3"):
            self.assertIn(line, patched)
        self.assertEqual(patched.count("inflation_radius: 0.47"), 2)
        self.assertIn(
            'plugins: ["static_layer", "inflation_layer", "clearance_layer"]',
            patched,
        )
        self.assertIn("clearance_layer:\n", patched)
        clearance = patched.split("clearance_layer:", 1)[1]
        self.assertIn(
            'plugin: "nav2_costmap_2d::InflationLayer"', clearance)
        self.assertIn("enabled: true", clearance)
        self.assertIn("inflation_radius: 0.90", clearance)
        self.assertIn("cost_scaling_factor: 1.5", clearance)
        self.assertIn("inflate_unknown: false", clearance)
        self.assertNotIn("inflation_radius: 0.18", patched)
        self.assertNotIn("inflation_radius: 0.20", patched)
        self.assertNotIn("inflation_radius: 0.25", patched)
        self.assertNotIn("inflation_radius: 0.55", patched)
        self.assertNotIn("inflation_radius: 0.60", patched)
        self.assertEqual(patched.count("robot_radius: 0.395"), 2)
        self.assertNotIn("robot_radius: 0.40", patched)
        self.assertNotIn("robot_radius: 0.25", patched)
        self.assertEqual(patched.count('footprint: "[ [0.225, 0.325]'), 1)
        self.assertIn('footprint: "[]"', patched)
        self.assertEqual(patched.count("footprint_padding: 0.0"), 2)
        self.assertIn("consider_footprint: true", patched)
        self.assertNotIn("consider_footprint: false", patched)
        self.assertEqual(patch_params(patched), patched)

    def test_behavior_tree_removes_backup_but_keeps_spin(self):
        patched, removed = patch_behavior_tree(TREE)
        self.assertEqual(removed, 1)
        self.assertNotIn("<BackUp", patched)
        self.assertNotIn("BackUpRecoveryWithChineseLog", patched)
        self.assertNotIn('name="SpinRecoveryWithChineseLog"', patched)
        self.assertIn('<Sequence name="RecoverySpin360WithLog">', patched)
        self.assertIn('<Spin name="RecoverySpin360"', patched)
        self.assertIn('spin_dist="6.283185"', patched)
        self.assertIn('<Wait name="WaitAfterRecoverySpin" wait_duration="3"/>', patched)
        self.assertIn('default_planner="GridBased_SmacPlanner2D_Planner"', patched)
        self.assertNotIn("WaitRecoveryWithChineseLog", patched)
        self.assertIn('number_of_retries="1" name="NavigateRecovery"', patched)
        self.assertEqual(patch_behavior_tree(patched), (patched, 0))


if __name__ == "__main__":
    unittest.main()
