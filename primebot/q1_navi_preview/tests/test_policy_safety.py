"""ROS-free regression tests for navigation safety boundaries."""
import unittest
from unittest.mock import patch

from primebot.q1_navi_preview.vendor.plugins.control_stream import negotiate
from primebot.q1_navi_preview.vendor.plugins.navi import policy


class NavigationSafetyPolicyTest(unittest.TestCase):
    def test_insufficient_corridor_coverage_holds_translation(self):
        config = policy.Config()
        state = policy.State()
        with patch.object(policy, "_clearance", return_value=(2.0, 0.1)) as clearance:
            values = policy._avoid(
                0.3, 0.1, -0.2, {"bands": {}}, config,
                policy.APPROACHING, "approaching target", state)

        self.assertEqual(values[:3], (0.0, 0.0, -0.2))
        self.assertEqual(values[3], policy.AVOIDING)
        self.assertEqual(clearance.call_count, 1)
        self.assertEqual(state.last_coverage, 0.1)

    def test_avoidance_turn_and_sidestep_signs_match_selected_clear_side(self):
        config = policy.Config()
        depth = {"bands": {}}
        cases = (
            ((2.0, 1.0), (3.0, 1.0), -1.0),  # more room on right
            ((3.0, 1.0), (2.0, 1.0), 1.0),   # more room on left
        )
        for left, right, expected_yaw_sign in cases:
            with self.subTest(left=left, right=right), \
                    patch.object(policy, "_clearance",
                                 side_effect=[(0.4, 1.0), left, right]), \
                    patch.object(policy, "_may_strafe", return_value=True):
                values = policy._avoid(
                    0.3, 0.0, 0.0, depth, config,
                    policy.APPROACHING, "approaching target", policy.State())

            self.assertEqual(values[0], 0.0)
            self.assertGreater(values[1] * expected_yaw_sign, 0.0)
            self.assertGreater(values[2] * expected_yaw_sign, 0.0)
            self.assertEqual(values[3], policy.AVOIDING)

    def test_missing_or_stale_observation_never_produces_a_motion_command(self):
        config = policy.Config()
        state = policy.State(target="chair")

        decision = policy.step(detections=None, depth={"bands": {}}, odom=None,
                               config=config, state=state, dt=0.1)

        self.assertEqual(decision.status, policy.BLIND)
        self.assertFalse(decision.publishes)

    def test_search_turns_towards_the_last_seen_side(self):
        config = policy.Config()
        for last_seen_side in (1.0, -1.0):
            state = policy.State(target="chair", last_seen_side=last_seen_side,
                                 missing_frames=config.lost_frames - 1)
            decision = policy._search(config, state, 0.1)
            self.assertEqual(decision.status, policy.SEARCHING)
            self.assertEqual(decision.values[5], -config.search_rate * last_seen_side)


class NavigationDescriptorNegotiationTest(unittest.TestCase):
    def test_rejects_same_dimension_but_incompatible_control_space(self):
        capabilities = {
            "control_mode": "twist",
            "action_dim": 6,
            "control_hz": 10,
            "chunk_size": 1,
        }
        descriptor = {
            "control_interface": negotiate.SCHEMA,
            "mode": "joint_position",
            "dof": 6,
        }

        problems = negotiate.check(capabilities, descriptor, label="导航")

        self.assertTrue(any("twist" in problem and "joint_position" in problem
                            for problem in problems))


if __name__ == "__main__":
    unittest.main()
