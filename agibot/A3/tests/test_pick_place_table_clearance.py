"""Regression for the real planner/trajectory path around a finite tabletop."""
import unittest
from unittest.mock import patch

import numpy as np

from agibot.A3.pick_place.collision import ProxyCollision, check_plan
from agibot.A3.pick_place.trajectory import compile_trajectory, validate_trajectory


class TranslationModel:
    root = "base"
    tip = "palm"
    links = {"palm"}
    xml = "translation-only test model"

    def validate(self, q):
        if set(q) != {"x", "y", "z"} or not all(np.isfinite(value) for value in q.values()):
            raise ValueError("invalid test pose")

    def forward(self, q):
        self.validate(q)
        pose = np.eye(4)
        pose[:3, 3] = [q[k] for k in ("x", "y", "z")]
        return {self.tip: pose}, {}

    def solve(self, pose, seed, *, backend):
        return {"converged": True, "joint_state": dict(zip(("x", "y", "z"), pose[:3, 3].tolist())),
                "tip_link": self.tip, "root_frame": self.root}


class TableClearanceTest(unittest.TestCase):
    def setUp(self):
        self.model = TranslationModel()
        self.scene = {
            "table_box": {"min_m": [.50, -.40, -.04], "max_m": [1., .40, .10]},
            "table_clearance_m": .08,
            "spheres": [{"id": "palm", "link": "palm", "center_m": [0., 0., 0.], "radius_m": .02}],
            "self_pairs": [], "boxes": [], "margin_m": .005,
        }
        self.checker = ProxyCollision(self.model, self.scene)
        self.start = {"x": .20, "y": 0., "z": 0.}
        self.plan = {
            "orientation_xyzw": [0., 0., 0., 1.],
            "waypoints_m": {
                "approach": [.65, 0., .20], "grasp": [.65, 0., .15],
                "lift": [.65, 0., .20], "transfer": [.72, 0., .20],
                "place": [.72, 0., .15], "retreat": [.72, 0., .20],
            },
        }

    def check_plan(self, start):
        with patch("agibot.A3.pick_place.model.A3Model", return_value=self.model):
            return check_plan(self.plan, start, self.scene, side="left", backend="numpy_reference",
                              root_frame=self.model.root, tip_link=self.model.tip)

    def test_tabletop_bounds_preserve_low_start_and_reject_edge(self):
        self.assertEqual(self.checker.check(self.start), [])
        edge = {"x": .49, "y": 0., "z": 0.}
        self.assertEqual(self.checker.check(edge)[0]["kind"], "table")
        above_edge = {"x": .51, "y": 0., "z": .20}
        self.assertEqual(self.checker.check(above_edge), [])
        self.assertEqual(self.checker.check(above_edge, stay_in_front=True)[0]["kind"],
                         "table_entry_boundary")
        self.assertFalse(self.checker.path(self.start, {"x": .65, "y": 0., "z": .14})["clear"])

    def test_finite_table_uses_checked_entry_and_exit_in_trajectory(self):
        checked = self.check_plan(self.start)
        self.assertTrue(checked["checks_passed"], checked)
        self.assertEqual(checked["results"][0]["waypoint"], "table_entry")
        self.assertEqual(checked["results"][-1]["waypoint"], "table_exit")
        self.assertAlmostEqual(checked["results"][0]["ik"]["joint_state"]["z"], .18)
        trajectory = compile_trajectory(checked, self.start, self.model, self.checker)
        checked_trajectory = validate_trajectory(trajectory, self.model, self.checker)
        self.assertEqual(checked_trajectory["frames"][0]["waypoint"], "table_entry")
        self.assertEqual(checked_trajectory["frames"][-1]["waypoint"], "table_exit")
        self.assertEqual([f["event"] for f in checked_trajectory["frames"] if f["event"]],
                         ["close", "release"])

    def test_plan_rejects_already_over_edge_as_outside_low_entry_contract(self):
        result = self.check_plan({"x": .51, "y": 0., "z": .20})
        self.assertFalse(result["checks_passed"])
        self.assertEqual(result["waypoint"], "table_entry")
        self.assertEqual(result["hits"][0]["kind"], "table_entry_boundary")


if __name__ == "__main__":
    unittest.main()
