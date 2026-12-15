import math
import sys
import unittest
from pathlib import Path

Q1_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[3]
for path in (Q1_DIR, REPO_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from posture import PostureCard, estimate_posture


def payload(knee=0.2, tilt=(1.0, 0.0, 0.0, 0.0), state="live", imu_state="live", effort=1.0):
    names = ("left_knee_joint", "right_knee_joint",
             "left_hip_pitch_joint", "right_hip_pitch_joint")
    return {
        "state": state,
        "imu_state": imu_state,
        "imu_quat": list(tilt),
        "joints": [
            {"name": name, "q": knee if "knee" in name else 0.1,
             "tau": effort if "knee" in name else 0.0}
            for name in names
        ],
    }


class PostureEstimate(unittest.TestCase):
    def test_classifies_standing_crouched_and_squat(self):
        self.assertEqual(estimate_posture(payload(knee=0.2))["posture"], "standing")
        self.assertEqual(estimate_posture(payload(knee=1.0))["posture"], "crouched")
        self.assertEqual(estimate_posture(payload(knee=1.8))["posture"], "squat")

    def test_uses_wxyz_imu_for_lying_and_effort_hint(self):
        half = math.radians(60) / 2
        quaternion = (math.cos(half), math.sin(half), 0, 0)
        result = estimate_posture(payload(knee=0.2, tilt=quaternion, effort=6))
        self.assertEqual(result["posture"], "lying")
        self.assertTrue(result["loaded"])
        self.assertAlmostEqual(result["torso_roll_deg"], 60.0, places=1)

    def test_stale_joint_or_imu_samples_are_unknown(self):
        self.assertEqual(estimate_posture(payload(state="stale"))["posture"], "unknown")
        self.assertEqual(estimate_posture(payload(imu_state="stale"))["posture"], "unknown")

    def test_bad_samples_are_unknown(self):
        sample = payload()
        sample["imu_quat"] = [0, 0, 0, 0]
        self.assertEqual(estimate_posture(sample)["posture"], "unknown")
        sample = payload()
        sample["joints"].pop()
        self.assertEqual(estimate_posture(sample)["posture"], "unknown")

    def test_card_exposes_sensor_tool_and_reads_shared_joint_card(self):
        from unittest.mock import MagicMock
        joints = MagicMock()
        joints.lock.__enter__ = MagicMock()
        joints.lock.__exit__ = MagicMock(return_value=False)
        joints._payload.return_value = payload(knee=1.8)
        card = PostureCard(joints)
        self.assertEqual(card.PREFIX, "posture")
        self.assertEqual(card.dispatch("start", {}), {"state": "running"})
        self.assertEqual(card.dispatch("stop", {}), {"state": "idle"})
        self.assertEqual(card.dispatch("info", {})["posture"], "squat")
        self.assertIsNone(card.dispatch("unsupported", {}))


if __name__ == "__main__":
    unittest.main()
