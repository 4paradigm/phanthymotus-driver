"""Hardware-free validation of the PiPER production card-set gate.

The passive diagnostic must accept the documented, opt-in trajectory planner
while still rejecting missing mandatory cards and unknown extras.
"""
import importlib.util
from pathlib import Path
import unittest

DIAGNOSE = Path(__file__).resolve().parents[1] / "agilex/piper/deploy/diagnose.py"
SPEC = importlib.util.spec_from_file_location("piper_deploy_diagnose", DIAGNOSE)
diagnose = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(diagnose)

MANDATORY = ["arm_control", "joints", "model", "piper_photo",
             "piper_camera_live", "piper_camera_depth"]


class DiagnoseCardSetTests(unittest.TestCase):
    def test_accepts_mandatory_set_without_optional_card(self):
        self.assertEqual(diagnose.validate_cards(list(MANDATORY)), MANDATORY)

    def test_accepts_optional_trajectory_planner(self):
        cards = [*MANDATORY, "trajectory_planner"]
        self.assertEqual(diagnose.validate_cards(list(reversed(cards))), list(reversed(cards)))

    def test_rejects_missing_mandatory_card(self):
        with self.assertRaisesRegex(RuntimeError, "Production tools mismatch"):
            diagnose.validate_cards([c for c in MANDATORY if c != "joints"])

    def test_rejects_unknown_extra_card(self):
        with self.assertRaisesRegex(RuntimeError, "Production tools mismatch"):
            diagnose.validate_cards([*MANDATORY, "trajectory_planner", "mystery_card"])


if __name__ == "__main__":
    unittest.main()
