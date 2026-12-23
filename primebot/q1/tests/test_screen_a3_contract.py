"""Check shared face policy without importing the A3 driver or its SDK."""
import ast
from pathlib import Path
import sys
import unittest

Q1 = Path(__file__).resolve().parents[1]
if str(Q1) not in sys.path:
    sys.path.insert(0, str(Q1))

from speech_face import SpeakingArbiter


class FacePolicyTest(unittest.TestCase):
    def test_q1_matches_a3_hook_priority_and_timing(self):
        # Q1-only images still check the A3 baseline from main at c98a6a79.
        baseline = {
            "HOOKS": ("on_kws_wakeup", "on_hearing", "on_thinking", "on_speaking", "on_error", "on_idle"),
            "BUSY": ("on_thinking", "on_speaking", "on_error"),
            "THROTTLE_SEC": 0.5,
            "MANUAL_HOLD_SEC": 10.0,
            "ERROR_HOLD_SEC": 3.0,
            "HANDBACK_EARLY_SEC": 0.3,
            "SPEECH_END_GRACE_SEC": 0.3,
        }
        q1 = {name: getattr(SpeakingArbiter, name) for name in baseline}
        self.assertEqual(q1, baseline)

        a3 = Q1.parents[1] / "agibot" / "A3"
        if a3.is_dir():
            values = {}
            for filename, owner in (("face_play.py", "FaceArbiter"), ("device.py", "FacePlayPlugin")):
                tree = ast.parse((a3 / filename).read_text(encoding="utf-8"))
                cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == owner)
                for item in cls.body:
                    if isinstance(item, ast.Assign) and isinstance(item.targets[0], ast.Name):
                        name = item.targets[0].id
                        if name in baseline:
                            values[name] = ast.literal_eval(item.value)
            self.assertEqual(q1, values)
