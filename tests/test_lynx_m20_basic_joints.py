from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import json
import sys
import unittest

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"
sys.path.insert(0, str(DRIVER))
import device

class JointReadoutTests(unittest.TestCase):
    def sample(self, size, bad=None):
        rows = [{"name": [65, 0, 0, 0], "data_id": i, "position": i / 10}
                for i in range(size)]
        if bad is not None:
            rows[bad]["position"] = float("nan")
        return {"header": {"id": 7}, "data": {"joints_data": rows}}

    def test_full_sample_preserves_existing_fields_and_zero(self):
        sample = self.sample(16)
        result = device._joint_readout(sample)
        self.assertEqual(sample["header"], result["header"])
        self.assertEqual(sample["data"], result["data"])
        self.assertEqual("complete", result["joint_readout"]["state"])
        self.assertEqual(0.0, result["data"]["joints_data"][0]["position"])

    def test_missing_record_is_reported_without_filling_slots(self):
        result = device._joint_readout(self.sample(15))
        self.assertEqual(15, len(result["data"]["joints_data"]))
        self.assertEqual("incomplete", result["joint_readout"]["state"])

    def test_nonfinite_position_becomes_null_on_published_sample(self):
        import threading
        nodes = object.__new__(device.M20Nodes)
        nodes.lock, nodes.values = threading.Lock(), {}
        publisher = Mock()
        callback = nodes._callback("joints", publisher, as_json=True, string_type=SimpleNamespace)
        callback(self.sample(16, bad=3))
        json_result = publisher.publish.call_args.args[0].data
        self.assertNotIn("NaN", json_result)
        sample = json.loads(json_result)
        self.assertEqual([3], sample["joint_readout"]["invalid_position_slots"])
        self.assertIsNone(sample["data"]["joints_data"][3]["position"])
