"""Contract tests for live telemetry mapping and stale-frame handling."""
import math
import time
import unittest
from types import SimpleNamespace as NS

from joints import JointsCard, decode_joints, model_joint_names, decode_orientation, attach_orientation


def message(names, stamp=None):
    sec, nanosec = stamp if stamp else (int(time.time()), 0)
    return NS(header=NS(stamp=NS(sec=sec, nanosec=nanosec), frame_id="q1_joint_state"),
              joints=[NS(name=name, position=i * .01, velocity=.1, effort=.2,
                         coil_temp=40, motor_temp=45) for i, name in enumerate(names)])


class JointContracts(unittest.TestCase):
    def test_orientation_order_normalization_and_invalid_data(self):
        msg = NS(orientation=NS(w=2., x=0., y=2., z=0.), orientation_covariance=[0.] * 9)
        q = decode_orientation(msg)
        self.assertAlmostEqual(q[0], math.sqrt(.5))
        self.assertAlmostEqual(q[2], math.sqrt(.5))
        msg.orientation_covariance[0] = -1
        self.assertIsNone(decode_orientation(msg))
        msg.orientation_covariance[0] = 0
        msg.orientation.w = math.nan
        self.assertIsNone(decode_orientation(msg))
        msg.orientation = NS(w=0., x=0., y=0., z=0.)
        self.assertIsNone(decode_orientation(msg))

    def test_orientation_expires_independently_of_live_joints(self):
        sample = {"joints": [1], "_attitude": {"received": 5., "quat": [1., 0., 0., 0.]}}
        self.assertEqual(attach_orientation(sample, 5.1)["imu_state"], "live")
        result = attach_orientation(sample, 6.)
        self.assertIsNone(result["imu_quat"])
        self.assertEqual(result["joints"], [1])
        self.assertNotIn("_attitude", result)
        self.assertIn("_attitude", sample)

    def test_real_model_has_22_unique_movable_joints(self):
        names = model_joint_names()
        self.assertEqual(len(names), 22)
        self.assertEqual(len(set(names)), 22)

    def test_reordered_vendor_array_maps_by_name(self):
        names = model_joint_names()
        msg = message(list(reversed(names)))
        result = decode_joints(msg, names)
        self.assertEqual([j["name"] for j in result["joints"]], names)
        self.assertEqual(result["joints"][0]["q"], .21)

    def test_rejects_missing_duplicate_unknown_and_nonfinite(self):
        names = model_joint_names()
        for sample in [message(names[:-1]), message(names + [names[0]]),
                       message(names + ["unknown"] )]:
            with self.assertRaises(ValueError):
                decode_joints(sample, names)
        for value in [math.nan, math.inf]:
            sample = message(names)
            sample.joints[0].position = value
            with self.assertRaises(ValueError):
                decode_joints(sample, names)

    def test_stale_and_invalid_samples_never_animate_as_live(self):
        card = JointsCard.__new__(JointsCard)
        card.expected = model_joint_names()
        card.error = None
        card.reader = NS(pid=None)
        card.sample = None
        self.assertEqual(card._payload()["state"], "waiting")
        card.sample = (time.monotonic(), decode_joints(message(card.expected), card.expected))
        self.assertEqual(len(card._payload()["joints"]), 22)
        card.sample = (time.monotonic() - 2, card.sample[1])
        self.assertEqual(card._payload()["state"], "stale")
        self.assertEqual(card._payload()["joints"], [])
        card.error = "Invalid frame"
        self.assertEqual(card._payload()["state"], "error")


if __name__ == "__main__":
    unittest.main()


class UrdfIndex(unittest.TestCase):
    def test_idx_uses_full_urdf_joint_index(self):
        from joints import joint_index_map, decode_joints, model_joint_names
        index_map = joint_index_map()
        self.assertEqual(len(index_map), 22)
        # Index 18 is the fixed left_wrist_yaw_joint; telemetry omits it but its
        # slot still shifts every right-arm joint.
        self.assertNotIn(18, index_map.values())
        self.assertEqual(index_map["right_shoulder_pitch_joint"], 19)
        names = model_joint_names()
        result = decode_joints(message(names), names)
        by_name = {item["name"]: item["idx"] for item in result["joints"]}
        for name in names:
            self.assertEqual(by_name[name], index_map[name])
        # The movable ordinal would be 18 here; a name-based lookup keeps 19.
        self.assertNotEqual(by_name["right_shoulder_pitch_joint"],
                            names.index("right_shoulder_pitch_joint"))

    def test_missing_operator_model_keeps_interface_index_and_errors(self):
        from pathlib import Path
        from joints import JointsCard, decode_joints, model_joint_names
        names = model_joint_names("/nonexistent/q1_v3.urdf")
        self.assertEqual(len(names), 22)
        result = decode_joints(message(names), names, "/nonexistent/q1_v3.urdf")
        by_name = {item["name"]: item["idx"] for item in result["joints"]}
        self.assertEqual(by_name["right_shoulder_pitch_joint"], 19)
        card = JointsCard.__new__(JointsCard)
        card.model_path = Path("/nonexistent/q1_v3.urdf")
        answer = card.dispatch("model", {})
        self.assertIn("error", answer)

    def test_nonfinite_temperatures_rejected(self):
        from joints import decode_joints
        names = model_joint_names()
        for field in ("coil_temp", "motor_temp"):
            sample = message(names)
            setattr(sample.joints[0], field, float("inf"))
            with self.assertRaises(ValueError):
                decode_joints(sample, names)

    def test_card_prefix_matches_tool(self):
        from joints import JointsCard
        self.assertEqual(JointsCard.PREFIX, "joints")


class _Unused:
    pass


class SourceStampFreshness(unittest.TestCase):
    def payload(self, stamp, age=0.0):
        from joints import JointsCard, decode_joints
        card = JointsCard.__new__(JointsCard)
        card.expected = model_joint_names()
        card.error = None
        card.reader = NS(pid=None)
        card.sample = (time.monotonic() - age, decode_joints(message(card.expected, stamp), card.expected))
        return card._payload()

    def test_fresh_source_stamp_is_live(self):
        now = int(time.time())
        result = self.payload((now, 0))
        self.assertEqual(result["state"], "live")
        self.assertEqual(len(result["joints"]), 22)
        self.assertLess(result["source_age_s"], 1.0)

    def test_republished_old_stamp_is_stale(self):
        result = self.payload((int(time.time()) - 10, 0))
        self.assertEqual(result["state"], "stale")
        self.assertEqual(result["joints"], [])
        self.assertEqual(result["error"], "stale source stamp")
        self.assertGreater(result["source_age_s"], 5)

    def test_invalid_or_zero_stamp_is_not_live(self):
        for stamp in [(0, 0), (int(time.time()), -5), (int(time.time()), 2_000_000_000)]:
            result = self.payload(stamp)
            self.assertEqual(result["state"], "stale")
            self.assertEqual(result["joints"], [])
            self.assertEqual(result["error"], "invalid source stamp")
