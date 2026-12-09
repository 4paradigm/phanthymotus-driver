"""ROS-free tests for gripper_contract (payload shaping + config resolution)."""
import unittest

import gripper_contract as gc


class TestPosition(unittest.TestCase):
    def test_accepts_bounds(self):
        self.assertEqual(gc.validate_position(0.0), 0.0)
        self.assertEqual(gc.validate_position(1.0), 1.0)
        self.assertEqual(gc.validate_position(0.5), 0.5)

    def test_rejects_out_of_range(self):
        for bad in (-0.01, 1.01):
            with self.assertRaises(ValueError):
                gc.validate_position(bad)

    def test_rejects_non_number(self):
        for bad in (True, "0.5", None):
            with self.assertRaises(ValueError):
                gc.validate_position(bad)

    def test_resolve_open_close_set(self):
        self.assertEqual(gc.resolve_position("open", {}), 0.0)
        self.assertEqual(gc.resolve_position("close", {}), 1.0)
        self.assertEqual(gc.resolve_position("set", {"position": 0.3}), 0.3)
        with self.assertRaises(ValueError):
            gc.resolve_position("set", {})


class TestSide(unittest.TestCase):
    def test_valid(self):
        for side in ("left", "right", "both"):
            self.assertEqual(gc.validate_side(side), side)

    def test_invalid(self):
        with self.assertRaises(ValueError):
            gc.validate_side("middle")


class TestPayload(unittest.TestCase):
    def test_float64(self):
        self.assertEqual(gc.build_payload("std_msgs/Float64", 0.25), {"data": 0.25})

    def test_float64_multiarray(self):
        self.assertEqual(gc.build_payload("std_msgs/Float64MultiArray", 0.7), {"data": [0.7]})

    def test_bool(self):
        self.assertEqual(gc.build_payload("std_msgs/Bool", 0.2), {"data": False})
        self.assertEqual(gc.build_payload("std_msgs/Bool", 0.8), {"data": True})

    def test_int32(self):
        self.assertEqual(gc.build_payload("std_msgs/Int32", 0.5), {"data": 50})

    def test_joint_state(self):
        payload = gc.build_payload("sensor_msgs/JointState", 0.4, joint_name="hand_l")
        self.assertEqual(payload["name"], ["hand_l"])
        self.assertEqual(payload["position"], [0.4])
        self.assertIn("header", payload)

    def test_template_positional(self):
        payload = gc.build_payload("custom/Msg", 0.6, template={"cmd": "{position}", "s": "{side}"},
                                   side="left")
        self.assertEqual(payload, {"cmd": 0.6, "s": "left"})

    def test_extra_does_not_override(self):
        payload = gc.build_payload("std_msgs/Float64", 0.2, extra={"data": 9.0, "mode": "parallel"})
        self.assertEqual(payload["data"], 0.2)
        self.assertEqual(payload["mode"], "parallel")

    def test_unsupported(self):
        with self.assertRaises(ValueError):
            gc.build_payload("custom/Msg", 0.5)

    def test_leju_claw_command(self):
        # normalized 0 = open -> claw 100; left claw name
        payload = gc.build_payload("kuavo_msgs/lejuClawCommand", 0.0,
                                   side="left", velocity=40.0, effort=1.5)
        self.assertEqual(payload["data"]["name"], ["left_claw"])
        self.assertEqual(payload["data"]["position"], [100.0])
        self.assertEqual(payload["data"]["velocity"], [40.0])
        self.assertEqual(payload["data"]["effort"], [1.5])
        # normalized 1 = closed -> claw 0; right claw name
        closed = gc.build_payload("kuavo_msgs/lejuClawCommand", 1.0, side="right")
        self.assertEqual(closed["data"]["name"], ["right_claw"])
        self.assertEqual(closed["data"]["position"], [0.0])
        # midpoint + name_map override
        mid = gc.build_payload("kuavo_msgs/lejuClawCommand", 0.5, side="left",
                               name_map={"left": "grip_l"})
        self.assertEqual(mid["data"]["name"], ["grip_l"])
        self.assertEqual(mid["data"]["position"], [50.0])
        self.assertIn("header", mid)

    def test_leju_claw_combined_both(self):
        payload = gc.build_leju_claw_payload(1.0, ["left", "right"])
        self.assertEqual(payload["data"]["name"], ["left_claw", "right_claw"])
        self.assertEqual(payload["data"]["position"], [0.0, 0.0])
        self.assertEqual(len(payload["data"]["velocity"]), 2)
        self.assertEqual(len(payload["data"]["effort"]), 2)
        one = gc.build_leju_claw_payload(0.0, ["right"])
        self.assertEqual(one["data"]["name"], ["right_claw"])
        self.assertEqual(one["data"]["position"], [100.0])


class TestTargets(unittest.TestCase):
    def test_topic_default(self):
        cmd = {"type": "topic", "msg_type": "std_msgs/Float64", "topic": "/grip"}
        targets = gc.cmd_targets(cmd, "both")
        self.assertEqual(len(targets), 2)
        self.assertEqual({t["side"] for t in targets}, {"left", "right"})
        self.assertTrue(all(t["target"] == "/grip" for t in targets))

    def test_per_side_override(self):
        cmd = {"type": "topic", "msg_type": "std_msgs/Float64",
               "topic": "/grip", "left_topic": "/grip_l", "right_topic": "/grip_r"}
        targets = {t["side"]: t["target"] for t in gc.cmd_targets(cmd, "both")}
        self.assertEqual(targets, {"left": "/grip_l", "right": "/grip_r"})

    def test_service(self):
        cmd = {"type": "service", "srv_type": "std_srvs/SetBool", "service": "/grip_srv"}
        target = gc.cmd_targets(cmd, "left")[0]
        self.assertEqual(target["kind"], "service")
        self.assertEqual(target["srv_type"], "std_srvs/SetBool")

    def test_missing_target(self):
        with self.assertRaises(ValueError):
            gc.cmd_targets({"type": "topic", "msg_type": "std_msgs/Float64"}, "both")

    def test_is_configured(self):
        self.assertTrue(gc.is_configured({"type": "topic", "msg_type": "std_msgs/Float64", "topic": "/g"}))
        self.assertFalse(gc.is_configured({"type": "topic", "msg_type": "std_msgs/Float64"}))
        self.assertFalse(gc.is_configured({}))


if __name__ == "__main__":
    unittest.main()
