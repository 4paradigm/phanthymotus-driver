"""Q1 servo ownership guards without ROS nodes or robot hardware."""
import importlib.util
from pathlib import Path
import sys
import threading
from types import ModuleType
import unittest
from unittest.mock import patch

Q1 = Path(__file__).resolve().parents[1]
ROOT = Q1.parents[1]
sys.path.insert(0, str(Q1))
sys.path.insert(0, str(ROOT))


def stub_module(name, **attributes):
    module = ModuleType(name)
    for key, value in attributes.items():
        setattr(module, key, value)
    module.__path__ = []
    return module


def load_motion_module():
    class Stub:
        pass

    msg = stub_module("aimdk_msgs.msg", **{
        name: type(name, (), {}) for name in (
            "CommonState", "McActionStatus", "McFormState", "McInputAction",
            "McLocomotionVelocity")
    })
    srv = stub_module("aimdk_msgs.srv", **{
        name: type(name, (), {}) for name in ("GetMcAction", "SetMcAction", "SetMcInputSource")
    })
    rclpy = stub_module("rclpy", create_node=lambda *_args, **_kwargs: None)
    executors = stub_module("rclpy.executors", SingleThreadedExecutor=Stub)
    aimdk = stub_module("aimdk_msgs", msg=msg, srv=srv)
    spec = importlib.util.spec_from_file_location("_q1_motion_servo_test", Q1 / "motion.py")
    module = importlib.util.module_from_spec(spec)
    replacements = {
        "rclpy": rclpy,
        "rclpy.executors": executors,
        "aimdk_msgs": aimdk,
        "aimdk_msgs.msg": msg,
        "aimdk_msgs.srv": srv,
    }
    with patch.dict(sys.modules, replacements):
        spec.loader.exec_module(module)
    return module


class MotionServoOwnershipTest(unittest.TestCase):
    def controller(self, motion_module):
        controller = motion_module.MotionController.__new__(motion_module.MotionController)
        controller.lock = threading.Lock()
        controller.state = {"state": "idle", "busy": False}
        controller.servo_enabled = True
        controller.servo_token = "test-bridge-token-that-is-longer-than-32-chars"
        controller.servo_last_seq = 10
        controller.servo_external_motion = True
        controller.servo_active = False
        controller.servo_rearm_required = False
        return controller

    def test_posture_guard_rejects_velocity_and_consumes_sequence(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        frame = {"seq": 11, "values": [0.2, 0.0, 0.0]}
        with patch.object(motion_module, "validate_frame", return_value=None):
            rejected = controller.set_servo_velocity(frame)
            replayed = controller.set_servo_velocity(frame)

        self.assertFalse(rejected["accepted"])
        self.assertIn("姿态动作", rejected["reason"])
        self.assertEqual(controller.servo_last_seq, 11)
        self.assertFalse(replayed["accepted"])
        self.assertIn("序号回退或重复", replayed["reason"])

    def test_guard_has_single_owner_until_explicit_release(self):
        motion_module = load_motion_module()
        controller = self.controller(motion_module)
        controller.servo_external_motion = False

        self.assertTrue(controller.begin_external_motion()["accepted"])
        self.assertTrue(controller.servo_external_motion)
        second = controller.begin_external_motion()
        self.assertFalse(second["accepted"])
        controller.end_external_motion()
        self.assertFalse(controller.servo_external_motion)


if __name__ == "__main__":
    unittest.main()
