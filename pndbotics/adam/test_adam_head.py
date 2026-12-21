"""Adam 头部俯仰控制集成测试：真实 ArmControlPlugin + _write_command + 状态机。"""
import math
import unittest

import device
import test_arm_path as S
from test_arm_path import rig, Q

PITCH = device.ADAM_PRO_JOINTS.index("neckPitch")
YAW = device.ADAM_PRO_JOINTS.index("neckYaw")


class HeadControlTests(unittest.TestCase):
    def test_idle_head_pitch_first_frame_no_fault(self):
        with rig() as r:
            r.sleep(.5)
            res = r.call("set_head", pitch_deg=40)
            self.assertTrue(res.get("success"), res)
            r.sleep(.1)   # 让 writer 写出首帧
            self.assertGreater(len(r.writes), 0, "首帧未写出")
            s = r.call("get_state")
            self.assertEqual(s["state"], "active", s.get("last_error"))
            self.assertIsNone(s["last_error"])
            self.assertIsNotNone(s["head"]["pitch"]["target_deg"])

    def test_head_pitch_span_respects_single_frame_limit(self):
        with rig() as r:
            r.sleep(.5)
            res = r.call("set_head", pitch_deg=40)
            # 峰值速度 1.875，单帧 0.2°，50Hz -> 最短 ~7.5s
            self.assertGreater(res["duration_s"], 7.0, res)
            start = r.last[PITCH]
            r.sleep(res["duration_s"] + 1.0)
            self.assertAlmostEqual(math.degrees(abs(r.last[PITCH] - start)), 40.0, delta=0.5)

    def test_head_pitch_done_ready_then_arm_continuation(self):
        with rig() as r:
            r.sleep(.5)
            r.call("set_head", pitch_deg=40)
            r.sleep(10.0)   # 头部完成 + 静稳
            s = r.call("get_state")
            self.assertEqual(s["motion_phase"], "AT_TARGET", s)
            self.assertTrue(s["ready_for_next"], s)
            # 头部到位后直接续接左臂 7 轴路径（非首次接管，无 release）
            p = r.call("prepare_step", previous=Q[0], first=1, duration_s=2, points=Q[1:3])
            self.assertTrue(p.get("success"), p)
            self.assertFalse(p.get("initial_takeover"), "应为续接而非首次接管")

    def test_arm_then_head_pitch_keeps_arm(self):
        with rig() as r:
            r.sleep(.5)
            # 单点左臂路径到完成
            s0 = r.observe(r.begin(1, 1))
            self.assertEqual(s0["motion_phase"], "AT_TARGET", s0)
            res = r.call("set_head", pitch_deg=40)
            self.assertTrue(res.get("success"), res)
            r.sleep(res["duration_s"] + 1.0)
            s = r.call("get_state")
            self.assertAlmostEqual(s["head"]["pitch"]["measured_deg"], 40.0, delta=0.5)
            # 手臂目标未被覆盖
            for key in S.NAMES:
                self.assertIsNotNone(s["joints"][key]["target_deg"])

    def test_head_speed_limit_rejects_leg_over_speed(self):
        with rig() as r:
            r.sleep(.5)
            r.leg = 8.0
            r.advance()   # 触发速度检查
            res = r.call("set_head", pitch_deg=40)
            self.assertFalse(res.get("success"), res)
            self.assertEqual(res.get("code"), "NOT_STILL", res)

    def test_stop_clears_head_target(self):
        with rig() as r:
            r.sleep(.5)
            r.call("set_head", pitch_deg=40)
            r.sleep(.5)
            r.call("stop")
            r.sleep(1.0)
            s = r.call("get_state")
            self.assertEqual(s["state"], "idle", s)
            self.assertIsNone(s["head"]["pitch"]["target_deg"])


if __name__ == "__main__":
    unittest.main()
