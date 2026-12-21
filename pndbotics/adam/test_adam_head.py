"""Adam 头部俯仰控制集成测试：真实 ArmControlPlugin + _write_command + 状态机。"""
import math
import unittest
from unittest.mock import patch

import device
import test_arm_path as S
from test_arm_path import rig, Q

PITCH = device.ADAM_PRO_JOINTS.index("neckPitch")
YAW = device.ADAM_PRO_JOINTS.index("neckYaw")


def row14(q7):
    """把 7 轴左臂行补齐为 14 轴（右臂镜像）用于 generic dual 路径。"""
    row = {}
    for key, value in q7.items():
        row[key] = value
        row[key.replace("left_", "right_")] = value
    return row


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

    def test_head_pregrasp_xyz_home_flow(self):
        with rig() as r:
            r.sleep(.5)
            res = r.call("set_head", pitch_deg=40)
            self.assertTrue(res.get("success"), res)
            r.sleep(10.0)
            s = r.call("get_state")
            self.assertEqual(s["motion_phase"], "AT_TARGET", s)
            self.assertTrue(s["ready_for_next"], s)
            # pregrasp 续接
            s = r.observe(r.begin(1, 1))
            self.assertEqual(s["motion_phase"], "AT_TARGET", s)
            # XYZ
            s = r.observe(r.begin(2, 1))
            self.assertEqual(s["motion_phase"], "AT_TARGET", s)
            # home（回到 Q[0]）
            p = r.call("prepare_step", previous=Q[2], first=3, duration_s=2, points=[Q[0]])
            self.assertTrue(p.get("success"), p)
            rec = r.call("commit_step", step_id=p["step_id"])
            self.assertTrue(rec.get("write_confirmed"), rec)
            s = r.observe(dict(step_id=p["step_id"], segment_id=rec["segment_id"]))
            self.assertEqual(s["motion_phase"], "AT_TARGET", s)
            self.assertAlmostEqual(s["head"]["pitch"]["measured_deg"], 40.0, delta=0.5)

    def test_pregrasp_then_head_pitch_then_xyz(self):
        with rig() as r:
            r.sleep(.5)
            s = r.observe(r.begin(1, 1))
            self.assertEqual(s["motion_phase"], "AT_TARGET", s)
            seg = s["segment_id"]
            # 已完成的手臂轨迹上转头：不能重新进入运动状态，也不能改段号/心跳
            res = r.call("set_head", pitch_deg=40)
            self.assertTrue(res.get("success"), res)
            r.sleep(1.0)
            s = r.call("get_state")
            self.assertEqual(s["motion_phase"], "AT_TARGET", s)
            self.assertTrue(s["ready_for_next"], s)
            self.assertEqual(s["segment_id"], seg, "转头不能改手臂段号")
            r.sleep(10.0)
            s = r.call("get_state")
            self.assertAlmostEqual(s["head"]["pitch"]["measured_deg"], 40.0, delta=0.5)
            self.assertEqual(s["motion_phase"], "AT_TARGET", s)
            # XYZ 正常续接
            s = r.observe(r.begin(2, 1))
            self.assertEqual(s["motion_phase"], "AT_TARGET", s)
            self.assertAlmostEqual(s["head"]["pitch"]["measured_deg"], 40.0, delta=0.5)

    def test_generic_dual_pregrasp_then_head_pitch_then_xyz(self):
        all_idx = [device.ADAM_PRO_JOINTS.index(device.ARM_JOINT_CONTROLS[k][1])
                   for k in device.ARM_JOINT_CONTROLS]
        q14 = [row14(q) for q in Q]
        with patch.object(S, "IDX", all_idx):
            with rig() as r:
                r.sleep(.5)
                p = r.call("prepare_step", previous=q14[0], first=1, duration_s=2,
                           points=[q14[1]], profile="dual_air_generic")
                self.assertTrue(p.get("success"), p)
                rec = r.call("commit_step", step_id=p["step_id"])
                self.assertTrue(rec.get("write_confirmed"), rec)
                s = r.observe(dict(step_id=p["step_id"], segment_id=rec["segment_id"]))
                self.assertEqual(s["motion_phase"], "AT_TARGET", s)
                # pregrasp 完成后转头，然后 XYZ 继续
                res = r.call("set_head", pitch_deg=40)
                self.assertTrue(res.get("success"), res)
                r.sleep(10.0)
                s = r.call("get_state")
                self.assertEqual(s["motion_phase"], "AT_TARGET", s)
                self.assertAlmostEqual(s["head"]["pitch"]["measured_deg"], 40.0, delta=0.5)
                p = r.call("prepare_step", previous=q14[1], first=2, duration_s=2,
                           points=[q14[2]], profile="dual_air_generic")
                self.assertTrue(p.get("success"), p)
                rec = r.call("commit_step", step_id=p["step_id"])
                s = r.observe(dict(step_id=p["step_id"], segment_id=rec["segment_id"]))
                self.assertEqual(s["motion_phase"], "AT_TARGET", s)
                self.assertAlmostEqual(s["head"]["pitch"]["measured_deg"], 40.0, delta=0.5)

    def test_head_pitch_rejected_while_arm_path_running(self):
        with rig() as r:
            r.sleep(.5)
            token = r.begin(1, 10)
            r.sleep(.1)
            before = r.call("get_state")
            self.assertEqual(before["motion_phase"], "INTERPOLATING", before)
            res = r.call("set_head", pitch_deg=40)
            self.assertFalse(res.get("success"), res)
            self.assertEqual(res.get("code"), "ARM_MOVING", res)
            after = r.call("get_state")
            self.assertEqual(after["segment_id"], before["segment_id"])
            self.assertEqual(after["path"]["written"], before["path"]["written"])
            self.assertIsNone(after["path"]["pause_at"])
            self.assertIsNone(after["path"]["reason"])
            self.assertIsNone(after["head"]["pitch"]["target_deg"])
            s = r.observe(token)
            self.assertEqual(s["motion_phase"], "AT_TARGET", s)
            self.assertEqual(s["path"]["written"], 10, s)
            self.assertAlmostEqual(s["head"]["pitch"]["measured_deg"], 0.0, delta=0.5)

    def test_head_not_at_target_is_not_reported_complete(self):
        with rig() as r:
            r.sleep(.5)
            r.feedback = lambda _rig, pos: pos.__setitem__(PITCH, math.radians(20.0))
            res = r.call("set_head", pitch_deg=40)
            self.assertTrue(res.get("success"), res)
            r.sleep(10.0)
            s = r.call("get_state")
            self.assertEqual(s["head"]["pitch"]["measured_deg"], 20.0)
            self.assertNotEqual(s["motion_phase"], "AT_TARGET", s)
            self.assertFalse(s["ready_for_next"], s)
            self.assertFalse(s["head"]["pitch"]["at_target"], s)
            self.assertFalse(s["settled"], s)
            self.assertEqual(s["state"], "active", s)
            self.assertEqual(s["owner"], "terminal", s)
            # 反馈恢复后自动到位，不自动释放控制权
            r.feedback = None
            r.sleep(.5)
            s = r.call("get_state")
            self.assertEqual(s["motion_phase"], "AT_TARGET", s)
            self.assertTrue(s["ready_for_next"], s)
            self.assertTrue(s["head"]["pitch"]["at_target"], s)

    def test_head_increment_bounded_under_variable_intervals(self):
        for dt in (0.02, 0.04, 0.06):
            with self.subTest(dt_ms=int(round(dt * 1000))):
                with rig() as r:
                    r.sleep(.5)
                    r.call("set_head", pitch_deg=40)
                    prev = r.last[PITCH]
                    peak = 0.0
                    for _ in range(3000):
                        r.advance(dt)
                        cur = r.last[PITCH]
                        peak = max(peak, abs(cur - prev))
                        prev = cur
                        if r.call("get_state")["head"]["pitch"]["at_target"]:
                            break
                    self.assertLessEqual(math.degrees(peak), 0.2 + 1e-3,
                                         f"dt={dt} max step {math.degrees(peak)}")
                    self.assertAlmostEqual(math.degrees(r.last[PITCH]), 40.0, delta=0.5)


if __name__ == "__main__":
    unittest.main()
