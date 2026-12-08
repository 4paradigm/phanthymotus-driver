"""山猫 M20 joints 卡三层测试：spec 纯函数 / 插件节点 / bundle 装配。"""
from __future__ import annotations

import importlib.util
import sys
import threading
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader
    spec.loader.exec_module(module)
    return module


joints_spec = load("m20_joints_spec", DRIVER / "joints_spec.py")
m20 = load("m20_joints_device", DRIVER / "device.py")


class _FakeNodes:
    def __init__(self):
        self.lock = threading.Lock()
        self.values = {}
        self.streams = {
            "motion_info": {"topic": "/host/lynx_m20/motion_info", "format": "data/json"},
            "imu": {"topic": "/host/lynx_m20/imu", "format": "data/json"},
            "lidar": {"topic": "/host/lynx_m20/lidar", "format": "sensor/pointcloud"},
            "lidar_rear": {"topic": "/host/lynx_m20/lidar_rear", "format": "sensor/pointcloud"},
            "hard_estop": {"topic": "/host/lynx_m20/hard_estop", "format": "data/json"},
            "charge_status": {"topic": "/host/lynx_m20/charge_status", "format": "data/json"},
            "gps": {"topic": "/host/lynx_m20/gps", "format": "data/json"},
            "joints": {"topic": "/host/lynx_m20/joints", "format": "data/json"},
        }
        self.rtsp_streams = {
            "camera_front": {"url": "rtsp://10.21.31.103:8554/video1", "format": "video/h265"},
            "camera_rear": {"url": "rtsp://10.21.31.103:8554/video2", "format": "video/h265"},
        }
        self.is_pro = False
        self.motion_event_topic = "/host/lynx_m20/motion_events"
        self.config = {"topics": {"charge": "/CHARGE"}}
        self.flat_stream_keys = {"joints"}


class JointsSpecTests(unittest.TestCase):
    def test_joints_are_flattened_with_sixteen_slots_and_readiness(self):
        def joint(index):
            return {"name": f"j{index}", "position": 0.1 * index, "velocity": 0.2,
                    "torque": 0.3, "motion_temp": 40, "driver_temp": 45}
        message = {"header": {}, "data": {"joints_data": [joint(i) for i in range(16)]}}
        payload = joints_spec.flatten_joints(message)
        self.assertTrue(payload["ready"])
        self.assertEqual(16, payload["usable_joints"])
        self.assertEqual(16, payload["joint_count"])
        self.assertEqual(1.5, payload["joint_15_position"])
        self.assertTrue(all(not isinstance(value, (dict, list)) for value in payload.values()))

    def test_short_sample_still_emits_all_sixteen_null_slots(self):
        # 只给收到的那几条出字段，短样本就会缺键。消费端按 16 槽渲染时看到的是
        # 「属性不存在」而不是「读到 null」，跟 README 承诺的固定 schema 不是一回事。
        message = {"data": {"joints_data": [
            {"name": "j0", "position": 0.1, "velocity": 0.2, "torque": 0.3},
            {"name": "j1", "position": 0.4, "velocity": 0.5, "torque": 0.6},
        ]}}
        payload = joints_spec.flatten_joints(message)
        self.assertEqual(2, payload["joint_count"])
        self.assertEqual(0.4, payload["joint_01_position"])
        for index in range(2, joints_spec.JOINT_COUNT):
            prefix = f"joint_{index:02d}"
            for field in ("name", "position", "velocity", "torque",
                          "motion_temp", "driver_temp"):
                key = f"{prefix}_{field}"
                self.assertIn(key, payload, f"{key} must exist even when the joint is absent")
                self.assertIsNone(payload[key], f"{key} must be null, not missing")

    def test_no_message_emits_the_full_sixteen_slot_schema(self):
        payload = joints_spec.flatten_joints(None)
        self.assertEqual(0, payload["joint_count"])
        self.assertEqual(0, payload["usable_joints"])
        self.assertFalse(payload["ready"])
        expected = {f"joint_{index:02d}_{field}" for index in range(joints_spec.JOINT_COUNT)
                    for field in ("name", "position", "velocity", "torque",
                                  "motion_temp", "driver_temp")}
        self.assertTrue(expected.issubset(payload.keys()),
                        "首帧的 schema 必须和正常样本一致，只是值全为 null")
        self.assertTrue(all(payload[key] is None for key in expected))

    def test_missing_joint_marks_card_not_ready_and_keeps_read_count(self):
        message = {"data": {"joints_data": [{"position": 0.1, "velocity": 0.2, "torque": 0.3}]}}
        payload = joints_spec.flatten_joints(message)
        self.assertFalse(payload["ready"])
        self.assertEqual(1, payload["joint_count"])
        self.assertEqual(1, payload["usable_joints"])

    def test_more_records_than_slots_is_counted_not_truncated(self):
        """17 条不能报成 16 条 + ready=true，那会把不一致藏起来。"""
        def joint(index):
            return {"name": f"j{index}", "position": 0.1, "velocity": 0.2,
                    "torque": 0.3, "motion_temp": 40, "driver_temp": 45}
        message = {"data": {"joints_data": [joint(i) for i in range(17)]}}
        payload = joints_spec.flatten_joints(message)
        self.assertEqual(17, payload["joint_count"])
        self.assertEqual(1, payload["extra_joints"])
        self.assertFalse(payload["ready"])
        # 固定 16 槽：多出来那条只计数，不生成 joint_16_* 字段。
        self.assertIn("joint_15_name", payload)
        self.assertNotIn("joint_16_name", payload)

    def test_extra_joints_is_zero_on_a_normal_sample(self):
        message = {"data": {"joints_data": [
            {"position": 0.1, "velocity": 0.2, "torque": 0.3} for _ in range(16)
        ]}}
        payload = joints_spec.flatten_joints(message)
        self.assertEqual(0, payload["extra_joints"])
        self.assertTrue(payload["ready"])

    def test_expected_joints_validation_raises(self):
        self.assertEqual(16, joints_spec.validate_expected_count(16))
        self.assertEqual(16, joints_spec.validate_expected_count(16.0))
        with self.assertRaises(ValueError):
            joints_spec.validate_expected_count(17)
        with self.assertRaises(ValueError):
            joints_spec.validate_expected_count(0)
        # 15.9 以前会被 int() 静默截成 15，等于把「期望 16 关节」悄悄改小。
        with self.assertRaises(ValueError):
            joints_spec.validate_expected_count(15.9)
        with self.assertRaises(ValueError):
            joints_spec.validate_expected_count(True)
        # 带引号的 "15" 也过 int()，但 YAML 里写了引号就是类型写错了，不能放过。
        with self.assertRaises(ValueError):
            joints_spec.validate_expected_count("15")
        with self.assertRaises(ValueError):
            joints_spec.validate_expected_count(b"15")
        with self.assertRaises(ValueError):
            joints_spec.validate_expected_count(None)


class PluginAndBundleTests(unittest.TestCase):
    def test_plugin_name_type_format_and_lifecycle(self):
        plugin = m20.M20JointsPlugin(_FakeNodes())
        definition = plugin.get_tool()
        self.assertEqual("joints", definition["name"])
        self.assertEqual("sensor", definition["type"])
        self.assertEqual("data/json", definition["topic_out"][0]["format"])
        self.assertEqual({"state": "running"}, plugin.dispatch("start", {}))
        self.assertEqual({"state": "idle"}, plugin.dispatch("stop", {}))

    def test_dispatch_returns_cached_flat_sample(self):
        nodes = _FakeNodes()
        nodes.values["joints"] = {"joint_count": 16, "ready": True}
        self.assertTrue(m20.M20JointsPlugin(nodes).dispatch("joints", {})["ready"])

    def test_before_the_first_message_returns_an_unavailable_sample(self):
        """首帧之前也必须是「不可用样本」而不是只有 state/topic_out：
        joint_count=0、usable_joints=0、ready=false，消费端才分得清「没数据」与「响应坏了」。"""
        payload = m20.M20JointsPlugin(_FakeNodes()).dispatch("joints", {})
        self.assertEqual(0, payload["joint_count"])
        self.assertEqual(0, payload["usable_joints"])
        self.assertIs(False, payload["ready"])
        self.assertEqual("running", payload["state"])

    def test_unknown_action_is_not_a_successful_read(self):
        # 未知 action 返回 None，运行时会把它当 Unknown tool 报错，
        # 而不是把上一次的缓存当成这次读取的成功结果。
        self.assertIsNone(m20.M20JointsPlugin(_FakeNodes()).dispatch("joitns", {}))

    def test_state_plugin_does_not_duplicate_joints_tool(self):
        names = [d["name"] for d in m20.M20StatePlugin(_FakeNodes()).get_tools()]
        self.assertNotIn("joints", names)

    def test_callback_wired_to_joints_flatter(self):
        source = (DRIVER / "device.py").read_text(encoding="utf-8")
        self.assertIn("joints_spec.flatten_joints(message, expected_count=count)", source)
        self.assertIn("self._callback(key, pub, as_json=as_json, string_type=String, flatter=flatter)", source)
        self.assertNotIn('("joints", JointsData, "/JOINTS_DATA", "data/raw"', source)

    def test_manifest_manual_copy_and_config_enable(self):
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn({"name": "joints", "type": "sensor"}, manifest["cards"])
        dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("COPY joints_spec.py /work/deep_robotics/lynx_m20/joints_spec.py", dockerfile)
        self.assertNotIn("COPY .", dockerfile)
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.assertTrue(config["plugins"]["joints"]["enabled"])

    def test_build_plugins_registers_only_joints_and_respects_enabled(self):
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        original = m20.M20Nodes
        try:
            m20.M20Nodes = lambda *a, **k: _FakeNodes()
            names = [d["name"] for p in m20.build_plugins(config, "host", object())
                     for d in (p.get_tools() if hasattr(p, "get_tools") else [p.get_tool()])]
        finally:
            m20.M20Nodes = original
        self.assertEqual(1, names.count("joints"))
        config["plugins"]["joints"]["enabled"] = False
        try:
            m20.M20Nodes = lambda *a, **k: _FakeNodes()
            names = [d["name"] for p in m20.build_plugins(config, "host", object())
                     for d in (p.get_tools() if hasattr(p, "get_tools") else [p.get_tool()])]
        finally:
            m20.M20Nodes = original
        self.assertNotIn("joints", names)


if __name__ == "__main__":
    unittest.main()
