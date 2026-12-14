"""山猫 M20 imu 卡三层测试：spec 纯函数 / 插件节点 / bundle 装配。"""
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


imu_spec = load("m20_imu_spec", DRIVER / "imu_spec.py")
m20 = load("m20_imu_device", DRIVER / "device.py")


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
        self.flat_stream_keys = {"imu"}


class ImuSpecTests(unittest.TestCase):
    def test_imu_is_flattened_to_top_level_scalars_and_partial_vectors_are_null(self):
        message = {
            "orientation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
            "angular_velocity": {"x": 0.1, "y": 0.2, "z": 0.3},
            "linear_acceleration": {"x": 1.0, "y": 2.0, "z": 9.8},
            "header": {"stamp": {"sec": 5, "nanosec": 100}, "frame_id": "imu_link"},
        }
        payload = imu_spec.flatten_imu(message)
        self.assertTrue(all(not isinstance(value, (dict, list)) for value in payload.values()))
        self.assertEqual((1.0, 0.0, 0.0, 0.0), tuple(payload[f"quat_{axis}"] for axis in "wxyz"))
        self.assertEqual((0.1, 0.2, 0.3), tuple(payload[f"gyro_{axis}"] for axis in "xyz"))
        self.assertTrue(imu_spec.imu_is_usable(payload))
        message["linear_acceleration"]["z"] = None
        partial = imu_spec.flatten_imu(message)
        self.assertTrue(all(partial[f"acc_{axis}"] is None for axis in "xyz"))

    def test_imu_without_orientation_and_vectors_is_not_usable(self):
        self.assertFalse(imu_spec.imu_is_usable({}))

    def test_orientation_marked_unavailable_is_not_published_as_identity(self):
        """协方差标 -1 时厂商仍给单位四元数：那个值不能当姿态发出去。"""
        message = {
            "orientation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
            "orientation_covariance": [-1.0] + [0.0] * 8,
            "angular_velocity": {"x": 0.1, "y": 0.2, "z": 0.3},
            "angular_velocity_covariance": [0.0] * 9,
            "linear_acceleration": {"x": 1.0, "y": 2.0, "z": 9.8},
            "linear_acceleration_covariance": [0.0] * 9,
        }
        payload = imu_spec.flatten_imu(message)
        self.assertTrue(all(payload[f"quat_{axis}"] is None for axis in "wxyz"))
        # 姿态没了，但陀螺与加速度还在，样本本身不算空。
        self.assertTrue(payload["usable"])

    def test_vector_covariance_unavailable_nulls_only_that_group(self):
        message = {
            "orientation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
            "angular_velocity": {"x": 0.1, "y": 0.2, "z": 0.3},
            "angular_velocity_covariance": [-1.0] + [0.0] * 8,
            "linear_acceleration": {"x": 1.0, "y": 2.0, "z": 9.8},
            "linear_acceleration_covariance": [-1.0] + [0.0] * 8,
        }
        payload = imu_spec.flatten_imu(message)
        self.assertTrue(all(payload[f"gyro_{axis}"] is None for axis in "xyz"))
        self.assertTrue(all(payload[f"acc_{axis}"] is None for axis in "xyz"))
        self.assertEqual((1.0, 0.0, 0.0, 0.0), tuple(payload[f"quat_{axis}"] for axis in "wxyz"))

    def test_all_groups_unavailable_makes_the_sample_unusable(self):
        message = {
            "orientation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
            "orientation_covariance": [-1.0] + [0.0] * 8,
            "angular_velocity": {"x": 0.0, "y": 0.0, "z": 0.0},
            "angular_velocity_covariance": [-1.0] + [0.0] * 8,
            "linear_acceleration": {"x": 0.0, "y": 0.0, "z": 0.0},
            "linear_acceleration_covariance": [-1.0] + [0.0] * 8,
        }
        self.assertFalse(imu_spec.flatten_imu(message)["usable"])

    def test_missing_or_empty_covariance_is_treated_as_available(self):
        """没填协方差、或填了空数组，都不等于「声明不可用」，别把正常样本打成 null。"""
        message = {
            "orientation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
            "orientation_covariance": [],
            "angular_velocity": {"x": 0.1, "y": 0.2, "z": 0.3},
            "linear_acceleration": {"x": 1.0, "y": 2.0, "z": 9.8},
        }
        payload = imu_spec.flatten_imu(message)
        self.assertEqual((1.0, 0.0, 0.0, 0.0), tuple(payload[f"quat_{axis}"] for axis in "wxyz"))


class PluginAndBundleTests(unittest.TestCase):
    def test_plugin_name_type_format_and_lifecycle(self):
        nodes = _FakeNodes()
        plugin = m20.M20ImuPlugin(nodes)
        definition = plugin.get_tool()
        self.assertEqual("imu", definition["name"])
        self.assertEqual("sensor", definition["type"])
        self.assertEqual("data/json", definition["topic_out"][0]["format"])
        self.assertEqual({"state": "running"}, plugin.dispatch("start", {}))
        self.assertEqual({"state": "idle"}, plugin.dispatch("stop", {}))

    def test_dispatch_returns_cached_flat_sample(self):
        nodes = _FakeNodes()
        nodes.values["imu"] = {
            "quat_w": 1.0, "quat_x": 0.0, "quat_y": 0.0, "quat_z": 0.0,
            "gyro_x": 0.1, "gyro_y": 0.2, "gyro_z": 0.3,
            "acc_x": 1.0, "acc_y": 2.0, "acc_z": 9.8,
            "stamp_sec": 5, "stamp_nanosec": 100, "frame_id": "imu_link",
            "usable": True,
        }
        payload = m20.M20ImuPlugin(nodes).dispatch("imu", {})
        self.assertEqual(1.0, payload["quat_w"])
        self.assertEqual("running", payload["state"])
        # 缓存必须整份透传：少一个标量字段就是回调/缓存层的回归。
        for field in ("quat_w", "quat_x", "quat_y", "quat_z", "gyro_x", "gyro_y", "gyro_z",
                      "acc_x", "acc_y", "acc_z", "stamp_sec", "stamp_nanosec", "frame_id", "usable"):
            self.assertIn(field, payload, f"缓存的 {field} 丢了")
        self.assertIs(True, payload["usable"])

    def test_before_the_first_message_the_schema_is_stable_and_all_null(self):
        """首帧之前也要给出同一套字段（全 null + usable false），
        否则画布拿到的是缺字段的 payload，分不清「没数据」和「没这个字段」。"""
        nodes = _FakeNodes()
        plugin = m20.M20ImuPlugin(nodes)
        empty = plugin.dispatch("imu", {})
        null_keys = {key for key, value in empty.items() if value is None}
        self.assertIn("quat_w", null_keys)
        self.assertIn("gyro_z", null_keys)
        self.assertIn("acc_y", null_keys)
        self.assertIs(False, empty["usable"])

        nodes.values["imu"] = imu_spec.flatten_imu({
            "orientation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
            "angular_velocity": {"x": 0.1, "y": 0.2, "z": 0.3},
            "linear_acceleration": {"x": 1.0, "y": 2.0, "z": 9.8},
            "header": {"stamp": {"sec": 5, "nanosec": 100}, "frame_id": "imu_link"},
        })
        populated = plugin.dispatch("info", {})
        # 字段集合必须一致：只允许取值变化，不允许 schema 变化。
        self.assertEqual(set(empty), set(populated))
        self.assertIs(True, populated["usable"])

    def test_unknown_action_is_not_a_successful_read(self):
        plugin = m20.M20ImuPlugin(_FakeNodes())
        self.assertIsNone(plugin.dispatch("joitns", {}))

    def test_state_plugin_does_not_duplicate_imu_tool(self):
        names = [d["name"] for d in m20.M20StatePlugin(_FakeNodes()).get_tools()]
        self.assertNotIn("imu", names)

    def test_callback_wired_to_imu_flatter(self):
        source = (DRIVER / "device.py").read_text(encoding="utf-8")
        self.assertIn('flatters = {"imu": imu_spec.flatten_imu}', source)
        self.assertIn("self._callback(key, pub, as_json=as_json, string_type=String, flatter=flatter)", source)
        self.assertNotIn('("imu", Imu, "/IMU", "data/imu"', source)

    def test_manifest_manual_copy_and_config_enable(self):
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn({"name": "imu", "type": "sensor"}, manifest["cards"])
        dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("COPY imu_spec.py /work/deep_robotics/lynx_m20/imu_spec.py", dockerfile)
        self.assertNotIn("COPY .", dockerfile)
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.assertTrue(config["plugins"]["imu"]["enabled"])

    def test_build_plugins_registers_only_imu_and_respects_enabled(self):
        config = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        original = m20.M20Nodes
        try:
            m20.M20Nodes = lambda *a, **k: _FakeNodes()
            names = [d["name"] for p in m20.build_plugins(config, "host", object())
                     for d in (p.get_tools() if hasattr(p, "get_tools") else [p.get_tool()])]
        finally:
            m20.M20Nodes = original
        self.assertEqual(1, names.count("imu"))
        config["plugins"]["imu"]["enabled"] = False
        try:
            m20.M20Nodes = lambda *a, **k: _FakeNodes()
            names = [d["name"] for p in m20.build_plugins(config, "host", object())
                     for d in (p.get_tools() if hasattr(p, "get_tools") else [p.get_tool()])]
        finally:
            m20.M20Nodes = original
        self.assertNotIn("imu", names)


if __name__ == "__main__":
    unittest.main()
