"""Unit tests for the Franka FR3 read-only LeRobot dataset_recorder card."""

from __future__ import annotations

import json
from pathlib import Path
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

from common.vendor_runtime import DriverBundle
from franka.fr3.dataset_recorder import DatasetRecorderPlugin


class FakeArmManager:
    def __init__(self, states=None):
        self.states = dict(states or {})
        self.acquire = mock.Mock(side_effect=AssertionError("Recorder must never acquire exclusive FCI"))

    def read_active_state(self, ip):
        value = self.states.get(ip)
        return dict(value) if value else {}


class FakeGripperManager:
    def __init__(self, states=None):
        self.states = dict(states or {})
        self.acquire = mock.Mock(side_effect=AssertionError("Recorder must never acquire gripper"))

    def read_active_state(self, ip):
        value = self.states.get(ip)
        return dict(value) if value else {}


class FakeSubscriber:
    def __init__(self, topics, payload=b"\xff\xd8\xff\xe0fake-jpeg"):
        self.topics = dict(topics)
        self.payload = payload
        self.closed = 0

    def snapshot(self):
        now_ms = time.time() * 1000.0
        return {
            key: {
                "data": self.payload,
                "format": "jpeg",
                "timestamp_ms": now_ms,
                "received_ms": now_ms,
            }
            for key in self.topics
        }

    def close(self):
        self.closed += 1


class FakeCameraPlugin:
    def __init__(self, views):
        self._lock = threading.RLock()
        self._nodes = {key: object() for key in views}
        self._views = dict(views)

    def _info(self, instance_id):
        return dict(self._views[instance_id])


class DatasetRecorderTests(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmpdir.cleanup)
        self.root = Path(self.tmpdir.name)
        now_ms = time.time() * 1000.0
        self.arm_manager = FakeArmManager(
            {
                "172.16.0.3": {
                    "connected": True,
                    "q": [0.1, -0.2, 0.3, -1.5, 0.0, 1.2, 0.4],
                    "q_d": [0.11, -0.2, 0.3, -1.5, 0.0, 1.2, 0.4],
                    "timestamp_ms": now_ms,
                },
                "172.16.0.4": {
                    "connected": True,
                    "q": [0.2, -0.1, 0.0, -1.4, 0.1, 1.1, 0.5],
                    "q_d": [0.21, -0.1, 0.0, -1.4, 0.1, 1.1, 0.5],
                    "timestamp_ms": now_ms,
                },
            }
        )
        self.gripper_manager = FakeGripperManager(
            {
                "172.16.0.3": {"connected": True, "width": 0.04, "max_width": 0.08, "is_grasped": True},
                "172.16.0.4": {"connected": True, "width": 0.08, "max_width": 0.08, "is_grasped": False},
            }
        )
        self.camera_plugin = FakeCameraPlugin(
            {
                "wrist_cam": {
                    "channel": "rgb",
                    "topic_out": [{"topic": "/franka/ext_camera/wrist_cam/rgb"}],
                },
                "depth_cam": {
                    "channel": "depth",
                    "topic_out": [{"topic": "/franka/ext_camera/depth_cam/depth"}],
                },
            }
        )
        self.controller_cfg = mock.Mock()
        self.controller_cfg.snapshot.return_value = (
            "172.16.0.10",
            {"left": "172.16.0.3", "right": "172.16.0.4"},
            "pnp",
            "secret",
        )
        self.subscribers = []

        def sub_factory(topics):
            sub = FakeSubscriber(topics)
            self.subscribers.append(sub)
            return sub

        self.plugin = DatasetRecorderPlugin(
            {},
            namespace="franka",
            arm_manager=self.arm_manager,
            gripper_manager=self.gripper_manager,
            camera_plugin=self.camera_plugin,
            controller_configuration=self.controller_cfg,
            frame_subscriber_factory=sub_factory,
            output_root=self.root,
        )
        self.addCleanup(self.plugin.stop)
        self.bundle = DriverBundle([self.plugin])

    def call(self, action, **args):
        return self.bundle.dispatch("dataset_recorder", {"action": action, **args})

    def test_tool_schema_and_read_only_status(self):
        tools = self.bundle.get_all_tools()
        self.assertEqual(len(tools), 1)
        spec = tools[0]
        self.assertEqual(spec["name"], "dataset_recorder")
        self.assertEqual(spec["type"], "actuator")
        actions = set(spec["inputSchema"]["properties"]["action"]["enum"])
        self.assertEqual(
            actions,
            {
                "create_dataset",
                "start_episode",
                "save_episode",
                "discard_episode",
                "finalize_dataset",
                "status",
                "list_datasets",
            },
        )
        status = self.call("status")
        self.assertEqual(status["state"], "idle")
        self.assertTrue(status["read_only_robot"])

    def test_full_continuous_record_discard_save_finalize_lifecycle(self):
        created = self.call(
            "create_dataset",
            dataset_name="pick_cup_v1",
            task="pick up the blue cup",
            fps=30,
            arms=["left", "right"],
        )
        self.assertEqual(created["state"], "ready")
        self.assertEqual(created["dataset"]["cameras"], {"wrist_cam": "/franka/ext_camera/wrist_cam/rgb"})
        self.assertEqual(len(self.subscribers), 1)

        # Record and discard an episode: index must stay 0.
        started = self.call("start_episode")
        self.assertEqual(started["state"], "recording")
        time.sleep(0.12)
        discarded = self.call("discard_episode")
        self.assertEqual(discarded["state"], "ready")
        self.assertGreaterEqual(discarded["discarded_frames"], 1)
        self.assertEqual(discarded["dataset"]["episodes_saved"], 0)

        # Record and save episode 0, then episode 1.
        for expected_idx in (0, 1):
            self.call("start_episode")
            time.sleep(0.12)
            live = self.call("status")
            self.assertEqual(live["state"], "recording")
            self.assertEqual(live["current_episode"]["episode_index"], expected_idx)
            saved = self.call("save_episode")
            self.assertEqual(saved["state"], "ready")
            self.assertEqual(saved["saved_episode"]["episode_index"], expected_idx)
            self.assertGreaterEqual(saved["saved_episode"]["length"], 1)
            self.assertEqual(saved["dataset"]["episodes_saved"], expected_idx + 1)

        # Finalize dataset and verify LeRobot metadata layout.
        finalized = self.call("finalize_dataset")
        self.assertEqual(finalized["state"], "idle")
        self.assertEqual(finalized["finalized"]["total_episodes"], 2)
        self.assertEqual(self.subscribers[0].closed, 1)

        ds_dir = self.root / "pick_cup_v1"
        info = json.loads((ds_dir / "meta" / "info.json").read_text(encoding="utf-8"))
        self.assertEqual(info["codebase_version"], "v2.1")
        self.assertEqual(info["robot_type"], "franka_fr3")
        self.assertEqual(info["total_episodes"], 2)
        self.assertEqual(info["features"]["observation.state"]["shape"], [16])
        self.assertEqual(info["features"]["action"]["shape"], [16])
        self.assertIn("observation.images.wrist_cam", info["features"])

        tasks = [json.loads(line) for line in (ds_dir / "meta" / "tasks.jsonl").read_text(encoding="utf-8").splitlines()]
        self.assertEqual(tasks, [{"task_index": 0, "task": "pick up the blue cup"}])

        episodes = [
            json.loads(line)
            for line in (ds_dir / "meta" / "episodes.jsonl").read_text(encoding="utf-8").splitlines()
        ]
        self.assertEqual(len(episodes), 2)
        self.assertEqual([ep["episode_index"] for ep in episodes], [0, 1])

        stats = [
            json.loads(line)
            for line in (ds_dir / "meta" / "episodes_stats.jsonl").read_text(encoding="utf-8").splitlines()
        ]
        self.assertEqual(len(stats), 2)
        self.assertEqual(len(stats[0]["stats"]["observation.state"]["mean"]), 16)

        ext = "parquet" if info["data_format"] == "parquet" else "jsonl"
        self.assertTrue((ds_dir / "data" / "chunk-000" / f"episode_000000.{ext}").is_file())
        self.assertTrue((ds_dir / "data" / "chunk-000" / f"episode_000001.{ext}").is_file())

        listed = self.call("list_datasets")
        self.assertEqual(len(listed["datasets"]), 1)
        self.assertEqual(listed["datasets"][0]["name"], "pick_cup_v1")
        self.assertEqual(listed["datasets"][0]["total_episodes"], 2)

        # Ensure exclusive FCI/gripper control was never acquired.
        self.arm_manager.acquire.assert_not_called()
        self.gripper_manager.acquire.assert_not_called()

    def test_reads_pnp_joint_stream_when_local_fci_is_idle(self):
        pnp_stream = mock.Mock(address="172.16.0.3")
        pnp_stream.snapshot.return_value = {
            "connected": True,
            "q": [0.5] * 7,
            "timestamp_ms": time.time() * 1000.0,
        }
        fake_sensor = types.SimpleNamespace(
            _lock=threading.RLock(),
            _instances={
                "left_card": types.SimpleNamespace(
                    config={"arm": "left", "robot_ip": "172.16.0.3"},
                    session=pnp_stream,
                )
            },
        )
        recorder = DatasetRecorderPlugin(
            {},
            arm_manager=FakeArmManager({}),  # local FCI idle while teach teleop owns arm
            gripper_manager=FakeGripperManager({}),
            sensor_plugin=fake_sensor,
            frame_subscriber_factory=lambda topics: FakeSubscriber(topics),
            output_root=self.root,
        )
        self.addCleanup(recorder.stop)
        recorder.dispatch(
            "create_dataset",
            {
                "_tool_name": "dataset_recorder",
                "dataset_name": "pnp_live",
                "task": "fold towel",
                "fps": 20,
                "robot_ips": ["172.16.0.3"],
            },
        )
        recorder.dispatch("start_episode", {"_tool_name": "dataset_recorder"})
        time.sleep(0.1)
        saved = recorder.dispatch("save_episode", {"_tool_name": "dataset_recorder"})
        self.assertEqual(saved["saved_episode"]["missing_state_frames"], 0)

    def test_validation_and_invalid_state_transitions(self):
        with self.assertRaisesRegex(ValueError, "dataset_name"):
            self.call("create_dataset", dataset_name="../escape", task="bad")
        with self.assertRaisesRegex(ValueError, "task"):
            self.call("create_dataset", dataset_name="valid_name", task="   ")
        with self.assertRaisesRegex(ValueError, "fps"):
            self.call("create_dataset", dataset_name="valid_name", task="ok", fps=120)
        with self.assertRaisesRegex(RuntimeError, "create_dataset"):
            self.call("start_episode")
        with self.assertRaisesRegex(RuntimeError, "No active dataset"):
            self.call("finalize_dataset")

        self.call("create_dataset", dataset_name="guard_test", task="test", fps=20, arms=["left"])
        self.call("start_episode")
        with self.assertRaisesRegex(RuntimeError, "still recording"):
            self.call("finalize_dataset")
        self.call("discard_episode")
        self.call("finalize_dataset")

        with self.assertRaisesRegex(ValueError, "already exists"):
            self.call("create_dataset", dataset_name="guard_test", task="test", fps=20, arms=["left"])

    def test_driver_manifest_and_dockerfile_include_dataset_recorder(self):
        import yaml

        driver_dir = Path(__file__).resolve().parents[1] / "franka" / "fr3"
        manifest = yaml.safe_load((driver_dir / "driver.yaml").read_text(encoding="utf-8"))
        cards = {entry["name"]: entry["type"] for entry in manifest["cards"]}
        self.assertEqual(cards.get("dataset_recorder"), "actuator")
        dockerfile = (driver_dir / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("dataset_recorder.py", dockerfile)


if __name__ == "__main__":
    unittest.main()
