"""用 PICO 的实际消息格式验证入站校验和遥操会话释放。"""

import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path
from threading import Event, Thread
from types import SimpleNamespace
from unittest.mock import Mock, patch


DRIVER_DIR = Path(__file__).resolve().parents[1]
for path in (DRIVER_DIR.parents[1], DRIVER_DIR):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from common.teleop_contract import (
    COMMAND_FORMAT, COMMAND_SCHEMA, COMMAND_TOPIC, FEEDBACK_FORMAT, STATE_TOPIC, TRACKING_FRAME, validate_feedback,
)
from common.vendor_runtime import DriverBundle
from teleop_control import TeleopControlPlugin
from teleop_motion import INPUT_AGE_NS
from teleop_trajectory import Capture, TrajectoryStore


class TeleopControlTest(unittest.TestCase):
    def setUp(self):
        self.now = 200_000_000
        self.sequence = 0
        self.core = Mock()
        self.pico_publisher = Mock()
        self.feedback_sent = Event()
        self.pico_publisher.publish.side_effect = lambda _message: self.feedback_sent.set()
        self.core.create_publisher.side_effect = lambda _type, topic, _qos: (
            self.pico_publisher if topic == STATE_TOPIC else self.core.create_publisher.return_value
        )
        self.motion = Mock()
        self.motion.status.return_value = {"active": False, "reason": "waiting_baseline_confirmation"}
        self.motion.take_recording.return_value = None
        self.factory = Mock(return_value=self.motion)
        self.notified = Event()
        self.notify = Mock(side_effect=lambda *args, **kwargs: self.notified.set())
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.store = TrajectoryStore(
            directory.name, DRIVER_DIR / "resource" / "a3_ultra.urdf",
            {"left": (-1., 1.), "right": (-1., 1.)},
            max_gap_ns=30_000_000, max_step=0.004500001,
        )
        self.plugin = TeleopControlPlugin(
            self.core, SimpleNamespace, "a3_test", motion_factory=self.factory,
            trajectory_store=self.store, clock_ns=lambda: self.now, clock_id="local-boot", notify=self.notify,
        )
        self.addCleanup(self.plugin.stop)
        self.bundle = DriverBundle({"teleop_control": self.plugin})

    def dispatch(self, action, **kwargs):
        return self.bundle.dispatch("teleop_control", {"action": action, **kwargs})

    def connect(self):
        return self.dispatch("start", input_topic=COMMAND_TOPIC)

    def send(self, *, callback=None, **changes):
        self.sequence += 1
        self.now += 1
        pose = {"tracked": True, "position": [0.0] * 3, "orientation_xyzw": [0., 0., 0., 1.]}
        frame = {
            "schema": COMMAND_SCHEMA, "kind": "input", "instance_id": "pico",
            "device_id": "测试头显", "connection_epoch": 1, "space_epoch": 1,
            "sequence": self.sequence, "received_monotonic_ns": self.now,
            "source_monotonic_ns": self.sequence, "clock_id": "local-boot",
            "tracking_frame": TRACKING_FRAME, "head_reference": pose,
            "left": {**pose, "grip": 0.0, "trigger": 0.0},
            "right": {**pose, "grip": 0.0, "trigger": 0.0},
        }
        frame.update(changes)
        if callback is None:
            callback = self.core.create_subscription.call_args.args[2]
        callback(SimpleNamespace(data=json.dumps(frame)))
        return self.dispatch("info")

    def test_canvas_matches_g1_settings_action_order_and_conditional_fields(self):
        card, = self.bundle.get_all_tools()
        self.assertFalse(card["multiInstance"])
        self.assertIn("teleop_device", card["description"])
        self.assertEqual(card["configSchema"], {
            "type": "object", "additionalProperties": False, "properties": {
                "usage_guide": {"type": "string", "title": "使用说明（固定，无需配置）",
                                "enum": ["无需配置"], "default": "无需配置", "scope": "instance"},
            },
        })
        schema = card["inputSchema"]
        actions = ["info", "config", "start", "stop", "record_start", "record_stop", "recordings",
                   "inspect", "start_difference", "play", "action_status"]
        self.assertEqual(schema["required"], ["action"])
        self.assertEqual(list(schema["properties"]), ["action", "input_topic", "filename", "action_id"])
        self.assertEqual(schema["properties"]["action"], {"type": "string", "enum": actions})
        self.assertEqual(list(schema["x-action-params"]), actions)
        fields = {"start": "input_topic", "inspect": "filename", "start_difference": "filename",
                  "play": "filename", "action_status": "action_id"}
        for name in actions:
            expected = [fields[name]] if name in fields else []
            self.assertEqual(schema["x-action-params"][name], {"params": expected})
        self.assertEqual(schema["x-resource"], ["arm_l", "arm_r"])
        self.assertEqual(schema["x-completion"]["actions"], ["play"])
        self.factory.assert_not_called()

    def test_config_only_reports_settings_and_never_restarts_the_session(self):
        idle = self.dispatch("info")
        self.assertEqual(idle["effective_config"], {"usage_guide": "无需配置"})
        self.assertEqual(idle["input_status"]["state"], "waiting_binding")
        self.assertEqual(self.dispatch("config", usage_guide="ignored"), idle)
        self.assertEqual(self.dispatch("start")["code"], "input_topic_required")
        self.factory.assert_not_called()
        self.connect()
        active = self.send()
        self.assertEqual(active["binding"], {"command_topic": COMMAND_TOPIC, "feedback_topic": STATE_TOPIC})
        self.assertEqual(active["topic_in"][0]["topic"], COMMAND_TOPIC)
        self.assertTrue(active["input_fresh"])
        self.assertEqual(self.dispatch("config", input_topic="/other", position_scale=5), active)
        self.motion.start.assert_called_once()
        self.motion.stop.assert_not_called()
        self.core.create_subscription.assert_called_once()

    def test_canvas_start_requires_connection_and_creates_motion(self):
        self.bundle.start_all()
        self.factory.assert_not_called()
        card, = self.bundle.get_all_tools()
        self.assertEqual(card["type"], "actuator")
        self.assertEqual(card["name"], self.plugin.PREFIX)
        self.assertEqual(card["topic_in"][0]["format"], COMMAND_FORMAT)
        self.assertEqual(card["topic_out"], [{"port_id": "state", "format": FEEDBACK_FORMAT, "topic": STATE_TOPIC}])
        self.assertIsNone(self.dispatch("unknown_action"))
        self.assertEqual(self.dispatch("start")["state"], "error")
        started = self.connect()
        self.assertEqual(started["state"], "ready")
        self.assertEqual(started["reason"], "waiting_input")
        self.assertFalse(started["motion"]["active"])
        self.assertEqual(started["topic_out"], card["topic_out"])
        self.assertEqual(started["diagnostic_topic"], "/a3_test/teleop_control/state")
        self.core.create_publisher.assert_any_call(SimpleNamespace, started["diagnostic_topic"], 1)
        self.assertEqual(self.dispatch("info")["state"], "running")
        self.motion.start.assert_called_once()
        self.send()
        self.motion.observe.assert_called_once()
        self.assertEqual(self.dispatch("stop")["state"], "idle")
        self.motion.stop.assert_called_once()
        self.core.destroy_subscription.assert_called_once()

    def feedback(self):
        self.assertTrue(self.feedback_sent.wait(1))
        envelope = json.loads(self.pico_publisher.publish.call_args.args[0].data)
        return validate_feedback(envelope, instance_id="pico", clock_id="local-boot", now_ns=self.now)

    def test_pico_feedback_maps_a3_stages_and_preserves_session_identity(self):
        self.connect()
        self.send()
        first = self.feedback()
        self.assertEqual((first["state"], first["reason"]), ("ready", "waiting_baseline_confirmation"))
        self.assertIn("输入帧：1", first["text"])
        self.assertEqual(first["input_status"]["state"], "fresh")
        self.assertEqual((first["connection_epoch"], first["space_epoch"], first["source_sequence"]), (1, 1, 1))
        self.assertTrue(first["available"])
        for reason, label in (("release_confirmation_buttons", "release_buttons_then_regrip"),
                              ("grip_to_start", "regrip_required")):
            self.motion.status.return_value = {"active": False, "reason": reason}
            self.feedback_sent.clear()
            self.assertEqual(self.feedback()["reason"], label)

        self.dispatch("stop")
        stopped = self.feedback()
        self.assertFalse(stopped["available"])
        self.connect()
        self.feedback_sent.clear()
        self.send()
        resumed = self.feedback()
        self.assertEqual(resumed["server_epoch"], first["server_epoch"])
        self.assertGreater(resumed["sequence"], stopped["sequence"])

    def test_pico_reports_estop_fault_and_expires_old_input(self):
        self.plugin._estop_status = lambda: {"state": "stale", "age_ms": 501}
        self.connect()
        self.send()
        blocked = self.feedback()
        self.assertEqual((blocked["state"], blocked["reason"]), ("fault", "estop_feedback_stale"))
        self.assertEqual(self.dispatch("info")["estop_feedback"]["age_ms"], 501)
        self.now += INPUT_AGE_NS + 1
        self.feedback_sent.clear()
        self.assertFalse(self.feedback()["available"])

    def test_channel_conflict_precedes_pico_ready_and_preserves_input_timeout(self):
        self.connect()
        reason = "arm_command_channel_not_exclusive"
        self.motion.status.return_value = {
            "active": False, "reason": "grip_to_start", "robot_interlock": reason,
            "arm_command_publishers": ["/a3_driver", "/aimrt_humanoid_policy_node"],
        }
        status = self.send()
        self.assertEqual(status["reason"], reason)
        feedback = self.feedback()
        self.assertEqual((feedback["state"], feedback["reason"]), ("hold", reason))
        self.assertFalse(feedback["execution"]["output_active"])
        self.now += INPUT_AGE_NS + 1
        status = self.dispatch("info")
        self.assertEqual(status["reason"], "input_timeout")
        self.assertEqual(status["motion"]["robot_interlock"], reason)
        self.assertIn("/aimrt_humanoid_policy_node", status["motion"]["arm_command_publishers"])

    def test_teaching_displays_conflict_without_prompting_for_grip_or_recording(self):
        from teaching import A3TeachingAdapter

        def guard(*, diagnostics):
            diagnostics["interlock_hint"] = "双臂指令通道未独占（/aimrt_humanoid_policy_node）"
            return "arm_command_channel_not_exclusive"

        adapter = A3TeachingAdapter(self.plugin, self.store, guard, Mock())
        check = adapter.check()
        self.assertFalse(check["ready"])
        self.assertIn("/aimrt_humanoid_policy_node", check["checks"][0]["reason"])
        self.factory.assert_not_called()
        self.connect()
        details = {}
        self.motion.status.return_value = {"active": False, "reason": "grip_to_start",
                                           "robot_interlock": guard(diagnostics=details), **details}
        self.send()
        info = adapter.info()
        self.assertFalse(info["can_record"])
        self.assertFalse(info["mapped"])
        self.assertEqual(info["teleop_hint"], details["interlock_hint"])
        with self.assertRaisesRegex(ValueError, "live_mapped_teleop_required"):
            adapter.record()
        self.motion.record_start.assert_not_called()

    def test_invalid_clock_source_or_sequence_stops_motion_admission(self):
        self.connect()
        self.assertEqual(self.send()["reason"], "waiting_baseline_confirmation")
        for changes, reason in (
            ({"clock_id": "other-host"}, "input_clock_mismatch"),
            ({"device_id": "其他头显"}, "input_source_changed"),
            ({"sequence": 1}, "input_out_of_order"),
        ):
            with self.subTest(reason=reason):
                self.assertEqual(self.send(**changes)["reason"], reason)
        self.motion.observe.assert_called_once()
        self.assertEqual(self.motion.invalidate_input.call_count, 3)

    def test_teaching_blocks_new_recording_when_holding_a_late_target(self):
        from teaching import A3TeachingAdapter

        self.connect()
        self.send()
        self.motion.status.return_value = {"active": True, "reason": "holding_last_command"}
        adapter = A3TeachingAdapter(self.plugin, self.store, Mock(), Mock())
        info = adapter.info()
        self.assertFalse(info["can_record"])
        self.assertIn("双臂目标", info["teleop_hint"])
        self.assertNotIn("松开", info["teleop_hint"])
        self.feedback_sent.clear()
        feedback = self.feedback()
        self.assertEqual((feedback["state"], feedback["reason"]), ("active", "holding_last_command"))
        with self.assertRaisesRegex(ValueError, "live_mapped_teleop_required"):
            adapter.record()
        self.motion.record_start.assert_not_called()

    def test_target_limit_explains_the_affected_side_and_keeps_feedback_active(self):
        from teaching import A3TeachingAdapter

        self.connect()
        self.send()
        adapter = A3TeachingAdapter(self.plugin, self.store, Mock(), Mock())
        for limit, expected in (
            (dict(side="right", joint="elbow", excursion_rad=.43, max_excursion_rad=.4), "右臂 elbow 目标偏移 0.430"),
            (dict(side="left", translation_m=.01, max_translation_m=.12, rotation_rad=.37, max_rotation_rad=.35),
             "左侧手柄转角 0.370"),
            (dict(side="right", translation_m=.13, max_translation_m=.12, rotation_rad=.01, max_rotation_rad=.35),
             "右侧腕部目标平移 13.0 cm"),
        ):
            self.motion.status.return_value = {"active": True, "reason": "holding_last_command", "limit": limit}
            info = adapter.info()
            self.assertFalse(info["can_record"])
            self.assertTrue(info["mapped"])
            self.assertIn(expected, info["teleop_hint"])
            self.assertIn("保持双握", info["teleop_hint"])
            self.motion.status.return_value["recording"] = {"active": True}
            self.assertIn(expected, adapter.info()["recording"]["hint"])
            self.feedback_sent.clear()
            feedback = self.feedback()
            self.assertEqual(feedback["state"], "active")
            self.assertIn(expected, feedback["text"])
        self.now += INPUT_AGE_NS + 1
        self.assertNotIn("保持双握", adapter.info()["teleop_hint"])
        self.feedback_sent.clear()
        self.assertNotIn("保持双握", self.feedback()["text"])

    def test_expired_input_and_previous_session_callback_are_discarded(self):
        self.connect()
        old_callback = self.core.create_subscription.call_args.args[2]
        self.send()
        self.now += INPUT_AGE_NS + 2
        self.assertEqual(self.dispatch("info")["reason"], "input_timeout")
        self.assertEqual(self.send(received_monotonic_ns=1)["reason"], "input_stale")
        self.dispatch("stop")
        self.connect()
        self.assertEqual(self.send(callback=old_callback)["reason"], "waiting_input")
        self.motion.observe.assert_called_once()

    def test_input_queued_during_start_cannot_bind_previous_device(self):
        self.connect()
        self.send(device_id="old")
        self.dispatch("stop")
        old_stamp = self.now
        self.now += 50_000_000
        self.connect()
        data = self.send(device_id="old", received_monotonic_ns=old_stamp)
        self.assertEqual(data["reason"], "waiting_input")
        self.assertIsNone(data["input"]["sequence"])
        fresh = self.send(device_id="new", sequence=1, source_monotonic_ns=1)
        self.assertEqual(fresh["reason"], "waiting_baseline_confirmation")
        self.motion.invalidate_input.assert_not_called()
        self.assertEqual(self.motion.observe.call_count, 2)

    def test_source_time_only_resets_with_new_epoch(self):
        self.connect()
        self.send(source_monotonic_ns=10)
        for stamp in (10, 9):
            status = self.send(source_monotonic_ns=stamp)
            self.assertEqual(status["reason"], "input_out_of_order")
            self.assertEqual(status["input"]["sequence"], 1)
        self.motion.observe.assert_called_once()
        self.assertEqual(self.motion.invalidate_input.call_count, 2)
        fresh = self.send(space_epoch=2, source_monotonic_ns=1, sequence=0)
        self.assertEqual(fresh["reason"], "waiting_baseline_confirmation")
        self.assertIsNone(fresh["input"]["source_hz"])

    def test_pico_reconnect_accepts_reset_space_and_sequence_but_rejects_old_frames(self):
        self.connect()
        self.assertEqual(self.send(connection_epoch=1, space_epoch=5, sequence=100)["reason"],
                         "waiting_baseline_confirmation")
        self.assertEqual(self.send(connection_epoch=2, space_epoch=0, sequence=0)["reason"],
                         "waiting_baseline_confirmation")
        self.assertEqual(self.send(connection_epoch=1, space_epoch=6, sequence=101)["reason"],
                         "input_epoch_outdated")
        self.assertEqual(self.send(connection_epoch=2, space_epoch=1, sequence=1)["reason"],
                         "waiting_baseline_confirmation")
        self.assertEqual(self.send(connection_epoch=2, space_epoch=0, sequence=2)["reason"],
                         "input_epoch_outdated")
        self.assertEqual(self.motion.observe.call_count, 3)

    def test_input_timing_preserves_delivery_and_gap_across_recovery(self):
        self.connect()
        self.send()
        self.now += 319_999_999
        self.assertEqual(self.dispatch("info")["reason"], "input_timeout")
        status = self.send(received_monotonic_ns=self.now + 1 - 40_000_000, source_monotonic_ns=10_000_001)
        self.assertEqual(status["reason"], "waiting_baseline_confirmation")
        timing = status["input"]
        self.assertEqual(timing["age_ms"], 40.)
        self.assertEqual(timing["delivery_ms"], 40.)
        self.assertEqual(timing["gap_ms"], 280.)
        self.assertEqual(timing["last_timeout"], {"previous_sequence": 1, "sequence": 2,
                                                  "gap_ms": 280., "delivery_ms": 40.,
                                                  "sample_gap_ms": 10., "delay_change_ms": 270.})
        self.assertEqual(self.send(source_monotonic_ns=20_000_001)["input"]["last_timeout"], timing["last_timeout"])
        self.dispatch("stop")
        self.assertIsNone(self.connect()["input"]["last_timeout"])

    def test_network_metrics_use_intervals_not_unsynchronized_clock_origins(self):
        self.connect()
        source = 8_100_000_000_000
        self.send(source_monotonic_ns=source)
        self.now += 89_999_999
        data = self.send(sequence=4, source_monotonic_ns=source + 30_000_000)["input"]
        self.assertEqual(data["skipped_sequences"], 2)
        self.assertEqual(data["source_hz"], 100.)
        self.assertEqual(data["accepted_hz"], 11.11)
        self.assertEqual(data["sample_gap_ms"], 30.)
        self.assertEqual(data["gap_ms"], 90.)
        self.assertEqual(data["delay_change_ms"], 60.)
        self.assertEqual(data["delivery_ms"], 0.)
        self.now += 999_999
        data = self.send(sequence=5, source_monotonic_ns=source + 40_000_000)["input"]
        self.assertEqual(data["delay_change_ms"], -9.)
        self.assertEqual(data["peak_delay_increase_ms"], 60.)
        self.assertEqual(self.send(sequence=3)["reason"], "input_out_of_order")
        data = self.send(connection_epoch=2, sequence=0, source_monotonic_ns=1)["input"]
        self.assertIsNone(data["delay_change_ms"])
        self.assertIsNone(data["source_hz"])
        self.assertIsNone(data["accepted_hz"])
        self.assertEqual(data["skipped_sequences"], 0)
        self.assertEqual(data["peak_delay_increase_ms"], 0.)

    def test_long_capture_interval_does_not_imply_network_jitter(self):
        self.connect()
        self.send(source_monotonic_ns=1)
        self.now += 169_999_999
        data = self.send(source_monotonic_ns=170_000_001)["input"]
        self.assertIsNone(data["last_timeout"])
        self.assertEqual(data["sample_gap_ms"], 170.)
        self.assertEqual(data["delay_change_ms"], 0.)
        self.assertEqual(data["source_hz"], 5.88)
        self.assertEqual(data["accepted_hz"], 5.88)

    def test_g1_input_window_is_inclusive_through_300_ms(self):
        self.connect()
        self.send()
        self.assertEqual(INPUT_AGE_NS, 300_000_000)
        self.now += 300_000_000
        self.assertEqual(self.dispatch("info")["reason"], "waiting_baseline_confirmation")
        self.assertTrue(self.plugin.teaching_status()[3])
        self.feedback_sent.clear()
        self.assertTrue(self.feedback()["available"])
        self.now += 1
        self.assertEqual(self.dispatch("info")["reason"], "input_timeout")
        self.assertFalse(self.plugin.teaching_status()[3])
        self.feedback_sent.clear()
        self.assertFalse(self.feedback()["available"])
        result = self.send(received_monotonic_ns=self.now + 1 - INPUT_AGE_NS)
        self.assertEqual(result["input"]["age_ms"], 300.)
        result = self.send(received_monotonic_ns=self.now - INPUT_AGE_NS)
        self.assertEqual(result["reason"], "input_stale")
        self.motion.invalidate_input.assert_called_once()
        self.feedback_sent.clear()
        self.assertEqual(self.feedback()["state"], "hold")
        self.assertFalse(self.plugin.teaching_status()[3])

    def test_untracked_input_does_not_enable_teaching_or_pico_ready(self):
        self.connect()
        status = self.send(head_reference={"tracked": False, "position": None, "orientation_xyzw": None})
        self.motion.observe.assert_called_once()
        self.assertFalse(status["input"]["tracked"])
        self.assertFalse(self.plugin.teaching_status()[3])
        self.assertEqual(self.feedback()["state"], "hold")

    def test_losing_status_publisher_stops_motion(self):
        stopped = Event()
        self.motion.stop.side_effect = lambda **_: stopped.set()
        self.core.create_publisher.return_value.publish.side_effect = RuntimeError("DDS 写入失败")
        self.connect()
        self.assertTrue(stopped.wait(1))
        self.motion.stop.assert_called_once_with(reason="status_publish_failed")
        self.assertEqual(self.dispatch("info")["reason"], "status_publish_failed")

    def test_pico_write_oserror_stops_motion_and_cleanup_error_does_not_lose_recording(self):
        stopped = Event()
        self.motion.stop.side_effect = lambda **_: stopped.set()
        capture = Capture()
        capture.append(0, (0., 0.))
        capture.append(10_000_000, (0.001, 0.))
        self.motion.take_recording.return_value = capture
        self.pico_publisher.publish.side_effect = OSError("closed")
        self.core.destroy_subscription.side_effect = RuntimeError("already destroyed")
        with self.assertLogs("teleop_control", level="ERROR"):
            self.connect()
            self.send()
            self.assertTrue(stopped.wait(1))
            self.assertEqual(self.dispatch("info")["reason"], "status_publish_failed")
            self.motion.stop.assert_called_once_with(reason="status_publish_failed")
            self.assertTrue(self.dispatch("stop")["last_recording"]["complete"])
        self.assertEqual(self.store.names(), [capture.filename])

    def test_estop_blocks_teaching_and_recording_before_async_guard_update(self):
        from teaching import A3TeachingAdapter

        self.connect()
        self.send()
        self.motion.status.return_value = {"active": False, "reason": "grip_to_start"}
        adapter = A3TeachingAdapter(self.plugin, self.store, lambda **_: None, Mock())
        for state, reason in (("active", "emergency_stop_active"), ("stale", "estop_feedback_stale")):
            self.plugin._estop_status = Mock(return_value={"state": state})
            info = adapter.info()
            self.assertEqual(info["reason"], reason)
            self.assertFalse(info["can_record"])
            self.assertFalse(adapter.check()["ready"])
            self.assertIn("急停", info["teleop_hint"])
            self.assertEqual(self.dispatch("record_start")["error"], reason)
        self.motion.record_start.assert_not_called()

    def test_old_teaching_finish_cannot_stop_new_canvas_recording(self):
        from teaching import A3TeachingAdapter

        self.connect()
        self.send()
        self.motion.status.return_value = {"active": False, "reason": "grip_to_start"}
        adapter = A3TeachingAdapter(self.plugin, self.store, Mock(), Mock())
        old, new = Capture(), Capture()
        self.motion.record_start.side_effect = [old.status(), new.status()]
        adapter.record()
        old.append(0, (0., 0.))
        old.append(10_000_000, (0.001, 0.))
        self.motion.take_recording.side_effect = [old, None, new]
        self.assertEqual(self.dispatch("record_stop")["filename"], old.filename)
        self.assertEqual(self.dispatch("record_stop")["reason"], "no_recording")
        self.dispatch("record_start")
        self.motion.status.return_value["recording"] = new.status()
        self.assertEqual(adapter.finish()["filename"], old.filename)
        self.motion.stop.assert_not_called()
        self.assertEqual(self.motion.take_recording.call_count, 2)
        self.assertEqual(self.dispatch("info")["motion"]["recording"]["filename"], new.filename)

    def test_teaching_observer_cannot_stop_replacement_session(self):
        from teaching import A3TeachingAdapter

        control = Mock()
        control.teaching_status.return_value = ({}, 3, True, True,
            {"action_id": "old", "generation": 1, "status": "running"})
        adapter = A3TeachingAdapter(control, self.store, Mock(), Mock())
        self.assertEqual(adapter.wait("old")["result"]["reason"], "action_replaced")
        control.stop.assert_not_called()

    def test_teaching_timeout_racing_replacement_is_cancelled(self):
        from teaching import A3TeachingAdapter

        control = Mock()
        control.teaching_status.return_value = ({}, 1, False, False,
            {"action_id": "old", "generation": 1, "status": "running"})
        control.stop.side_effect = ValueError("teaching_session_changed")
        adapter = A3TeachingAdapter(control, self.store, Mock(), Mock())
        adapter.completion_timeout = 0
        self.assertEqual(adapter.wait("old")["result"]["reason"], "action_replaced")
        control.stop.assert_called_once_with(generation=1)

    def test_inspect_start_difference_and_action_status_never_start_motion(self):
        capture = Capture()
        for index in range(360):
            capture.append(1_000_000_000 + index * 10_000_000, (index * .0001, -.01))
        capture.finish("recording_stopped")
        self.store.save(capture)
        filename = capture.filename
        info = self.dispatch("inspect", filename=filename)
        self.assertTrue(info["complete"])
        self.assertEqual(info["joint_names"], ["left", "right"])
        self.assertEqual(info["duration_seconds"], info["duration_s"])
        self.assertLessEqual(len(info["preview"]), 181)
        for i in (0, -1):
            self.assertEqual(info["preview"][i], {"t": capture.frames[i][0] / 1e9, "kind": "target",
                                                  "target_q": list(capture.frames[i][1]), "feedback_q": None})
        self.assertEqual(self.dispatch("action_status", action_id="old")["code"], "unknown_action_id")
        self.assertEqual(self.dispatch("play", filename=filename, execute=False)["code"], "use_inspect_before_replay")
        self.assertEqual(self.dispatch("start_difference", filename="../bad")["code"], "invalid_trajectory_filename")
        self.factory.assert_not_called()
        difference = {"ready": False, "current_q": [.1, -.01], "target_q": [0., -.01],
                      "joint_delta_rad": [.1, 0.]}
        self.motion.start_difference.return_value = difference
        self.assertEqual(self.dispatch("start_difference", filename=filename), difference)
        self.motion.start_difference.assert_called_once_with(capture.frames)
        self.motion.start.assert_not_called()
        self.motion.prepare_replay.assert_not_called()
        self.core.create_subscription.assert_not_called()
        self.core.create_publisher.assert_not_called()
        self.assertEqual(self.dispatch("info")["state"], "idle")

    def test_record_and_replay_use_persistent_files_and_exclude_live_motion(self):
        self.assertEqual(self.dispatch("record_start")["error"], "start_teleop_before_recording")
        self.connect()
        self.motion.status.return_value.update(active=True, reason="following")
        capture = Capture()
        self.motion.record_start.return_value = capture.status()
        started = self.dispatch("record_start")
        self.assertEqual(started["filename"], capture.filename)
        self.assertTrue(started["recording"]["active"])
        capture.append(1_000_000_000, (0., 0.))
        capture.append(1_010_000_000, (0.003, -0.003))
        capture.finish("grip_released")
        self.motion.take_recording.side_effect = [capture, None, None]
        saved = self.dispatch("record_stop")
        self.assertTrue(saved["complete"])
        self.assertEqual(self.dispatch("recordings")["recordings"], [capture.filename])
        self.assertEqual(self.dispatch("inspect", filename=capture.filename)["start_joints_rad"],
                         {"left": 0., "right": 0.})
        self.assertEqual(self.dispatch("play", filename=capture.filename)["error"], "stop_teleop_before_replay")
        self.dispatch("stop")

        replay = Mock()
        replay.status.return_value = {"active": False, "reason": "moving_to_start", "replay": {"active": True}}
        replay.take_recording.return_value = None
        cancelled = Event()
        replay.wait_replay.side_effect = cancelled.wait

        def stop_replay():
            replay.status.return_value = {"active": False, "reason": "stopped",
                                          "replay": {"active": False, "frame": 0}}
            cancelled.set()

        replay.stop.side_effect = stop_replay
        self.factory.return_value = replay
        accepted = self.dispatch("play", filename=capture.filename)
        self.assertEqual(accepted["state"], "running")
        action_id = accepted["action_id"]
        self.assertEqual(self.dispatch("action_status", action_id=action_id)["phase"], "moving_to_start")
        replay.status.return_value["reason"] = "replaying"
        self.assertEqual(self.dispatch("action_status", action_id=action_id)["phase"], "replaying")
        self.assertEqual(self.dispatch("action_status", action_id="wrong")["code"], "unknown_action_id")
        self.assertTrue(self.dispatch("info")["replay_active"])
        self.assertFalse(self.notified.is_set())
        self.bundle.action_response_sent(accepted["action_id"])
        self.core.create_subscription.assert_called_once()
        replay.prepare_replay.assert_called_once_with(capture.filename, [(0, (0., 0.)), (10_000_000, (0.003, -0.003))])
        self.assertEqual(self.connect()["error"], "replay_active")
        self.assertEqual(self.dispatch("stop")["state"], "idle")
        replay.stop.assert_called_once()
        self.assertTrue(self.notified.wait(1))
        self.assertEqual(self.dispatch("action_status", action_id=action_id)["status"], "cancelled")
        self.notify.assert_called_once_with(accepted["action_id"], "cancelled",
            {"filename": capture.filename, "frames": 0, "reason": "stopped"}, "teleop_control", retries=2)

    def test_play_can_replace_an_unconfirmed_canvas_binding_but_never_an_operator(self):
        self.connect()
        self.send()
        capture = Capture()
        capture.append(1_000_000_000, (0., 0.))
        capture.append(1_010_000_000, (.003, 0.))
        capture.finish("recording_stopped")
        self.store.save(capture)
        self.assertEqual(self.dispatch("play", filename="../bad")["code"], "invalid_trajectory_filename")
        self.motion.stop.assert_not_called()

        replay = Mock()
        replay.status.return_value = {"active": False, "reason": "replay_completed",
                                      "replay": {"active": False, "frame": 2}}
        replay.take_recording.return_value = None
        self.factory.return_value = replay
        live = self.motion.status.return_value
        for change in ({"reason": "grip_to_start"}, {"recording": {"active": True}},
                       {"reason": "following", "active": True}):
            with self.subTest(change=change):
                live.clear()
                live.update(active=False, reason="waiting_baseline_confirmation")
                replay.prepare_replay.side_effect = lambda *_: live.update(change)
                self.assertEqual(self.dispatch("play", filename=capture.filename)["code"],
                                 "stop_teleop_before_replay")
                self.motion.stop.assert_not_called()
                replay.start.assert_not_called()
                self.core.destroy_subscription.assert_not_called()

        live.update(active=False, reason="waiting_baseline_confirmation")
        replay.prepare_replay.side_effect = None
        started = self.dispatch("play", filename=capture.filename)
        self.assertEqual(started["status"], "running")
        self.bundle.action_response_sent(started["action_id"])
        self.assertTrue(self.notified.wait(1))
        self.motion.stop.assert_called_once()
        self.core.destroy_subscription.assert_called_once()
        replay.start.assert_called_once()
        self.assertIsNone(self.dispatch("info")["binding"])

    def test_replay_reports_completed_or_error_after_mcp_admission(self):
        card, = self.bundle.get_all_tools()
        self.assertEqual(card["inputSchema"]["x-completion"]["actions"], ["play"])
        capture = Capture()
        capture.append(1_000_000_000, (0., 0.))
        capture.append(1_010_000_000, (0.003, 0.))
        capture.finish("recording_stopped")
        self.store.save(capture)
        action_ids = set()
        for reason, expected in (("replay_completed", "completed"), ("emergency_stop_active", "error")):
            with self.subTest(reason=reason):
                self.notified.clear()
                self.notify.reset_mock()
                replay = Mock()
                replay.take_recording.return_value = None
                replay.status.return_value = {"active": False, "reason": reason,
                                              "replay": {"active": False, "frame": 2}}
                self.factory.return_value = replay
                motion_finished = Event()

                def finish(_):
                    motion_finished.set()
                    return True

                replay.wait_replay.side_effect = finish
                result = self.dispatch("play", filename=capture.filename)
                self.assertEqual(result["status"], "running")
                action_id = result["action_id"]
                self.assertNotIn(action_id, action_ids)
                action_ids.add(action_id)
                self.assertTrue(motion_finished.wait(1))
                self.notify.assert_not_called()
                self.bundle.action_response_sent(action_id)
                self.assertTrue(self.notified.wait(1))
                self.notify.assert_called_once_with(action_id, expected,
                    {"filename": capture.filename, "frames": 2, "reason": reason}, "teleop_control", retries=2)
                self.assertEqual(self.dispatch("info")["last_action"]["status"], expected)
                self.assertEqual(self.dispatch("action_status", action_id=action_id), self.dispatch("info")["last_action"])
                for old_id in action_ids - {action_id}:
                    self.assertEqual(self.dispatch("action_status", action_id=old_id)["code"], "unknown_action_id")

    def test_failed_save_can_be_retried_and_modified_files_cannot_play(self):
        self.connect()
        capture = Capture()
        capture.append(1_000_000_000, (0., 0.))
        capture.append(1_010_000_000, (0.003, 0.))
        capture.finish("recording_stopped")
        self.motion.take_recording.side_effect = [capture, None, None]
        with patch.object(self.store, "save", side_effect=OSError("disk unavailable")):
            self.assertEqual(self.dispatch("record_stop")["state"], "error")
        saved = self.dispatch("record_stop")
        self.assertTrue(saved["complete"])
        self.dispatch("stop")
        path = self.store.directory / capture.filename
        payload = json.loads(path.read_text())
        payload["frames"][1][1][0] = 0.004
        path.write_text(json.dumps(payload))
        self.assertEqual(self.dispatch("play", filename=capture.filename)["error"], "trajectory_checksum_mismatch")
        self.assertEqual(self.dispatch("play", filename="../other.json")["error"], "invalid_trajectory_filename")
        self.factory.assert_called_once()

    def test_stop_releases_lifecycle_lock_before_saving_with_concurrent_record_start(self):
        self.connect()
        capture = Capture()
        capture.append(1_000_000_000, (0., 0.))
        capture.append(1_010_000_000, (0.003, 0.))
        self.motion.take_recording.side_effect = [capture, None]
        saving, release_save, record_requested = Event(), Event(), Event()
        save = self.store.save
        results = {}

        def stalled_save(recording):
            saving.set()
            if not release_save.wait(2):
                raise RuntimeError("save_test_timeout")
            return save(recording)

        def request_recording():
            record_requested.set()
            results["record_start"] = self.dispatch("record_start")

        stop = Thread(target=lambda: results.update(stop=self.dispatch("stop")), daemon=True)
        record = Thread(target=request_recording, daemon=True)
        with patch.object(self.store, "save", side_effect=stalled_save):
            stop.start()
            try:
                self.assertTrue(saving.wait(1))
                self.motion.stop.assert_called_once()
                lifecycle_lock = self.plugin._lifecycle_lock
                self.assertTrue(lifecycle_lock.acquire(blocking=False), "保存期间仍持有生命周期锁")
                lifecycle_lock.release()
                record.start()
                self.assertTrue(record_requested.wait(1))
            finally:
                release_save.set()
                stop.join(2)
                if record.ident is not None:
                    record.join(2)
        self.assertFalse(stop.is_alive())
        self.assertFalse(record.is_alive())
        self.assertEqual(results["stop"]["state"], "idle")
        self.assertTrue(results["stop"]["last_recording"]["complete"])
        self.assertEqual(results["record_start"]["error"], "start_teleop_before_recording")

    def test_stop_during_file_load_prevents_replay_from_starting(self):
        loading, proceed = Event(), Event()

        def load(_):
            loading.set()
            if not proceed.wait(2):
                raise RuntimeError("file_load_test_timeout")
            return [(0, (0., 0.)), (10_000_000, (0.001, 0.))]

        result = []
        with patch.object(self.store, "load", side_effect=load):
            runner = Thread(target=lambda: result.append(self.dispatch("play", filename="sample")))
            runner.start()
            try:
                self.assertTrue(loading.wait(1))
                self.assertEqual(self.dispatch("stop")["state"], "idle")
            finally:
                proceed.set()
                runner.join(2)
        self.assertEqual(result[0]["error"], "motion_changed_during_load")
        self.motion.start.assert_not_called()

    def test_invalid_recording_is_not_listed_and_does_not_block_next_recording(self):
        self.connect()
        capture = Capture()
        capture.append(1_000_000_000, (0., 0.))
        capture.append(1_010_000_000, (0.3, 0.))
        self.motion.take_recording.side_effect = [capture, None]
        self.assertEqual(self.dispatch("record_stop")["error"], "trajectory_joint_step")
        self.assertEqual(self.dispatch("recordings")["recordings"], [])
        self.motion.record_start.return_value = Capture().status()
        self.assertTrue(self.dispatch("record_start")["recording"]["active"])

    def assert_trajectory_boundary(self, frames, extra_frame, *, capture_reason, store_error):
        capture = Capture()
        origin = 1_000_000_000
        for stamp, positions in frames:
            capture.append(origin + stamp, positions)
        self.assertTrue(capture.status()["active"])
        self.assertEqual(capture.frames, frames)

        stamp, positions = extra_frame
        capture.append(origin + stamp, positions)
        self.assertFalse(capture.status()["active"])
        self.assertEqual(capture.status()["reason"], capture_reason)
        self.assertEqual(capture.frames, frames)
        self.assertTrue(self.store.save(capture)["complete"])
        self.assertEqual(self.store.load(capture.filename), frames)

        oversized = Capture()
        # 绕过录制截断，验证存储层也会独立拒绝越界数据。
        oversized.frames = [*frames, extra_frame]
        with self.assertRaisesRegex(ValueError, f"^{store_error}$"):
            self.store.save(oversized)
        self.assertEqual(self.store.names(), [capture.filename])

    def test_trajectory_preserves_timestamps_for_bounded_holds_only(self):
        capture = Capture()
        frames = [(0, (0., 0.)), (29_999_999, (0., 0.002)),
                  (59_999_999, (0., 0.002)), (359_999_999, (0., 0.002)),
                  (369_999_999, (0.001, 0.002))]
        for stamp, positions in frames:
            capture.append(1_000_000_000 + stamp, positions)
        capture.finish("recording_stopped")
        self.assertEqual(self.store.save(capture)["frames"], len(frames))
        self.assertEqual(self.store.load(capture.filename), frames)

    def test_trajectory_invalid_gaps_rejected_on_save_and_checksummed_read(self):
        capture = Capture()
        capture.append(0, (0., 0.))
        capture.append(10_000_000, (0., 0.))
        self.store.save(capture)
        path = self.store.directory / capture.filename
        header = json.loads(path.read_text())
        header.pop("sha256")
        for gap, positions in ((0, (0., 0.)), (30_000_000, (0., 1e-12)),
                               (97_000_000, (0.001, 0.)), (300_000_000, (0., 0.001)),
                               (300_000_001, (0., 0.))):
            with self.subTest(gap=gap, positions=positions):
                capture.frames = [(0, (0., 0.)), (gap, positions)]
                with self.assertRaisesRegex(ValueError, "^trajectory_time_gap$"):
                    self.store.save(capture)
                payload = {**header, "frames": capture.frames}
                digest = hashlib.sha256(json.dumps(payload, separators=(",", ":")).encode()).hexdigest()
                path.write_text(json.dumps({**payload, "sha256": digest}))
                with self.assertRaisesRegex(ValueError, "^trajectory_time_gap$"):
                    self.store.load(capture.filename)

    def test_trajectory_duration_limit_includes_exactly_30_seconds(self):
        frames = [(index * 20_000_000, (0., 0.)) for index in range(1501)]
        self.assert_trajectory_boundary(
            frames, (30_000_000_001, (0., 0.)),
            capture_reason="recording_limit", store_error="trajectory_time",
        )

    def test_trajectory_frame_limit_includes_exactly_3001_frames(self):
        frames = [(index * 5_000_000, (0., 0.)) for index in range(3001)]
        self.assert_trajectory_boundary(
            frames, (15_005_000_000, (0., 0.)),
            capture_reason="recording_limit", store_error="trajectory_frame_count",
        )

    def test_trajectory_excursion_limit_includes_exactly_point_four_radians(self):
        frames = [(index * 10_000_000, (-0.2 + index * 0.004, 0.)) for index in range(101)]
        self.assert_trajectory_boundary(
            frames, (1_010_000_000, (0.200001, 0.)),
            capture_reason="recording_excursion_limit", store_error="trajectory_joint_excursion",
        )

    def test_checksummed_file_over_live_excursion_is_rejected_before_motion(self):
        capture = Capture()
        capture.append(1_000_000_000, (0., 0.))
        capture.append(1_010_000_000, (0.003, 0.))
        capture.finish("recording_stopped")
        self.store.save(capture)
        path = self.store.directory / capture.filename
        file = json.loads(path.read_text())
        file.pop("sha256")
        # 文件摘要、时间戳和单帧步长都合法，但总偏移达到 0.5 rad。
        file["frames"] = [[index * 10_000_000, [index * 0.004, 0.]] for index in range(126)]
        file["sha256"] = hashlib.sha256(json.dumps(file, separators=(",", ":")).encode()).hexdigest()
        path.write_text(json.dumps(file))
        self.assertEqual(self.dispatch("play", filename=capture.filename)["error"], "trajectory_joint_excursion")
        self.factory.assert_not_called()

    def test_teaching_card_reuses_control_for_recording_and_confirmed_trial(self):
        from teaching import teaching_plugin

        self.store.directory /= "recordings"
        teaching = teaching_plugin(self.plugin, self.store, lambda **kwargs: None, lambda: (0., 0.))
        bundle = DriverBundle([self.plugin, teaching])

        def call(action, **args):
            return bundle.dispatch("a3_teaching", {"action": action, **args})

        self.assertEqual([card["name"] for card in bundle.get_all_tools()],
                         ["teleop_control", "a3_teaching"])
        self.assertIn("html", call("ui"))
        self.assertTrue(call("check")["ready"])
        self.factory.assert_not_called()
        draft = call("new")["id"]
        self.connect()
        self.send()
        self.motion.status.return_value = {"active": False, "reason": "grip_to_start"}
        capture = Capture()
        self.motion.record_start.return_value = capture.status()
        self.motion.take_recording.side_effect = [capture, None]
        self.assertEqual(call("record", draft_id=draft)["recording"]["filename"], capture.filename)
        self.motion.status.return_value["recording"] = capture.status()
        capture.append(1_000_000_000, (0., 0.))
        capture.append(1_010_000_000, (0.003, 0.))
        save = self.store.save
        with patch.object(self.store, "save", side_effect=OSError("write failed")) as write:
            with self.assertRaisesRegex(OSError, "write failed"):
                call("finish", draft_id=draft)
            write.side_effect = save
            self.assertTrue(call("finish", draft_id=draft)["complete"])
        self.assertEqual(self.dispatch("info")["state"], "idle")

        self.motion.prepare_replay.return_value = (0., 0.)
        self.motion.wait_replay.return_value = True
        self.motion.status.return_value = {"active": False, "reason": "replay_completed",
                                           "replay": {"active": False, "frame": 2}}
        preview = call("trial", draft_id=draft)
        self.assertFalse(preview["executed"])
        self.assertEqual(self.motion.start.call_count, 1)
        with self.assertRaisesRegex(ValueError, "user_confirmation_required"):
            call("trial", draft_id=draft, execute=True, preview_id=preview["preview_id"])
        result = call("trial", draft_id=draft, execute=True, preview_id=preview["preview_id"],
                      workspace_clear=True, take_control=True)
        bundle.action_response_sent(result["action_id"])
        teaching.observer.join(2)
        self.assertEqual(call("info")["draft"]["trial"]["status"], "completed")
        saved = call("save", draft_id=draft, name="双臂示范", conditions="工位清空", effect_confirmed=True)
        self.assertIn("asset_id", saved)

    def test_trajectory_store_rejects_symlink_and_non_regular_files(self):
        capture = Capture()
        capture.append(1_000_000_000, (0., 0.))
        capture.append(1_010_000_000, (0.003, 0.))
        capture.finish("recording_stopped")
        self.store.save(capture)
        link = self.store.directory / Capture().filename
        link.symlink_to(self.store.directory / capture.filename)
        directory = self.store.directory / Capture().filename
        directory.mkdir()
        self.assertEqual(self.store.names(), [capture.filename])
        with self.assertRaises(OSError):
            self.store.load(link.name)
        with self.assertRaisesRegex(ValueError, "invalid_trajectory_file"):
            self.store.load(directory.name)


if __name__ == "__main__":
    unittest.main()
