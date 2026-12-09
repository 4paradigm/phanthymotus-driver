import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from agibot.A3.preview_pause import PreviewPauseRelay, RecordingPreviewPause
from agibot.A3.teaching import Teach


class TeachTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.enabled = False
        self.unknown = False
        self.reject_disable = False
        self.commands = []
        self.notifications = []
        self.pose = [0.] * 14
        self.names = [str(index) for index in range(14)]
        nodes = SimpleNamespace(rpc=SimpleNamespace(arm_compliance=self.compliance),
                                publish_joint_command=self.publish)
        self.card = Teach(nodes, {"data_dir": directory.name},
                          {"left": self.names[:7], "right": self.names[7:]}, {},
                          lambda *_: (-2, 2), lambda *_: None, lambda *args: args,
                          lambda *_: {}, self.notify)
        self.done = threading.Event()
        self.feed_thread = threading.Thread(target=self.feed)
        self.feed_thread.start()
        self.addCleanup(self.feed_thread.join)
        self.addCleanup(self.done.set)
        self.addCleanup(self.card.stop)
        self.wait(lambda: self.card.sample is not None)

    def compliance(self, operation):
        if operation == "enable":
            self.enabled = True
        if operation == "disable":
            if self.reject_disable:
                raise RuntimeError("offline")
            self.enabled = False
        return {} if self.unknown else {"enabled": self.enabled}

    def feed(self):
        stamp = 0
        while not self.done.is_set():
            stamp += 10_000_000
            self.emit_feedback(stamp)
            self.done.wait(.009)

    def emit_feedback(self, stamp):
        sec, nanosec = divmod(stamp, 1_000_000_000)
        self.card.feedback(SimpleNamespace(name=self.names, position=self.pose,
            header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec))))

    def publish(self, topic, positions):
        self.pose = list(positions.values())
        self.commands.append(self.pose)

    def notify(self, action_id, status, detail, tool):
        self.notifications.append((action_id, status, detail, tool, self.enabled))

    def assert_terminal(self, action_id, status, action, *, compliance=False):
        self.wait(lambda: any(event[0] == action_id for event in self.notifications))
        [(identifier, outcome, detail, tool, enabled)] = [
            event for event in self.notifications if event[0] == action_id
        ]
        self.assertEqual((identifier, outcome, tool, enabled), (action_id, status, "teach", compliance))
        self.assertEqual((detail["action"], detail["name"]), (action, "挥手"))
        return detail

    def wait(self, predicate):
        deadline = time.monotonic() + 2
        while not predicate() and time.monotonic() < deadline:
            time.sleep(.002)
        self.assertTrue(predicate(), self.card.result)

    def call(self, action):
        return self.card.dispatch(action, {"name": "挥手"})

    def record(self):
        action_id = self.call("record")["action_id"]
        self.wait(lambda: self.card.frames and len(self.card.frames) >= 6)
        self.assertTrue(action_id.startswith("teach_record_"))
        self.assertFalse(any(event[0] == action_id for event in self.notifications))
        return action_id

    def setup_preview_pause(self, acknowledge=True):
        self.card.preview_control_file = self.card.directory / "active_streams"
        relay = PreviewPauseRelay(self.card.preview_control_file)
        if acknowledge:
            acquire = RecordingPreviewPause.acquire

            def acknowledge_request(pause, cancel):
                pause.renew()
                relay.acknowledge(relay.active_token(), previews_in_flight=0)
                return acquire(pause, cancel)

            patcher = patch.object(RecordingPreviewPause, "acquire", acknowledge_request)
            patcher.start()
            self.addCleanup(patcher.stop)
        return relay

    def test_completion_schema(self):
        schema = self.card.get_tool()[3]
        self.assertEqual(schema["x-completion"]["actions"], ["record", "play"])
        self.assertGreater(schema["x-completion"]["timeout"], self.card.MAX_TRAJECTORY_S)
        self.assertEqual(schema["x-hooks"]["on_interrupt_motion"], {"action": "abort"})

    def test_recording_keeps_real_timestamps_with_jitter(self):
        self.done.set()
        self.feed_thread.join()
        offsets = [0, 10_800_000, 18_800_000, 98_800_000, 198_800_000]
        deliveries = [0, 10_800_000, 18_800_000, 96_340_000, 196_340_000]
        self.card.frames = []
        origin = 1_796_708_000_000_000_000
        with patch("agibot.A3.teaching.time.monotonic_ns", side_effect=deliveries):
            for offset in offsets:
                self.emit_feedback(origin + offset)
        self.assertEqual(self.card.sample_error, "")
        self.assertEqual([frame[0] for frame in self.card.frames],
                         [offset / 1_000_000_000 for offset in offsets])
        details = self.card.store(self.card.path("jitter"), self.card.frames, "test")
        self.assertEqual(details["points"], len(offsets))

    def test_recording_rejects_gaps_in_source_or_delivery(self):
        self.done.set()
        self.feed_thread.join()
        for source_gap, delivery_gap in ((100_000_001, 10_000_000), (10_000_000, 100_000_001)):
            with self.subTest(source_gap=source_gap, delivery_gap=delivery_gap):
                self.card.sample = None
                self.card.sample_error = ""
                self.card.frames = []
                with patch("agibot.A3.teaching.time.monotonic_ns", side_effect=[0, delivery_gap]):
                    self.emit_feedback(1_000_000_000)
                    self.emit_feedback(1_000_000_000 + source_gap)
                self.assertIn("exceeds 100 ms", self.card.sample_error)
                self.assertIn("source", self.card.sample_error)
                self.assertIn("delivery", self.card.sample_error)
                self.assertEqual(len(self.card.frames), 1)

    def test_recording_and_playback_use_different_live_feedback_limits(self):
        self.done.set()
        self.feed_thread.join()
        self.card.sample = (0, 1, self.pose)
        self.card.state = "playing"
        for age in (38_360_000, 75_000_000):
            with self.subTest(age=age), patch("agibot.A3.teaching.time.monotonic_ns", return_value=age):
                self.assertEqual(self.card.fresh(), self.pose)
        with patch("agibot.A3.teaching.time.monotonic_ns", return_value=75_000_001):
            self.assertEqual(self.card.fresh(self.card.MAX_RECORD_FEEDBACK_GAP_NS), self.pose)
            with self.assertRaisesRegex(ValueError, r"playing: 75\.000001 ms since update \(limit 75 ms\)"):
                self.card.fresh()

    def test_playback_interpolates_across_allowed_recording_gap(self):
        target = [0.05] * 14
        self.card.store(self.card.path("挥手"), [[0, self.pose], [0.100, target]], "test")
        play_id = self.call("play")["action_id"]
        self.assert_terminal(play_id, "completed", "play")
        self.assertEqual(self.commands[-1], target)
        self.assertTrue(any(0 < pose[0] < target[0] for pose in self.commands))

    def test_longer_gap_does_not_allow_larger_position_jump(self):
        with self.assertRaisesRegex(ValueError, "invalid trajectory timing or speed"):
            self.card.store(self.card.path("jump"), [[0, self.pose], [0.100, [0.35] * 14]], "test")

    def test_roundtrip(self):
        relay = self.setup_preview_pause()
        record_id = self.record()
        self.assertEqual(relay.active_token(), record_id)
        result = self.call("save")
        self.assertIsNone(relay.active_token())
        self.assertFalse(self.enabled)
        self.assertGreaterEqual(result["points"], 6)
        terminal = self.assert_terminal(record_id, "completed", "record")
        self.assertEqual(terminal["points"], result["points"])
        self.assertEqual(self.call("list")["names"], ["挥手"])
        self.assertEqual(self.call("info")["points"], result["points"])
        def publish_with_preview_load(topic, positions):
            if relay.active_token() is None:
                time.sleep(.045)
            self.publish(topic, positions)

        with patch.object(self.card.nodes, "publish_joint_command", publish_with_preview_load):
            play_id = self.call("play")["action_id"]
            self.assertTrue(play_id.startswith("teach_play_"))
            self.assert_terminal(play_id, "completed", "play")
        self.assertIsNone(relay.active_token())
        self.assertEqual(self.card.state, "idle", self.card.result)
        self.assertGreater(len(self.commands), 2)
        self.call("delete")
        self.assertEqual(self.call("list")["names"], [])

    def test_abort_and_feedback_loss(self):
        relay = self.setup_preview_pause()
        record_id = self.record()
        self.call("abort")
        self.assertIsNone(relay.active_token())
        self.assert_terminal(record_id, "cancelled", "record")
        self.assertFalse(self.enabled)
        next_id = self.record()
        self.assertNotEqual(record_id, next_id)
        self.done.set()
        terminal = self.assert_terminal(next_id, "error", "record")
        self.assertIn("arm feedback stale", terminal["error"])
        self.assertEqual(self.card.state, "error")
        self.assertFalse(self.enabled)
        self.assertIsNone(relay.active_token())
        self.assertFalse(list(Path(self.card.directory).glob("*.json")))

    def test_abort_during_approach_and_play(self):
        relay = self.setup_preview_pause()
        self.record()
        self.call("save")
        for phase, distance in (("approaching", .1), ("playing", 0)):
            self.pose = [distance] * 14
            self.wait(lambda: self.card.fresh()[0] == distance)
            play_id = self.call("play")["action_id"]
            self.wait(lambda: self.card.state == phase)
            self.assertEqual(relay.active_token(), play_id)
            self.call("abort")
            self.assert_terminal(play_id, "cancelled", "play")
            self.assertIsNone(relay.active_token())
            count = len(self.commands)
            time.sleep(.03)
            self.assertEqual(len(self.commands), count)
            self.assertFalse(self.enabled)

    def test_play_reports_where_the_late_cycle_spent_its_time(self):
        relay = self.setup_preview_pause()
        self.card.store(self.card.path("挥手"), [[0, self.pose], [.1, self.pose]], "test")
        real_wait = self.card.cancel.wait
        real_fresh = self.card.fresh
        for compute_ms, publish_ms, wake_late_ms in ((44, 1, 0), (2, 43, 0), (2, 1, 35)):
            with self.subTest(compute_ms=compute_ms, publish_ms=publish_ms, wake_late_ms=wake_late_ms):
                self.commands.clear()
                elapsed = 0.0
                clock = SimpleNamespace(monotonic=lambda: elapsed, monotonic_ns=time.monotonic_ns)

                def fresh(*args):
                    nonlocal elapsed
                    if self.card.state == "approaching":
                        elapsed += compute_ms / 1000
                    return real_fresh(*args)

                def publish(topic, positions):
                    nonlocal elapsed
                    self.publish(topic, positions)
                    elapsed += publish_ms / 1000

                def wait(timeout):
                    nonlocal elapsed
                    if self.card.state != "approaching":
                        return real_wait(timeout)
                    elapsed += timeout
                    if self.commands:
                        elapsed += wake_late_ms / 1000
                    return False

                with (patch("agibot.A3.teaching.time", clock),
                      patch.object(self.card, "fresh", fresh),
                      patch.object(self.card.cancel, "wait", wait),
                      patch.object(self.card.nodes, "publish_joint_command", publish),
                      patch.object(self.card, "compliance", wraps=self.card.compliance) as compliance):
                    play_id = self.call("play")["action_id"]
                    result = self.assert_terminal(play_id, "error", "play")

                self.assertIn("exceeded 30 ms during approaching", result["error"])
                self.assertIn("cycle_ms=45.00", result["error"])
                self.assertIn(f"feedback_compute_ms={compute_ms:.2f}", result["error"])
                self.assertIn(f"publish_ms={publish_ms:.2f}", result["error"])
                self.assertIn("post_publish_ms=0.00", result["error"])
                self.assertIn(f"planned_wait_ms={max(0, 10 - compute_ms - publish_ms):.2f}", result["error"])
                self.assertIn(f"wake_late_ms={wake_late_ms:.2f}", result["error"])
                self.assertEqual(len(self.commands), 1)
                self.assertEqual([call.args for call in compliance.call_args_list], [(False,), (False,)])
                self.assertIsNone(relay.active_token())

    def test_play_cleans_up_on_stale_feedback(self):
        relay = self.setup_preview_pause()
        frames = [[i / 100, self.pose] for i in range(101)]
        self.card.store(self.card.path("挥手"), frames, "test")
        play_id = self.call("play")["action_id"]
        self.wait(lambda: self.card.state == "playing")
        self.done.set()
        result = self.assert_terminal(play_id, "error", "play")
        self.assertIn("arm feedback stale during playing", result["error"])
        self.assertIn("limit 75 ms", result["error"])
        self.assertIsNone(relay.active_token())

    def test_play_stops_if_preview_lease_cannot_be_renewed(self):
        relay = self.setup_preview_pause()
        frames = [[i / 100, self.pose] for i in range(101)]
        self.card.store(self.card.path("挥手"), frames, "test")
        renew = RecordingPreviewPause.renew

        def fail_during_playback(pause):
            if self.card.state == "playing":
                raise OSError("test renewal failure")
            renew(pause)

        with (patch("agibot.A3.preview_pause.RENEW_NS", 10_000_000),
              patch.object(RecordingPreviewPause, "renew", fail_during_playback)):
            play_id = self.call("play")["action_id"]
            result = self.assert_terminal(play_id, "error", "play")
        self.assertIn("test renewal failure", result["error"])
        self.assertIsNone(relay.active_token())

    def test_unconfirmed_compliance(self):
        relay = self.setup_preview_pause()
        self.unknown = True
        action_id = self.call("record")["action_id"]
        self.assert_terminal(action_id, "error", "record")
        self.assertFalse(self.enabled)
        self.unknown = False
        action_id = self.record()
        self.reject_disable = True
        self.assertEqual(self.call("abort")["state"], "fault")
        self.assertIsNone(relay.active_token())
        self.assertEqual(self.assert_terminal(action_id, "error", "record", compliance=True)["state"], "fault")
        with self.assertRaises(ValueError):
            self.call("record")
        self.reject_disable = False
        self.assertEqual(self.call("abort")["state"], "idle")

    def test_write_failure_closes_compliance(self):
        relay = self.setup_preview_pause()
        self.card.directory = self.card.directory / "file"
        self.card.directory.touch()
        action_id = self.record()
        self.assertIn("error", self.call("save"))
        self.assertIn("error", self.assert_terminal(action_id, "error", "record"))
        self.assertFalse(self.enabled)
        self.assertIsNone(relay.active_token())

    def test_preview_pause_timeout_never_enables_compliance(self):
        relay = self.setup_preview_pause(acknowledge=False)
        with (patch("agibot.A3.preview_pause.ACK_TIMEOUT_NS", 40_000_000),
              patch.object(self.card.nodes.rpc, "arm_compliance") as compliance):
            action_id = self.call("record")["action_id"]
            result = self.assert_terminal(action_id, "error", "record")
            compliance.assert_not_called()
        self.assertIn("camera relay did not confirm", result["error"])
        self.assertFalse(self.enabled)
        self.assertIsNone(relay.active_token())

    def test_abort_while_waiting_for_preview_pause_clears_request(self):
        relay = self.setup_preview_pause(acknowledge=False)
        with patch.object(self.card.nodes.rpc, "arm_compliance") as compliance:
            action_id = self.call("record")["action_id"]
            self.wait(relay.request.exists)
            self.call("abort")
            self.assert_terminal(action_id, "cancelled", "record")
            compliance.assert_not_called()
        self.assertFalse(relay.request.exists())
