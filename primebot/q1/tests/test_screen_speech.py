"""Native TTS telemetry to screen hooks, without ROS, a network or a robot."""
from pathlib import Path
from queue import Queue
import sys
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

for root in (Path(__file__).resolve().parents[1], Path(__file__).resolve().parents[3]):
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))

from screen_speech import NativeSpeech
from speech_face import SpeakingArbiter
from tts import DOMAIN, MAX_PLAYING, PLAYBACK_TIMEOUT_S


A, B, C = ("q1-tts-" + c * 32 for c in "abc")


class NativeSpeechTest(unittest.TestCase):
    def setUp(self):
        patcher = patch("screen_speech.monotonic", return_value=10.0)
        self.clock = patcher.start()
        self.addCleanup(patcher.stop)
        self.events = Queue(maxsize=8)
        self.active_since = NS(value=1.0)
        node, qos = Mock(), object()
        with patch.dict(sys.modules, {"aimdk_msgs.msg": NS(TtsStatus=object),
                                      "rclpy.qos": NS(qos_profile_sensor_data=qos)}):
            self.speech = NativeSpeech(node, self.events, self.active_since)
        node.create_subscription.assert_called_once_with(object, "/interaction/tts_status",
                                                         self.speech.observe, qos)
        node.create_timer.assert_called_once_with(.25, self.speech.tick)

    def status(self, trace, value, domain=DOMAIN):
        self.speech.observe(NS(trace_id=trace, domain=domain, tts_status=NS(value=value)))

    def test_timer_failure_removes_the_partial_subscription(self):
        node = Mock()
        node.create_timer.side_effect = RuntimeError("no timer")
        with patch.dict(sys.modules, {"aimdk_msgs.msg": NS(TtsStatus=object),
                                      "rclpy.qos": NS(qos_profile_sensor_data=object())}):
            with self.assertRaises(RuntimeError):
                NativeSpeech(node, self.events, self.active_since)
        node.destroy_subscription.assert_called_once_with(node.create_subscription.return_value)

    def drain(self):
        return [self.events.get_nowait() for _ in range(self.events.qsize())]

    def test_incomplete_speech_from_inactive_and_previous_canvas_cannot_hold_new_face(self):
        self.active_since.value = 0.0
        self.status(A, 1)
        self.active_since.value = 2.0
        self.status(A, 2)
        self.status(B, 1)
        self.active_since.value = 3.0  # Stop and restart between DDS messages.
        self.status(B, 2)
        self.status(C, 1)
        self.status(C, 3)
        self.assertEqual(self.drain(), [(10, "on_speaking", B), (10, "on_speaking", C), (10, "on_idle", C)])

    def test_only_motus_progress_and_normalized_firmware_traces(self):
        for trace, domain in ((A, "other"), (A, ""), (A + "_12", DOMAIN), (A + "_bad!", ""),
                              (A[:-1], DOMAIN), (A.upper(), DOMAIN), ("other", DOMAIN)):
            self.status(trace, 1, domain)
        for state in (0, 6, 8):
            self.status(A, state)
        self.assertFalse(self.drain())
        self.status(A + "_145z7tKg8FcZ530DKmvZo2g", 2, "")
        self.status(A, 1)
        self.status(A, 2)
        self.status(A, 4, "other")
        self.assertEqual(self.drain(), [(10, "on_speaking", A)])
        self.status(A + "_x1", 3, "")
        self.assertEqual(self.drain(), [(10, "on_idle", A)])

    def test_terminal_before_progress_and_duplicate_status(self):
        for n, terminal in enumerate((3, 4, 5, 7)):
            early, started = (f"q1-tts-{i:032x}" for i in (2 * n, 2 * n + 1))
            self.status(early, terminal)
            self.status(early, 2)
            self.status(started, 1)
            self.status(started, terminal)
            self.status(started, terminal)
            self.status(started, 2)
            self.assertEqual(self.drain(), [(10, "on_speaking", started), (10, "on_idle", started)])

    def test_overlap_and_late_progress_release_only_newest_face(self):
        timers, sent = [], []

        def send(*args, hook, **kwargs):
            sent.append(hook)
            return {"accepted": True}

        arbiter = SpeakingArbiter(threading.Lock(), threading.Event(), send, {"on_speaking": ("play", {})}, ("reset", {}),
                                  schedule=lambda delay, callback: timers.append(callback))
        with patch("speech_face.time", NS(monotonic=lambda: 9.0)):
            arbiter.start_canvas()
        for trace in (A, B, A, C, B):
            self.status(trace, 2)
        self.status(A, 4)
        self.status(C, 3)
        self.status(A, 2)
        self.status(B, 2)
        events = self.drain()
        self.assertEqual(events, [(10, "on_speaking", trace) for trace in (A, B, C)])
        self.status(B, 4)
        last = self.drain()
        self.assertEqual(last, [(10, "on_idle", C)])
        for stamp, hook, trace in events + last:
            arbiter.on_hook(hook, {"q1_native_trace": trace, "after_speech": hook == "on_idle"},
                            received_at=stamp)
        self.assertEqual(sent, ["on_speaking"])
        self.assertEqual(len(timers), 1)
        timers[0]()
        self.assertEqual(sent, ["on_speaking", "on_idle"])

    def test_missing_terminal_has_fixed_deadline_per_sentence(self):
        self.status(A, 1)
        self.clock.return_value = 11
        self.status(B, 1)
        self.status(A, 2)
        self.drain()
        self.clock.return_value = 10 + PLAYBACK_TIMEOUT_S
        self.speech.tick()
        self.assertEqual(set(self.speech.active), {B})
        self.assertFalse(self.drain())
        self.clock.return_value += 1
        self.speech.tick()
        self.status(A, 2)
        self.status(B, 3)
        self.assertEqual(self.drain(), [(11 + PLAYBACK_TIMEOUT_S, "on_idle", B)])

    def test_full_queue_keeps_only_latest_event_with_original_timestamp(self):
        self.events = self.speech.events = Queue(maxsize=1)
        self.status(A, 1)
        self.status(B, 2)
        self.status(A, 4)
        self.assertEqual(self.drain(), [(10, "on_speaking", A)])
        self.clock.return_value = 11
        self.speech.tick()
        self.status(B, 3)
        self.assertEqual(self.drain(), [(10, "on_speaking", B)])
        self.clock.return_value = 12
        self.speech.tick()
        self.speech.tick()
        self.assertEqual(self.drain(), [(11, "on_idle", B)])

    def test_speech_ending_while_queue_is_full_does_not_start_late(self):
        self.events = self.speech.events = Queue(maxsize=1)
        self.status(A, 1)
        self.status(B, 1)
        self.status(B, 4)
        self.status(A, 3)
        self.assertEqual(self.drain(), [(10, "on_speaking", A)])
        self.speech.tick()
        self.assertEqual(self.drain(), [(10, "on_idle", A)])

    def test_lost_status_does_not_fill_up_tracking_forever(self):
        for i in range(100):
            self.status(f"q1-tts-{i:032x}", 1)
        self.assertEqual(len(self.speech.active), MAX_PLAYING)
        self.assertLessEqual(len(self.speech.finished), 64)
        self.drain()
        self.speech.tick()
        self.assertEqual(self.drain(), [(10, "on_speaking", f"q1-tts-{99:032x}")])


if __name__ == "__main__":
    unittest.main()
