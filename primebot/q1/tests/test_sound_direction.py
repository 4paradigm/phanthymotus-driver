"""Q1 sound-direction DSP and card lifecycle tests; no ROS or robot required."""
import random
import struct
import subprocess
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

REPO = Path(__file__).resolve().parents[3]
Q1 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(Q1))

from common.vendor_runtime import DriverBundle
from sound_direction import (
    CAPTURE_BYTES,
    CHANNELS,
    SoundDirectionCard,
    WINDOW_SAMPLES,
    estimate_delay,
    estimate_window,
)


def delayed_pair(delay, length=WINDOW_SAMPLES, seed=14):
    rng = random.Random(seed)
    source = [rng.randint(-2000, 2000) for _ in range(length)]
    if delay > 0:
        second = [0] * delay + source[:-delay]
    elif delay < 0:
        second = source[-delay:] + [0] * -delay
    else:
        second = source[:]
    return source, second


class SoundDirectionDspTests(unittest.TestCase):
    def test_delay_sign_and_magnitude(self):
        first, second = delayed_pair(5)
        self.assertEqual(estimate_delay(first, second)[0], 5)
        self.assertEqual(estimate_delay(second, first)[0], -5)

    def test_window_maps_delay_to_side_and_supports_reversed_mapping(self):
        first, second = delayed_pair(4)
        result = estimate_window(first, second, min_rms=20)
        self.assertIsNone(result["side"])
        self.assertEqual(result["angle_convention"], "relative_delay_only; side_unavailable_until_calibrated")
        self.assertIsNone(result["angle_deg"])
        self.assertEqual(result["reader_window_end_us"] - result["reader_window_start_us"], 64_000)
        self.assertEqual(result["reader_timestamp_ms"], result["reader_window_end_us"] // 1000)
        stamped = estimate_window(first, second, min_rms=20, reader_window_end_us=8_123_456)
        self.assertEqual(stamped["reader_window_end_us"], 8_123_456)
        self.assertEqual(stamped["reader_window_start_us"], 8_059_456)
        self.assertEqual(stamped["reader_timestamp_ms"], 8_123)
        self.assertEqual(result["delay_samples"], 4)
        calibrated_left = estimate_window(
            first, second, min_rms=20, positive_lag_side="left")
        self.assertEqual(calibrated_left["side"], "left")
        calibrated_right = estimate_window(
            first, second, min_rms=20, positive_lag_side="right")
        self.assertEqual(calibrated_right["side"], "right")
        self.assertIn("calibrated_channel_side_mapping", calibrated_left["angle_convention"])

    def test_center_and_silence(self):
        first, second = delayed_pair(0)
        self.assertIsNone(estimate_window(first, second, min_rms=20)["side"])
        self.assertEqual(estimate_window(
            first, second, min_rms=20, positive_lag_side="left")["side"], "center")
        self.assertIsNone(estimate_window([0] * WINDOW_SAMPLES, [0] * WINDOW_SAMPLES))
        rng = random.Random(71)
        unrelated = [rng.randint(-2000, 2000) for _ in range(WINDOW_SAMPLES)]
        self.assertIsNone(estimate_window(first, unrelated, min_rms=20, min_confidence=0.9))

    def test_invalid_configuration_is_rejected(self):
        with self.assertRaises(ValueError):
            SoundDirectionCard("q1", Mock(), "tcp:q1.test:4713", "source",
                               {"positive_lag_side": "front"})
        uncalibrated = SoundDirectionCard("q1", Mock(), "tcp:q1.test:4713", "source")
        self.assertIsNone(uncalibrated.positive_lag_side)
        with self.assertRaises(ValueError):
            SoundDirectionCard("q1", Mock(), "tcp:q1.test:4713", "source",
                               {"max_lag_samples": 0})


class SoundDirectionCardTests(unittest.TestCase):
    def setUp(self):
        self.publish = Mock()
        self.card = SoundDirectionCard(
            "primebot_q1", self.publish, "tcp:q1.test:4713", "q1-mic",
            {"min_rms": 20, "min_confidence": 0.1, "center_lag_samples": 2, "stale_after_s": 0.7},
        )
        self.bundle = DriverBundle([self.card])
        self.addCleanup(self.bundle.stop_all)

    def call(self, action):
        return self.bundle.dispatch("sound_direction", {"action": action})

    @staticmethod
    def fake_recorder(script):
        return subprocess.Popen([sys.executable, "-u", "-c", script],
                                stdout=subprocess.PIPE, bufsize=0)

    def test_canvas_contract_and_unconfigured_endpoint(self):
        info = self.call("info")
        self.assertEqual(info["parameters"]["center_lag_samples"], 2)
        self.assertEqual(info["parameters"]["stale_after_s"], 0.7)
        definition, = self.bundle.get_all_tools()
        self.assertEqual((definition["name"], definition["type"]),
                         ("sound_direction", "sensor"))
        self.assertEqual(definition["topic_out"], [{
            "topic": self.card.topic,
            "format": "data/json",
        }])
        self.assertEqual(set(definition["inputSchema"]["properties"]["action"]["enum"]),
                         {"start", "stop", "info"})
        self.card.pulse_server = ""
        with patch("sound_direction.start_parec") as spawn:
            self.bundle.start_all()
            self.assertEqual(self.call("info")["state"], "idle")
            started = self.call("start")
            self.assertEqual(started["state"], "error")
            self.assertIn("Q1_MIC_PULSE_SERVER", started["error"])
            self.assertEqual(self.call("stop")["state"], "idle")
            spawn.assert_not_called()

    def test_start_publishes_direction_and_stop_releases_capture(self):
        frame_count = CAPTURE_BYTES // (CHANNELS * 2) * 3
        script = (
            "import random,struct,sys,time; r=random.Random(14); "
            f"src=[r.randint(-2000,2000) for _ in range({frame_count})]; "
            "sys.stdout.buffer.write(b''.join(struct.pack('<8h',0,0,0,0,v, "
            "src[i-4] if i>=4 else 0,0,0) for i,v in enumerate(src))); "
            "sys.stdout.flush(); time.sleep(30)"
        )
        spawned = []

        def spawn(pulse_server, source):
            self.assertEqual(pulse_server, "tcp:q1.test:4713")
            self.assertEqual(source, "q1-mic")
            process = self.fake_recorder(script)
            spawned.append(process)
            return process

        with patch("sound_direction.start_parec", side_effect=spawn):
            started = self.call("start")
            self.assertEqual(started["state"], "running", started)
            deadline = time.monotonic() + 2
            while not self.publish.called and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertTrue(self.publish.called)
            observation = self.publish.call_args.args[0]
            self.assertEqual(observation["state"], "fresh")
            self.assertIsNone(observation["side"])
            self.assertGreater(observation["delay_samples"], 0)
            self.assertEqual(observation["angle_convention"], "relative_delay_only; side_unavailable_until_calibrated")
            self.assertEqual(self.call("start")["state"], "running")
            self.assertEqual(len(spawned), 1)
            stopped = self.call("stop")
            self.assertEqual(stopped["state"], "idle")
            self.assertEqual(self.card.current, {"state": "no_event"})
            self.assertIsNotNone(spawned[0].poll())

    def test_stop_does_not_hold_card_lock_while_reaping_capture(self):
        stopping = threading.Event()
        release = threading.Event()

        class SlowCapture:
            error = ""
            last_chunk_at = None
            def stop(self):
                stopping.set()
                release.wait(2)

        self.card.capture = SlowCapture()
        stopper = threading.Thread(target=lambda: self.call("stop"))
        stopper.start()
        try:
            self.assertTrue(stopping.wait(1))
            self.assertEqual(self.call("info")["state"], "idle")
        finally:
            release.set()
        stopper.join(2)
        self.assertFalse(stopper.is_alive())

    def test_capture_failure_publishes_stale_state(self):
        class FailedCapture:
            error = "Q1 PulseAudio stopped sending microphone audio"
            last_chunk_at = None
            def stop(self):
                pass
        self.card.capture = FailedCapture()
        self.card.current = {"state": "fresh", "angle_deg": 90}
        self.card._tick()
        self.assertEqual(self.publish.call_args.args[0]["state"], "stale")
        self.assertIn("error", self.publish.call_args.args[0])

    def test_stale_event_is_cleared(self):
        now = [10.0]
        card = SoundDirectionCard("q1", self.publish, "tcp:q1.test:4713", "source",
                                  {"stale_after_s": 0.5}, clock=lambda: now[0])
        card._set_current({"state": "fresh", "side": "left"})
        now[0] += 0.6
        card._tick()
        self.assertEqual(card.current, {"state": "no_event"})


if __name__ == "__main__":
    unittest.main()
