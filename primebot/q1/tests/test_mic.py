"""Check the Q1 audio conversion without ROS or a microphone."""

import math
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mic import INPUT_SAMPLES, OUTPUT_SAMPLES, SOURCE_RATE, PcmConverter


def array_pcm(samples):
    interleaved = (sample for pair in samples for sample in (28_000, -27_000, 0, 0, *pair, 0, 0))
    return b"".join(struct.pack("<h", sample) for sample in interleaved)


class PcmConverterTest(unittest.TestCase):
    def test_partial_inputs_preserve_frame_alignment_and_filter_history(self):
        source = array_pcm([(2_000, 6_000)] * (INPUT_SAMPLES * 2))
        contiguous = list(PcmConverter((5, 6)).feed(source))
        converter = PcmConverter((5, 6))
        fragmented = [
            frame
            for offset in range(0, len(source), 997)
            for frame in converter.feed(source[offset:offset + 997])
        ]
        self.assertEqual(fragmented, contiguous)
        self.assertEqual([len(frame) for frame in fragmented], [1024, 1024])
        self.assertEqual(set(struct.unpack(f"<{OUTPUT_SAMPLES}h", fragmented[1])), {4000})

    def test_downsampling_rejects_frequencies_that_would_alias_into_speech(self):
        def rms(frequency):
            tone = [
                round(12_000 * math.sin(2 * math.pi * frequency * i / SOURCE_RATE))
                for i in range(INPUT_SAMPLES * 2)
            ]
            _, steady_frame = PcmConverter((5, 6)).feed(array_pcm(zip(tone, tone)))
            output = struct.unpack(f"<{OUTPUT_SAMPLES}h", steady_frame)
            return math.sqrt(sum(sample**2 for sample in output) / OUTPUT_SAMPLES)

        speech = rms(1_000)
        self.assertGreater(speech, 8_000)
        self.assertLess(rms(11_000), speech * 0.02)

    def test_reference_channels_cannot_be_selected(self):
        with self.assertRaises(ValueError):
            PcmConverter((1, 2))


class RobotMicMonitorTest(unittest.TestCase):
    def test_remote_capture_and_monitor_payload(self):
        import os
        from types import ModuleType, SimpleNamespace
        from unittest.mock import MagicMock, patch
        from mic import MicCard, RobotMicCard

        names = ("rclpy", "rclpy.node", "rclpy.qos", "audio_msgs", "audio_msgs.msg")
        modules = {name: ModuleType(name) for name in names}
        modules["rclpy.node"].Node = MagicMock()
        modules["rclpy.qos"].qos_profile_sensor_data = object()
        modules["audio_msgs.msg"].AudioChunk = lambda: SimpleNamespace(header=SimpleNamespace())
        with patch.dict(sys.modules, modules), patch.dict(os.environ, {
            "PULSE_SERVER": "unix:/local", "Q1_ROBOT_MIC_SERVER": "tcp:robot:4713"
        }):
            card = RobotMicCard({"server": "tcp:wired:4713"}, "primebot_q1", MagicMock())
            local = MicCard({}, "primebot_q1", MagicMock())
        self.assertEqual(local.server, "unix:/local")
        self.assertEqual(card.server, "tcp:robot:4713")
        self.assertEqual(card.get_tool()["topic_out"], [
            {"topic": "/primebot_q1/robot_mic/audio", "format": "audio/pcm-16k"}])
        frames = card._converter().feed(array_pcm([(2000, 6000)] * INPUT_SAMPLES))
        card._publish(next(frames))
        message = card.publisher.publish.call_args.args[0]
        self.assertEqual(message.format, "pcm_16k_16bit_mono")
        self.assertEqual(len(message.data), 1024)
        self.assertEqual(struct.unpack_from("<h", message.data, 1022)[0], 4000)


if __name__ == "__main__":
    unittest.main()
