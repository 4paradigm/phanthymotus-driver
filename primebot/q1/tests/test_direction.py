import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from direction import DelayFrames, classify
from mic import INPUT_SAMPLES


class DirectionTests(unittest.TestCase):
    def test_fragmented_capture_ignores_playback_reference(self):
        tone = np.random.default_rng(4).integers(-10000, 10000, INPUT_SAMPLES)
        channels = [tone[::-1], -tone] + [np.roll(tone, i) for i in range(6)]
        data = np.stack(channels, axis=1).astype("<i2").tobytes()
        frames = DelayFrames()
        self.assertEqual(list(frames.feed(data[:13])), [])
        signature, = frames.feed(data[13:])
        np.testing.assert_array_equal(signature, np.arange(1, 6))
        refs = {"left": signature, "right": -signature}
        self.assertEqual(classify(signature, refs), "left")
        self.assertEqual(classify(-signature, refs), "right")
        self.assertEqual(classify(signature * 0, refs), "unknown")
        self.assertEqual(classify(signature, {}), "unknown")
        self.assertEqual(list(frames.feed(bytes(len(data)))), [None])
