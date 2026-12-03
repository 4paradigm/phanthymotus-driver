"""Check camera lifecycle behavior without opening a V4L2 device."""

import sys
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Condition, Event, Lock
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import camera_rgb
from camera_rgb import CameraRgbCard


class CameraLifecycleTest(unittest.TestCase):
    def test_capture_retries_after_read_timeout(self):
        card = CameraRgbCard.__new__(CameraRgbCard)
        card.data_lock = Lock()
        card.stopping = Event()
        card.frame_generation = 0
        card.pending_frame = b"old frame"
        card.last_frame = time.monotonic()

        with patch.object(card.stopping, "wait", return_value=False) as backoff:
            def read_frame():
                if not backoff.called:
                    raise TimeoutError("camera read timed out")
                self.assertEqual(card.error, "camera read timed out")
                self.assertIsNone(card.pending_frame)
                self.assertIsNone(card.last_frame)
                card.stopping.set()

            card._read_stream = read_frame
            card._stream()

        backoff.assert_called_once()
        self.assertTrue(card.stopping.is_set())

    def test_capture_failure_can_clear_state_during_dds_publish(self):
        entered = Event()
        release = Event()

        def publish(_):
            entered.set()
            if not release.wait(timeout=3):
                raise TimeoutError("test did not release publish")

        card = CameraRgbCard.__new__(CameraRgbCard)
        card.data_lock = Lock()
        card.stopping = Event()
        card.frame_generation = 0
        card.frame_count = 0
        card.pending_frame = (b"jpeg", (960, 696), time.monotonic(), None)
        card.message_type = lambda: SimpleNamespace(header=SimpleNamespace())
        card.publisher = SimpleNamespace(publish=publish)

        with ThreadPoolExecutor(max_workers=2) as workers:
            result = workers.submit(card._publish_latest, None)
            try:
                self.assertTrue(entered.wait(timeout=2))
                workers.submit(card._clear_frame, "capture interrupted").result(timeout=1)
            finally:
                release.set()
            self.assertFalse(result.result(timeout=2))

        self.assertEqual(card.error, "capture interrupted")
        self.assertIsNone(card.last_frame)
        self.assertEqual(card.dimensions, (None, None))

    def test_stop_shares_one_timeout_between_workers(self):
        class Worker:
            def __init__(self, clock, elapsed):
                self.clock = clock
                self.elapsed = elapsed
                self.waited = None

            def join(self, timeout):
                self.waited = timeout
                self.clock.now += min(timeout, self.elapsed)

            def is_alive(self):
                return self.waited < self.elapsed

        card = CameraRgbCard.__new__(CameraRgbCard)
        card.data_lock = Lock()
        card.frame_ready = Condition(card.data_lock)
        card.stopping = Event()
        clock = SimpleNamespace(now=0)
        card.thread = Worker(clock, 3)
        card.publish_thread = Worker(clock, 5)

        with patch.object(camera_rgb, "time", SimpleNamespace(monotonic=lambda: clock.now)):
            with self.assertRaisesRegex(RuntimeError, "仍在停止"):
                card._pause()

        self.assertEqual(clock.now, camera_rgb.STOP_TIMEOUT)
        self.assertEqual(card.publish_thread.waited, 1)
