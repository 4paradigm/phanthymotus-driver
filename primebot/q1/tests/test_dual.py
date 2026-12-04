import unittest
from joints_dual import select_source, stamp_fresh


def sample(stamp_age=0.0):
    wall = 1000.0
    return {"stamp_valid": True, "stamp": {"sec": int(wall), "nanosec": int((wall % 1) * 1e9)}}


class SourceSelection(unittest.TestCase):
    def test_single_live_source(self):
        now, wall = 100.0, 1000.0
        self.assertEqual(select_source({"ros2": (99.5, sample())}, now, wall), "ros2")
        self.assertEqual(select_source({"iceoryx": (99.9, sample())}, now, wall), "iceoryx")

    def test_freshest_wins_when_both_live(self):
        now, wall = 100.0, 1000.0
        latest = {"ros2": (98.5, sample()), "iceoryx": (99.9, sample())}
        self.assertEqual(select_source(latest, now, wall), "iceoryx")
        latest = {"ros2": (99.95, sample()), "iceoryx": (99.4, sample())}
        self.assertEqual(select_source(latest, now, wall), "ros2")

    def test_stale_sources_are_ignored(self):
        now, wall = 100.0, 1000.0
        self.assertIsNone(select_source({}, now, wall))
        self.assertIsNone(select_source({"iceoryx": (96.0, sample())}, now, wall))
        self.assertEqual(
            select_source({"iceoryx": (96.0, sample()), "ros2": (99.5, sample())}, now, wall), "ros2")

    def test_mode_switch_hands_over_without_restart(self):
        now, wall = 100.0, 1000.0
        latest = {"iceoryx": (99.99, sample()), "ros2": (90.0, sample())}
        self.assertEqual(select_source(latest, now, wall), "iceoryx")
        later = now + 3.0
        latest["ros2"] = (later, sample())
        self.assertEqual(select_source(latest, later, wall), "ros2")

    def test_republished_old_stamp_loses_to_healthy_source(self):
        now, wall = 100.0, 1000.0
        old = {"stamp_valid": True, "stamp": {"sec": int(wall) - 10, "nanosec": 0}}
        old["_at"] = 0
        latest = {"iceoryx": (99.99, old), "ros2": (99.5, {"stamp_valid": True,
                                                           "stamp": {"sec": int(wall), "nanosec": 0}})}
        self.assertEqual(select_source(latest, now, wall), "ros2")
        self.assertFalse(stamp_fresh(old, wall))

    def test_invalid_stamp_never_selected(self):
        now, wall = 100.0, 1000.0
        latest = {"iceoryx": (99.9, {"stamp_valid": False, "stamp": {"sec": 0, "nanosec": 0}})}
        self.assertIsNone(select_source(latest, now, wall))


if __name__ == "__main__":
    unittest.main()


class AttitudeSelection(unittest.TestCase):
    def test_attitude_picks_newest_and_rejects_stale(self):
        from joints_dual import newest_attitude
        now = 200.0
        samples = {"iceoryx": (199.9, [1.0, 0.0, 0.0, 0.0]),
                   "ros2": (180.0, [0.0, 1.0, 0.0, 0.0])}
        self.assertEqual(newest_attitude(samples, now), (199.9, [1.0, 0.0, 0.0, 0.0]))
        self.assertIsNone(newest_attitude({"ros2": (180.0, [1.0, 0.0, 0.0, 0.0])}, now))
        self.assertIsNone(newest_attitude({}, now))


class ReaderRetry(unittest.TestCase):
    def test_missing_reader_retries_after_backoff(self):
        from joints_dual import reader_due
        self.assertFalse(reader_due(True, 0.0, 100.0))
        self.assertFalse(reader_due(False, 130.0, 129.9))
        self.assertTrue(reader_due(False, 130.0, 130.0))
        self.assertTrue(reader_due(False, 0.0, 1.0))
