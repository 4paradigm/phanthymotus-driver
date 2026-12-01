import unittest
from joints_dual import select_source


class SourceSelection(unittest.TestCase):
    def test_single_live_source(self):
        now = 100.0
        self.assertEqual(select_source({"ros2": (99.5, None)}, now), "ros2")
        self.assertEqual(select_source({"iceoryx": (99.9, None)}, now), "iceoryx")

    def test_freshest_wins_when_both_live(self):
        now = 100.0
        latest = {"ros2": (98.5, None), "iceoryx": (99.9, None)}
        self.assertEqual(select_source(latest, now), "iceoryx")
        latest = {"ros2": (99.95, None), "iceoryx": (99.4, None)}
        self.assertEqual(select_source(latest, now), "ros2")

    def test_stale_sources_are_ignored(self):
        now = 100.0
        self.assertIsNone(select_source({}, now))
        self.assertIsNone(select_source({"iceoryx": (96.0, None)}, now))
        self.assertEqual(select_source({"iceoryx": (96.0, None), "ros2": (99.5, None)}, now), "ros2")

    def test_mode_switch_hands_over_without_restart(self):
        now = 100.0
        latest = {"iceoryx": (99.99, None), "ros2": (90.0, None)}
        self.assertEqual(select_source(latest, now), "iceoryx")
        later = now + 3.0
        latest["ros2"] = (later, None)
        self.assertEqual(select_source(latest, later), "ros2")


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
