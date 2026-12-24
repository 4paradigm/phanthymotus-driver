import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

with patch.object(sys, 'path', [str(Path(__file__).resolve().parents[1]), *sys.path]):
    from arm_teach_store import TeachStore, validate_name


class ArmTeachStoreTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "teach" / "arms.db"
        self.store = TeachStore(self.path)
        self.q = [.1] * 7

    def test_persistent_names_are_scoped_to_kind_and_side(self):
        self.assertFalse(self.path.parent.exists())
        frames = [(0., self.q), (.02, [.2] * 7)]
        self.store.save_point("left", " 取件 ", "model", self.q)
        self.store.save_trajectory("left", "取件", "model", frames)
        self.store.save_point("arms", "取件", "model", self.q * 2)
        other = TeachStore(self.path)
        with self.assertRaises(ValueError):
            other.save_point("left", "取件", "model", [.2] * 7)
        with self.assertRaises(ValueError):
            other.save_trajectory("left", "取件", "model", [(0., self.q), (1., self.q)])
        self.assertEqual(other.load("left", "trajectory", "取件", "model"), frames)
        self.assertEqual(other.load("left", "point", "取件", "model"), [(0., self.q)])
        self.assertEqual(other.load("arms", "point", "取件", "model"), [(0., self.q * 2)])
        self.assertEqual(other.list("right", "point"), [])
        with self.assertRaises(ValueError):
            other.load("left", "trajectory", "取件", "new-model")
        other.delete("left", "trajectory", "取件")
        self.assertEqual(self.store.list("left", "trajectory"), [])
        self.assertEqual(self.store.list("left", "point"), ["取件"])

    def test_sequence_replacement_is_atomic_and_preserves_repeated_points(self):
        q2 = [.2] * 7
        self.store.save_point("right", "A", "m", self.q)
        self.store.save_point("right", "B", "m", q2)
        self.store.save_point("right", "C", "m2", q2)
        self.store.save_point("left", "D", "m", q2)
        self.store.save_sequence("right", "任务", "m", ["B", "A", "B"])
        for invalid in (["A", "C"], ["D"], [], ["A"] * 101, "A"):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                self.store.save_sequence("right", "任务", "m", invalid)
        self.assertEqual(self.store.list("right", "sequence"), ["任务"])
        self.assertEqual(self.store.load("right", "sequence", "任务", "m"),
                         [(0., q2), (0., self.q), (0., q2)])
        with self.assertRaises(ValueError):
            self.store.load("right", "sequence", "任务", "m2")
        with self.assertRaises(ValueError):
            self.store.delete("right", "point", "A")
        self.store.save_sequence("right", "任务", "m", ["B"])
        self.store.delete("right", "point", "A")
        self.assertEqual(self.store.load("right", "sequence", "任务", "m"), [(0., q2)])
        self.store.delete("right", "sequence", "任务")
        self.store.delete("right", "point", "B")

    def test_bad_labels_angles_and_groups_are_rejected(self):
        for name in (None, "", "  ", "A\nB", "a" * 65):
            with self.subTest(name=name), self.assertRaises(ValueError):
                validate_name(name)
        for bad in (True, "1", float("nan"), float("inf"), 10 ** 500):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.store.save_point("left", "P", "m", self.q[:-1] + [bad])
        for side in ("upper_body", "head", "arms"):
            with self.subTest(side=side), self.assertRaises(ValueError):
                self.store.save_point(side, "P", "m", self.q)
        with self.assertRaises(ValueError):
            self.store.save_point("left", "P", None, self.q)
        self.assertEqual(self.store.list("left", "point"), [])

    def test_only_bounded_monotonic_trajectories_are_saved(self):
        for times in ([0], [-1, 0], [0, 0], [0, 2, 1], [0, True], [0, float("nan")],
                      [0, 301], range(15_002)):
            with self.subTest(times=times), self.assertRaises(ValueError):
                self.store.save_trajectory("left", "T", "m", [(t, self.q) for t in times])
        frames = [(0., self.q), (300., self.q)]
        self.store.save_trajectory("left", "T", "m", frames)
        self.assertEqual(self.store.load("left", "trajectory", "T", "m"), frames)
