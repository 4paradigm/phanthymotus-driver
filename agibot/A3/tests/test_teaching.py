import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

from agibot.A3.teaching import Teach


class TeachTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.enabled = False
        self.unknown = False
        self.reject_disable = False
        self.commands = []
        self.pose = [0.] * 14
        self.names = [str(index) for index in range(14)]
        nodes = SimpleNamespace(rpc=SimpleNamespace(arm_compliance=self.compliance),
                                publish_joint_command=self.publish)
        self.card = Teach(nodes, {"data_dir": directory.name},
                          {"left": self.names[:7], "right": self.names[7:]}, {},
                          lambda *_: (-2, 2), lambda *_: None, lambda *args: args,
                          lambda *_: {})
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
            sec, nanosec = divmod(stamp, 1_000_000_000)
            self.card.feedback(SimpleNamespace(name=self.names, position=self.pose,
                header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec))))
            self.done.wait(.009)

    def publish(self, topic, positions):
        self.pose = list(positions.values())
        self.commands.append(self.pose)

    def wait(self, predicate):
        deadline = time.monotonic() + 2
        while not predicate() and time.monotonic() < deadline:
            time.sleep(.002)
        self.assertTrue(predicate(), self.card.result)

    def call(self, action):
        return self.card.dispatch(action, {"name": "挥手"})

    def record(self):
        self.call("record")
        self.wait(lambda: self.card.frames and len(self.card.frames) >= 6)

    def test_roundtrip(self):
        self.record()
        result = self.call("save")
        self.assertFalse(self.enabled)
        self.assertGreaterEqual(result["points"], 6)
        self.assertEqual(self.call("list")["names"], ["挥手"])
        self.assertEqual(self.call("info")["points"], result["points"])
        self.call("play")
        self.wait(lambda: self.card.worker is None)
        self.assertEqual(self.card.state, "idle", self.card.result)
        self.assertGreater(len(self.commands), 2)
        self.call("delete")
        self.assertEqual(self.call("list")["names"], [])

    def test_abort_and_feedback_loss(self):
        self.record()
        self.call("abort")
        self.assertFalse(self.enabled)
        self.record()
        self.done.set()
        self.wait(lambda: self.card.worker is None)
        self.assertEqual(self.card.state, "error")
        self.assertFalse(self.enabled)
        self.assertFalse(list(Path(self.card.directory).glob("*.json")))

    def test_abort_during_approach_and_play(self):
        self.record()
        self.call("save")
        for phase, distance in (("approaching", .1), ("playing", 0)):
            self.pose = [distance] * 14
            self.wait(lambda: self.card.fresh()[0] == distance)
            self.call("play")
            self.wait(lambda: self.card.state == phase)
            self.call("abort")
            count = len(self.commands)
            time.sleep(.03)
            self.assertEqual(len(self.commands), count)
            self.assertFalse(self.enabled)

    def test_unconfirmed_compliance(self):
        self.unknown = True
        self.call("record")
        self.wait(lambda: self.card.worker is None)
        self.assertFalse(self.enabled)
        self.unknown = False
        self.record()
        self.reject_disable = True
        self.assertEqual(self.call("abort")["state"], "fault")
        with self.assertRaises(ValueError):
            self.call("record")
        self.reject_disable = False
        self.assertEqual(self.call("abort")["state"], "idle")

    def test_write_failure_closes_compliance(self):
        self.card.directory = self.card.directory / "file"
        self.card.directory.touch()
        self.record()
        self.assertIn("error", self.call("save"))
        self.assertFalse(self.enabled)
