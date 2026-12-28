"""SPPRO receiver discovery and interlocks, with a simulated clock and ROS graph."""
import sys
import unittest
from enum import IntEnum
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from standing_live import nuc
from standing_live.transport import LocalRos


class Reliability(IntEnum):
    SYSTEM_DEFAULT = 0
    RELIABLE = 1
    BEST_EFFORT = 2
    UNKNOWN = 3


def endpoint(name="adam_joint_state_subscriber", reliability=Reliability.RELIABLE, gid=b"one"):
    return NS(node_name=name, node_namespace="/", endpoint_gid=gid,
              topic_type="sensor_msgs/msg/JointState", qos_profile=NS(reliability=reliability))


class ReceiverTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.io = LocalRos.__new__(LocalRos)
        self.io.node = Mock()
        self.io.observe = Mock()
        self.io.pub = self.io.peer = self.io.discovery = None
        self.io.received = 0
        self.writers = []
        self.peers = []
        self.io.node.get_publishers_info_by_topic.side_effect = lambda _: self.writers
        self.io.node.get_subscriptions_info_by_topic.side_effect = lambda _: self.peers
        self.box = NS(status={}, current=self.current)
        self.session = Mock(start_at=13.12, start_utc_ns=13_120_000_000)
        self.session.status.side_effect = lambda: "start" if self.now >= self.session.start_at else None
        self.interrupt = None
        self.sent = []
        self.blocked = False
        self.stale = False
        self.stop = False
        for p in (patch.dict(sys.modules, {"rclpy.qos": NS(ReliabilityPolicy=Reliability)}),
                  patch("time.time_ns", lambda: int(self.now * 1e9)),
                  patch("time.monotonic", lambda: self.now),
                  patch("time.sleep", self.advance), patch.object(nuc, "emit"),
                  patch("standing_live.transport.emit", side_effect=lambda *a, **k: self.sent.append((a, k)))):
            p.start()
            self.addCleanup(p.stop)

    def advance(self, dt):
        self.now += dt
        if self.now > 17:
            raise AssertionError("discovery did not respect its deadline")
        if self.interrupt:
            self.interrupt()

    def current(self):
        if self.stop:
            return {"op": "stop"}
        if self.box.status.get("phase") == "ready":
            return dict(op="follow", grant=self.box.status["grant"])
        return {"op": "wait"}

    def read(self):
        ns = int(self.now * 1e9)
        hand = dict(received=self.now, source_ns=ns, source=1, changes=0, position=[0]*12)
        state = dict(received=self.now, source_ns=ns, source=2, tick=ns, q=[0.]*31, dq=[0.]*31,
                     state=[0]*31, hand=hand)
        cmd = dict(state, source=3)
        if self.stale:
            state["source_ns"] -= 200_000_000
        return state, cmd, dict(emergency_stop=self.blocked, standing_ready=True, poll_age_ms=25)

    def ready(self):
        try:
            return nuc.ready_session(self.box, self, self.io, self.session)
        finally:
            self.io.node.create_publisher.assert_not_called()

    def test_pending_metadata_can_resolve_before_deadline(self):
        def discovery():
            if self.now >= 15:
                self.peers = [endpoint()]
            elif self.now >= 14.5:
                self.peers = [endpoint(reliability=Reliability.UNKNOWN)]
            elif self.now >= 13.2:
                self.peers = [endpoint("_NODE_NAME_UNKNOWN_")]
        self.interrupt = discovery
        self.assertIsNotNone(self.ready().locked)
        self.assertEqual(self.io.peer, b"one")
        self.assertEqual(self.box.status["phase"], "ready")
        self.assertGreaterEqual(self.now, 15)
        self.assertLess(self.now, 15.1)
        self.assertEqual(len(self.sent), 3)  # log changes, not every tick

    def test_empty_or_unresolved_graph_times_out(self):
        self.interrupt = lambda: setattr(self, "peers", [endpoint("_NODE_NAME_UNKNOWN_")]) if self.now > 14 else None
        with self.assertRaisesRegex(ValueError, "discovery timeout.*UNKNOWN"):
            self.ready()
        self.assertAlmostEqual(self.now-self.session.start_at, nuc.OBSERVE_SEC, delta=.03)
        self.assertNotIn("grant", self.box.status)

    def test_real_conflicts_do_not_wait(self):
        for peers, writers in (([endpoint(), endpoint(gid=b"two")], []), ([endpoint("other")], []),
                               ([endpoint(reliability=Reliability.BEST_EFFORT)], []), ([], [endpoint()])):
            with self.subTest(peers=peers):
                self.peers, self.writers = peers, writers
                with self.assertRaises(ValueError):
                    self.io.receiver(discovering=True)

    def test_no_wait_after_lock_or_during_publication(self):
        self.io.peer = b"one"
        for peers in ([], [endpoint("_NODE_NAME_UNKNOWN_")], [endpoint(gid=b"new")]):
            self.peers = peers
            with self.assertRaises(ValueError):
                self.io.receiver()
        self.io.pub = Mock()
        self.io.node.get_name.return_value = "mine"
        self.writers = [endpoint("mine")]
        self.peers = []
        with self.assertRaisesRegex(ValueError, "exclusive"):
            self.io.send({})
        self.io.pub.publish.assert_not_called()

    def test_stop_during_discovery(self):
        self.interrupt = lambda: setattr(self, "stop", self.now > 14)
        with self.assertRaisesRegex(nuc.Stopped, "user_stop"):
            self.ready()

    def test_stale_during_discovery(self):
        self.interrupt = lambda: setattr(self, "stale", self.now > 14)
        with self.assertRaisesRegex(ValueError, "source age"):
            self.ready()

    def test_estop_during_discovery(self):
        self.interrupt = lambda: setattr(self, "blocked", self.now > 14)
        with self.assertRaisesRegex(ValueError, "PAC"):
            self.ready()
