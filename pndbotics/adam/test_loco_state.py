"""Contract tests for the Adam ``loco_state`` sensor card.

Covers the pure payload builder and the ROS2-free poller, so the published
contract and the failure semantics are verifiable without a robot or rclpy.
"""

from __future__ import annotations

import sys
import threading
import time
import types
import unittest
from pathlib import Path

sys.modules.setdefault("numpy", types.ModuleType("numpy"))
sys.path.insert(0, str(Path(__file__).parent))

import device
from device import LocoStatePoller, build_loco_state_payload

FULL_STATE = {
    "success": True,
    "fsm_state": "STAND_WALK",
    "vx": 0.2,
    "vy": -0.1,
    "vyaw": 0.3,
    "height": -0.05,
    "current_motion_file": "Sources/motion/Greeting.txt",
    "motion_playing": True,
    "current_tracking_motion": "",
    "tracking_playing": False,
    "switchable_states": ["STOP", "ZERO", "STAND_WALK", "MULTI_AGENT"],
    "available_actions": ["SetMotion", "SetTrackingMotion", "SetVelocity"],
}


class _FakeClient:
    def __init__(self, state=None, control=None, exc=None):
        self._state = state
        self._control = control
        self._exc = exc
        self.calls = 0
        self.closed = 0

    def get_robot_state(self):
        self.calls += 1
        if self._exc is not None:
            raise self._exc
        return dict(self._state or {})

    def get_control_state(self):
        return dict(self._control or {"success": True, "domain_id": 1})

    def close(self):
        self.closed += 1


class PayloadTests(unittest.TestCase):
    def test_full_state_is_mapped(self):
        payload = build_loco_state_payload(
            FULL_STATE, {"success": True, "domain_id": 1}, now_ms=1000)
        self.assertEqual(payload["schema"], "adam.loco_state/1")
        self.assertTrue(payload["available"])
        self.assertEqual(payload["fsm_state"], "STAND_WALK")
        self.assertEqual(payload["control_domain"], 1)
        self.assertAlmostEqual(payload["vx"], 0.2)
        self.assertAlmostEqual(payload["height"], -0.05)
        self.assertTrue(payload["motion_playing"])
        self.assertEqual(payload["current_motion_file"],
                         "Sources/motion/Greeting.txt")
        self.assertFalse(payload["tracking_playing"])
        self.assertEqual(payload["available_actions"],
                         ["SetMotion", "SetTrackingMotion", "SetVelocity"])
        self.assertEqual(payload["errors"], {})

    def test_failure_keeps_card_alive(self):
        payload = build_loco_state_payload(
            {"success": False, "message": "controller busy"}, None, now_ms=1000)
        self.assertFalse(payload["available"])
        self.assertIsNone(payload["fsm_state"])
        self.assertIn("controller busy", payload["errors"]["robot_state"])
        self.assertEqual(payload["unavailable_fields"],
                         ["position", "odometry"])

    def test_non_finite_and_bool_values_are_dropped(self):
        state = dict(FULL_STATE, vx=float("nan"), vy=float("inf"),
                     height=True, motion_playing="yes")
        payload = build_loco_state_payload(state, None, now_ms=1000)
        self.assertIsNone(payload["vx"])
        self.assertIsNone(payload["vy"])
        self.assertIsNone(payload["height"])
        self.assertIsNone(payload["motion_playing"])

    def test_control_domain_validation(self):
        self.assertEqual(build_loco_state_payload(
            FULL_STATE, {"success": True, "domain_id": 0},
            now_ms=1)["control_domain"], 0)
        self.assertIsNone(build_loco_state_payload(
            FULL_STATE, {"success": True, "domain_id": 7},
            now_ms=1)["control_domain"])
        self.assertIsNone(build_loco_state_payload(
            FULL_STATE, {"success": True, "domain_id": True},
            now_ms=1)["control_domain"])
        self.assertIsNone(build_loco_state_payload(
            FULL_STATE, None, now_ms=1)["control_domain"])

    def test_staleness_uses_last_successful_sample(self):
        fresh = build_loco_state_payload(
            FULL_STATE, None, now_ms=10_000, last_ok_ms=9_000,
            stale_after_sec=2.0)
        self.assertFalse(fresh["stale"])
        self.assertEqual(fresh["sample_age_ms"], 1_000)

        stale = build_loco_state_payload(
            FULL_STATE, None, now_ms=10_000, last_ok_ms=5_000,
            stale_after_sec=2.0)
        self.assertTrue(stale["stale"])
        self.assertEqual(stale["sample_age_ms"], 5_000)

        never = build_loco_state_payload(FULL_STATE, None, now_ms=10_000)
        self.assertTrue(never["stale"])
        self.assertIsNone(never["sample_age_ms"])

    def test_failed_read_is_stale_even_right_after_a_success(self):
        payload = build_loco_state_payload(
            {"success": False, "code": "UNAVAILABLE"}, None, now_ms=10_000,
            last_ok_ms=9_999, stale_after_sec=2.0)
        self.assertFalse(payload["available"])
        self.assertTrue(payload["stale"])


class PollerTests(unittest.TestCase):
    def test_poll_once_marks_available_and_counts_samples(self):
        poller = LocoStatePoller(_FakeClient(FULL_STATE))
        payload = poller.poll_once()
        self.assertTrue(payload["available"])
        self.assertEqual(poller.samples, 1)
        snapshot = poller.snapshot()
        self.assertEqual(snapshot["fsm_state"], "STAND_WALK")
        self.assertFalse(snapshot["stale"])

    def test_transport_exception_is_reported_not_raised(self):
        poller = LocoStatePoller(_FakeClient(exc=RuntimeError("grpc down")))
        payload = poller.poll_once()
        self.assertFalse(payload["available"])
        self.assertIn("grpc down", payload["errors"]["robot_state"])
        self.assertTrue(poller.snapshot()["stale"])

    def test_failed_poll_after_success_stays_stale_in_snapshot(self):
        """A fresh-looking age must not mask an unavailable current sample."""
        client = _FakeClient(FULL_STATE)
        poller = LocoStatePoller(client, stale_after_sec=2.0)
        poller.poll_once()
        self.assertFalse(poller.snapshot()["stale"])

        client._state = {"success": False, "message": "controller gone"}
        poller.poll_once()
        snapshot = poller.snapshot()
        self.assertFalse(snapshot["available"])
        self.assertTrue(snapshot["stale"])
        self.assertIsNotNone(snapshot["sample_age_ms"])

    def test_missing_client_reports_unavailable(self):
        poller = LocoStatePoller(None)
        payload = poller.poll_once()
        self.assertFalse(payload["available"])
        self.assertIn("grpc_client", payload["errors"])
        self.assertFalse(poller.client_available)
        self.assertEqual(poller.snapshot()["fsm_state"], None)

    def test_stale_after_successful_sample_expires(self):
        poller = LocoStatePoller(_FakeClient(FULL_STATE), stale_after_sec=0.5)
        poller.poll_once()
        self.assertFalse(poller.snapshot()["stale"])
        time.sleep(0.6)
        self.assertTrue(poller.snapshot()["stale"])

    def test_start_and_stop_own_the_thread(self):
        poller = LocoStatePoller(_FakeClient(FULL_STATE), rate_hz=50)
        poller.start()
        deadline = time.time() + 2.0
        while poller.samples == 0 and time.time() < deadline:
            time.sleep(0.01)
        self.assertTrue(poller.running())
        self.assertGreater(poller.samples, 0)
        poller.stop()
        self.assertFalse(poller.running())
        stopped_at = poller.samples
        time.sleep(0.1)
        self.assertEqual(poller.samples, stopped_at)

    def test_close_releases_the_owned_client_exactly_once(self):
        """The plugin creates the client, so the poller must close it."""
        client = _FakeClient(FULL_STATE)
        poller = LocoStatePoller(client)
        poller.poll_once()
        self.assertTrue(poller.client_available)

        poller.close()
        self.assertEqual(client.closed, 1)
        self.assertFalse(poller.client_available)
        self.assertFalse(poller.running())

        poller.close()
        self.assertEqual(client.closed, 1)

    def test_poll_after_close_reports_unavailable_instead_of_raising(self):
        client = _FakeClient(FULL_STATE)
        poller = LocoStatePoller(client)
        poller.poll_once()
        poller.close()

        payload = poller.poll_once()
        self.assertFalse(payload["available"])
        self.assertIn("grpc_client", payload["errors"])
        self.assertEqual(client.calls, 1)

    def test_stop_then_start_never_runs_two_workers(self):
        """A worker stuck in gRPC must not be replaced by a second one."""
        entered = threading.Event()
        release = threading.Event()

        class _BlockingClient(_FakeClient):
            def get_robot_state(self):
                entered.set()
                release.wait(2.0)
                return dict(FULL_STATE)

        poller = LocoStatePoller(_BlockingClient())
        poller.start()
        self.assertTrue(entered.wait(1.0), "worker never entered the RPC")

        poller.stop()                      # join times out: the RPC is blocked
        self.assertFalse(poller.running())
        stuck = poller._thread
        self.assertIsNotNone(stuck)

        poller.start()                     # must not spawn a second worker
        self.assertIs(poller._thread, stuck)

        release.set()
        deadline = time.time() + 3.0
        while stuck.is_alive() and time.time() < deadline:
            time.sleep(0.01)
        self.assertFalse(stuck.is_alive())

        poller.start()                     # the slot is free again
        self.assertIsNot(poller._thread, stuck)
        poller.close()


if __name__ == "__main__":
    unittest.main()
