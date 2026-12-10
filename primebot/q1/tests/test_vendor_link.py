"""Motion completion, the link process protocol and its restart; no ROS needed."""
import os
import sys
import threading
import time
import unittest
from unittest.mock import Mock
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from preset_postures import (PLAYER_ERROR, PLAYER_IDLE, PLAYER_PLAYING, PLAYER_PRE_PLAYING,
                             START_TIMEOUT_S, TRACK_TIMEOUT_S, MotionTracker)
from vendor_link import LinkSession, VendorLink


def common(player=PLAYER_IDLE, task_id=0, mode=1005, status=100, ready=True, fallen=False):
    return {"action": {"value": mode, "status": status, "switch_ready": ready},
            "is_fallen": fallen, "is_lifted": False, "is_moving": player != PLAYER_IDLE,
            "player": player, "motion": "", "steps": 0, "task_id": task_id}


class TrackerTest(unittest.TestCase):
    def run_samples(self, tracker, samples, start=10.0, step=.1):
        now = start
        for sample in samples:
            now += step
            outcome = tracker.update((now, sample), now)
            if outcome:
                return outcome
        return None

    def test_gesture_finishes_when_the_player_returns_to_idle(self):
        tracker = MotionTracker("wave", {"task_id": 7}, 1005, 10.0)
        # IDLE before playback starts is not the end of the motion.
        self.assertIsNone(self.run_samples(tracker, [common(), common(task_id=7)]))
        status, result = self.run_samples(
            tracker, [common(PLAYER_PRE_PLAYING, 7), common(PLAYER_PLAYING, 7), common(PLAYER_IDLE, 7)],
            start=10.3)
        self.assertEqual(status, "completed")
        self.assertTrue(result["execution_confirmed"])
        self.assertEqual(result["task_id"], 7)

    def test_error_fall_interrupt_and_supersede(self):
        cases = [
            ([common(PLAYER_PLAYING, 7), common(PLAYER_ERROR, 7)], "error", False),
            ([common(PLAYER_PLAYING, 7), common(PLAYER_PLAYING, 7, fallen=True)], "error", False),
            ([common(PLAYER_PLAYING, 7), common(PLAYER_PLAYING, 8)], "cancelled", False),
            ([common(PLAYER_PLAYING, 7), common(PLAYER_IDLE, 7)], "cancelled", True),
        ]
        for samples, expected, interrupted in cases:
            with self.subTest(expected=expected, interrupted=interrupted):
                tracker = MotionTracker("boxing", {"task_id": 7}, 1002, 10.0)
                tracker.interrupted = interrupted
                status, result = self.run_samples(tracker, samples)
                self.assertEqual(status, expected)
                self.assertFalse(result["execution_confirmed"])

    def test_no_playback_or_no_end_is_an_error_not_a_success(self):
        tracker = MotionTracker("wave", {"task_id": 7}, 1005, 10.0)
        self.assertIsNone(tracker.update(None, 10.0 + START_TIMEOUT_S))
        status, _ = tracker.update(None, 10.0 + START_TIMEOUT_S + .1)
        self.assertEqual(status, "error")
        tracker = MotionTracker("dance_mj", {"task_id": 7}, 1002, 10.0)
        tracker.update((10.1, common(PLAYER_PLAYING, 7)), 10.1)
        status, _ = tracker.update(None, 10.0 + TRACK_TIMEOUT_S["motion"] + .1)
        self.assertEqual(status, "error")

    def test_basic_posture_finishes_in_the_target_mode(self):
        tracker = MotionTracker("lie_face_up", {"task_id": 3}, 1002, 10.0)
        samples = [common(mode=1002), common(mode=1010, ready=False), common(mode=1010)]
        status, result = self.run_samples(tracker, samples)
        self.assertEqual(status, "completed")
        tracker = MotionTracker("lie_face_up", {"task_id": 3}, 1002, 10.0)
        status, _ = self.run_samples(tracker, [common(mode=2)])
        self.assertEqual(status, "error")

    def test_samples_from_before_acceptance_are_ignored(self):
        tracker = MotionTracker("wave", {"task_id": 7}, 1005, 10.0)
        tracker.update((9.0, common(PLAYER_PLAYING, 7)), 10.1)
        self.assertFalse(tracker.started)


class FakeTransport:
    def __init__(self, mode=1005):
        self.mode, self.calls, self.deadline = mode, [], float("inf")
        self.last_response = {"code": 0, "state": 1, "reason": 0, "task_id": 7}
        self.on_common = None

    def check(self):
        pass

    def pause(self, _):
        pass

    def services(self):
        return {"GetMcAction": True}

    def query(self):
        return {"value": self.mode, "status": 100, "switch_ready": True, "source": "",
                "description": "", "native_fresh": True, "state_consistent": True,
                "telemetry_age_s": 0, "is_fallen": False, "is_lifted": False, "is_moving": False}

    def posture(self):
        return {"upright": True, "source": "/torso_imu_orientation", "age_s": 0}

    def set_mode(self, mode):
        self.calls.append(("mode", mode))
        self.mode = mode
        return self.last_response

    def preset(self, number, interrupt):
        self.calls.append(("preset", number, interrupt))
        return self.last_response

    def motion(self, name):
        self.calls.append(("motion", name))
        return self.last_response


class SessionTest(unittest.TestCase):
    def test_accept_track_interrupt_and_report_once(self):
        transport, sent = FakeTransport(), []
        session = LinkSession(transport, sent.append)
        session.handle("motion", "r1", ("wave", "a1"), time.monotonic() + 5)
        self.assertEqual(sent[-1][0:2], ("reply", "r1"))
        self.assertEqual(sent[-1][2]["tracking"], "a1")
        # Another motion while one is tracked is refused in the link process too.
        session.handle("motion", "r2", ("cheer", "a2"), time.monotonic() + 5)
        self.assertEqual(sent[-1][2]["state"], "busy")
        self.assertEqual(transport.calls, [("preset", 3004, False)])
        session.handle("stop_motion", "r3", None, time.monotonic() + 5)
        self.assertEqual(transport.calls[-1], ("preset", 0, True))
        now = time.monotonic()
        transport.on_common((now, common(PLAYER_PLAYING, 7)))
        transport.on_common((now + .1, common(PLAYER_IDLE, 7)))
        session.tick()
        done = [event for event in sent if event[0] == "done"]
        self.assertEqual(len(done), 1)
        self.assertEqual(done[0][1:3], ("a1", "cancelled"))
        session.tick()
        self.assertEqual(len([event for event in sent if event[0] == "done"]), 1)

    def test_preset_and_locomotion_share_the_base(self):
        transport, sent, motion = FakeTransport(), [], Mock()
        session = LinkSession(transport, sent.append, motion)
        motion.state = {"busy": True}
        deadline = time.monotonic() + 5
        session.handle("motion", "r1", ("wave", "a1"), deadline)
        self.assertEqual(sent[-1][2]["state"], "busy")
        session.handle("status", "status", None, deadline)
        self.assertEqual(sent[-1][2]["state"], "busy")
        self.assertEqual(transport.calls, [])

        motion.state = {"busy": False}
        session.handle("motion", "r2", ("wave", "a2"), deadline)
        self.assertEqual(sent[-1][2]["tracking"], "a2")
        completion = Mock()
        session.handle("locomotion", "r3", ("move", {"_completion": completion}), deadline)
        self.assertIn("error", sent[-1][2])
        motion.handle.assert_not_called()
        completion.close.assert_called_once()

    def test_rejected_request_is_not_tracked(self):
        transport, sent = FakeTransport(mode=2), []
        session = LinkSession(transport, sent.append)
        session.handle("motion", "r1", ("wave", "a1"), time.monotonic() + 5)
        self.assertEqual(sent[-1][2]["state"], "rejected")
        self.assertIsNone(session.tracker)


def fake_link(domain, conn, cancelled):
    """A link process without ROS: one battery sample, then scripted answers."""
    conn.send(("battery", (time.monotonic(), {"percentage": 80})))
    conn.send(("initialized",))
    while True:
        message = conn.recv()
        if message is None:
            return
        kind, rid, payload, _ = message
        if kind == "die":
            os._exit(3)
        if kind == "motion":
            conn.send(("reply", rid, {"state": "accepted", "tracking": payload[1]}))
            time.sleep(.2)
            conn.send(("done", payload[1], "completed", {"state": "finished"}))
        elif kind == "hang":
            time.sleep(1)
        else:
            conn.send(("reply", rid, {"state": "ready"}))


def lost_link(domain, conn, cancelled):
    conn.send(("initialized",))
    message = conn.recv()
    conn.send(("reply", message[1], {"state": "accepted", "tracking": message[2][1]}))
    os._exit(3)


def fake_tts_link(domain, conn, cancelled):
    """Withhold one acknowledgement while still accepting a preempting request."""
    conn.send(("initialized",))
    while True:
        message = conn.recv()
        if message is None:
            return
        kind, rid, *rest = message
        if kind == "tts":
            action, args = rest[0]
            if args.get("text") == "die":
                os._exit(3)
            if args.get("text") != "hold":
                conn.send(("reply", rid, {"ret": 0, "text": args.get("text"),
                                         "interrupt": args.get("interrupt", False)}))
        elif kind == "cancel_tts":
            conn.send(("reply", rid, {"ret": 1, "execution_uncertain": True}))
        elif kind != "hold_motion":
            conn.send(("reply", rid, {"state": "ready"}))


class VendorLinkTest(unittest.TestCase):
    def wait(self, condition, timeout=10):
        end = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), end)
            time.sleep(.05)

    def test_requests_battery_completion_and_restart(self):
        link = VendorLink(93, target=fake_link)
        done = []
        link.on_done = lambda *event: done.append(event)
        self.assertEqual(link.request("status", None, 1)["state"], "initializing")
        link.start()
        try:
            self.wait(lambda: link.state() == "ready")
            self.assertEqual(link.battery()[1], {"percentage": 80})
            self.assertEqual(link.request("status", None, 2)["state"], "ready")
            self.assertEqual(link.request("motion", ("wave", "a1"), 2)["tracking"], "a1")
            self.wait(lambda: done)
            self.assertEqual(done, [("a1", "completed", {"state": "finished"})])
            # A reply that misses its deadline never answers the next request.
            self.assertEqual(link.request("hang", None, .3)["state"], "unknown")
            self.assertEqual(link.request("status", None, 2)["state"], "ready")
            first = link._process.pid
            link.request("die", None, .5)
            self.wait(lambda: link._process is not None and link._process.pid != first
                      and link.state() == "ready", timeout=15)
        finally:
            link.close()

    def test_a_dead_link_reports_its_running_motion_as_unknown(self):
        link = VendorLink(93, target=lost_link)
        done = []
        link.on_done = lambda *event: done.append(event)
        link.start()
        try:
            self.wait(lambda: link.state() == "ready")
            link.request("motion", ("wave", "a1"), 2)
            self.wait(lambda: done)
            action_id, status, result = done[0]
            self.assertEqual((action_id, status), ("a1", "error"))
            self.assertFalse(result["execution_confirmed"])
        finally:
            link.close()

    def test_tts_does_not_wait_for_motion_or_an_earlier_tts_reply(self):
        link = VendorLink(93, target=fake_tts_link)
        link.start()
        try:
            self.wait(lambda: link.state() == "ready")
            old, motion, cancelled = [], [], threading.Event()
            worker = threading.Thread(target=lambda: old.append(
                link.request("tts", ("speak", {"text": "hold"}), 2, cancelled=cancelled)))
            moving = threading.Thread(target=lambda: motion.append(link.request("hold_motion", None, .7)))
            worker.start()
            moving.start()
            self.wait(lambda: len(link._pending) == 2)
            begin = time.monotonic()
            result = link.request("tts", ("speak", {"text": "new", "interrupt": True}), 1)
            self.assertLess(time.monotonic() - begin, .5)
            self.assertEqual(result, {"ret": 0, "text": "new", "interrupt": True})
            self.assertTrue(worker.is_alive())
            self.assertTrue(moving.is_alive())
            cancelled.set()
            worker.join(1)
            moving.join(2)
            self.assertEqual(old[0]["state"], "unknown")
            self.assertFalse(link._cancel.is_set())  # TTS stop must not cancel a motion.
            self.assertEqual(motion[0]["state"], "unknown")
            self.assertFalse(link._pending)
            # The late response for the cancelled id cannot answer this new one.
            self.assertEqual(link.request("tts", ("speak", {"text": "next"}), 1)["text"], "next")
        finally:
            link.close()

    def test_tts_link_loss_is_unknown_and_is_not_replayed(self):
        link = VendorLink(93, target=fake_tts_link)
        link.start()
        try:
            self.wait(lambda: link.state() == "ready")
            result = link.request("tts", ("speak", {"text": "die"}), 3)
            self.assertEqual(result["state"], "unknown")
            self.assertFalse(link._pending)
        finally:
            link.close()

    def test_tts_cancellation_before_send_and_pending_limit(self):
        link = VendorLink(93)
        link._ready, link._conn = True, Mock()
        cancelled = threading.Event()
        cancelled.set()
        self.assertEqual(link.request("tts", ("get_volume", {}), 1, cancelled=cancelled)["state"], "cancelled")
        link._conn.send.assert_not_called()
        link._pending = {str(i): {} for i in range(16)}
        self.assertEqual(link.request("tts", ("get_volume", {}), 1)["state"], "busy")
        self.assertEqual(len(link._pending), 16)
        link._conn.send.assert_not_called()


if __name__ == "__main__":
    unittest.main()
