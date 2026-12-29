"""Motion completion, the link process protocol and its restart; no ROS needed."""
import os
import sys
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from queue import Queue
from unittest.mock import Mock, patch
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
    def test_teaching_probe_is_read_only_and_requires_idle_locomotion_and_presets(self):
        transport, sent, motion = FakeTransport(), [], Mock()
        session = LinkSession(transport, sent.append, motion)
        cases = (({}, None, False, False), ({"busy": True}, None, False, False),
                 ({"busy": False}, object(), False, False), ({"busy": False}, None, True, False),
                 ({"busy": False}, None, False, True))
        for state, tracker, servo_active, idle in cases:
            motion.state, session.tracker, motion.servo_active = state, tracker, servo_active
            session.handle("reserve_teaching", "r", "record", time.monotonic() + 1)
            self.assertIs(sent[-1][2]["body_idle"], idle)
        motion.handle.assert_not_called()
        self.assertEqual(transport.calls, [])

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

    def test_posture_guard_is_held_until_tracker_finishes(self):
        transport, sent, motion = FakeTransport(), [], Mock()
        motion.state = {"busy": False}
        motion.begin_external_motion.return_value = {"accepted": True}
        session = LinkSession(transport, sent.append, motion)
        tracker = Mock()
        session._tracker_type = Mock(return_value=tracker)
        controller = Mock()
        controller.execute.side_effect = [
            {"state": "accepted", "task_id": 7, "previous_action": {"value": 1005}},
            {"state": "accepted"},
        ]
        session._controller = lambda *_args: controller
        deadline = time.monotonic() + 5

        session.handle("motion", "r1", ("wave", "a1"), deadline)
        self.assertEqual(sent[-1][2]["tracking"], "a1")
        motion.begin_external_motion.assert_called_once_with()
        motion.end_external_motion.assert_not_called()

        # A second posture request is refused without acquiring or releasing
        # the guard owned by the already-running tracker.
        session.handle("motion", "r2", ("boxing", "a2"), deadline)
        self.assertEqual(sent[-1][2]["state"], "busy")
        motion.begin_external_motion.assert_called_once_with()
        motion.end_external_motion.assert_not_called()

        # Stopping an active posture must retain the same guard through the
        # stop RPC; tick() releases it only after tracker completion is seen.
        tracker.update.return_value = ("cancelled", {"execution_confirmed": True})
        session.handle("stop_motion", "r3", None, deadline)
        motion.end_external_motion.assert_not_called()
        session.tick()
        motion.end_external_motion.assert_called_once_with()
        self.assertIsNone(session.tracker)
        self.assertEqual(sent[-1][0:3], ("done", "a1", "cancelled"))

    def test_controller_setup_failure_releases_temporary_servo_guard(self):
        transport, sent, motion = FakeTransport(), [], Mock()
        motion.state = {"busy": False}
        motion.begin_external_motion.return_value = {"accepted": True}
        session = LinkSession(transport, sent.append, motion)
        session._controller = Mock(side_effect=RuntimeError("controller setup failed"))

        with self.assertRaisesRegex(RuntimeError, "controller setup failed"):
            session.handle("stop_motion", "r1", None, time.monotonic() + 5)

        motion.end_external_motion.assert_called_once_with()

    def test_stop_without_tracker_releases_its_temporary_servo_guard(self):
        transport, sent, motion = FakeTransport(), [], Mock()
        motion.state = {"busy": False}
        motion.begin_external_motion.return_value = {"accepted": True}
        session = LinkSession(transport, sent.append, motion)
        controller = Mock()
        controller.execute.return_value = {"state": "accepted"}
        session._controller = lambda *_args: controller

        session.handle("stop_motion", "r1", None, time.monotonic() + 5)

        motion.begin_external_motion.assert_called_once_with()
        motion.end_external_motion.assert_called_once_with()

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
        elif kind == "reserve_teaching":
            conn.send(("reply", rid, {"body_idle": True}))
        else:
            conn.send(("reply", rid, {"state": "ready"}))


def lost_link(domain, conn, cancelled):
    conn.send(("initialized",))
    message = conn.recv()
    conn.send(("reply", message[1], {"state": "accepted", "tracking": message[2][1]}))
    os._exit(3)


class VendorLinkTest(unittest.TestCase):
    def wait(self, condition, timeout=10):
        end = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), end)
            time.sleep(.05)

    def test_teaching_claim_serializes_admission_without_queueing_moves(self):
        link = VendorLink(93)
        self.assertFalse(link.reserve_teaching("offline"))
        sent = Queue()
        link._ready, link._conn = True, Mock(send=sent.put)
        with ThreadPoolExecutor(max_workers=1) as pool:
            pending = pool.submit(link.request, "motion", ("wave", "m"), 2)
            _, rid, _, _ = sent.get(timeout=1)
            self.assertFalse(link.reserve_teaching("preparing"))
            link._route(("reply", rid, {"state": "accepted", "tracking": "m"}))
            pending.result(timeout=1)
            self.assertFalse(link.reserve_teaching("tracking"))
            link._route(("done", "m", "completed", {}))
            link.cancel()
            frame = {"seq": 1, "values": [0.2, 0.0, 0.0]}
            for probe in ({"body_idle": False}, {}, {"body_idle": True}):
                link.offer_velocity(frame)
                claim = pool.submit(link.reserve_teaching, "record")
                kind, rid, _, _ = sent.get(timeout=1)
                self.assertEqual(kind, "reserve_teaching")
                link.offer_velocity(frame)
                link._send_latest_velocity(link._conn)
                self.assertTrue(sent.empty())
                self.assertEqual(link.request("motion", ("wave", "m2"), 2)["state"], "busy")
                self.assertFalse(link.request("stop_motion", None, 1)["motion_request_sent"])
                link._route(("reply", rid, probe))
                self.assertEqual(claim.result(timeout=1), probe.get("body_idle", False))
            link.release_teaching("stale")
            self.assertFalse(link.reserve_teaching("other"))
            for action in ("move", "move_distance", "rotate"):
                self.assertIs(link.request("locomotion", (action, {}), 1)["accepted"], False)
            self.assertFalse(link.request("motion", ("wave", "m3"), 1)["motion_request_sent"])
            self.assertFalse(link.request("stop_motion", None, 1)["mode_request_sent"])
            self.assertTrue(sent.empty())
            for kind, payload in (("tts", ("get_volume", {})), ("status", None), ("light", {}),
                                  ("locomotion", ("info", {})), ("locomotion", ("stop_move", {}))):
                control = pool.submit(link.request, kind, payload, 1)
                _, rid, _, _ = sent.get(timeout=1)
                if kind == "tts":
                    # Neither the teaching probe nor speech may clear motion cancellation.
                    self.assertTrue(link._cancel.is_set())
                    self.assertFalse(link.busy())
                link._route(("reply", rid, {"state": "ready"}))
                self.assertEqual(control.result(timeout=1)["state"], "ready")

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
            self.assertTrue(link.reserve_teaching("record"))
            link.request("die", None, .5)
            self.wait(lambda: link._process is not None and link._process.pid != first
                      and link.state() == "ready", timeout=15)
            self.assertEqual(link.request("motion", ("wave", "a2"), 2)["state"], "busy")
            link.release_teaching("record")
            self.assertEqual(link.request("motion", ("wave", "a2"), 2)["tracking"], "a2")
        finally:
            link.close()

    def test_velocity_ack_uses_link_request_id_and_releases_next_frame(self):
        link = VendorLink(93)
        transport, child_events, motion = FakeTransport(), [], Mock()
        motion.set_servo_velocity.return_value = {"accepted": True}
        session = LinkSession(transport, child_events.append, motion)
        conn = Mock()
        try:
            first = {"seq": 9001, "stamp_ms": time.time() * 1000, "obs_stamp_ms": None, "ttl_ms": 300, "values": [0.2, 0.0, 0.0]}
            self.assertFalse(link.offer_velocity(first))
            link._route(("initialized",))
            link._send_latest_velocity(conn)
            conn.send.assert_not_called()  # Cold frames must not wait for the vendor process.
            self.assertTrue(link.offer_velocity(first))
            link._send_latest_velocity(conn)
            kind, first_rid, payload, deadline = conn.send.call_args.args[0]
            self.assertEqual((kind, payload), ("velocity", first))
            self.assertNotEqual(first_rid, payload["seq"])

            session.handle(kind, first_rid, payload, deadline)
            motion.set_servo_velocity.assert_called_once_with(first, deadline=deadline)
            first_ack = child_events.pop()
            self.assertEqual(first_ack[:2], ("velocity_ack", first_rid))
            link._route(first_ack)
            self.assertEqual(link.velocity_status(), {
                "last_ack": {"seq": 9001, "accepted": True, "reason": None},
                "rejected_count": 0,
                "dropped_count": 1,
                "dropped_reasons": {"not_ready": 1},
            })

            motion.set_servo_velocity.return_value = {"accepted": False, "reason": "base is not ready"}
            second = {"seq": 9002, "stamp_ms": time.time() * 1000, "obs_stamp_ms": None, "ttl_ms": 300, "values": [0.0, 0.0, 0.0]}
            link.offer_velocity(second)
            link._send_latest_velocity(conn)
            self.assertEqual(conn.send.call_count, 2)
            kind, second_rid, payload, deadline = conn.send.call_args_list[-1].args[0]
            self.assertEqual((kind, payload), ("velocity", second))
            self.assertNotEqual(second_rid, payload["seq"])

            session.handle(kind, second_rid, payload, deadline)
            second_ack = child_events.pop()
            self.assertEqual(second_ack[:2], ("velocity_ack", second_rid))
            link._route(second_ack)
            self.assertEqual(link.velocity_status(), {
                "last_ack": {"seq": 9002, "accepted": False, "reason": "base is not ready"},
                "rejected_count": 1,
                "dropped_count": 1,
                "dropped_reasons": {"not_ready": 1},
            })
            link._route(("velocity_ack", first_rid, {"accepted": False, "reason": "late"}))
            self.assertEqual(link.velocity_status()["rejected_count"], 1)
        finally:
            link.close()

    def test_velocity_pipe_write_does_not_hold_link_lock(self):
        link = VendorLink(93)
        conn = Mock()
        link._route(("initialized",))
        first = {"seq": 9101, "stamp_ms": time.time() * 1000, "obs_stamp_ms": None, "ttl_ms": 300, "values": [0.2, 0.0, 0.0]}
        second = {"seq": 9102, "stamp_ms": time.time() * 1000, "obs_stamp_ms": None, "ttl_ms": 300, "values": [0.0, 0.0, 0.0]}
        self.assertTrue(link.offer_velocity(first))
        conn.send.side_effect = lambda _message: self.assertTrue(link.offer_velocity(second))

        link._send_latest_velocity(conn)

        self.assertEqual(link._velocity_inflight[1], first["seq"])
        self.assertEqual(link._velocity_latest[1], second)

    def test_velocity_deadline_preserves_remaining_command_and_observation_age(self):
        for values, stamp_ms, obs_ms, expected in [
            ([0.2, 0.0, 0.0], 9805, 9990, 10.005),
            ([0.2, 0.0, 0.0], 9990, 9501, 10.001),
            ([0.0, 0.0, 0.0], 9990, 9000, 10.190),
            ([0.2, 0.0, 0.0], 9700, 9990, 10.0),
        ]:
            with self.subTest(values=values, stamp_ms=stamp_ms, obs_ms=obs_ms):
                link, conn = VendorLink(93), Mock()
                link._route(("initialized",))
                frame = {"seq": 1, "stamp_ms": stamp_ms, "obs_stamp_ms": obs_ms,
                         "ttl_ms": 200, "values": values}
                link.offer_velocity(frame)
                with patch("vendor_link.time.time", return_value=10.0), \
                     patch("vendor_link.time.monotonic", return_value=10.0):
                    link._send_latest_velocity(conn)
                self.assertAlmostEqual(conn.send.call_args.args[0][3], expected)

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


if __name__ == "__main__":
    unittest.main()
