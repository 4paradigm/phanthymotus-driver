"""Motion completion, the link process protocol and its restart; no ROS needed."""
import os
import sys
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from queue import Queue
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
    def test_preset_status_skips_vendor_rpc_only_while_playing(self):
        transport, sent = FakeTransport(), []
        transport.query = Mock(wraps=transport.query)
        session = LinkSession(transport, sent.append)
        session.replay = Mock(playing=True)
        deadline = time.monotonic() + 1
        session.handle("status", "during", None, deadline)
        self.assertEqual(sent[-1][2]["state"], "busy")
        self.assertEqual(sent[-1][2]["code"], "upper_replay_busy")
        transport.query.assert_not_called()
        session.replay.playing = False
        session.handle("status", "after", None, deadline)
        transport.query.assert_called_once_with()

    def test_stop_supersedes_queued_play_and_preserves_unrelated_calls(self):
        from collections import deque
        sent = []
        session = LinkSession(FakeTransport(), sent.append)
        session.replay = Mock()
        session.replay.handle.return_value = {"state": "stopped"}
        other = ("status", "b", None, 2)
        inbox = deque([("replay", "a", ("play", {"confirm": True}), 2), other,
                       ("replay", "c", ("capture", {}), 2)])
        self.assertEqual(session.stop_replay(inbox), {"state": "stopped"})
        self.assertEqual(list(inbox), [other])
        self.assertEqual([(r[1], r[2]["state"]) for r in sent], [("a", "cancelled"), ("c", "cancelled")])
        session.replay.handle.assert_called_once_with("stop", {})

    def test_replay_ownership(self):
        transport, sent, motion = FakeTransport(), [], Mock()
        session = LinkSession(transport, sent.append, motion)
        session.replay = Mock(playing=True)
        deadline = time.monotonic() + 5
        session.handle("motion", "a", ("wave", "a1"), deadline)
        self.assertEqual(sent[-1][2]["error"], "upper_replay_busy")
        completion = Mock()
        session.handle("locomotion", "b", ("move", {"_completion": completion}), deadline)
        completion.close.assert_called_once()
        motion.handle.assert_not_called()
        session.handle("replay", "c", ("info", {}), deadline)
        session.replay.handle.assert_called_once_with("info", {})
        session.replay.playing = False
        motion.state = {"busy": True}
        session.handle("replay", "d", ("play", {"confirm": True}), deadline)
        self.assertEqual(sent[-1][2]["error"], "motion_busy")

    def test_replaying_body_is_not_idle_for_a_teaching_reservation(self):
        transport, sent, motion = FakeTransport(), [], Mock()
        motion.state = {"busy": False}
        session = LinkSession(transport, sent.append, motion)
        session.replay = Mock(playing=True)
        deadline = time.monotonic() + 5
        session.handle("reserve_teaching", "r1", "record", deadline)
        self.assertIs(sent[-1][2]["body_idle"], False)
        session.replay.playing = False
        session.handle("reserve_teaching", "r2", "record", deadline)
        self.assertIs(sent[-1][2]["body_idle"], True)
        motion.handle.assert_not_called()

    def test_teaching_probe_is_read_only_and_requires_idle_locomotion_and_presets(self):
        transport, sent, motion = FakeTransport(), [], Mock()
        session = LinkSession(transport, sent.append, motion)
        for state, tracker, idle in (({}, None, False), ({"busy": True}, None, False),
                                     ({"busy": False}, object(), False), ({"busy": False}, None, True)):
            motion.state, session.tracker = state, tracker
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

    def test_rejected_request_is_not_tracked(self):
        transport, sent = FakeTransport(mode=2), []
        session = LinkSession(transport, sent.append)
        session.handle("motion", "r1", ("wave", "a1"), time.monotonic() + 5)
        self.assertEqual(sent[-1][2]["state"], "rejected")
        self.assertIsNone(session.tracker)

    def test_replay_mode_switches_between_walk_run_and_custom_upper_and_blocks_while_busy(self):
        transport, sent, motion = FakeTransport(mode=1002), [], Mock()
        motion.state = {"busy": False}
        session = LinkSession(transport, sent.append, motion)
        session.replay = Mock(playing=False, capture=None)
        deadline = time.monotonic() + 10

        session.handle("replay_mode", "m1", 1014, deadline)
        self.assertEqual(sent[-1][2]["state"], "ready")
        self.assertEqual(sent[-1][2]["mode"], "BIPED_CUSTOM_UPPER")
        self.assertEqual(transport.calls, [("mode", 1014)])

        session.handle("replay_mode", "m2", 1014, deadline)
        self.assertTrue(sent[-1][2]["already_in_mode"])
        self.assertEqual(transport.calls, [("mode", 1014)])

        session.handle("replay_mode", "m3", 1002, deadline)
        self.assertEqual(sent[-1][2]["state"], "ready")
        self.assertEqual(sent[-1][2]["mode"], "BIPED_WALK_RUN")
        self.assertEqual(transport.calls, [("mode", 1014), ("mode", 1002)])

        transport.mode = 1005
        transport.calls.clear()
        session.handle("replay_mode", "m4", 1014, deadline)
        self.assertEqual(sent[-1][2]["state"], "ready")
        self.assertEqual(transport.calls, [("mode", 1002), ("mode", 1014)])

        session.replay.playing = True
        session.handle("replay_mode", "m5", 1002, deadline)
        self.assertEqual(sent[-1][2]["error"], "upper_replay_busy")
        session.replay.playing = False
        session.replay.capture = []
        session.handle("replay_mode", "m6", 1002, deadline)
        self.assertEqual(sent[-1][2]["error"], "upper_replay_busy")
        session.replay.capture = None
        motion.state = {"busy": True}
        session.handle("replay_mode", "m7", 1002, deadline)
        self.assertEqual(sent[-1][2]["state"], "busy")

    def test_replay_play_tolerates_missing_motion_state(self):
        transport, sent = FakeTransport(), []
        session = LinkSession(transport, sent.append)
        session.replay = Mock(playing=False)
        session.replay.handle.return_value = {"state": "playing"}
        session.handle("replay", "r1", ("play", {"confirm": True}), time.monotonic() + 5)
        session.replay.handle.assert_called_once_with("play", {"confirm": True})
        self.assertEqual(sent[-1][2], {"state": "playing"})

    def test_replay_mode_waits_for_switch_ready_on_custom_upper(self):
        class DelayedReadyTransport(FakeTransport):
            def __init__(self):
                super().__init__(mode=1002)
                self.custom_queries = 0

            def query(self):
                info = super().query()
                if self.mode == 1014:
                    self.custom_queries += 1
                    info["switch_ready"] = self.custom_queries >= 3
                return info

        transport, sent, motion = DelayedReadyTransport(), [], Mock()
        motion.state = {"busy": False}
        session = LinkSession(transport, sent.append, motion)
        session.replay = Mock(playing=False, capture=None)
        session.handle("replay_mode", "m1", 1014, time.monotonic() + 10)
        self.assertEqual(transport.custom_queries, 3)
        self.assertEqual(sent[-1][2]["state"], "ready")
        self.assertEqual(sent[-1][2]["mode"], "BIPED_CUSTOM_UPPER")
        self.assertTrue(sent[-1][2]["execution_confirmed"])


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
            for probe in ({"body_idle": False}, {}, {"body_idle": True}):
                claim = pool.submit(link.reserve_teaching, "record")
                kind, rid, _, _ = sent.get(timeout=1)
                self.assertEqual(kind, "reserve_teaching")
                self.assertEqual(link.request("motion", ("wave", "m2"), 2)["state"], "busy")
                self.assertFalse(link.request("stop_motion", None, 1)["motion_request_sent"])
                link._route(("reply", rid, probe))
                self.assertEqual(claim.result(timeout=1), probe.get("body_idle", False))
            link.release_teaching("stale")
            self.assertFalse(link.reserve_teaching("other"))
            refused = link.request("replay", ("play", {"confirm": True}), 1)
            self.assertEqual(refused["error"], "teaching_busy")
            self.assertEqual((refused["state"], refused["accepted"], refused["command_sent"],
                              refused["execution_confirmed"]), ("busy", False, False, False))
            self.assertTrue(sent.empty())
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

    def test_replay_polls_do_not_own_motion_lock_or_clear_cancel(self):
        link = VendorLink(93)
        sent = Queue()
        link._ready, link._conn = True, Mock(send=sent.put)
        link.cancel()
        with ThreadPoolExecutor(max_workers=3) as pool:
            def submit(action):
                future = pool.submit(link.request, "replay", (action, {}), 2)
                kind, rid, payload, _ = sent.get(timeout=1)
                self.assertEqual((kind, payload[0]), ("replay", action))
                return future, rid

            watcher = submit("info")
            self.assertFalse(link.busy())
            write = submit("delete_clip")
            self.assertTrue(link.busy())
            query = submit("info")
            self.assertTrue(link._cancel.is_set())
            for future, rid in (query, write, watcher):
                link._route(("reply", rid, {"state": "playing", "id": rid}))
                self.assertEqual(future.result(timeout=1)["id"], rid)
            self.assertFalse(link.busy())

    def test_timed_out_replay_queries_return_busy_not_unknown(self):
        link = VendorLink(93)
        link._ready, link._conn = True, Mock(send=lambda _msg: None)
        for action in ("info", "list_clips"):
            with self.subTest(action=action):
                result = link.request("replay", (action, {}), .05)
                self.assertEqual(result["state"], "busy")
                self.assertEqual(result["error"], "replay_status_busy")
                self.assertFalse(result["execution_confirmed"])

    def test_requests_battery_completion_and_restart(self):
        link = VendorLink(93, target=fake_link)
        done = []
        link.on_done = lambda *event: done.append(event)
        self.assertEqual(link.request("status", None, 1)["state"], "initializing")
        link.start()
        try:
            self.wait(lambda: link.state() == "ready")
            self.assertEqual(link.battery()[1], {"percentage": 80})
            with link._call:
                self.assertEqual(link.request("replay", ("play", {}), 1)["state"], "busy")
                self.assertEqual(link.request("replay", ("stop", {}), 1)["state"], "ready")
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
