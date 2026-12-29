"""Offline tests for the Jetson card, link contract and NUC publishing loop."""

import json
import math
import time
from contextlib import ExitStack
from types import SimpleNamespace as NS
from unittest import TestCase
from unittest.mock import Mock, patch

import test_standing_servo as fixtures
from standing_live import nuc
from standing_live.motion import Neck, profile


class LoopTests(TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.t = 10.0
        self.q = [0.0] * 31
        self.q[20] = -0.16
        self.published = []
        self.session, self.ros = Mock(), Mock()
        self.session.status.return_value = "start"
        self.ros.send.side_effect = lambda m: self.published.append(m)
        self.ros.connect.side_effect = lambda _, observe: observe()
        self.msg = {"op": "follow", "rate": (0.2, 0.2), "seq": 1, "until": 10**12}
        self.inbox = NS(current=lambda: self.msg)
        self.gate = Mock()
        self.gate.anchor = self.pair()
        self.gate.observe.return_value = {"stage": "candidate"}
        self.gate.failure = None
        self.gate.failure_kind = None
        self.gate.locked = None
        stack.enter_context(patch.object(nuc, "emit"))
        for key, val in (
            ("monotonic", lambda: self.t),
            ("sleep", self.sleep),
            ("time_ns", self.ns),
            ("monotonic_ns", self.ns),
        ):
            stack.enter_context(patch.object(time, key, val))

    def ns(self):
        return int(self.t * 1e9)

    def sleep(self, dt):
        self.t += dt

    def pair(self):
        hand = {
            "position": [1000] * 12,
            "changes": 0,
            "source": 3,
            "source_ns": self.ns(),
            "received": self.t,
        }
        state = {
            "q": self.q.copy(),
            "dq": [0.0] * 31,
            "state": [0] * 31,
            "source_ns": self.ns(),
            "received": self.t,
            "source": 1,
            "hand": hand,
        }
        return nuc.Pair(state, dict(state, source=2))

    def read(self):
        p = self.pair()
        return p.state, p.cmd, {"standing_ready": True, "emergency_stop": False, "poll_age_ms": 10}

    def test_first_frame_pause_expired_reacquire_and_stop(self):
        def current():
            n = len(self.published)
            if n == 30:
                self.msg.update(op="pause")
            if n == 45:
                self.msg.update(op="follow", until=0)
            if n == 55:
                self.msg.update(until=10**12)
            if n == 80:
                self.msg.update(op="finish")
            return self.msg

        self.inbox.current = current
        with self.assertRaisesRegex(nuc.Stopped, "user_stop"):
            nuc.track(self.inbox, self, self.ros, self.session, self.gate, profile())
        assert self.published[0] == nuc.aligned(self.q)
        assert all(len(x) == 19 for x in self.published)
        assert all(
            m[k] == v for k, v in self.published[0].items() if k != nuc.NECK[1] for m in self.published
        )
        y = [m[nuc.NECK[1]] for m in self.published]
        assert y[0] == 0 < y[29] == y[54] < y[-1]

    def test_explicit_canvas_stop_retires_idle_link_without_claiming_release(self):
        self.inbox.closed = Mock()
        self.inbox.closed.is_set.return_value = False
        self.inbox.latest = {"op": "stop"}
        self.inbox.status = {"phase": "tracking"}
        self.session.end_seen = False
        with patch.object(nuc, "ready_session", side_effect=nuc.Stopped("user_stop")):
            nuc.run(self.inbox, self, self.ros, self.session)
        self.ros.disconnect.assert_called_once()
        self.assertEqual(self.t, 10.)
        self.assertEqual(self.inbox.status["outcome"], "user_stop")
        self.assertIsNone(self.inbox.status["release_confirmed"])

    def test_receiver_loss_stops_first_then_late_end(self):
        self.inbox.closed = Mock()
        self.inbox.closed.is_set.return_value = True
        self.inbox.status = {}
        self.session.status.side_effect = ["start", "post handle", "end"]
        with (
            patch.object(nuc, "ready_session", return_value=self.gate),
            patch.object(nuc, "track", side_effect=ValueError("exclusive SPPRO receiver unavailable")),
        ):
            nuc.run(self.inbox, self, self.ros, self.session)
        self.ros.disconnect.assert_called_once()
        assert self.inbox.status["outcome"] == "vendor_exit"
        assert self.inbox.status["release_confirmed"] is None

    def test_disconnected_no_replay(self):
        def current():
            if len(self.published) == 5:
                raise ConnectionError("peer closed")
            return self.msg

        self.inbox.current = current
        with self.assertRaises(ConnectionError):
            nuc.track(self.inbox, self, self.ros, self.session, self.gate, profile("dual_small"))
        assert len(self.published) == 5
        assert self.published[-1][nuc.NECK[0]] > 0

    def test_safety_faults_stop_before_next_publish(self):
        for fault in ("PAC", "stale", "joint", "mode", "hand"):
            with self.subTest(fault=fault):
                self.published.clear()

                def read(fault=fault):
                    state, cmd, pac = self.read()
                    if self.published:
                        if fault == "PAC":
                            pac["emergency_stop"] = True
                        elif fault == "stale":
                            state["source_ns"] -= 200_000_000
                        elif fault == "joint":
                            state["state"][nuc.IY] = 1
                        elif fault == "mode":
                            pac["standing_ready"] = False
                        else:
                            cmd["hand"]["changes"] += 1
                    return state, cmd, pac

                with self.assertRaises(ValueError):
                    nuc.track(self.inbox, NS(read=read), self.ros, self.session, self.gate, profile())
                self.assertEqual(self.published, [nuc.aligned(self.q)])

    def test_session_change_is_not_normal_exit(self):
        self.session.status.return_value = "unexpected start"
        with self.assertRaisesRegex(ValueError, "unexpected retarget"):
            nuc.track(self.inbox, self, self.ros, self.session, self.gate, profile())
        self.assertFalse(self.published)

    def test_match_waits_after_shifted_arm_then_recovers(self):
        # A wait_offset sample loses candidate for that tick; track must wait
        # for candidate again instead of aborting the session.
        stages = iter([{"stage": "candidate"}, {"stage": "wait_offset"},
                       {"stage": "candidate"}])
        self.gate.observe.side_effect = lambda pair: next(stages, {"stage": "candidate"})

        def tick():
            if len(self.published) == 3:
                self.msg.update(op="stop")
            return self.msg

        self.inbox.current = tick
        with self.assertRaises(nuc.Stopped):
            nuc.track(self.inbox, self, self.ros, self.session, self.gate, profile())
        self.assertEqual(len(self.published), 3)
        self.assertEqual(self.published[0], nuc.aligned(self.q))

    def test_dual_output_and_mpc_are_independent(self):
        def tick():
            if len(self.published) == 25:
                self.msg.update(op="stop")
            return self.msg

        self.inbox.current = tick
        with self.assertRaises(nuc.Stopped):
            nuc.track(self.inbox, self, self.ros, self.session, self.gate, profile("dual"))
        self.assertEqual(self.published[0], nuc.aligned(self.q))
        for row in self.published:
            self.assertEqual(len(row), 19)
            for key, old in self.published[0].items():
                if key not in nuc.NECK:
                    self.assertEqual(row[key], old)
        status = self.inbox.status
        self.assertEqual(status["writes"], 25)
        self.assertEqual(status["nonzero_ticks"], 24)
        for axis in ("pitch", "yaw"):
            self.assertGreater(status["target_deg"][axis], 0)
            self.assertEqual(status["mpc_deg"][axis], 0)
            self.assertEqual(status["actual_deg"][axis], 0)


class ServoTests(TestCase):
    def test_limits_reversal_and_hold(self):
        for name, bounds in (("dual_small", (5, 5)), ("dual", (45, 55))):
            neck = Neck([0, 0], config=profile(name))
            for sign in (1, -1, 1):
                for _ in range(1100):
                    last = neck.target
                    q = neck.step(last, (-0.4 * sign, 0.4 * sign), 0.01)
                    for angle, old in zip(q, last):
                        self.assertLessEqual(abs(angle - old), neck.config.speed * 0.01 + 1e-12)
                for angle, expected in zip(q, (-sign * bounds[0], sign * bounds[1])):
                    self.assertAlmostEqual(math.degrees(angle), expected)
                self.assertEqual(neck.limited, ["range", "range"])
                self.assertEqual(neck.speed, [0, 0])
                lagged = tuple(a * 0.95 for a in q)
                self.assertEqual(neck.step(lagged, (0, 0), 0.01), q)

    def test_reversal_slew_and_independent_axes(self):
        neck = Neck([0, 0], config=profile("dual"))
        for rate in (0.3, -0.3):
            for _ in range(60):
                prev = neck.speed[1]
                neck.step(neck.target, (0, rate), 0.01)
                self.assertEqual(neck.target[0], 0)
                self.assertLessEqual(abs(neck.speed[1] - prev), neck.config.accel * 0.01 + 1e-10)
            self.assertGreater(rate * neck.speed[1], 0)
        yaw = neck.target[1]
        for _ in range(30):
            neck.step(neck.target, (-0.2, 0), 0.01)
        self.assertEqual(neck.target[1], yaw)
        self.assertLess(neck.target[0], 0)

    def test_lead_feedback_and_fault_are_not_range(self):
        neck = Neck([0, 0], config=profile("dual"))
        for _ in range(150):
            neck.step((0, 0), (0.2, 0.2), 0.01)
        # lead threshold +10 deg per field request: 5 -> 15 deg
        self.assertAlmostEqual(math.degrees(neck.target[0]), 15)
        self.assertEqual(neck.limited, ["lead", "lead"])
        for q in ((-0.1, 0), (0, math.nan)):
            with self.assertRaises(ValueError):
                neck.step(q, (0, 0), 0.01)

    def test_tracking_error_message_reports_configured_threshold_and_actual(self):
        neck = Neck([0, 0], config=profile("dual"))
        for _ in range(150):
            neck.step((0, 0), (0.2, 0.2), 0.01)
        with self.assertRaises(ValueError) as caught:
            neck.step((-0.1, -0.1), (0, 0), 0.01)
        message = str(caught.exception)
        self.assertIn("±20°", message)          # TRACKING_ERROR is 20 deg now
        self.assertIn("20.73°", message)         # actual deviation at trigger
        self.assertNotIn("> 10°", message)

    def test_custom_profile(self):
        for kw in (
            {"speed_deg_s": 30},
            {"accel_deg_s2": math.nan},
            {"pitch_range": (-46, 45)},
            {"yaw_range": (2, 1)},
        ):
            with self.assertRaises(ValueError):
                profile("dual", **kw)
        cfg = profile("dual", yaw_range=(-3, 4), speed_deg_s=7, accel_deg_s2=18)
        with self.assertRaises(ValueError):
            Neck((0, 0.1), config=cfg)
        neck = Neck((0, 0), config=cfg)
        for _ in range(150):
            neck.step(neck.target, (0, 0.5), 0.01)
        self.assertAlmostEqual(math.degrees(neck.target[1]), 4)


class InputTests(TestCase):
    def setUp(self):
        self.t = 100.0
        for key, fn in (
            ("time", lambda: self.t),
            ("time_ns", lambda: int(self.t * 1e9)),
            ("monotonic", lambda: self.t),
        ):
            clock = patch.object(time, key, fn)
            clock.start()
            self.addCleanup(clock.stop)
        f = fixtures.StandingCardTests()
        f.setUp()
        self.addCleanup(f.doCleanups)
        self.card = f.card
        self.card.remote = {"phase": "ready", "grant": "new"}
        self.send(0)
        self.card.dispatch("follow", {})
        self.card.remote = {"phase": "tracking"}
        self.t += 1

    def send(self, seq, rates=(0.375, 0.173), **updates):
        now = round(self.t * 1000)
        msg = {
            "schema": "motus.control/1",
            "seq": seq,
            "source": "head",
            "stamp_ms": now,
            "obs_stamp_ms": now,
            "ttl_ms": 200,
            "values": [0.0] * 4 + list(rates),
            "mode": "twist",
            "dof": 6,
        }
        msg.update(updates)
        self.card.receive(self.card.session, json.dumps(msg))
        return self.card._packet(self.card.session)

    def test_driver_clock_and_rejection_evidence(self):
        for kw in (
            {"stamp_ms": 101169},
            {"obs_stamp_ms": 101051},
            {"ttl_ms": 501},
            {"obs_stamp_ms": 100699},
            {"stamp_ms": 100800},
            {"mode": "position"},
        ):
            self.assertFalse(any(self.send(1, **kw)["rate"]))
        self.assertEqual(self.send(1, stamp_ms=101050)["rate"], (0.1, 0.1))
        self.send(1)
        n = self.card.dispatch("tracking_status", {})["navi"]
        self.assertEqual((n["received"], n["ignored"], n["rejected"], n["accepted"]), (9, 1, 7, 1))
        self.assertEqual(n["rejections"]["future"], 2)
        self.assertEqual(n["rejections"]["seq"], 1)
        self.assertEqual(n["last_accepted"]["age_ms"], -50)
        self.assertEqual(n["last_accepted"]["obs_age_ms"], 0)
        self.assertEqual(n["last_nonzero_ms"], 101000)
        self.assertEqual(n["clamped"], 1)
        self.t += 0.31
        self.assertFalse(any(self.card._packet(self.card.session)["rate"]))

    def test_zero_only_and_inactive_vs_expired(self):
        self.send(1, (0, 0))
        self.assertIn("零速", self.card.dispatch("tracking_status", {})["hint"])
        self.send(2)
        self.card.dispatch("pause", {})
        self.send(3)
        self.t += 0.12
        self.card.dispatch("resume", {})
        self.assertFalse(any(self.send(4, stamp_ms=101005)["rate"]))
        self.assertTrue(any(self.send(5)["rate"]))
        self.card.dispatch("end_follow", {})
        self.assertFalse(any(self.send(6)["rate"]))

    def test_reversal_does_not_refresh_old_sign(self):
        for i in range(4):
            self.send(i, (0.4, 0.4))
        self.assertEqual(self.send(4, (-0.4, 0))["rate"], (0, 0))
        self.assertEqual(self.send(5, (-0.4, 0))["rate"], (-0.1, 0))

    def test_reported_twist_moves_old_yaw_with_a_live_lease(self):
        rate = self.send(1)["rate"]
        neck = Neck((math.radians(0.2276), math.radians(-0.037637)))
        for _ in range(19):
            neck.step(neck.origin, rate, 0.01)
        self.assertGreater(neck.target[1], neck.origin[1])
        self.assertEqual(neck.target[0], neck.origin[0])
        self.assertEqual(neck.limited[0], "disabled")

    def test_reconnect_retires_old_token_and_nonzero_rate(self):
        token = self.card.session
        self.assertTrue(any(self.send(1)["rate"]))
        self.card.stop()
        with patch("standing_servo.threading.Thread"):
            self.card.dispatch("start", {"instance_id": "canvas1", "input_topic": "/navi/head_cmd"})
        self.assertIsNot(token, self.card.session)
        self.card.receive(token, "{}")
        self.assertEqual(self.card.counts["received"], 0)
        self.assertFalse(any(self.card._packet(self.card.session)["rate"]))

    def test_status_is_serializable_after_bad_input(self):
        for data in ("broken", "null", '{"seq": 2,"values":[0,0,0,0,NaN,Infinity]}'):
            self.card.receive(self.card.session, data)
        status = self.card.dispatch("tracking_status", {})
        self.assertEqual(status["navi"]["rejected"], 3)
        self.assertFalse(status["ownership"]["lowcmd_writer"])
        json.dumps(status, allow_nan=False)
