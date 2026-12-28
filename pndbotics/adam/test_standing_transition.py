"""Offline tests for the recoverable retarget-entry settle gate."""
import gzip
import json
import math
import os
from pathlib import Path
import unittest

from standing_live.motion import LEAD, TRACKING_ERROR
from standing_live.transition import (ALIGN, MOTION_LIMIT, NEUTRAL, QUIET, STILL,
                                      SWITCH_SPEED, WINDOW_DRIFT, Pair, Transition)
from standing_live.transport import JOINTS, preflight

ANKLE_L = JOINTS.index("anklePitch_Left")
WAIST = JOINTS.index("waistPitch")
ELBOW = JOINTS.index("elbow_Left")
ARM_AXES = [JOINTS.index(name) for name in (
    "shoulderPitch_Left", "shoulderRoll_Left", "elbow_Left",
    "shoulderPitch_Right", "shoulderRoll_Right", "elbow_Right")]
LOG = Path(os.environ.get("ADAM_STANDING_ANKLE_LOG",
                          str(Path.home() / "Downloads" / "adam-ankle.jsonl.gz")))


def pair(t, q=None, dq=None, cmdq=None):
    # source_ns must be positive; relative spacing is what Transition uses.
    ns = int(round((t + 10.0) * 1e9))
    q = list(q) if q is not None else [0.0] * 31
    state = dict(q=q, dq=list(dq) if dq is not None else [0.0] * 31, source=1,
                 source_ns=ns, received=t, state=[0] * 31)
    cmd = dict(q=list(cmdq) if cmdq is not None else list(q), dq=[0.0] * 31,
               source=2, source_ns=ns, received=t)
    return Pair(state, cmd)


def gate_for(anchor_q=None, start=0.0):
    return Transition(pair(-0.02, q=anchor_q), start, JOINTS)


def zeros(steps=1):
    q = [0.0] * 31
    for _ in range(steps):
        yield q


class SettleGateTests(unittest.TestCase):
    def test_thresholds_raised_by_ten_degrees(self):
        self.assertAlmostEqual(math.degrees(NEUTRAL), 11.0, places=6)
        self.assertAlmostEqual(math.degrees(ALIGN), 10.085943669269623, places=6)
        # window-internal drift budget stays the original STILL * NOMINAL
        self.assertAlmostEqual(math.degrees(WINDOW_DRIFT), 0.085943669269623, places=6)
        self.assertAlmostEqual(math.degrees(LEAD), 15.0, places=6)
        self.assertAlmostEqual(math.degrees(TRACKING_ERROR), 20.0, places=6)

    def test_slow_neck_drift_never_looks_still(self):
        # 4 deg/s on the neck: below STILL per sample (0.0698 rad/s), so only
        # the window-spread check can reject it. With WINDOW_DRIFT=0.08594 deg
        # a 0.5 s window (2 deg spread) must never become candidate.
        gate = gate_for()
        neck = JOINTS.index("neckPitch")
        for i in range(1, 260):
            q = [0.0] * 31
            q[neck] = math.radians(4.0) * (i * 0.01)
            r = gate.observe(pair(i * 0.01, q=q))
            self.assertNotEqual(r["stage"], "candidate", i)
        self.assertIsNone(gate.failure)
        # After motion stops a fresh window settles normally.
        stopped = list(q)
        for i in range(260, 330):
            r = gate.observe(pair(i * 0.01, q=stopped))
        self.assertEqual(gate.last["stage"], "candidate")
        gate.lock()

    def test_post_grant_slow_drift_drops_candidate_then_recovers(self):
        gate = gate_for()
        for i in range(60):
            gate.observe(pair(i * 0.01))
        gate.lock()
        neck = JOINTS.index("neckPitch")
        q = [0.0] * 31
        for i in range(1, 120):          # 4 deg/s for 1.2 s after grant
            q[neck] = math.radians(4.0) * (i * 0.01)
            r = gate.observe(pair(0.60 + i * 0.01, q=q))
            # A sliding window needs ~3 samples (21 ms) to see 0.08594 deg of
            # drift; after that it can never remain candidate while drifting.
            if i > 3:
                self.assertNotEqual(r["stage"], "candidate", i)
        self.assertIsNone(gate.failure)
        for i in range(120, 200):
            r = gate.observe(pair(0.60 + i * 0.01, q=q))
        self.assertEqual(gate.last["stage"], "candidate")

    def test_brief_adjustment_restarts_window_but_does_not_fail(self):
        gate = gate_for()
        for i in range(31):
            gate.observe(pair(i * 0.01))
        dq = [0.0] * 31
        dq[ANKLE_L] = 0.30   # observed ankle peak 0.337 rad/s, below SWITCH_SPEED
        report = gate.observe(pair(0.31, dq=dq))
        self.assertEqual(report["stage"], "wait_motion")
        self.assertIsNone(gate.failure)
        reports = []
        for i in range(1, 80):
            reports.append(gate.observe(pair(0.31 + i * 0.01)))
        self.assertIsNone(gate.failure)
        self.assertTrue(any(r["stage"] == "candidate" for r in reports))
        gate.lock()

    def test_persistent_overstill_motion_is_blocked(self):
        gate = gate_for()
        dq = [0.0] * 31
        dq[ANKLE_L] = 0.20
        for i in range(120):
            r = gate.observe(pair(i * 0.01, dq=dq))
            if gate.failure:
                break
        self.assertIsNotNone(gate.failure)
        self.assertEqual(gate.failure_kind, "persistent")
        self.assertEqual(r["stage"], "blocked_rate")

    def test_dangerous_speed_is_blocked_immediately(self):
        gate = gate_for()
        dq = [0.0] * 31
        dq[ANKLE_L] = SWITCH_SPEED + 0.05
        r = gate.observe(pair(0.0, dq=dq))
        self.assertIsNotNone(gate.failure)
        self.assertEqual(gate.failure_kind, "speed")
        self.assertEqual(r["stage"], "blocked_rate")

    def test_switch_phase_pose_adjustment_is_allowed(self):
        # Vendor moves the shoulder/elbow from its pre-session pose toward
        # neutral and changes the waist while switching. No anchor budget.
        anchor = [0.0] * 31
        anchor[ELBOW] = 0.10
        gate = gate_for(anchor)
        for i in range(26):
            q = [0.0] * 31
            q[ELBOW] = max(0.0, 0.10 - 0.004 * i)
            q[WAIST] = 0.0004 * i
            gate.observe(pair(i * 0.01, q=q))
        tail = [0.0] * 31
        tail[WAIST] = 0.0004 * 25
        for i in range(26, 95):
            gate.observe(pair(i * 0.01, q=tail))
        self.assertIsNone(gate.failure)
        self.assertEqual(gate.last["stage"], "candidate")
        gate.lock()

    def test_neutral_band_accepts_ten_degrees(self):
        q = [0.0] * 31
        for i in ARM_AXES:
            q[i] = math.radians(10.0)
        gate = gate_for(q)
        for i in range(70):
            gate.observe(pair(i * 0.01, q=q))
        self.assertEqual(gate.last["stage"], "candidate")

    def test_arms_outside_neutral_wait(self):
        q = [0.0] * 31
        for i in ARM_AXES:
            q[i] = math.radians(12.0)
        gate = gate_for(q)
        for i in range(70):
            gate.observe(pair(i * 0.01, q=q))
        self.assertEqual(gate.last["stage"], "wait_neutral")

    def test_post_lock_drift_uses_handover_budget(self):
        gate = gate_for()
        for i in range(60):
            gate.observe(pair(i * 0.01))
        self.assertEqual(gate.last["stage"], "candidate")
        gate.lock()
        # Move the waist slowly by 12 deg: faster than STILL but below SWITCH_SPEED.
        for i in range(1, 61):
            q = [0.0] * 31
            q[WAIST] = math.radians(0.2 * i)
            gate.observe(pair(0.60 + i * 0.01, q=q))
        self.assertIsNone(gate.failure)
        self.assertEqual(gate.last["stage"], "wait_offset")
        self.assertGreater(abs(gate.last["offset_deg"]["encoder.waistPitch"]),
                           math.degrees(ALIGN))

    def test_post_lock_small_drift_stays_candidate(self):
        gate = gate_for()
        for i in range(60):
            gate.observe(pair(i * 0.01))
        gate.lock()
        for i in range(1, 21):
            q = [0.0] * 31
            q[WAIST] = math.radians(0.1 * i)   # 2 deg total < 10 deg budget
            gate.observe(pair(0.60 + i * 0.01, q=q))
        for i in range(21, 80):
            gate.observe(pair(0.60 + i * 0.01, q=q))
        self.assertEqual(gate.last["stage"], "candidate")


class PreflightTests(unittest.TestCase):
    def _state(self, dq=0.0, code=0):
        q = [0.0] * 31
        return dict(q=q, dq=[dq] * 31, state=[code] + [0] * 30,
                    source=1, source_ns=1_000_000_000, received=1.0)
    def _cmd(self):
        return dict(q=[0.0] * 31, source=2, source_ns=1_000_000_000,
                    received=1.0)
    def _pac(self):
        return dict(standing_ready=True, emergency_stop=False, poll_age_ms=10)

    def test_transient_speed_is_not_a_preflight_failure(self):
        preflight(self._state(dq=0.30), self._cmd(), self._pac(), 1.0,
                  event_utc_ns=1_000_000_000)

    def test_motor_code_and_nonfinite_dq_still_fail(self):
        with self.assertRaises(ValueError):
            preflight(self._state(code=1), self._cmd(), self._pac(), 1.0,
                      event_utc_ns=1_000_000_000)
        with self.assertRaises(ValueError):
            preflight(self._state(dq=float("nan")), self._cmd(), self._pac(), 1.0,
                      event_utc_ns=1_000_000_000)


@unittest.skipUnless(LOG.exists(), "real adam-ankle.jsonl.gz not available")
class RealLogReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rows = [json.loads(line) for line in gzip.open(LOG, "rt")]
        cls.rows = rows
        cls.start = [r for r in rows if r.get("event") == "controller_event"
                     and r.get("marker") == "start"][0]["journal_monotonic"]

    def pairs(self):
        rows, start = self.rows, self.start
        before = [r for r in rows if r.get("event") == "before_entry"]
        i = max(k for k, r in enumerate(before)
                if max(r["lowstate"]["received"], r["existing_cmd"]["received"]) < start)
        anchor = before[i]
        seq = [Pair(r["lowstate"], r["existing_cmd"]) for r in rows
               if r.get("event") in ("before_entry", "entry", "post")
               and r["lowstate"]["received"] > anchor["lowstate"]["received"]]
        return Pair(anchor["lowstate"], anchor["existing_cmd"]), seq

    def test_fault_frame_is_a_transient_and_quiet_window_exists_before_deadline(self):
        anchor, seq = self.pairs()
        gate = Transition(anchor, self.start, JOINTS)
        candidate_at = first_fail = None
        peak = 0.0
        for p in seq:
            r = gate.observe(p)
            t = p.state["received"] - self.start
            peak = max(peak, *[abs(v) for v in p.state["dq"]])
            if gate.failure and first_fail is None:
                first_fail = (t, gate.failure_kind)
            if r["stage"] == "candidate" and candidate_at is None:
                candidate_at = t
        self.assertIsNone(first_fail)
        self.assertIsNone(gate.failure)
        self.assertIsNotNone(candidate_at)
        # The old gate aborted at ~1.084 s (ankle dq -10.07/-11.69 deg/s).
        # After the fix the first 0.5 s quiet window ends at ~2.0-2.1 s, inside 3 s.
        self.assertGreater(candidate_at, 1.5)
        self.assertLess(candidate_at, 3.0 - 0.5)
        self.assertGreater(peak, STILL)
        self.assertLess(peak, SWITCH_SPEED)

    def test_candidate_persists_after_lock_to_log_end(self):
        anchor, seq = self.pairs()
        gate = Transition(anchor, self.start, JOINTS)
        locked = False
        for p in seq:
            r = gate.observe(p)
            if not locked and r["stage"] == "candidate":
                gate.lock()
                locked = True
            elif locked:
                self.assertEqual(r["stage"], "candidate")
        self.assertTrue(locked)
        self.assertIsNone(gate.failure)


if __name__ == "__main__":
    unittest.main()
