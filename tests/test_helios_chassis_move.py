"""base_drive: open-loop timed movement with endpoint correction (chassis_move.py, base_drive_worker.py)."""

import json
import math
import os
import subprocess
import sys
import textwrap
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from rokae.helios import base_drive_worker as bd
from rokae.helios import relative_move_worker as shared
from rokae.helios.chassis_move import MOVE_MAX_DURATION_S, HeliosChassisMove
from rokae.helios.relative_move import HeliosRelativeMove

DRIVER = Path(__file__).resolve().parents[1] / "rokae/helios"
ENABLED = {"chassis_motion_enabled": True, "chassis_allow_lateral": True}


class Sim:
    """Chassis with a first-order speed lag (which also sets its coast) or ramps at accel/decel
    ((linear, angular) or one value for both), a command response delay, a wake delay and an
    optional speed cap. Odometry at 40 Hz may under-read turns; localization at 10 Hz is true but
    arrives loc_latency_s late, stamped with the time it was taken (both sources share a clock)."""

    def __init__(self, lag_s=0.3, wake_s=0.0, cap=None, odom_yaw_scale=1.0, localization=True, yaw=0.4,
                 accel=None, decel=None, delay_s=0.0, loc_latency_s=0.0):
        self.now = 0.0
        self.x, self.y, self.yaw = 1.0, -2.0, yaw
        self.odom = [0.0, 0.0, 0.0]
        self.v = [0.0, 0.0, 0.0]
        self.command = (0.0, 0.0, 0.0)
        self.lag_s, self.wake_s, self.cap, self.scale = lag_s, wake_s, cap, odom_yaw_scale
        self.accel = accel  # if set, speed ramps at this rate instead of the first-order lag
        self.decel = decel if decel is not None else accel
        self.delay_s, self.loc_latency_s = delay_s, loc_latency_s
        self.history = []   # (time, x, y, yaw) for the delayed localization
        self.next_odom = 0.0
        self.localization, self.loc_off_at = localization, None
        self.first_command = None
        self.feedback = shared.Feedback(clock=lambda: self.now)
        self.stamp = 0
        self.next_loc = 0.0
        self.start = (self.x, self.y, self.yaw)
        self.sent = []
        self.publish()

    def publish(self):
        self.stamp = round(self.now * 1e9) + 1
        if self.now >= self.next_odom - 1e-9:
            self.next_odom = self.now + 0.025
            self.feedback.on_odom(SimpleNamespace(x=self.odom[0], y=self.odom[1],
                                                  theta=math.remainder(self.odom[2], math.tau), timestamp_ns=self.stamp))
        loc_on = self.localization and (self.loc_off_at is None or self.now < self.loc_off_at)
        if loc_on and self.now >= self.next_loc - 1e-9:
            self.next_loc = self.now + 0.1
            taken = self.now - self.loc_latency_s
            t, x, y, yaw = next((h for h in reversed(self.history) if h[0] <= taken + 1e-9),
                                (self.now, self.x, self.y, self.yaw))
            self.feedback.on_loc(SimpleNamespace(x=x, y=y, theta=math.remainder(yaw, math.tau),
                                                 timestamp_ns=round(t * 1e9) + 1, status=0, confidence=1.0))

    def send(self, vx, vy, wz):
        if self.first_command is None and any((vx, vy, wz)):
            self.first_command = self.now
        self.command = (vx, vy, wz)
        self.sent.append((self.now, vx, vy, wz))
        return True

    def sleep(self, dt):
        steps = max(1, round(dt / 0.005))
        for _ in range(steps):
            h = dt / steps
            awake = self.first_command is not None and self.now - self.first_command >= self.wake_s + self.delay_s
            command = [0.0, 0.0, 0.0]
            if awake:
                command = list(next((c[1:] for c in reversed(self.sent) if c[0] <= self.now - self.delay_s + 1e-9),
                                    (0.0, 0.0, 0.0)))
            if self.cap:
                command[:2] = [max(-self.cap, min(self.cap, c)) for c in command[:2]]
            if self.accel:
                up = self.accel if isinstance(self.accel, tuple) else (self.accel, self.accel)
                down = self.decel if isinstance(self.decel, tuple) else (self.decel, self.decel)
                new = []
                for i, (v, c) in enumerate(zip(self.v, command)):
                    braking = abs(c) < abs(v) or c * v < 0
                    step = (down if braking else up)[i // 2] * h
                    new.append(v + max(-step, min(step, c - v)))
                self.v = new
            else:
                alpha = min(1.0, h / self.lag_s)
                self.v = [v + alpha * (c - v) for v, c in zip(self.v, command)]
            dx, dy = shared.rotate(self.v[0] * h, self.v[1] * h, self.yaw)
            self.x, self.y, self.yaw = self.x + dx, self.y + dy, self.yaw + self.v[2] * h
            ox, oy = shared.rotate(self.v[0] * h, self.v[1] * h, self.odom[2])
            self.odom = [self.odom[0] + ox, self.odom[1] + oy, self.odom[2] + self.v[2] * h * self.scale]
            self.now += h
            self.history.append((self.now, self.x, self.y, self.yaw))
            if len(self.history) > 400:
                del self.history[:100]
        self.publish()

    def moved(self):
        x, y, yaw = bd.relative(self.start, (self.x, self.y, self.yaw))
        return x, y, math.degrees(yaw)

    def run(self, vx=0.0, vy=0.0, vyaw=0.0, duration=1.0, lin=0.5, ang=30.0, lin_delay=0.0, ang_delay=0.0,
            blocked=lambda waking=False: None, stop=None):
        loop = bd.OpenLoop(self.feedback, self.send, blocked, stop or threading.Event(), vx, vy, vyaw,
                           duration, lin, ang, lin_delay, ang_delay, clock=lambda: self.now, sleep=self.sleep)
        return loop.run(self.now + 1000)


# ── nominal endpoint ────────────────────────────────────────────────────
def test_nominal_endpoint_of_straight_moves_is_speed_times_duration():
    assert bd.nominal_endpoint(0.5, 0, 0, 2) == (1.0, 0.0, 0.0)
    assert bd.nominal_endpoint(0, -0.25, 0, 2) == (0.0, -0.5, 0.0)


def test_nominal_endpoint_of_an_arc_follows_the_constant_twist():
    # A quarter circle of radius 1 m turning left ends 1 m ahead and 1 m to the left.
    x, y, yaw = bd.nominal_endpoint(math.pi / 2, 0, math.pi / 2, 1)
    assert (x, y, yaw) == pytest.approx((1.0, 1.0, math.pi / 2))


# ── endpoint accuracy ───────────────────────────────────────────────────
@pytest.mark.parametrize("vx,vy,duration", [(0.2, 0, 5), (0.5, 0, 2), (-0.5, 0, 2), (0, 0.3, 5 / 3), (1.0, 0, 2)])
def test_straight_moves_stop_at_the_nominal_endpoint_with_a_calibrated_deceleration(vx, vy, duration):
    # This chassis coasts v * lag: its effective deceleration at speed v is v / (2 * lag).
    lag = 0.3
    status, result = Sim(lag_s=lag).run(vx=vx, vy=vy, duration=duration, lin=abs(vx or vy) / (2 * lag))
    sim_target = (vx * duration, vy * duration)
    assert status == "completed" and result["stop_reason"] == "target_reached", result
    assert result["pose_source"] == "localization" and result["settled"]
    assert math.hypot(result["moved"]["forward_m"] - sim_target[0], result["moved"]["left_m"] - sim_target[1]) < 0.03


# Robot-like chassis: ramps up slowly, brakes harder, answers the command late, and localization
# arrives late (stamped when taken).
ROBOT = dict(accel=(0.4, math.radians(60)), decel=(0.6, math.radians(150)), delay_s=0.25, loc_latency_s=0.15,
             odom_yaw_scale=0.9, yaw=0.3)


def test_a_wrong_coast_model_is_learned_from_the_measured_coast():
    """On the robot 1 m/s for 1 s travelled 1.17 m with the old prediction."""
    sim = Sim(**ROBOT)
    status, first = sim.run(vx=1.0, duration=1, lin=2.0, lin_delay=0.0)  # predicts far too little coast
    assert status == "completed" and first["moved"]["forward_m"] > 1.1  # overshoots
    sample = first["coast_sample"]
    assert sample["axis"] == "linear" and sample["decel_from"] == "trace"
    assert sample["decel"] == pytest.approx(0.6, rel=0.1) and sample["delay_s"] == pytest.approx(0.25, abs=0.05)
    for vx, duration in ((1.0, 1), (-1.0, 1), (0.5, 2), (0.2, 5)):
        sim = Sim(**ROBOT)
        _, again = sim.run(vx=vx, duration=duration, lin=sample["decel"], lin_delay=sample["delay_s"])
        assert abs(sim.moved()[0] - vx * duration) < 0.02, (vx, again)


def test_fast_short_turns_are_accurate_once_calibrated():
    """On the robot 90°/s for 1 s ended 79-95° and 180°/s 174-186° with the old prediction."""
    sim = Sim(**ROBOT)
    _, first = sim.run(vyaw=90, duration=1, ang=150.0, ang_delay=0.3)
    sample = first["coast_sample"]
    assert sample["axis"] == "angular" and sample["decel"] == pytest.approx(150, rel=0.1)
    for vyaw, duration in ((90, 1), (-90, 1), (180, 1), (30, 3), (10, 9)):
        sim = Sim(**ROBOT)
        _, result = sim.run(vyaw=vyaw, duration=duration, ang=sample["decel"], ang_delay=sample["delay_s"])
        assert result["pose_source"] == "localization", result
        assert abs(sim.moved()[2] - vyaw * duration) < 3, (vyaw, result)


def test_late_localization_is_joined_to_odometry_by_stamp():
    sim = Sim(**ROBOT)
    _, result = sim.run(vx=1.0, duration=1, lin=0.6, lin_delay=0.25)
    assert result["speed_source"] == "odometry" and result["alignment"] == "stamp"
    assert result["localization_lag_s"] == pytest.approx(0.15, abs=0.03)
    assert abs(sim.moved()[0] - 1.0) < 0.02


def test_odometry_is_scaled_to_localization_on_turns():
    sim = Sim(**ROBOT)
    _, result = sim.run(vyaw=30, duration=3, ang=150.0, ang_delay=0.25)
    assert result["odometry_scale"] == pytest.approx(1 / 0.9, rel=0.02)


def test_fast_moves_widen_the_pose_jump_limit_only_for_themselves():
    sim = Sim(**ROBOT)
    sim.run(vyaw=180, duration=1, ang=150.0, ang_delay=0.25)
    assert sim.feedback.jump_rad > math.radians(60)
    assert shared.Feedback().jump_rad == shared.JUMP_RAD and shared.Feedback().jump_m == shared.JUMP_M


def test_odometry_speed_and_acceleration_come_from_a_quadratic_fit():
    feedback = shared.Feedback(clock=lambda: now)
    track = bd.OdometryTrack(feedback, lambda d: d[0])
    for i in range(13):
        now = i * 0.025
        feedback.on_odom(SimpleNamespace(x=0.2 * now + 0.5 * 0.4 * now * now, y=0.0, theta=0.0, timestamp_ns=i + 1))
        track.update()
    speed, accel = track.speed()
    assert speed == pytest.approx(0.2 + 0.4 * 0.3, abs=1e-6) and accel == pytest.approx(0.4, abs=1e-6)


def test_coast_distance_covers_delay_ramp_and_braking():
    assert bd.coast_distance(1.0, 0.0, 0.5) == pytest.approx(1.0)
    assert bd.coast_distance(1.0, 0.2, 0.5) == pytest.approx(0.2 + 1.0)
    # Still accelerating at 0.5 m/s²: 0.6 m/s after the delay, capped by the command.
    assert bd.coast_distance(0.5, 0.2, 1.0, (0.5, 2.0)) == pytest.approx(0.2 * 1.1 / 2 + 0.36 / 2)
    assert bd.coast_distance(0.5, 0.2, 1.0, (0.5, 0.55)) == pytest.approx(0.2 * 1.05 / 2 + 0.55 ** 2 / 2)
    assert bd.coast_distance(0.0, 0.2, 1.0) == 0.0


def test_turns_use_localization_where_odometry_under_reads_rotation():
    """On the robot odometry reported 91° for a turn measured near 100° (it under-reads ~11 %)."""
    sim = Sim(lag_s=0.15, odom_yaw_scale=0.89)
    status, result = sim.run(vyaw=10, duration=9, ang=10 / (2 * 0.15))
    assert status == "completed" and result["pose_source"] == "localization" and result["progress_axis"] == "angular"
    assert abs(sim.moved()[2] - 90) < 3


def test_without_localization_odometry_is_the_fallback():
    sim = Sim(lag_s=0.15, localization=False)
    status, result = sim.run(vyaw=-30, duration=3, ang=30 / (2 * 0.15))
    assert status == "completed" and result["pose_source"] == "odometry"
    assert abs(sim.moved()[2] + 90) < 3


def test_combined_twist_ends_on_the_arc_endpoint():
    sim = Sim(lag_s=0.15)
    status, result = sim.run(vx=0.3, vyaw=30, duration=3, ang=30 / (2 * 0.15))
    target = bd.nominal_endpoint(0.3, 0, math.radians(30), 3)
    x, y, yaw = sim.moved()
    assert status == "completed" and result["progress_axis"] == "angular"
    assert abs(yaw - 90) < 3 and math.hypot(x - target[0], y - target[1]) < 0.06


def test_localization_dropout_continues_on_odometry_without_learning():
    sim = Sim(lag_s=0.3)
    sim.loc_off_at = 1.0
    status, result = sim.run(vx=0.5, duration=2, lin=0.5 / 0.6)
    assert status == "completed" and result["pose_source"] == "localization+odometry"
    assert abs(sim.moved()[0] - 1.0) < 0.03
    assert "decel_sample" not in result


def test_no_feedback_falls_back_to_time_only():
    sim = Sim()
    loop = bd.OpenLoop(shared.Feedback(clock=lambda: sim.now), sim.send, lambda waking=False: None,
                       threading.Event(), 0.2, 0, 0, 1.0, 0.5, 30, clock=lambda: sim.now, sleep=sim.sleep)
    status, result = loop.run(1000)
    assert status == "completed" and result["stop_reason"] == "time_only"
    streamed = [t for t, vx, _, _ in sim.sent if vx]
    assert streamed[-1] - streamed[0] == pytest.approx(1.0, abs=0.05)
    assert result["extension_s"] == 0


def test_the_duration_starts_when_the_waking_base_moves():
    sim = Sim(lag_s=0.15, wake_s=2.2)
    status, result = sim.run(vx=0.2, duration=5, lin=0.2 / 0.3)
    assert status == "completed" and result["stop_reason"] == "target_reached"
    assert 2.2 <= result["start_delay_s"] < 2.6
    assert abs(sim.moved()[0] - 1.0) < 0.03


def test_a_short_fast_move_gets_enough_extension_to_cover_acceleration():
    # 1 m/s for 1 s on a base that ramps at 0.4 m/s² (1.25 s for the first metre): the old
    # min(25 %, 1 s) extension stopped it short.
    sim = Sim(accel=0.4)
    status, result = sim.run(vx=1.0, duration=1, lin=0.4)
    assert status == "completed" and result["stop_reason"] == "target_reached"
    assert result["extension_limit_s"] == pytest.approx(min(5.0, 1.0 + 1.0 / 0.4))
    assert abs(sim.moved()[0] - 1.0) < 0.03


def test_a_slower_base_stops_at_the_extended_time_limit():
    sim = Sim(lag_s=0.15, cap=0.3)
    status, result = sim.run(vx=1.0, duration=2, lin=1.0)
    assert status == "completed" and result["stop_reason"] == "time_limit"
    assert result["extension_s"] == pytest.approx(result["extension_limit_s"], abs=0.05)
    assert sim.moved()[0] < 2.0


def test_stop_cancels_and_a_chassis_exception_errors():
    stop = threading.Event()
    sim = Sim()
    original = sim.sleep

    def sleep(dt):
        original(dt)
        if sim.now > 1.0:
            stop.set()
    sim.sleep = sleep
    status, result = sim.run(vx=0.3, duration=5, stop=stop)
    assert (status, result["stop_reason"]) == ("cancelled", "cancelled")
    assert "decel_sample" not in result

    sim = Sim()
    status, result = sim.run(vx=0.3, duration=5,
                             blocked=lambda waking=False: None if sim.now < 1.0 else "chassis_exception level=1")
    assert (status, result["stop_reason"]) == ("error", "chassis_exception level=1")


def test_wake_codes_are_tolerated_only_while_the_base_wakes():
    sim = Sim(wake_s=1.5)
    calls = []

    def blocked(waking=False):
        calls.append((sim.now, waking))
        return None
    sim.run(vx=0.2, duration=1, blocked=blocked)
    assert all(waking for t, waking in calls if t < shared.WAKE_S)
    assert not any(waking for t, waking in calls if t > shared.WAKE_MAX_S)


# ── card ────────────────────────────────────────────────────────────────
class FakeProc:
    def __init__(self, reply, result_fd):
        self.reply, self.returncode, self.fd = reply, None, os.dup(result_fd)
        self.done = threading.Event()
        self.lock = threading.Lock()

    def poll(self):
        return self.returncode

    def terminate(self):
        self.reply = json.dumps({"status": "cancelled", "result": {"stop_reason": "cancelled",
                                                                   "stop_confirmed": True}})
        self.done.set()

    def kill(self):
        self.done.set()

    def wait(self, timeout=None):
        if not self.done.wait(timeout):
            raise subprocess.TimeoutExpired("worker", timeout)
        with self.lock:
            if self.returncode is None:
                os.write(self.fd, self.reply.encode())
                os.close(self.fd)
                self.returncode = 0
        return self.returncode


def completed(sample=None):
    result = {"stop_reason": "target_reached", "stop_confirmed": True}
    if sample:
        result["coast_sample"] = sample
    return json.dumps({"status": "completed", "result": result})


def card(config=ENABLED, replies=()):
    calls, procs, notified = [], [], []
    replies = list(replies)

    def popen(argv, **kwargs):
        assert kwargs["pass_fds"] == (int(argv[14]),)
        calls.append(argv)
        procs.append(FakeProc(replies.pop(0) if replies else completed(), int(argv[14])))
        return procs[-1]

    move = HeliosChassisMove(dict(config), popen=popen, notify=lambda *a: notified.append(a))
    dispatch = move.dispatch

    def call(action, args):
        reply = dispatch(action, args)
        if isinstance(reply, dict) and reply.get("action_id"):
            move.response_sent(reply["action_id"])
        return reply
    move.dispatch = call
    return move, calls, procs, notified


def wait_for(predicate):
    for _ in range(300):
        if predicate():
            return True
        threading.Event().wait(0.01)
    return False


def test_schema():
    schema = HeliosChassisMove(ENABLED).get_tools()[0]["inputSchema"]
    assert schema["x-resource"] == "base"
    assert schema["x-completion"]["actions"] == ["move", "stop_move"]
    assert schema["x-completion"]["timeout"] == 3600
    assert schema["x-hooks"]["on_interrupt_all"] == {"action": "stop_move"}
    assert schema["x-action-params"]["move"]["params"] == ["vx", "vy", "vyaw", "duration_s"]
    assert schema["properties"]["duration_s"]["maximum"] == MOVE_MAX_DURATION_S
    hidden = HeliosChassisMove({"chassis_motion_enabled": True}).get_tools()[0]["inputSchema"]
    assert "vy" not in hidden["properties"] and hidden["x-action-params"]["move"]["params"] == ["vx", "vyaw", "duration_s"]


def test_move_is_off_unless_enabled(monkeypatch):
    monkeypatch.delenv("HELIOS_CHASSIS_MOTION_ENABLED", raising=False)
    with pytest.raises(RuntimeError, match="disabled"):
        HeliosChassisMove({}).dispatch("move", {"vx": 0.1, "duration_s": 1})
    monkeypatch.setenv("HELIOS_CHASSIS_MOTION_ENABLED", "")
    with pytest.raises(RuntimeError, match="disabled"):
        HeliosChassisMove({}).dispatch("move", {"vx": 0.1, "duration_s": 1})
    monkeypatch.setenv("HELIOS_CHASSIS_MOTION_ENABLED", "0")
    with pytest.raises(RuntimeError, match="disabled"):
        HeliosChassisMove({"chassis_motion_enabled": True}).dispatch("move", {"vx": 0.1, "duration_s": 1})


@pytest.mark.parametrize("args", [{"vx": 0.1}, {"vx": 0.1, "duration_s": 0.01}, {"vx": 3.5, "duration_s": 1},
                                  {"vyaw": 200, "duration_s": 1}, {"duration_s": 1},
                                  {"vx": float("nan"), "duration_s": 1}, {"vx": True, "duration_s": 1}])
def test_rejects_invalid_moves(args):
    with pytest.raises(ValueError):
        HeliosChassisMove(ENABLED).dispatch("move", args)


def test_lateral_needs_its_own_opt_in(monkeypatch):
    monkeypatch.delenv("HELIOS_CHASSIS_ALLOW_LATERAL", raising=False)
    with pytest.raises(ValueError, match="lateral"):
        HeliosChassisMove({"chassis_motion_enabled": True}).dispatch("move", {"vy": 0.1, "duration_s": 1})


@pytest.mark.parametrize("key,value", [("chassis_max_linear_m_s", 4), ("chassis_max_angular_deg_s", 0),
                                       ("chassis_linear_decel_m_s2", -1), ("chassis_angular_decel_deg_s2", "x"),
                                       ("chassis_linear_delay_s", -0.1), ("chassis_angular_delay_s", 2),
                                       ("chassis_linear_delay_s", True)])
def test_rejects_invalid_configuration(key, value):
    with pytest.raises(ValueError):
        HeliosChassisMove({key: value})


def test_move_runs_the_worker_with_the_current_deceleration_and_completes():
    move, calls, procs, notified = card()
    reply = move.dispatch("move", {"vx": 0.5, "vyaw": 10, "duration_s": 2})
    assert reply["state"] == "running" and reply["expected_duration_s"] == pytest.approx(2 + 45 + 10)
    argv = calls[0]
    assert argv[2].endswith("base_drive_worker.py") and argv[5:13] == ["0.5", "0.0", "10.0", "2.0", "0.8", "150.0", "0.4", "0.3"]
    assert move.dispatch("move", {"vx": 0.1, "duration_s": 1}).get("error")  # one move at a time
    procs[0].done.set()
    assert wait_for(lambda: notified)
    assert notified[0][:2] == (reply["action_id"], "completed")
    assert move.dispatch("info", {})["last_move"]["vx"] == 0.5


def test_completed_moves_refine_the_coast_model_per_axis():
    move, calls, procs, notified = card(replies=[
        completed({"axis": "linear", "decel": 0.9, "delay_s": 0.2}),  # first sample replaces the guess
        completed({"axis": "angular", "decel": 1000, "delay_s": 5}),  # bounded to 360°/s², 1.5 s
        json.dumps({"status": "error", "result": {"stop_reason": "chassis_exception", "stop_confirmed": True,
                                                  "coast_sample": {"axis": "linear", "decel": 5, "delay_s": 0}}}),
        completed({"axis": "linear", "decel": 0.5, "delay_s": 0.4}),  # then averaged
        completed({"axis": "linear", "decel": True, "delay_s": 0.4}),  # malformed: ignored
    ])
    for i in range(5):
        move.dispatch("move", {"vx": 0.5, "duration_s": 2})
        procs[i].done.set()
        assert wait_for(lambda: len(notified) == i + 1)
    decel = move.dispatch("info", {})["deceleration"]
    assert decel["linear_m_s2"] == pytest.approx(0.7) and decel["linear_delay_s"] == pytest.approx(0.3)
    assert decel["angular_deg_s2"] == pytest.approx(360) and decel["angular_delay_s"] == pytest.approx(1.5)
    assert decel["default_linear_m_s2"] == 0.8 and decel["default_angular_delay_s"] == 0.3
    assert decel["samples"] == {"linear": 2, "angular": 1}  # the failed move taught nothing
    move.dispatch("move", {"vx": 0.5, "duration_s": 2})
    assert calls[-1][9:13] == ["0.7", "360.0", "0.3", "1.5"]


def test_learning_can_be_turned_off():
    move, calls, procs, notified = card(config={**ENABLED, "chassis_decel_learning": False},
                                        replies=[completed({"axis": "linear", "value": 0.9})])
    move.dispatch("move", {"vx": 0.5, "duration_s": 2})
    procs[0].done.set()
    assert wait_for(lambda: notified)
    assert move.dispatch("info", {})["deceleration"]["linear_m_s2"] == 0.8


def test_stop_move_confirms_through_the_worker():
    move, calls, procs, notified = card()
    move.dispatch("move", {"vx": 0.5, "duration_s": 20})
    reply = move.dispatch("stop_move", {})
    assert reply["state"] == "stopping"
    assert wait_for(lambda: any(n[0] == reply["action_id"] for n in notified))
    assert next(n for n in notified if n[0] == reply["action_id"])[1] == "completed"
    assert not move.busy()


def test_only_one_card_drives_the_base():
    drive, calls, procs, _ = card()
    relative = HeliosRelativeMove({}, popen=lambda argv, **kw: FakeProc(completed(), int(argv[11])),
                                  notify=lambda *a: None)
    HeliosRelativeMove.share_base(relative, drive)
    drive.dispatch("move", {"vx": 0.5, "duration_s": 2})
    assert "another card" in relative.dispatch("move", {"x_m": 0.5})["error"]
    procs[0].done.set()
    assert wait_for(lambda: not drive.busy())
    reply = relative.dispatch("move", {"x_m": 0.5})
    assert reply["state"] == "running"
    assert "another card" in drive.dispatch("move", {"vx": 0.5, "duration_s": 2})["error"]
    relative._proc.done.set()


def test_unknown_actions_take_the_unsupported_path():
    assert HeliosChassisMove(ENABLED).dispatch("dance", {}) is None


# ── worker process ──────────────────────────────────────────────────────
FAKE_SDK = {
    "fakebase.py": """
        import threading, time
        command = [0.0, 0.0, 0.0]
        pose = [0.0, 0.0, 0.0]
        lock = threading.Lock()
        def run():
            while True:
                time.sleep(0.01)
                with lock:
                    pose[0] += command[0] * 0.01
    """,
    "py_client_common.py": """
        import os
        class ClientConfig: pass
        def init_client(conf):
            os.write(1, b"[vendor] connecting")
            return True
    """,
    "exception.py": """
        import threading, types
        def has_exception_dev(): return True
        def exception_state(cb):
            threading.Timer(0.02, cb, args=(types.SimpleNamespace(robot_exception=0, exceptions=[]),)).start()
    """,
    "odometry.py": """
        def has_odom_dev(): return False
    """,
    "localization.py": """
        import threading, time, types, fakebase
        def has_location_dev(): return True
        def loc_state(cb):
            threading.Thread(target=fakebase.run, daemon=True).start()
            def run():
                stamp = 0
                while True:
                    stamp += 1
                    with fakebase.lock:
                        x = fakebase.pose[0]
                    cb(types.SimpleNamespace(x=x, y=0.0, theta=0.0, timestamp_ns=stamp, status=0, confidence=1.0))
                    time.sleep(0.02)
            threading.Thread(target=run, daemon=True).start()
    """,
    "nav.py": """
        import fakebase
        class Vector3: pass
        class Twist: pass
        def has_nav_dev(): return True
        def set_third_speed_ctrl(): return True
        def close_third_speed_ctrl(): return True
        def send_third_expected_speed(t):
            with fakebase.lock:
                fakebase.command[0] = t.linear.x
            return True
    """,
}


def test_worker_process_reaches_the_endpoint_and_reports_on_the_pipe(tmp_path):
    lib = tmp_path / "lib"
    lib.mkdir()
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    read_fd, write_fd = os.pipe()
    env = {**os.environ, "PYTHONPATH": os.pathsep.join((str(lib), str(DRIVER.parents[1])))}
    proc = subprocess.run(
        [sys.executable, "-P", str(DRIVER / "base_drive_worker.py"), "127.0.0.1", "9003",
         "0.2", "0", "0", "1", "100", "30", "0", "0", "30", str(write_fd)],
        env=env, pass_fds=(write_fd,), capture_output=True, timeout=30)
    os.close(write_fd)
    with os.fdopen(read_fd) as results:
        reply = json.loads(results.read())
    assert proc.returncode == 0, proc.stderr
    result = reply["result"]
    assert reply["status"] == "completed" and result["stop_reason"] == "target_reached", result
    assert result["stop_confirmed"] is True and result["pose_source"] == "localization"
    assert abs(result["moved"]["forward_m"] - 0.2) < 0.02
    assert b"[base_drive pid=" in proc.stdout and b'{"status"' not in proc.stdout
