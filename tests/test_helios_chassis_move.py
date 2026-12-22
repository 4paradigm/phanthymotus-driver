"""base_drive: calibrated open-loop timed movement (chassis_move.py, base_drive_worker.py)."""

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
from rokae.helios.chassis_move import CALIBRATION, MOVE_MAX_DURATION_S, HeliosChassisMove
from rokae.helios.relative_move import HeliosRelativeMove

DRIVER = Path(__file__).resolve().parents[1] / "rokae/helios"
ENABLED = {"chassis_motion_enabled": True, "chassis_allow_lateral": True}


class Sim:
    """Chassis that wakes after wake_s, ramps at accel, follows every command change lag_s late and
    brakes at decel, all per direction as in CALIBRATION. The wheels steer first: with wiggle the
    waking base turns 2 degrees. Odometry (40 Hz) may under-read turns; localization (10 Hz) is true."""

    def __init__(self, calibration=CALIBRATION, wake_s=0.0, wiggle=False, odom_yaw_scale=1.0,
                 localization=True, odometry=True):
        self.now = 0.0
        self.x, self.y, self.yaw = 1.0, -2.0, 0.4
        self.odom = [0.0, 0.0, 0.0]
        self.v = [0.0, 0.0, 0.0]
        self.calibration, self.wake_s, self.wiggle = calibration, wake_s, wiggle
        self.scale, self.localization, self.odometry = odom_yaw_scale, localization, odometry
        self.first_command = None
        self.feedback = shared.Feedback(clock=lambda: self.now)
        self.next_loc = self.next_odom = 0.0
        self.start = (self.x, self.y, self.yaw)
        self.sent = []
        self.publish()

    def publish(self):
        stamp = round(self.now * 1e9) + 1
        if self.odometry and self.now >= self.next_odom - 1e-9:
            self.next_odom = self.now + 0.025
            self.feedback.on_odom(SimpleNamespace(x=self.odom[0], y=self.odom[1],
                                                  theta=math.remainder(self.odom[2], math.tau), timestamp_ns=stamp))
        if self.localization and self.now >= self.next_loc - 1e-9:
            self.next_loc = self.now + 0.1
            self.feedback.on_loc(SimpleNamespace(x=self.x, y=self.y, theta=math.remainder(self.yaw, math.tau),
                                                 timestamp_ns=stamp, status=0, confidence=1.0))

    def send(self, vx, vy, wz):
        if self.first_command is None and any((vx, vy, wz)):
            self.first_command = self.now
        self.sent.append((self.now, vx, vy, wz))
        return True

    def sleep(self, dt):
        steps = max(1, math.ceil(dt / 0.002))
        h = dt / steps
        for _ in range(steps):
            awake = self.now - self.first_command - self.wake_s if self.first_command is not None else -1.0
            new = []
            for i, names in enumerate((("forward", "backward"), ("left", "right"), ("turn_left", "turn_right"))):
                unit = math.radians(1) if i == 2 else 1.0
                late = self.calibration[names[0]]["lag_s"]
                command = 0.0
                if awake >= 0:
                    command = next((c[1 + i] for c in reversed(self.sent) if c[0] <= self.now - late + 1e-9), 0.0)
                c = self.calibration[names[command < 0 or command == 0 and self.v[i] < 0]]
                command *= c["scale"]
                rate = c["accel"] if abs(command) > abs(self.v[i]) else c["decel"]
                new.append(self.v[i] + max(-rate * unit * h, min(rate * unit * h, command - self.v[i])))
            self.v = new
            turn = self.v[2]
            if self.wiggle and self.first_command is not None and 0.2 <= self.now - self.first_command < 0.7:
                turn += math.radians(4)
            dx, dy = shared.rotate(self.v[0] * h, self.v[1] * h, self.yaw)
            self.x, self.y, self.yaw = self.x + dx, self.y + dy, self.yaw + turn * h
            ox, oy = shared.rotate(self.v[0] * h, self.v[1] * h, self.odom[2])
            self.odom = [self.odom[0] + ox, self.odom[1] + oy, self.odom[2] + turn * h * self.scale]
            self.now += h
        self.publish()

    def moved(self):
        x, y, yaw = bd.relative(self.start, (self.x, self.y, self.yaw))
        return x, y, math.degrees(yaw)

    def run(self, vx=0.0, vy=0.0, vyaw=0.0, duration=1.0, calibration=CALIBRATION,
            blocked=lambda waking=False: None, stop=None):
        loop = bd.OpenLoop(self.feedback, self.send, blocked, stop or threading.Event(), vx, vy, vyaw,
                           duration, calibration, clock=lambda: self.now, sleep=self.sleep)
        return loop.run(self.now + 1000)


# ── nominal endpoint ────────────────────────────────────────────────────
def test_nominal_endpoint_of_straight_moves_is_speed_times_duration():
    assert bd.nominal_endpoint(0.5, 0, 0, 2) == (1.0, 0.0, 0.0)
    assert bd.nominal_endpoint(0, -0.25, 0, 2) == (0.0, -0.5, 0.0)


def test_nominal_endpoint_of_an_arc_follows_the_constant_twist():
    # A quarter circle of radius 1 m turning left ends 1 m ahead and 1 m to the left.
    x, y, yaw = bd.nominal_endpoint(math.pi / 2, 0, math.pi / 2, 1)
    assert (x, y, yaw) == pytest.approx((1.0, 1.0, math.pi / 2))


# ── command time ────────────────────────────────────────────────────────
def travelled(command_s, speed, accel, decel, lag):
    """Distance of a base that ramps for command_s + lag and then brakes, integrated numerically."""
    v = x = t = 0.0
    while t < command_s + lag:
        v, t = min(speed, v + accel * 1e-4), t + 1e-4
        x += v * 1e-4
    return x + v * v / (2 * decel)


@pytest.mark.parametrize("travel,speed", [(1.0, 1.0), (3.0, 1.0), (1.0, 0.2), (0.2, 0.5), (30, 3)])
def test_command_time_covers_the_travel_with_and_without_reaching_the_speed(travel, speed):
    command_s, peak = bd.command_time(travel, speed, 0.34, 1.35, 0.18)
    assert travelled(command_s, speed, 0.34, 1.35, 0.18) == pytest.approx(travel, rel=0.002)
    assert peak <= speed


def test_command_time_is_the_duration_for_an_ideal_base():
    assert bd.command_time(2.0, 0.5, 1e6, 1e6, 0.0)[0] == pytest.approx(4.0, abs=1e-3)


def test_command_time_reproduces_the_field_moves_the_defaults_were_fitted_to():
    # (command time from the first motion, commanded speed, travel measured by localization). The
    # two forward runs of 2026-12-21 differ by 16 cm at the same command time.
    for seconds, speed, travel, direction in (
            (1.988, 1.0, 1.434, "forward"), (1.988, 1.0, 1.269, "forward"), (1.894, 1.0, 1.131, "left"),
            (1.37, 90, 126.1, "turn_left"), (36.0, 10, 390, "turn_left")):
        c = CALIBRATION[direction]
        predicted = travelled(seconds, speed * c["scale"], c["accel"], c["decel"], c["lag_s"])
        assert predicted == pytest.approx(travel, rel=0.07)


@pytest.mark.parametrize("twist,direction", [
    ((0.5, 0, 0), "forward"), ((-0.5, 0, 0), "backward"), ((0, 0.5, 0), "left"), ((0, -0.5, 0), "right"),
    ((0, 0, 30), "turn_left"), ((0, 0, -30), "turn_right"), ((0.3, 0, 30), "turn_left"), ((0.3, -0.5, 1), "right")])
def test_each_direction_uses_its_own_calibration(twist, direction):
    calibration = {name: dict(values) for name, values in CALIBRATION.items()}
    before = bd.plan(*twist, 3, calibration)
    calibration[direction]["lag_s"] = 0.0
    after = bd.plan(*twist, 3, calibration)
    assert before.direction == direction
    assert after.command_s - before.command_s == pytest.approx(CALIBRATION[direction]["lag_s"])


# ── the move ────────────────────────────────────────────────────────────
MOVES = [dict(vx=1.0, duration=1), dict(vx=-1.0, duration=1), dict(vy=1.0, duration=1), dict(vy=-0.5, duration=2),
         dict(vx=0.2, duration=5), dict(vx=3.0, duration=4), dict(vyaw=10, duration=9), dict(vyaw=-30, duration=3),
         dict(vyaw=90, duration=1), dict(vyaw=-180, duration=1)]


@pytest.mark.parametrize("move", MOVES, ids=str)
def test_a_calibrated_base_covers_speed_times_duration(move):
    sim = Sim(wake_s=2.2, wiggle=True, odom_yaw_scale=0.89)
    status, result = sim.run(**move)
    x, y, yaw = sim.moved()
    wiggle = 2.0  # degrees turned by the steering wheels before the move
    assert (status, result["stop_reason"], result["start_reason"]) == ("completed", "time_elapsed", "moving")
    assert 1.9 < result["start_delay_s"] < 2.6 and result["settled"]
    assert abs(yaw - wiggle - move.get("vyaw", 0) * move["duration"]) < 2.5
    if not move.get("vyaw"):
        assert math.hypot(x, y) == pytest.approx(
            abs(move.get("vx", 0) + move.get("vy", 0)) * move["duration"], abs=0.03)
    # The result reports what localization measured, also where odometry reads turns short.
    assert result["pose_source"] == "localization"
    assert result["moved"]["yaw_deg"] == pytest.approx(yaw, abs=0.05)
    assert result["error"]["forward_m"] == pytest.approx(x - result["target"]["forward_m"], abs=2e-3)


def test_feedback_does_not_end_the_move():
    # A base 20 % faster than calibrated overshoots by the same share: the time is fixed up front.
    fast = {name: {**values, "scale": values["scale"] * 1.2} for name, values in CALIBRATION.items()}
    sim = Sim(calibration=fast)
    status, result = sim.run(vx=0.2, duration=10)
    assert status == "completed"
    assert result["applied_duration_s"] == pytest.approx(bd.plan(0.2, 0, 0, 10, CALIBRATION).command_s, abs=1e-3)
    assert result["error"]["forward_m"] == pytest.approx(0.4, abs=0.03)
    assert result["peak_speed"] == pytest.approx(0.24, abs=0.005)  # the scale to enter: 0.24 / 0.2
    assert Sim(calibration=fast).run(vx=0.2, duration=10, calibration=fast)[1]["error"]["forward_m"] \
        == pytest.approx(0, abs=0.02)


def with_error(direction, points):
    return {**CALIBRATION, direction: {**CALIBRATION[direction], "error": points}}


@pytest.mark.parametrize("move,direction,axis,speed", [
    (dict(vx=1.0, duration=1), "forward", "forward_m", 1.0),
    (dict(vy=-0.5, duration=2), "right", "left_m", 0.5),
    (dict(vyaw=90, duration=1), "turn_left", "yaw_deg", 90)], ids=str)
@pytest.mark.parametrize("change", [{"accel": 0.85}, {"accel": 1.15}, {"lag_s": 1.5}])
def test_entering_the_measured_error_compensates_it(move, direction, axis, speed, change):
    # The real base differs from the model: measure once, enter the error, repeat the move.
    base = {name: {**values, **{k: values[k] * f for k, f in change.items()}}
            for name, values in CALIBRATION.items()}
    sign = -1 if direction in ("right", "turn_right", "backward") else 1
    before = sign * Sim(calibration=base).run(**move)[1]["error"][axis]
    after = sign * Sim(calibration=base).run(**move, calibration=with_error(direction, [[speed, before]]))[1]["error"][axis]
    assert abs(before) > (3 if axis == "yaw_deg" else 0.03)
    assert abs(after) < 0.2 * abs(before)


def test_measured_errors_are_interpolated_over_speed_and_bounded():
    points = [[0.5, 0.02], [1.0, 0.1]]
    assert [bd.measured_error(points, v) for v in (0.25, 0.5, 0.75, 1.0, 2.0)] == pytest.approx(
        [0.01, 0.02, 0.06, 0.1, 0.1])
    assert bd.measured_error([], 1.0) == 0
    # An error larger than a short move never turns into a zero or negative command time.
    short = bd.plan(1.0, 0, 0, 0.1, with_error("forward", points))
    assert short.command_s == pytest.approx(bd.plan(1.0, 0, 0, 0.05, CALIBRATION).command_s)


def test_the_applied_time_is_published_to_the_loop_accuracy():
    sim = Sim(wake_s=1.0)
    _, result = sim.run(vx=0.5, duration=2)
    moving = [t for t, *twist in sim.sent if any(twist)]
    zero = next(t for t, *twist in sim.sent if not any(twist))
    assert zero - moving[0] == pytest.approx(result["published_duration_s"], abs=1e-3)
    assert result["published_duration_s"] == pytest.approx(
        result["start_delay_s"] + result["applied_duration_s"], abs=0.01)


def test_the_trace_keeps_the_progress_of_both_sources_for_calibration():
    sim = Sim(wake_s=1.0, odom_yaw_scale=0.89)
    loop = bd.OpenLoop(sim.feedback, sim.send, lambda waking=False: None, threading.Event(), 0, 0, 30, 3,
                       CALIBRATION, clock=lambda: sim.now, sleep=sim.sleep)
    _, result = loop.run(1000)
    lines = {line.split()[1]: [tuple(map(float, p.split(":"))) for p in line.split()[2:]]
             for line in loop.trace_lines()}
    assert set(lines) == {"localization", "odometry"}
    for source, scale in (("localization", 1), ("odometry", 0.89)):
        times, progress = zip(*lines[source])
        assert list(times) == sorted(times) and progress[0] == pytest.approx(0, abs=0.01)
        assert times[-1] > result["published_duration_s"]  # the coast is in the trace
        assert progress[-1] == pytest.approx(sim.moved()[2] * scale, abs=0.5)
        assert min(b - a for a, b in zip(times, times[1:])) >= bd.TRACE_PERIOD_S - 0.011


def test_the_trace_of_a_long_move_is_bounded():
    sim = Sim()
    loop = bd.OpenLoop(sim.feedback, sim.send, lambda waking=False: None, threading.Event(), 0.2, 0, 0, 60,
                       CALIBRATION, clock=lambda: sim.now, sleep=sim.sleep)
    loop.run(1000)
    head, tail = loop.trace["odometry"]
    assert (len(head), len(tail)) == (bd.TRACE_SAMPLES, bd.TRACE_SAMPLES)
    assert head[0][0] < 0.1 and tail[-1][0] > 59


def test_steering_while_waking_does_not_start_the_clock():
    # On the robot the wheels turned the body past 1.5 degrees up to 2 s before a turn began.
    steady = Sim(wake_s=2.2)
    steady.run(vyaw=90, duration=1)
    shaken = Sim(wake_s=2.2, wiggle=True)
    result = shaken.run(vyaw=90, duration=1)[1]
    assert result["start_delay_s"] > 2.0
    assert shaken.moved()[2] - 2.0 == pytest.approx(steady.moved()[2], abs=1.0)


def test_localization_alone_can_start_the_clock():
    sim = Sim(wake_s=2.2, odometry=False)
    status, result = sim.run(vx=0.5, duration=4)
    assert (status, result["start_reason"], result["pose_source"]) == ("completed", "moving", "localization")
    assert abs(sim.moved()[0] - 2.0) < 0.08


def test_losing_all_feedback_still_zeroes_on_schedule():
    sim = Sim(wake_s=0.5)
    original = sim.sleep

    def sleep(dt):
        if sim.now > 2.0:
            sim.localization = sim.odometry = False
        original(dt)
    sim.sleep = sleep
    status, result = sim.run(vx=0.2, duration=5)
    assert (status, result["stop_reason"], result["settled"]) == ("completed", "time_elapsed", False)
    sim.sleep(1.0)  # the base coasts out unseen
    assert abs(sim.moved()[0] - 1.0) < 0.03


def test_without_any_motion_the_clock_starts_after_the_grace_time():
    sim = Sim(wake_s=1000)
    status, result = sim.run(vx=0.5, duration=2)
    assert (status, result["start_reason"]) == ("completed", "grace")
    assert result["start_delay_s"] == pytest.approx(bd.START_GRACE_S, abs=0.05)
    assert result["error"]["forward_m"] == pytest.approx(-1.0)


def test_fast_moves_widen_the_pose_jump_limit():
    sim = Sim()
    status, result = sim.run(vyaw=180, duration=2)
    assert status == "completed" and result["pose_source"] == "localization"
    assert sim.feedback.jump_rad > shared.JUMP_RAD and sim.feedback.jump_m == shared.JUMP_M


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
    assert 0 < result["moved"]["forward_m"] < 0.3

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


def completed():
    return json.dumps({"status": "completed", "result": {"stop_reason": "time_elapsed", "stop_confirmed": True}})


def card(config=ENABLED, replies=()):
    calls, procs, notified = [], [], []
    replies = list(replies)

    def popen(argv, **kwargs):
        assert kwargs["pass_fds"] == (int(argv[11]),)
        calls.append(argv)
        procs.append(FakeProc(replies.pop(0) if replies else completed(), int(argv[11])))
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
                                       ("chassis_calibration", [1]),
                                       ("chassis_calibration", {"up": {"scale": 1}}),
                                       ("chassis_calibration", {"left": {"gain": 1}}),
                                       ("chassis_calibration", {"left": {"scale": 3}}),
                                       ("chassis_calibration", {"left": {"accel": 0}}),
                                       ("chassis_calibration", {"left": {"lag_s": -0.1}}),
                                       ("chassis_calibration", {"left": {"decel": True}}),
                                       ("chassis_calibration", {"left": {"error": 0.1}}),
                                       ("chassis_calibration", {"left": {"error": [[0, 0.1]]}}),
                                       ("chassis_calibration", {"left": {"error": [[1, 0.1], [0.5, 0.1]]}})])
def test_rejects_invalid_configuration(key, value):
    with pytest.raises(ValueError):
        HeliosChassisMove({key: value})


def test_deployment_calibration_overrides_config_per_value(monkeypatch):
    monkeypatch.setenv("HELIOS_BASE_DRIVE_CALIBRATION", '{"turn_left": {"scale": 1.2}}')
    move, calls, _, _ = card({**ENABLED, "chassis_calibration": {"turn_left": {"scale": 1.1, "accel": 70},
                                                                 "forward": {"lag_s": 0}}})
    calibration = move.dispatch("info", {})["calibration"]
    assert calibration["turn_left"] == {**CALIBRATION["turn_left"], "scale": 1.2, "accel": 70}
    assert calibration["forward"] == {**CALIBRATION["forward"], "lag_s": 0}
    assert calibration["backward"] == CALIBRATION["backward"]  # the defaults are not shared or changed
    monkeypatch.setenv("HELIOS_BASE_DRIVE_CALIBRATION", "")
    assert HeliosChassisMove({}).dispatch("info", {})["calibration"] == CALIBRATION
    monkeypatch.setenv("HELIOS_BASE_DRIVE_CALIBRATION", "{turn")
    with pytest.raises(ValueError):
        HeliosChassisMove({})


def test_move_runs_the_worker_with_the_calibration_and_completes():
    move, calls, procs, notified = card()
    reply = move.dispatch("move", {"vx": 1, "duration_s": 1})
    applied = bd.plan(1, 0, 0, 1, CALIBRATION).command_s
    assert applied > 1.5  # the base needs that long for a metre
    assert reply["state"] == "running" and reply["applied_duration_s"] == pytest.approx(applied, abs=1e-3)
    assert reply["expected_duration_s"] == pytest.approx(applied + 40 + 10)
    argv = calls[0]
    assert argv[2].endswith("base_drive_worker.py") and argv[5:9] == ["1.0", "0.0", "0.0", "1.0"]
    assert json.loads(argv[9]) == CALIBRATION
    assert move.dispatch("move", {"vx": 0.1, "duration_s": 1}).get("error")  # one move at a time
    procs[0].done.set()
    assert wait_for(lambda: notified)
    assert notified[0][:2] == (reply["action_id"], "completed")
    assert move.dispatch("info", {})["last_move"]["vx"] == 1


def test_the_longest_move_stays_inside_the_static_completion_timeout():
    move, _, _, _ = card()
    reply = move.dispatch("move", {"vx": 3, "duration_s": MOVE_MAX_DURATION_S})
    assert reply["expected_duration_s"] < 3600
    slow, _, _, _ = card({**ENABLED, "chassis_calibration": {"forward": {"scale": 0.5}}})
    with pytest.raises(ValueError, match="shorten"):
        slow.dispatch("move", {"vx": 1, "duration_s": MOVE_MAX_DURATION_S})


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


def test_worker_process_runs_the_move_and_reports_on_the_pipe(tmp_path):
    lib = tmp_path / "lib"
    lib.mkdir()
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    # The fake base follows the command at once.
    calibration = {**CALIBRATION, "forward": {"scale": 1.0, "accel": 1e6, "decel": 1e6, "lag_s": 0.0, "error": []}}
    read_fd, write_fd = os.pipe()
    env = {**os.environ, "PYTHONPATH": os.pathsep.join((str(lib), str(DRIVER.parents[1])))}
    proc = subprocess.run(
        [sys.executable, "-P", str(DRIVER / "base_drive_worker.py"), "127.0.0.1", "9003",
         "0.2", "0", "0", "1", json.dumps(calibration), "30", str(write_fd)],
        env=env, pass_fds=(write_fd,), capture_output=True, timeout=30)
    os.close(write_fd)
    with os.fdopen(read_fd) as results:
        reply = json.loads(results.read())
    assert proc.returncode == 0, proc.stderr
    result = reply["result"]
    assert reply["status"] == "completed" and result["stop_reason"] == "time_elapsed", result
    assert result["stop_confirmed"] is True and result["pose_source"] == "localization"
    assert abs(result["moved"]["forward_m"] - 0.2) < 0.03
    assert b"[base_drive pid=" in proc.stdout and b'{"status"' not in proc.stdout
    # Written after the finish line, so that logging never delays the stop.
    assert 0 < proc.stdout.index(b"] finish ") < proc.stdout.index(b"] trace ")
