import importlib.util
import math
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from rokae.helios.relative_move import HeliosRelativeMove

DRIVER = Path(__file__).resolve().parents[1] / "rokae/helios"
spec = importlib.util.spec_from_file_location("relative_move_worker", DRIVER / "relative_move_worker.py")
worker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(worker)


class Base:
    """Kinematic chassis with a first-order speed lag, publishing odometry at 50 Hz."""

    def __init__(self, lag_s=0.15, yaw=0.3, stuck=False):
        self.now = 0.0
        self.x = self.y = 0.0
        self.yaw = yaw
        self.v = [0.0, 0.0, 0.0]
        self.command = (0.0, 0.0, 0.0)
        self.lag_s, self.stuck = lag_s, stuck
        self.feedback = worker.Feedback(clock=lambda: self.now)
        self.stamp = 0
        self.publish()

    def publish(self):
        self.stamp += 1
        self.feedback.on_odom(SimpleNamespace(x=self.x, y=self.y, theta=math.remainder(self.yaw, math.tau),
                                              timestamp_ns=self.stamp))

    def send(self, vx, vy, wz):
        self.command = (vx, vy, wz)
        return True

    def sleep(self, dt):
        alpha = min(1.0, dt / self.lag_s)
        self.v = [v + alpha * (c - v) for v, c in zip(self.v, self.command)]
        if not self.stuck:
            dx, dy = worker.rotate(self.v[0] * dt, self.v[1] * dt, self.yaw)
            self.x, self.y, self.yaw = self.x + dx, self.y + dy, self.yaw + self.v[2] * dt
        self.now += dt
        self.publish()

    def run(self, x, y, yaw_deg, blocked=lambda waking=False: None, stop=None):
        controller = worker.Controller(self.feedback, self.send, blocked, stop or threading.Event(),
                                       0.3, math.radians(30), clock=lambda: self.now, sleep=self.sleep)
        return controller.run(x, y, yaw_deg, 120)


@pytest.mark.parametrize("x,y,yaw", [(0.5, 0, 0), (-0.5, 0, 0), (0.4, -0.3, 0), (0, 0, 90),
                                     (0, 0, -360), (1.0, 0.5, 45)])
def test_reaches_the_target_in_the_starting_body_frame(x, y, yaw):
    base = Base()
    status, result = base.run(x, y, yaw)
    assert status == "completed", result
    forward, left = worker.rotate(base.x, base.y, -0.3)
    assert math.hypot(forward - x, left - y) <= worker.POS_TOL
    assert abs(math.degrees(base.yaw - 0.3) - yaw) <= 1.5
    assert result["stop_reason"] == "target_reached" and result["pose_source"] == "odometry"


def test_prefers_healthy_localization_and_ignores_a_low_confidence_fix():
    feedback = worker.Feedback(clock=lambda: 0.0)
    fix = dict(x=1.0, y=2.0, theta=0.1, timestamp_ns=1, status=0)
    feedback.on_loc(SimpleNamespace(**fix, confidence=0.2))
    assert feedback.pose("localization") is None
    feedback.on_loc(SimpleNamespace(**{**fix, "timestamp_ns": 2}, confidence=0.9))
    assert feedback.pose("localization") == (1.0, 2.0, 0.1)


def test_rejects_stale_jumping_and_replayed_poses():
    now = [0.0]
    feedback = worker.Feedback(clock=lambda: now[0])
    feedback.on_odom(SimpleNamespace(x=0.0, y=0.0, theta=3.1, timestamp_ns=5))
    feedback.on_odom(SimpleNamespace(x=0.0, y=0.0, theta=-3.1, timestamp_ns=6))
    assert feedback.pose("odometry")[2] == pytest.approx(math.tau - 3.1)  # unwrapped
    feedback.on_odom(SimpleNamespace(x=9.0, y=0.0, theta=0.0, timestamp_ns=5))
    assert feedback.pose("odometry")[0] == 0.0
    now[0] = 1.0
    assert feedback.pose("odometry") is None
    feedback.on_odom(SimpleNamespace(x=0.5, y=0.0, theta=-3.1, timestamp_ns=7))
    assert feedback.pose("odometry") is None


def test_stuck_base_stops_with_no_progress():
    status, result = Base(stuck=True).run(0.5, 0, 0)
    assert (status, result["stop_reason"]) == ("error", "no_progress")


def test_chassis_exception_stops_the_move():
    base = Base()
    blocked = lambda waking=False: "chassis_exception level=1" if base.now > 0.5 else None
    status, result = base.run(1.0, 0, 0, blocked=blocked)
    assert (status, result["stop_reason"]) == ("error", "chassis_exception level=1")


def test_stop_cancels():
    stop = threading.Event()
    stop.set()
    status, result = Base().run(1.0, 0, 0, stop=stop)
    assert (status, result["stop_reason"]) == ("cancelled", "cancelled")


def test_waking_base_is_tolerated_only_with_wake_codes():
    exceptions = worker.Exceptions()
    exceptions.on_state(SimpleNamespace(robot_exception=SimpleNamespace(value=1),
                                        exceptions=[SimpleNamespace(exception_moudle=2, exception_code=7)]))
    assert exceptions.blocked(waking=True) is None
    assert exceptions.blocked(waking=False)
    exceptions.on_state(SimpleNamespace(robot_exception=1,
                                        exceptions=[SimpleNamespace(exception_moudle=5, exception_code=3)]))
    assert exceptions.blocked(waking=True)


class FakeProc:
    def __init__(self, reply):
        self.reply, self.returncode, self.terminated = reply, None, False
        self.done = threading.Event()

    def communicate(self, timeout=None):
        self.done.wait(timeout)
        self.returncode = 0
        return self.reply, None

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.done.set()

    def wait(self, timeout=None):
        self.done.wait(timeout)


def card(reply='{"status": "completed", "result": {"stop_reason": "target_reached"}}\n'):
    calls, notified = [], []
    procs = []

    def popen(argv, **kwargs):
        calls.append(argv)
        procs.append(FakeProc(reply))
        return procs[-1]

    move = HeliosRelativeMove({}, popen=popen, notify=lambda *a: notified.append(a))
    return move, calls, procs, notified


def test_schema_declares_base_completion_and_interrupt_hooks():
    schema = HeliosRelativeMove({}).get_tools()[0]["inputSchema"]
    assert schema["x-resource"] == "base"
    assert schema["x-completion"]["actions"] == ["move"]
    assert schema["x-hooks"] == {"on_interrupt_motion": {"action": "stop_move"},
                                 "on_interrupt_all": {"action": "stop_move"}}


def test_move_runs_the_worker_and_reports_completion():
    move, calls, procs, notified = card()
    reply = move.dispatch("move", {"x_m": 0.5, "yaw_deg": 90})
    assert reply["state"] == "running"
    assert calls[0][1:3] == ["-P", str(DRIVER / "relative_move_worker.py")]
    assert calls[0][5:8] == ["0.5", "0", "90"]
    assert move.dispatch("move", {"x_m": 1})["error"]
    procs[0].done.set()
    for _ in range(100):
        if notified:
            break
        threading.Event().wait(0.01)
    assert notified == [(reply["action_id"], "completed", {"stop_reason": "target_reached"})]


def test_stop_move_terminates_the_worker():
    move, _, procs, notified = card('{"status": "cancelled", "result": {"stop_reason": "cancelled"}}\n')
    move.dispatch("move", {"yaw_deg": 30})
    assert move.dispatch("stop_move", {}) == {"state": "idle", "stopped": True}
    for _ in range(100):
        if notified:
            break
        threading.Event().wait(0.01)
    assert procs[0].terminated and notified[0][1] == "cancelled"


@pytest.mark.parametrize("args", [{"x_m": 6}, {"yaw_deg": 400}, {"x_m": True}, {"x_m": float("nan")}])
def test_rejects_out_of_range_requests(args):
    with pytest.raises(ValueError):
        HeliosRelativeMove({}).dispatch("move", args)


def test_worker_crash_is_reported_as_error():
    move, _, procs, notified = card("")
    move.dispatch("move", {"x_m": 0.2})
    procs[0].done.set()
    for _ in range(100):
        if notified:
            break
        threading.Event().wait(0.01)
    assert notified[0][1] == "error"
