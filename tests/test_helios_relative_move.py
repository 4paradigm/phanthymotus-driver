import importlib.util
import json
import math
import os
import subprocess
import sys
import textwrap
import threading
import time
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


class DelayedBase(Base):
    """Base that acts on a speed command only after a dead time, like the real chassis."""

    def __init__(self, dead_s, **kwargs):
        self.dead_s, self.pending = dead_s, []
        super().__init__(**kwargs)

    def send(self, vx, vy, wz):
        self.pending.append((self.now + self.dead_s, (vx, vy, wz)))
        return True

    def sleep(self, dt):
        while self.pending and self.pending[0][0] <= self.now:
            self.command = self.pending.pop(0)[1]
        super().sleep(dt)


@pytest.mark.parametrize("dead_s", [0.5, 1.0])
@pytest.mark.parametrize("x,y,yaw", [(0, -0.5, 0), (0.5, 0, 0), (0, 0.5, 90)])
def test_delayed_base_converges_instead_of_oscillating(dead_s, x, y, yaw):
    # On the robot, y=-0.5 went right, past the target, left, and kept swinging: the controller
    # reversed as soon as it passed the target while the base was still answering older commands.
    base = DelayedBase(dead_s, lag_s=0.5)
    status, result = base.run(x, y, yaw)
    assert status == "completed", result
    assert result["corrections"] <= 2 and result["response_delay_s"] >= dead_s
    forward, left = worker.rotate(base.x, base.y, -0.3)
    assert math.hypot(forward - x, left - y) <= worker.POS_TOL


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


ENABLED = {"chassis_motion_enabled": True, "chassis_allow_lateral": True}


@pytest.fixture(autouse=True)
def no_switch_env(monkeypatch):
    monkeypatch.delenv("HELIOS_CHASSIS_MOTION_ENABLED", raising=False)
    monkeypatch.delenv("HELIOS_CHASSIS_ALLOW_LATERAL", raising=False)


class FakeProc:
    """Stands in for the worker: writes its reply to the result pipe it was handed, then exits."""

    def __init__(self, reply, result_fd):
        self.reply, self.returncode, self.terminated = reply, None, False
        self.fd = os.dup(result_fd)  # the parent closes its copy right after spawning
        self.done = threading.Event()
        self.lock = threading.Lock()

    def _exit(self):
        with self.lock:  # card._wait and card._terminate both wait on the same process
            if self.returncode is None:
                os.write(self.fd, self.reply.encode())
                os.close(self.fd)
                self.returncode = 0

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.done.set()

    def kill(self):
        self.terminate()

    def wait(self, timeout=None):
        if not self.done.wait(timeout):
            raise subprocess.TimeoutExpired("worker", timeout)
        self._exit()
        return self.returncode


def card(reply='{"status": "completed", "result": {"stop_reason": "target_reached"}}\n', config=ENABLED):
    calls, notified = [], []
    procs = []

    def popen(argv, **kwargs):
        assert kwargs["pass_fds"] == (int(argv[-1]),) and "stdout" not in kwargs
        calls.append(argv)
        procs.append(FakeProc(reply, int(argv[-1])))
        return procs[-1]

    move = HeliosRelativeMove(dict(config), popen=popen, notify=lambda *a: notified.append(a))
    return move, calls, procs, notified


def wait_for(predicate):
    for _ in range(200):
        if predicate():
            return True
        threading.Event().wait(0.01)
    return False


def test_schema_declares_base_completion_and_interrupt_hooks():
    schema = HeliosRelativeMove({}).get_tools()[0]["inputSchema"]
    assert schema["x-resource"] == "base"
    assert schema["x-completion"]["actions"] == ["move", "rotate"]
    assert schema["x-hooks"] == {"on_interrupt_motion": {"action": "stop_move"},
                                 "on_interrupt_all": {"action": "stop_move"}}


def test_move_runs_the_worker_and_reports_completion():
    move, calls, procs, notified = card()
    reply = move.dispatch("move", {"x_m": 0.5, "yaw_deg": 90})
    assert reply["state"] == "running"
    assert calls[0][1:3] == ["-P", str(DRIVER / "relative_move_worker.py")]
    assert calls[0][5:8] == ["0.5", "0", "90"]
    status = move.dispatch("status", {})
    assert status["state"] == "running" and status["active"]["target"] == {"x_m": 0.5, "y_m": 0, "yaw_deg": 90}
    assert move.dispatch("move", {"x_m": 1})["error"]
    procs[0].done.set()
    assert wait_for(lambda: notified)
    assert notified == [(reply["action_id"], "completed", {"stop_reason": "target_reached"})]
    last = move.dispatch("status", {})
    assert last["state"] == "idle" and last["active"] is None
    assert last["last_result"] == {"action_id": reply["action_id"], "status": "completed",
                                   "stop_reason": "target_reached"}


def test_stop_move_terminates_the_worker():
    move, _, procs, notified = card('{"status": "cancelled", "result": {"stop_reason": "cancelled"}}\n')
    move.dispatch("move", {"yaw_deg": 30})
    assert move.dispatch("stop_move", {}) == {"state": "idle", "stopped": True}
    assert wait_for(lambda: notified)
    assert procs[0].terminated and notified[0][1] == "cancelled"


@pytest.mark.parametrize("args", [{"x_m": 6}, {"yaw_deg": 400}, {"x_m": True}, {"x_m": float("nan")}])
def test_rejects_out_of_range_requests(args):
    with pytest.raises(ValueError):
        HeliosRelativeMove(dict(ENABLED)).dispatch("move", args)


def test_worker_crash_is_reported_as_error():
    move, _, procs, notified = card("")
    move.dispatch("move", {"x_m": 0.2})
    procs[0].done.set()
    assert wait_for(lambda: notified)
    assert notified[0][1] == "error"


def test_motion_and_lateral_are_off_until_the_deployment_opts_in(monkeypatch):
    move, calls, _, _ = card(config={})
    status = move.dispatch("status", {})
    assert status["motion_enabled"] is False and status["lateral_enabled"] is False
    assert "y_m" not in move.get_tools()[0]["inputSchema"]["properties"]
    for action, args in (("move", {"x_m": 0.5}), ("rotate", {"angle_deg": 30})):
        with pytest.raises(ValueError, match="HELIOS_CHASSIS_MOTION_ENABLED"):
            move.dispatch(action, args)
    assert calls == []
    monkeypatch.setenv("HELIOS_CHASSIS_MOTION_ENABLED", "1")
    move, calls, _, _ = card(config={})
    with pytest.raises(ValueError, match="HELIOS_CHASSIS_ALLOW_LATERAL"):
        move.dispatch("move", {"y_m": 0.5})
    assert move.dispatch("move", {"x_m": 0.5})["state"] == "running" and len(calls) == 1
    monkeypatch.setenv("HELIOS_CHASSIS_ALLOW_LATERAL", "1")
    move, calls, _, _ = card(config={})
    assert "y_m" in move.get_tools()[0]["inputSchema"]["properties"]
    assert move.dispatch("move", {"y_m": 0.5})["state"] == "running"


def test_service_passes_both_switches_default_off():
    service = (DRIVER / "deploy/service.yml").read_text()
    assert "HELIOS_CHASSIS_MOTION_ENABLED=${HELIOS_CHASSIS_MOTION_ENABLED:-}" in service
    assert "HELIOS_CHASSIS_ALLOW_LATERAL=${HELIOS_CHASSIS_ALLOW_LATERAL:-}" in service


def test_empty_deployment_switch_leaves_config_in_charge(monkeypatch):
    # service.yml passes the variables through empty when the host does not set them
    monkeypatch.setenv("HELIOS_CHASSIS_MOTION_ENABLED", "")
    monkeypatch.setenv("HELIOS_CHASSIS_ALLOW_LATERAL", "")
    move, _, _, _ = card(config={"chassis_motion_enabled": True, "chassis_allow_lateral": True})
    status = move.dispatch("status", {})
    assert status["motion_enabled"] is True and status["lateral_enabled"] is True
    move, _, _, _ = card(config={})
    assert move.dispatch("status", {})["motion_enabled"] is False
    monkeypatch.setenv("HELIOS_CHASSIS_MOTION_ENABLED", "0")
    move, _, _, _ = card(config={"chassis_motion_enabled": True})
    assert move.dispatch("status", {})["motion_enabled"] is False  # an explicit 0 still wins
    assert HeliosRelativeMove.PREFIX == "loco_relative_move"


def test_rotate_turns_in_place_through_the_worker():
    move, calls, _, _ = card()
    assert move.dispatch("rotate", {"angle_deg": -90})["state"] == "running"
    assert calls[0][5:8] == ["0", "0", "-90"]
    actions = move.get_tools()[0]["inputSchema"]["x-action-params"]
    assert set(actions) == {"move", "rotate", "stop_move", "status"}


@pytest.mark.parametrize("key", ["relative_max_linear_m_s", "relative_max_angular_deg_s"])
@pytest.mark.parametrize("value", [0, -0.1, float("nan"), float("inf"), True, "0.3"])
def test_rejects_invalid_speed_limits(key, value):
    with pytest.raises(ValueError, match=key):
        HeliosRelativeMove({**ENABLED, key: value})


FAKE_SDK = {
    "py_client_common.py": """
        import os
        class ClientConfig: pass
        def init_client(conf):
            os.write(1, b"[vendor] connecting")  # native-style output without a newline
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
        import threading, time, types
        def has_location_dev(): return True
        def loc_state(cb):
            def run():
                stamp = 0
                while True:
                    stamp += 1
                    cb(types.SimpleNamespace(x=1.0, y=2.0, theta=0.5, timestamp_ns=stamp, status=0, confidence=1.0))
                    time.sleep(0.02)
            threading.Thread(target=run, daemon=True).start()
    """,
    "nav.py": """
        import os
        class Vector3: pass
        class Twist: pass
        def has_nav_dev(): return True
        def set_third_speed_ctrl(): return True
        def close_third_speed_ctrl():
            os.write(1, b"Operation aborted")
            return True
        def send_third_expected_speed(t): return True
    """,
}


def test_worker_keeps_stdout_and_returns_its_result_on_the_pipe(tmp_path):
    """No fd surgery: vendor noise stays on stdout and the result arrives intact on result_fd."""
    lib = tmp_path / "lib"
    lib.mkdir()
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    read_fd, write_fd = os.pipe()
    env = {**os.environ, "PYTHONPATH": os.pathsep.join((str(lib), str(DRIVER.parents[1])))}
    proc = subprocess.run(
        [sys.executable, "-P", str(DRIVER / "relative_move_worker.py"), "127.0.0.1", "9003",
         "0", "0", "0", "0.3", "30", "20", str(write_fd)],
        env=env, pass_fds=(write_fd,), capture_output=True, timeout=30)
    os.close(write_fd)
    with os.fdopen(read_fd) as results:
        reply = json.loads(results.read())
    assert proc.returncode == 0, proc.stderr
    assert reply["status"] == "completed" and reply["result"]["stop_reason"] == "target_reached"
    assert b"[vendor] connecting" in proc.stdout and b"Operation aborted" in proc.stdout
    assert b'{"status"' not in proc.stdout  # the result goes to the pipe; stdout only gets log lines
    assert b"[loco_relative_move pid=" in proc.stdout


def test_slow_setup_counts_against_the_move_budget(tmp_path):
    # The card kills the worker timeout + 10 s after starting it. Time spent connecting and
    # acquiring speed control must come out of the controller's budget, so the worker always
    # reports its own result first.
    lib = tmp_path / "lib"
    lib.mkdir()
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    (lib / "nav.py").write_text(textwrap.dedent("""
        import time
        class Vector3: pass
        class Twist: pass
        def has_nav_dev(): return True
        def set_third_speed_ctrl():
            time.sleep(1.5)
            return True
        def close_third_speed_ctrl(): return True
        def send_third_expected_speed(t): return True
    """))
    read_fd, write_fd = os.pipe()
    env = {**os.environ, "PYTHONPATH": os.pathsep.join((str(lib), str(DRIVER.parents[1])))}
    started = time.monotonic()
    proc = subprocess.run(
        [sys.executable, "-P", str(DRIVER / "relative_move_worker.py"), "127.0.0.1", "9003",
         "0.5", "0", "0", "0.3", "30", "2.5", str(write_fd)],
        env=env, pass_fds=(write_fd,), capture_output=True, timeout=30)
    elapsed = time.monotonic() - started
    os.close(write_fd)
    with os.fdopen(read_fd) as results:
        reply = json.loads(results.read())
    assert reply["status"] == "error" and reply["result"]["stop_reason"] == "timeout"
    assert elapsed < 2.5 + 1.0, elapsed  # the base never moves in the fake SDK


def test_unknown_actions_take_the_unsupported_path():
    assert HeliosRelativeMove(dict(ENABLED)).dispatch("dance", {}) is None


def test_stop_during_speed_control_acquisition_never_starts_the_controller(tmp_path):
    lib = tmp_path / "lib"
    lib.mkdir()
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    log = tmp_path / "speeds.log"
    (lib / "nav.py").write_text(textwrap.dedent(f"""
        import os, signal
        class Vector3: pass
        class Twist: pass
        def has_nav_dev(): return True
        def set_third_speed_ctrl():
            os.kill(os.getpid(), signal.SIGTERM)  # stop_move arrives while acquiring
            return True
        def close_third_speed_ctrl():
            open({str(log)!r}, "a").write("release\\n")
            return True
        def send_third_expected_speed(t):
            open({str(log)!r}, "a").write(f"speed {{t.linear.x}} {{t.linear.y}} {{t.angular.z}}\\n")
            return True
    """))
    read_fd, write_fd = os.pipe()
    env = {**os.environ, "PYTHONPATH": os.pathsep.join((str(lib), str(DRIVER.parents[1])))}
    proc = subprocess.run(
        [sys.executable, "-P", str(DRIVER / "relative_move_worker.py"), "127.0.0.1", "9003",
         "0.5", "0", "0", "0.3", "30", "20", str(write_fd)],
        env=env, pass_fds=(write_fd,), capture_output=True, timeout=30)
    os.close(write_fd)
    with os.fdopen(read_fd) as results:
        reply = json.loads(results.read())
    assert proc.returncode == 0, proc.stderr
    assert reply == {"status": "cancelled", "result": {"stop_reason": "cancelled"}}
    assert log.read_text().splitlines() == ["release"]  # no speed was ever commanded
