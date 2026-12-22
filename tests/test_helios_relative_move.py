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

# The former 3 cm / 1.5° tolerances, for chassis models that put a long dead time on EVERY command:
# at the 2 cm/s, 2°/s creep they coast 2-4 cm or 2-3° after any zero, so no zero point reaches the
# 1 cm / 0.5° defaults. Those tests cover oscillation, pauses and phase order, not the tolerance.
# On the robot the slow start is wake-up; a running base coasted 0-6 mm after zero.
LOOSE = (0.03, math.radians(1.5), {})


def learned(*results):
    """The lead times the card would carry to the next worker, from workers' results."""
    coast = {}
    for result in results:
        for brake in result["brakes"]:
            if brake["learned"]:
                coast.setdefault(brake["axis"], []).append(brake["lead_s"])
    return {axis: values[-worker.COAST_KEEP:] for axis, values in coast.items()}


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

    def run(self, x, y, yaw_deg, blocked=lambda waking=False: None, stop=None, tuning=None):
        controller = worker.Controller(self.feedback, self.send, blocked, stop or threading.Event(),
                                       0.3, math.radians(30), clock=lambda: self.now, sleep=self.sleep,
                                       tuning=tuning)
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
    status, result = base.run(x, y, yaw, tuning=LOOSE)
    assert status == "completed", result
    assert result["corrections"] <= 2 and result["response_delay_s"] >= dead_s
    if yaw == 0:
        # Prefer one continuous approach over the former 7 s sprint/early predictive stop. At 1 s
        # the 3.6 cm coast exceeds even 3 cm before any coast is learned: one correction.
        assert result["corrections"] <= (1 if dead_s >= 1 else 0)
        assert base.now <= (20.0 if dead_s >= 1 else 15.0), base.now
    forward, left = worker.rotate(base.x, base.y, -0.3)
    assert math.hypot(forward - x, left - y) <= LOOSE[0]


@pytest.mark.parametrize("x,y,yaw", [(0, -0.5, 0), (0.5, 0, 0), (0, 0.5, 90)])
def test_delayed_base_reaches_the_default_tolerance_once_its_coast_is_learned(x, y, yaw):
    # 0.5 s dead time and lag: a 2 cm coast at the creep, twice the 1 cm tolerance. The first move
    # needs a correction; the next one zeroes by the learned coast and needs none.
    first = DelayedBase(0.5, lag_s=0.5)
    status, calibration = first.run(x, y, yaw)
    assert status == "completed", calibration
    base = DelayedBase(0.5, lag_s=0.5)
    status, result = base.run(x, y, yaw, tuning=(worker.POS_TOL, worker.YAW_TOL, learned(calibration)))
    assert status == "completed" and result["corrections"] == 0, result
    forward, left = worker.rotate(base.x, base.y, -0.3)
    assert math.hypot(forward - x, left - y) <= worker.POS_TOL
    assert abs(math.degrees(base.yaw - 0.3) - yaw) <= math.degrees(worker.YAW_TOL)


class FastBase(DelayedBase):
    """Delayed base that travels faster than commanded (scale > 1), so a translation overshoots."""

    def __init__(self, dead_s, scale, **kwargs):
        self.scale = scale
        super().__init__(dead_s, **kwargs)

    def send(self, vx, vy, wz):
        return super().send(vx * self.scale, vy * self.scale, wz)


@pytest.mark.parametrize("dead_s", [0.3, 0.6, 1.0])
@pytest.mark.parametrize("scale", [0.8, 1.3, 1.6])
def test_position_is_reached_before_turning(dead_s, scale):
    # On the robot a move with a turn went: translate, turn, then translate again to fix the
    # position. The position is now settled and corrected first, then the base turns.
    base = FastBase(dead_s, scale, lag_s=0.5)
    controller = worker.Controller(base.feedback, base.send, lambda waking=False: None,
                                   threading.Event(), 0.3, math.radians(30),
                                   clock=lambda: base.now, sleep=base.sleep, tuning=LOOSE)
    phases = []
    for name in ("_translate", "_rotate"):
        original = getattr(controller, name)
        setattr(controller, name, lambda *a, _o=original, _n=name: (phases.append(_n), _o(*a))[1])
    status, result = controller.run(0, 0.5, 90, 120)
    assert status == "completed", result
    assert "_rotate" in phases and "_translate" not in phases[phases.index("_rotate"):], phases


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


def test_a_pose_jump_is_latched_instead_of_becoming_a_new_baseline():
    # Review of 25e86d1: after a rejected jump the next sample was accepted unconditionally.
    feedback = worker.Feedback(clock=lambda: 0.0)
    fix = dict(theta=0.0, status=0, confidence=1.0)
    feedback.on_loc(SimpleNamespace(x=0.0, y=0.0, timestamp_ns=1, **fix))
    feedback.on_loc(SimpleNamespace(x=0.5, y=0.0, timestamp_ns=2, **fix))   # jump: rejected
    feedback.on_loc(SimpleNamespace(x=0.51, y=0.0, timestamp_ns=3, **fix))  # near the jump
    assert feedback.pose("localization") is None and feedback.has_jumped("localization")
    feedback.on_loc(SimpleNamespace(x=0.0, y=0.0, timestamp_ns=4, **fix))   # even back at the start
    assert feedback.pose("localization") is None


def test_an_unhealthy_stretch_does_not_reset_the_jump_reference():
    feedback = worker.Feedback(clock=lambda: 0.0)
    feedback.on_loc(SimpleNamespace(x=0.0, y=0.0, theta=0.0, timestamp_ns=1, status=0, confidence=1.0))
    feedback.on_loc(SimpleNamespace(x=0.0, y=0.0, theta=0.0, timestamp_ns=2, status=0, confidence=0.1))
    feedback.on_loc(SimpleNamespace(x=0.6, y=0.0, theta=0.0, timestamp_ns=3, status=0, confidence=1.0))
    assert feedback.pose("localization") is None and feedback.has_jumped("localization")


def test_move_stops_on_a_pose_jump_without_another_nonzero_command():
    now, sent, stamp = [0.0], [], [0]
    feedback = worker.Feedback(clock=lambda: now[0])
    pose = [0.0]

    def publish(x):
        stamp[0] += 1
        feedback.on_odom(SimpleNamespace(x=x, y=0.0, theta=0.0, timestamp_ns=stamp[0]))

    def send(vx, vy, wz):
        sent.append((now[0], vx, vy, wz))
        return True

    def sleep(dt):
        now[0] += dt
        if now[0] >= 2.0 and not getattr(sleep, "jumped", False):
            sleep.jumped = True
            publish(pose[0] + 0.5)  # persistent discontinuity ...
            sleep.after = len(sent)
        elif getattr(sleep, "jumped", False):
            publish(pose[0] + 0.5 + 0.001)  # ... then fresh samples near the jumped pose
        else:
            pose[0] += 0.004
            publish(pose[0])

    publish(0.0)
    controller = worker.Controller(feedback, send, lambda waking=False: None, threading.Event(),
                                   0.3, math.radians(30), clock=lambda: now[0], sleep=sleep)
    status, result = controller.run(1.0, 0, 0, 60)
    assert status == "error" and result["stop_reason"] == "feedback_jump", result
    assert all(vx == vy == wz == 0 for _, vx, vy, wz in sent[sleep.after:]), sent[sleep.after:]


def test_stuck_base_stops_with_no_progress():
    status, result = Base(stuck=True).run(0.5, 0, 0)
    assert (status, result["stop_reason"]) == ("error", "no_progress")


def test_chassis_exception_stops_the_move():
    base = Base()
    blocked = lambda waking=False: "chassis_exception level=1" if base.now > 0.5 else None
    status, result = base.run(1.0, 0, 0, blocked=blocked)
    assert (status, result["stop_reason"]) == ("error", "chassis_exception level=1")


def test_chassis_exception_is_read_as_one_sample():
    # A reader running between two attribute updates must never see the new level with the old
    # (allowed) codes: a real fault would then pass the waking-base tolerance for one command.
    seen = []

    class Probe(worker.Exceptions):
        def __setattr__(self, name, value):
            super().__setattr__(name, value)
            if hasattr(self, "seen"):
                seen.append(self.blocked(waking=True))

    exceptions = Probe()
    exceptions.on_state(SimpleNamespace(robot_exception=0, exceptions=[]))
    seen.clear()
    exceptions.on_state(SimpleNamespace(robot_exception=1, exceptions=[
        SimpleNamespace(exception_moudle=9, exception_code=9)]))
    assert seen and all(seen), seen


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


ENABLED = {}


class FakeProc:
    """Stands in for the worker: writes its reply to the result pipe it was handed, then exits.

    hang=True models a worker stuck in an SDK call that ignores SIGTERM until it is killed."""

    def __init__(self, reply, result_fd, hang=False):
        self.reply, self.returncode, self.terminated, self.killed = reply, None, False, False
        self.hang = hang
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
        if not self.hang:
            self.done.set()

    def kill(self):
        self.killed = True
        self.reply = ""  # killed: the worker never writes its result
        self.done.set()

    def wait(self, timeout=None):
        if not self.done.wait(timeout):
            raise subprocess.TimeoutExpired("worker", timeout)
        self._exit()
        return self.returncode


def card(reply='{"status": "completed", "result": {"stop_reason": "target_reached", "stop_confirmed": true}}\n',
         config=ENABLED, hang=False, recovery_confirmed=True):
    calls, notified = [], []
    procs = []

    def popen(argv, **kwargs):
        assert kwargs["pass_fds"] == (int(argv[11]),) and "stdout" not in kwargs
        calls.append(argv)
        recovery = argv[-1] == "stop_only"
        message = json.dumps({"status": "cancelled" if recovery_confirmed else "error",
                              "result": {"stop_confirmed": recovery_confirmed}}) if recovery else reply
        procs.append(FakeProc(message, int(argv[11]), hang if not recovery else False))
        if recovery:
            procs[-1].done.set()
        return procs[-1]

    move = served(HeliosRelativeMove(dict(config), popen=popen, notify=lambda *a: notified.append(a)))
    return move, calls, procs, notified


def served(move):
    """Dispatch as the MCP handler does: send the reply, then call response_sent(action_id)."""
    dispatch = move.dispatch

    def call(action, args):
        reply = dispatch(action, args)
        if isinstance(reply, dict) and reply.get("action_id"):
            move.response_sent(reply["action_id"])
        return reply

    move.dispatch = call
    return move


def wait_for(predicate):
    for _ in range(200):
        if predicate():
            return True
        threading.Event().wait(0.01)
    return False


def stop(move, notified):
    """stop_move is an ACP action: return its completion result (or the immediate idle reply)."""
    reply = move.dispatch("stop_move", {})
    if "action_id" not in reply:
        return reply
    assert reply["state"] == "stopping"
    assert getattr(type(reply["action_id"]), "response_mark", None)  # released by response_sent
    assert wait_for(lambda: any(n[0] == reply["action_id"] for n in notified))
    status, result = next(n[1:] for n in notified if n[0] == reply["action_id"])
    assert status == ("completed" if result["state"] == "idle" else "error")
    return result


def test_schema_declares_base_completion_and_interrupt_hooks():
    schema = HeliosRelativeMove({}).get_tools()[0]["inputSchema"]
    assert schema["x-resource"] == "base"
    assert schema["x-completion"]["actions"] == ["move", "stop_move"]
    assert all(schema["x-action-params"][name]["description"] for name in ("move", "stop_move"))
    assert schema["properties"]["action"]["enum"] == ["move", "stop_move"]
    assert set(schema["x-action-params"]) == {"move", "stop_move"}
    assert HeliosRelativeMove.PREFIX == "loco_relative_move"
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
    assert wait_for(lambda: notified)
    assert notified == [(reply["action_id"], "completed", {"stop_reason": "target_reached", "stop_confirmed": True})]


def test_stop_move_terminates_the_worker():
    move, _, procs, notified = card(
        '{"status": "cancelled", "result": {"stop_reason": "cancelled", "stop_confirmed": true}}\n')
    move_id = move.dispatch("move", {"yaw_deg": 30})["action_id"]
    assert stop(move, notified) == {"state": "idle", "stopped": True}
    assert wait_for(lambda: any(n[0] == move_id for n in notified))
    assert procs[0].terminated and not procs[0].killed
    assert next(n for n in notified if n[0] == move_id)[1] == "cancelled"


def test_stop_move_reports_an_error_when_the_worker_must_be_killed(monkeypatch):
    # A worker stuck in an SDK call is killed after the grace period, which skips its zero-speed
    # and release path: stop_move must not claim the base is idle.
    monkeypatch.setattr("rokae.helios.relative_move.STOP_GRACE_S", 0.05)
    move, _, procs, notified = card(hang=True)
    move.dispatch("move", {"x_m": 0.3})
    reply = stop(move, notified)
    assert reply["state"] == "error" and reply["stopped"] is False and "unconfirmed" in reply["error"]
    assert procs[0].terminated and procs[0].killed
    assert wait_for(lambda: notified) and notified[0][1] == "error"


def test_stop_move_is_not_idle_when_the_worker_cannot_confirm_the_stop():
    move, _, procs, notified = card(
        '{"status": "error", "result": {"stop_reason": "stop_unconfirmed", "stop_confirmed": false}}\n')
    move.dispatch("move", {"x_m": 0.3})
    reply = stop(move, notified)
    assert reply["state"] == "error" and reply["stopped"] is False
    assert reply["result"]["stop_confirmed"] is False
    assert wait_for(lambda: notified) and notified[0][1] == "error"


def test_stop_move_without_a_move_is_idle():
    move, _, _, notified = card()
    assert move.dispatch("stop_move", {}) == {"state": "idle", "stopped": False}
    assert not notified  # nothing to stop: no ACP action is opened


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


def test_worker_exits_even_if_the_sdk_blocks_interpreter_shutdown(tmp_path):
    # Seen on the robot (6b2891e): the worker wrote its result but did not exit, so the card
    # waited for its timeout and reported worker_timeout for a move that had completed.
    lib = tmp_path / "lib"
    lib.mkdir()
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    (lib / "odometry.py").write_text(textwrap.dedent("""
        import threading
        def has_odom_dev():
            threading.Thread(target=threading.Event().wait).start()  # non-daemon, never ends
            return False
    """))
    read_fd, write_fd = os.pipe()
    env = {**os.environ, "PYTHONPATH": os.pathsep.join((str(lib), str(DRIVER.parents[1])))}
    proc = subprocess.run(
        [sys.executable, "-P", str(DRIVER / "relative_move_worker.py"), "127.0.0.1", "9003",
         "0", "0", "0", "0.3", "30", "20", str(write_fd)],
        env=env, pass_fds=(write_fd,), capture_output=True, timeout=15)
    os.close(write_fd)
    with os.fdopen(read_fd) as results:
        reply = json.loads(results.read())
    assert proc.returncode == 0, proc.stderr
    assert reply["status"] == "completed"
    assert b"finish completed" in proc.stdout  # log lines still flushed before the hard exit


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


@pytest.mark.parametrize("failure", ["zero_false", "zero_raises", "close_false", "close_raises"])
def test_rejected_zero_speed_or_release_is_never_reported_as_completed(tmp_path, failure):
    lib = tmp_path / "lib"
    lib.mkdir()
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    (lib / "nav.py").write_text(textwrap.dedent(f"""
        class Vector3: pass
        class Twist: pass
        FAILURE = {failure!r}
        def has_nav_dev(): return True
        def set_third_speed_ctrl(): return True
        def close_third_speed_ctrl():
            if FAILURE == "close_raises":
                raise RuntimeError("rpc timeout")
            return FAILURE != "close_false"
        def send_third_expected_speed(t):
            moving = t.linear.x or t.linear.y or t.angular.z
            if not moving and FAILURE == "zero_raises":
                raise RuntimeError("rpc timeout")
            return bool(moving) or FAILURE != "zero_false"
    """))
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
    assert reply["status"] == "error" and reply["result"]["stop_reason"] == "stop_unconfirmed"
    assert reply["result"]["stop_confirmed"] is False
    assert reply["result"]["motion_status"] == "completed"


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
    assert reply.pop("resting_codes") == []  # the card hands these to the next worker
    assert reply == {"status": "cancelled", "result": {"stop_reason": "cancelled", "stop_confirmed": True}}
    lines = log.read_text().splitlines()
    assert lines[-1] == "release" and set(lines[:-1]) <= {"speed 0.0 0.0 0.0"}  # only zero speed


@pytest.mark.parametrize("acquire", ["raise", "false"])
def test_failed_acquire_zeroes_and_releases_control(tmp_path, acquire):
    # Review of 7ac807e: a raising set_third_speed_ctrl must not skip zero speed and release.
    lib = tmp_path / "lib"
    lib.mkdir()
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    log = tmp_path / "speeds.log"
    (lib / "nav.py").write_text(textwrap.dedent(f"""
        class Vector3: pass
        class Twist: pass
        def has_nav_dev(): return True
        def set_third_speed_ctrl():
            open({str(log)!r}, "a").write("acquire\\n")
            if {acquire!r} == "raise":
                raise RuntimeError("rpc timeout")
            return False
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
    lines = log.read_text().splitlines()
    assert (reply["status"], reply["result"]) == (
        "error", {"stop_reason": "speed control not acquired", "stop_basis": "released",
                  "acquire_refusals": lines.count("acquire"), "stop_confirmed": True})
    assert lines.count("acquire") >= worker.ACQUIRE_ATTEMPTS
    assert "speed 0.0 0.0 0.0" in lines and lines[-1] == "release"
    assert set(lines) <= {"acquire", "release", "speed 0.0 0.0 0.0"}


class ColdStartBase(DelayedBase):
    """Steering/wake discards early commands; subsequent commands have only the running lag.

    The hardware log stopped a 0.5 m move with 0.369 m still to go after ~2 s startup. A pure
    dead-time queue alone cannot reproduce this: not every command waits for motor wake-up.
    """

    def __init__(self, wake_s=2.0, **kwargs):
        self.wake_s = wake_s
        self.commands = []
        super().__init__(0.2, **kwargs)

    def send(self, vx, vy, wz):
        self.commands.append((self.now, vx, vy, wz, self.x, self.y, self.yaw))
        if self.now < self.wake_s:
            return True
        return super().send(vx, vy, wz)

    def publish(self):
        self.stamp += 1
        # Match the millimetre-quantized wheel odometry in the supplied hardware logs.
        self.feedback.on_odom(SimpleNamespace(x=round(self.x, 3), y=round(self.y, 3),
            theta=round(math.remainder(self.yaw, math.tau), 4), timestamp_ns=self.stamp))


@pytest.mark.parametrize("goal", [(0.5, 0, 0), (-0.5, 0, 0), (0, -0.5, 0), (0.5, 0.5, 0),
                                  (0, 0, 2), (0, 0, -2), (0, 0, 5), (0, 0, -10), (0, 0, 90)])
def test_cold_start_does_not_end_a_phase_on_fictional_distance(goal):
    # One earlier move in the same direction teaches the coast, as the card does on the robot.
    status, calibration = ColdStartBase(lag_s=0.3, yaw=0).run(*goal)
    assert status == "completed", calibration
    base = ColdStartBase(lag_s=0.3, yaw=0)
    status, result = base.run(*goal, tuning=(worker.POS_TOL, worker.YAW_TOL, learned(calibration)))
    assert status == "completed", result
    assert result["corrections"] == 0, result
    commands = base.commands
    bursts = [i for i, cmd in enumerate(commands) if any(cmd[1:4]) and
              (i == 0 or not any(commands[i - 1][1:4]))]
    assert len(bursts) == 1  # one continuous approach, no stop/restart before arrival
    first_stop = next(cmd for cmd in commands[bursts[0]:] if not any(cmd[1:4]))
    # The zero comes no earlier than the learned coast (plus one pose sample) before the target.
    brake = result["brakes"][0]
    if goal[0] or goal[1]:
        left = math.hypot(goal[0] - first_stop[4], goal[1] - first_stop[5])
        assert left <= brake["predicted_coast"] + 0.2 * worker.POS_TOL + 0.003
        assert max(math.hypot(c[1], c[2]) for c in commands if c[0] < base.wake_s) <= 0.06
    else:
        left = abs(math.radians(goal[2]) - first_stop[6])
        assert left <= math.radians(brake["predicted_coast"]) + 0.2 * worker.YAW_TOL + math.radians(0.3)
        assert max(abs(c[3]) for c in commands if c[0] < base.wake_s) <= math.radians(6)
    # Let all delayed commands and the physical coast finish before checking the endpoint.
    for _ in range(150):
        base.send(0, 0, 0)
        base.sleep(0.02)
    assert math.hypot(goal[0] - base.x, goal[1] - base.y) <= worker.POS_TOL
    assert abs(math.radians(goal[2]) - base.yaw) <= worker.YAW_TOL


@pytest.mark.parametrize("angular", [False, True])
@pytest.mark.parametrize("linear_cap", [0.001, 0.004])
def test_small_configured_speed_cap_is_never_overridden_by_creep(angular, linear_cap):
    base = Base(yaw=0)
    commands = []
    def send(*v):
        commands.append(v)
        return base.send(*v)
    controller = worker.Controller(base.feedback, send, lambda waking=False: None, threading.Event(),
                                   linear_cap, math.radians(0.2), clock=lambda: base.now, sleep=base.sleep)
    status, result = controller.run(0 if angular else 0.04, 0, 2 if angular else 0, 60)
    assert status == "completed", result
    assert max(math.hypot(v[0], v[1]) for v in commands) <= linear_cap + 1e-12
    assert max(abs(v[2]) for v in commands) <= math.radians(0.2) + 1e-12


def test_cross_track_correction_respects_total_linear_cap():
    base = Base(yaw=0)
    commands = []
    displaced = False
    def send(*v):
        commands.append(v)
        return base.send(*v)
    def sleep(dt):
        nonlocal displaced
        if base.now > 0.6 and not displaced:
            base.y += 0.1
            displaced = True
        base.sleep(dt)
    controller = worker.Controller(base.feedback, send, lambda waking=False: None, threading.Event(),
                                   0.05, math.radians(30), clock=lambda: base.now, sleep=sleep)
    status, result = controller.run(0.5, 0, 0, 60)
    assert status == "completed", result
    assert any(abs(v[1]) > 0.001 for v in commands)
    assert max(math.hypot(v[0], v[1]) for v in commands) <= 0.05 + 1e-12


@pytest.mark.parametrize("loc_delay,healthy,expected", [(0.5, True, "localization"),
                                                        (0.5, False, "odometry"),
                                                        (10, True, "odometry")])
def test_setup_waits_for_localization_before_odometry_fallback(loc_delay, healthy, expected):
    base = Base()
    exceptions = worker.Exceptions()
    exceptions.on_state(SimpleNamespace(robot_exception=0, exceptions=[]))
    def sleep(dt):
        base.sleep(dt)
        if base.now >= loc_delay:
            base.feedback.on_loc(SimpleNamespace(x=0.0, y=0.0, theta=0.0,
                timestamp_ns=base.stamp, status=0, confidence=1.0 if healthy else 0.1))
    worker.wait_for_feedback(base.feedback, exceptions, threading.Event(), True,
                             clock=lambda: base.now, sleep=sleep)
    source = "localization" if base.feedback.pose("localization") else "odometry"
    assert source == expected
    assert base.now >= (loc_delay if expected == "localization" else 3.0)
    assert base.now <= 3.1


@pytest.mark.parametrize("reply", ["", '{"status":"error","result":{"stop_confirmed":false}}'])
def test_unconfirmed_stop_blocks_motion_and_explicit_stop_recovers(reply):
    move, calls, procs, notified = card(reply)
    move.dispatch("move", {"x_m": 0.3})
    procs[0].done.set()
    assert wait_for(lambda: notified)
    assert move.dispatch("move", {"x_m": 0.3})["state"] == "error"
    assert len(calls) == 1
    assert stop(move, notified) == {"state": "idle", "stopped": True}
    assert calls[1][-1] == "stop_only" and calls[1][5:8] == ["0", "0", "0"]
    assert move.dispatch("move", {"x_m": 0.1})["state"] == "running"
    procs[-1].done.set()
    assert wait_for(lambda: len(notified) == 2)


def test_failed_recovery_keeps_the_fault_latched():
    move, calls, procs, notified = card('', recovery_confirmed=False)
    move.dispatch("move", {"x_m": 0.3})
    procs[0].done.set()
    assert wait_for(lambda: notified)
    assert stop(move, notified)["state"] == "error"
    assert move.dispatch("move", {"x_m": 0.1})["state"] == "error"
    assert len(calls) == 2


@pytest.mark.parametrize("confirmed", [False, True])
def test_stop_waits_for_pipe_result_even_when_worker_already_exited(confirmed):
    move, _, procs, notified = card(json.dumps({"status": "cancelled",
                                               "result": {"stop_confirmed": confirmed}}))
    original = move._wait
    read_result = threading.Event()
    def delayed_wait(*args):
        assert read_result.wait(2)
        original(*args)
    move._wait = delayed_wait
    move.dispatch("move", {"x_m": 0.3})
    procs[0].done.set()
    procs[0].wait()  # poll() says exited, but the result is deliberately not yet consumed
    stopped = []
    thread = threading.Thread(target=lambda: stopped.append(stop(move, notified)))
    thread.start()
    try:
        time.sleep(0.03)
        assert not stopped
        assert "error" in move.dispatch("move", {"x_m": 0.1})
    finally:
        read_result.set()
        thread.join(2)
    assert stopped[0]["state"] == ("idle" if confirmed else "error")
    assert wait_for(lambda: notified)


@pytest.mark.parametrize("failure", [None, "connect", "zero", "release"])
def test_stop_only_worker_never_acquires_or_moves_without_feedback(tmp_path, failure):
    lib = tmp_path / "lib"
    lib.mkdir()
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    # Recovery must be possible even with missing pose/exception feedback.
    (lib / "exception.py").write_text('def has_exception_dev(): raise AssertionError("feedback requested")\n')
    (lib / "localization.py").write_text('def has_location_dev(): raise AssertionError("feedback requested")\n')
    if failure == "connect":
        (lib / "py_client_common.py").write_text('class ClientConfig: pass\ndef init_client(conf): return False\n')
    calls = tmp_path / "stop_calls"
    (lib / "nav.py").write_text(textwrap.dedent(f'''
        class Vector3: pass
        class Twist: pass
        def has_nav_dev(): return True
        def set_third_speed_ctrl(): raise AssertionError("recovery acquired control")
        def close_third_speed_ctrl():
            open({str(calls)!r}, "a").write("release\\n")
            return {failure != 'release'}
        def send_third_expected_speed(t):
            assert (t.linear.x, t.linear.y, t.angular.z) == (0, 0, 0)
            open({str(calls)!r}, "a").write("zero\\n")
            return {failure != 'zero'}
    '''))
    read_fd, write_fd = os.pipe()
    try:
        proc = subprocess.run(
            [sys.executable, "-P", str(DRIVER / "relative_move_worker.py"), "127.0.0.1", "9003",
             "0", "0", "0", "0.3", "30", "15", str(write_fd), "stop_only"],
            env={**os.environ, "PYTHONPATH": os.pathsep.join((str(lib), str(DRIVER.parents[1])))},
            pass_fds=(write_fd,), capture_output=True, timeout=20)
    finally:
        os.close(write_fd)
    with os.fdopen(read_fd) as results:
        reply = json.loads(results.read())
    assert proc.returncode == 0, proc.stderr
    assert reply["result"]["stop_confirmed"] is (failure is None)
    assert reply["status"] == ("cancelled" if failure is None else "error")
    if failure != "connect":
        assert calls.read_text().splitlines() == ["zero"] * 5 + ["release"]


def _rejecting_worker(tmp_path, mode, odom):
    """Fake SDK that refuses speed control and rejects zero/release, as on the robot on
    2026-12-09 (86abaa0): the card latched stop_unconfirmed and every recovery failed."""
    lib = tmp_path / "lib"
    lib.mkdir()
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    if mode == "stop_only":
        (lib / "exception.py").write_text('def has_exception_dev(): raise AssertionError("feedback requested")\n')
        (lib / "localization.py").write_text('def has_location_dev(): raise AssertionError("feedback requested")\n')
    else:
        (lib / "localization.py").write_text('def has_location_dev(): return False\n')
    (lib / "odometry.py").write_text(textwrap.dedent(f'''
        import threading, time, types
        def has_odom_dev(): return {odom is not None}
        def odom_state(cb):
            def run():
                stamp = 0
                while True:
                    stamp += 1
                    x = 0.01 * stamp if {odom == "moving"} else 0.25
                    cb(types.SimpleNamespace(x=x, y=0.0, theta=0.0, timestamp_ns=stamp))
                    time.sleep(0.02)
            threading.Thread(target=run, daemon=True).start()
    '''))
    calls = tmp_path / "calls"
    (lib / "nav.py").write_text(textwrap.dedent(f'''
        class Vector3: pass
        class Twist: pass
        def has_nav_dev(): return True
        def set_third_speed_ctrl():
            open({str(calls)!r}, "a").write("acquire\\n")
            return False
        def close_third_speed_ctrl(): return False
        def send_third_expected_speed(t):
            assert (t.linear.x, t.linear.y, t.angular.z) == (0, 0, 0)
            return False
    '''))
    read_fd, write_fd = os.pipe()
    argv = [sys.executable, "-P", str(DRIVER / "relative_move_worker.py"), "127.0.0.1", "9003",
            "0.3", "0", "0", "0.3", "30", "15", str(write_fd)]
    if mode == "stop_only":
        argv[5:8] = ["0", "0", "0"]
        argv.append("stop_only")
    try:
        proc = subprocess.run(
            argv, env={**os.environ, "PYTHONPATH": os.pathsep.join((str(lib), str(DRIVER.parents[1])))},
            pass_fds=(write_fd,), capture_output=True, timeout=30)
    finally:
        os.close(write_fd)
    with os.fdopen(read_fd) as results:
        reply = json.loads(results.read())
    assert proc.returncode == 0, proc.stderr
    acquired = calls.read_text().splitlines() if calls.exists() else []
    return reply, acquired


@pytest.mark.parametrize("odom", [None, "still", "moving"])
def test_recovery_without_held_control_is_confirmed_by_a_still_base(tmp_path, odom):
    reply, acquired = _rejecting_worker(tmp_path, "stop_only", odom)
    assert acquired == []  # recovery never acquires control
    assert reply["result"]["stop_confirmed"] is (odom == "still")
    assert reply["status"] == ("cancelled" if odom == "still" else "error")
    assert reply["result"]["stop_basis"] == ("at_rest" if odom == "still" else None)


@pytest.mark.parametrize("odom", ["still", "moving"])
def test_refused_speed_control_does_not_latch_when_the_base_is_still(tmp_path, odom):
    reply, acquired = _rejecting_worker(tmp_path, "move", odom)
    assert set(acquired) == {"acquire"} and len(acquired) >= worker.ACQUIRE_ATTEMPTS
    assert reply["result"]["acquire_refusals"] == len(acquired)
    assert reply["status"] == "error"
    assert reply["result"]["stop_reason"] == "speed control not acquired"
    assert reply["result"]["stop_confirmed"] is (odom == "still")


def test_refused_speed_control_leaves_the_card_ready_for_the_next_move():
    move, calls, procs, notified = card(json.dumps({"status": "error", "result": {
        "stop_reason": "speed control not acquired", "stop_basis": "at_rest", "stop_confirmed": True}}))
    move.dispatch("move", {"x_m": 0.3})
    procs[0].done.set()
    assert wait_for(lambda: notified)
    assert move.dispatch("move", {"x_m": 0.3})["state"] == "running"
    assert calls[-1][-1] != "stop_only"
    procs[-1].done.set()
    assert wait_for(lambda: len(notified) == 2)


class _Clock:
    def __init__(self):
        self.now = 0.0
    def __call__(self):
        return self.now
    def sleep(self, dt):
        self.now += dt


def test_acquire_keeps_asking_through_a_temporary_refusal():
    # One press must still move when the base refuses speed control for a few seconds.
    clock, asks = _Clock(), []
    def acquire():
        asks.append(clock.now)
        return clock.now >= 5.0
    assert worker.acquire_control(acquire, threading.Event(), clock=clock, sleep=clock.sleep) is None
    assert len(asks) > worker.ACQUIRE_ATTEMPTS and asks[-1] >= 5.0


def test_acquire_gives_up_after_the_window():
    clock = _Clock()
    refused = worker.acquire_control(lambda: False, threading.Event(), clock=clock, sleep=clock.sleep)
    assert refused >= worker.ACQUIRE_ATTEMPTS
    assert worker.ACQUIRE_WINDOW_S <= clock.now <= worker.ACQUIRE_WINDOW_S + worker.ACQUIRE_RETRY_S


def test_acquire_stops_asking_when_cancelled():
    clock, stop = _Clock(), threading.Event()
    def acquire():
        if clock.now >= 1.0:
            stop.set()
        return False
    assert worker.acquire_control(acquire, stop, clock=clock, sleep=clock.sleep) is None
    assert clock.now < 2.0


def test_at_rest_needs_a_fresh_still_pose():
    now = [0.0]
    feedback = worker.Feedback(clock=lambda: now[0])
    stamp = [0]
    def publish(x):
        stamp[0] += 1
        feedback.on_odom(SimpleNamespace(x=x, y=0.0, theta=0.0, timestamp_ns=stamp[0]))
    def sleep(dt, drift=0.0):
        now[0] += dt
        publish(0.1 + drift * now[0])
    assert worker.at_rest(feedback, clock=lambda: now[0], sleep=sleep)
    assert not worker.at_rest(feedback, clock=lambda: now[0], sleep=lambda dt: sleep(dt, 0.02))
    def silent(dt):
        now[0] += dt
    assert not worker.at_rest(feedback, clock=lambda: now[0], sleep=silent)


def test_worker_timeout_does_not_treat_normal_exit_as_stop_confirmation():
    move, _, procs, notified = card('{"status":"error","result":{"stop_confirmed":false}}')
    original = move._popen
    def popen(*args, **kwargs):
        proc = original(*args, **kwargs)
        wait = proc.wait
        first = True
        def timeout_once(timeout=None):
            nonlocal first
            if first:
                first = False
                raise subprocess.TimeoutExpired("worker", timeout)
            return wait(timeout)
        proc.wait = timeout_once
        return proc
    move._popen = popen
    move.dispatch("move", {"x_m": 0.5})
    assert wait_for(lambda: notified)
    result = notified[0][2]
    assert result["stop_reason"] == "worker_timeout" and result["stop_confirmed"] is False
    assert move.dispatch("move", {"x_m": 0.1})["state"] == "error"


class DeadbandBase(DelayedBase):
    """Cold-start chassis with command deadband and 10 Hz quantized feedback.

    A nonzero command below the deadband produces no motion. Unlike the original continuous
    kinematic model, this detects physical stops even when the controller never sends zero.
    The thresholds are simulation cases, not measurements of the real robot's deadband.
    """

    def __init__(self, dead_s, linear_deadband, **kwargs):
        self.linear_deadband = linear_deadband
        self.commands, self.trace = [], []
        self.next_pose = 0.0
        super().__init__(dead_s, **kwargs)

    def send(self, vx, vy, wz):
        self.commands.append((self.now, vx, vy, wz))
        if self.now < 2.0:
            return True  # wheel steering / motor wake-up
        if math.hypot(vx, vy) < self.linear_deadband:
            vx = vy = 0.0
        if abs(wz) < math.radians(1):
            wz = 0.0
        return super().send(vx, vy, wz)

    def sleep(self, dt):
        super().sleep(dt)
        self.trace.append((self.now, self.x, self.y, self.yaw, *self.v))

    def publish(self):
        if self.now + 1e-9 < self.next_pose:
            return
        self.next_pose = self.now + 0.1
        self.stamp += 1
        self.feedback.on_odom(SimpleNamespace(x=round(self.x, 3), y=round(self.y, 3),
            theta=round(math.remainder(self.yaw, math.tau), 4), timestamp_ns=self.stamp))


@pytest.mark.parametrize("dead_s", [0.3, 0.6, 1.0])
@pytest.mark.parametrize("deadband", [0.01, 0.018])
@pytest.mark.parametrize("goal", [(-0.2, 0, 0), (-0.5, 0, 0), (1, 0, 0), (0, 1, 0),
                                  (1, 1, 0), (0, 0, 90), (0, 0, -2)])
def test_no_physical_pause_or_speed_rebound_inside_an_approach(dead_s, deadband, goal):
    base = DeadbandBase(dead_s, deadband, lag_s=0.3, yaw=0)
    status, result = base.run(*goal, tuning=LOOSE)
    assert status == "completed", result
    translating = bool(goal[0] or goal[1])
    floor = worker.MIN_LINEAR if translating else worker.MIN_ANGULAR
    accel = worker.LINEAR_ACCEL if translating else worker.ANGULAR_ACCEL
    decel = worker.LINEAR_DECEL if translating else worker.ANGULAR_DECEL
    tolerance = LOOSE[0] if translating else LOOSE[1]
    # End at the first commanded settle, so an allowed final correction is not a false pause.
    end = next(i for i, c in enumerate(base.commands) if not any(c[1:]))
    approach = base.commands[:end]
    speeds = [math.hypot(c[1], c[2]) if translating else abs(c[3]) for c in approach]
    reached_floor = next(i for i, v in enumerate(speeds) if v >= floor - 1e-12)
    assert min(speeds[reached_floor:]) >= floor - 1e-12
    peak = speeds.index(max(speeds))
    lowest = speeds[peak]
    for speed in speeds[peak:]:
        # No repeated braking/re-acceleration cycle after the cruise peak.
        assert speed <= lowest + 1e-6
        lowest = min(lowest, speed)
    for previous, current, a, b in zip(speeds, speeds[1:], approach, approach[1:]):
        dt = b[0] - a[0]
        assert -decel * dt - 1e-10 <= current - previous <= accel * dt + 1e-10
    moving, pause_since = False, None
    for now, x, y, yaw, vx, vy, wz in base.trace:
        if now > base.commands[end][0]:
            break
        speed = math.hypot(vx, vy) if translating else abs(wz)
        error = math.hypot(goal[0] - x, goal[1] - y) if translating else abs(math.radians(goal[2]) - yaw)
        moving = moving or speed >= floor / 2
        if moving and error > tolerance and speed < floor / 4:
            pause_since = now if pause_since is None else pause_since
            assert now - pause_since < 0.2, (now, error, speed)
        else:
            pause_since = None
    # Check actual settled motion, not just the last reported/quantized pose.
    for _ in range(150):
        base.send(0, 0, 0)
        base.sleep(0.02)
    assert math.hypot(goal[0] - base.x, goal[1] - base.y) <= LOOSE[0]
    assert abs(math.radians(goal[2]) - base.yaw) <= LOOSE[1]
    assert base.now < 40  # includes 2 s wake-up, final settling and the extra 3 s coast above


@pytest.mark.parametrize("rpc_s", [0.012, 0.03])
def test_command_period_includes_rpc_time(rpc_s):
    base = Base()
    starts = []
    def send(*v):
        starts.append(base.now)
        base.sleep(rpc_s)
        return base.send(*v)
    controller = worker.Controller(base.feedback, send, lambda waking=False: None, threading.Event(),
                                   0.3, math.radians(30), clock=lambda: base.now, sleep=base.sleep)
    for _ in range(10):
        controller._command(0.1, 0, 0)
    # Adding a full 20 ms after a 30 ms RPC drops the old loop to 20 Hz; it should be ~33 Hz.
    assert [b - a for a, b in zip(starts, starts[1:])] == pytest.approx([max(rpc_s, 0.02)] * 9)
    assert controller.max_command_gap_s == pytest.approx(max(rpc_s, 0.02))


def test_progress_logs_expose_command_and_feedback_without_flooding(capsys):
    base = Base(yaw=0)
    status, result = base.run(0.5, 0, 0)
    assert status == "completed"
    lines = [s for s in capsys.readouterr().out.splitlines() if "drive kind=" in s]
    assert 2 <= len(lines) <= math.ceil(base.now / worker.PROGRESS_LOG_S) + 1
    assert all("left=" in s and "observed=" in s and "vx=" in s and "send_ms=" in s and "gap_ms=" in s
               for s in lines)
    assert result["max_command_gap_s"] == pytest.approx(0.02)


# Not 1 s: its 3.6 cm coast is beyond LEAD_MAX_S at the creep, so the zero is not at the coast.
@pytest.mark.parametrize("dead_s", [0.3, 0.6])
@pytest.mark.parametrize("goal", [(1, 0, 0), (0, 1, 0), (-0.5, 0, 0), (0, -0.3, 0)])
def test_translation_zeroes_by_the_learned_coast(dead_s, goal):
    # Formerly the zero came a fixed 1 cm short of the target; on the robot (154ecbd) 1 m moves
    # ended 0.2-1.1 cm short. Now it comes where the coast measured on an earlier move carries the
    # base: here a 2 cm/s creep with dead_s + 0.3 s of response, so 1-2.6 cm before the target.
    status, calibration = DeadbandBase(dead_s, 0.01, lag_s=0.3, yaw=0).run(*goal)
    assert calibration["brakes"][0]["learned"], calibration
    base = DeadbandBase(dead_s, 0.01, lag_s=0.3, yaw=0)
    status, result = base.run(*goal, tuning=(worker.POS_TOL, worker.YAW_TOL, learned(calibration)))
    assert status == "completed" and result["corrections"] == 0, result
    zero_at = next(c[0] for c in base.commands if c[0] > 2.0 and not any(c[1:]))
    x, y = next((x, y) for now, x, y, *_ in base.trace if now >= zero_at)
    coast = 0.02 * (dead_s + 0.3)
    assert abs(math.hypot(goal[0] - x, goal[1] - y) - coast) <= 0.006
    for _ in range(150):
        base.send(0, 0, 0)
        base.sleep(0.02)
    assert math.hypot(goal[0] - base.x, goal[1] - base.y) <= 0.005


class WakingBase(Base):
    """Base that reports the brake wake code and stays still until `wake_s` after the first command."""

    def __init__(self, wake_s, late_code_at=None, **kwargs):
        self.wake_s, self.late_code_at, self.first = wake_s, late_code_at, None
        super().__init__(**kwargs)

    def send(self, vx, vy, wz):
        if self.first is None and (vx or vy or wz):
            self.first = self.now
        awake = self.first is not None and self.now - self.first >= self.wake_s
        return super().send(*((vx, vy, wz) if awake else (0.0, 0.0, 0.0)))

    def exceptions(self):
        exceptions = worker.Exceptions()
        late = self.late_code_at is not None and self.now >= self.late_code_at
        waking = self.first is None or self.now - self.first < self.wake_s
        codes = [(2, 2), (116, 1)] if waking or late else [(116, 1)]
        exceptions.on_state(SimpleNamespace(robot_exception=SimpleNamespace(value=1 if waking or late else 0),
                                            exceptions=[SimpleNamespace(exception_moudle=m, exception_code=c)
                                                        for m, c in codes]))
        return exceptions


def _run_waking(base, x=0.3):
    controller = worker.Controller(base.feedback, base.send,
                                   lambda waking=False: base.exceptions().blocked(waking),
                                   threading.Event(), 0.3, math.radians(30),
                                   clock=lambda: base.now, sleep=base.sleep)
    return controller.run(x, 0, 0, 120)


def test_brake_wake_code_is_tolerated_until_the_base_moves():
    # On the robot (958b99a) the brake code was still set 2 s after the first command.
    status, result = _run_waking(WakingBase(wake_s=3.0))
    assert status == "completed", result


def test_wake_tolerance_ends_after_four_seconds_without_motion():
    base = WakingBase(wake_s=10.0)
    status, result = _run_waking(base)
    assert status == "error" and result["stop_reason"].startswith("chassis_exception"), result
    assert worker.WAKE_MAX_S <= base.now - base.first < worker.WAKE_MAX_S + 0.1


def test_brake_code_after_the_base_moved_stops_the_move():
    status, result = _run_waking(WakingBase(wake_s=0.5, late_code_at=2.5), x=1.0)
    assert status == "error" and result["stop_reason"].startswith("chassis_exception"), result


# Seen on the robot (248eddb) with relocalization failed: at rest, level 0 with these notices.
UNLOCALIZED_NOTICES = [(0, 1), (4, 1), (311, 1)]


class NoticeBase(WakingBase):
    """Waking base that also carries persistent notices, reported at level 0 while resting.

    One Exceptions instance sees every sample, as the worker's subscription does."""

    def __init__(self, wake_s, notices=(), wake_extra=(), **kwargs):
        self.notices, self.wake_extra = list(notices), list(wake_extra)
        self.tracker = worker.Exceptions()
        super().__init__(wake_s, **kwargs)

    def exceptions(self):
        waking = self.first is not None and self.now - self.first < self.wake_s
        codes = [(116, 1)] + self.notices + ([(2, 2)] + self.wake_extra if waking else [(2, 7)] if self.first is None else [])
        self.tracker.on_state(SimpleNamespace(
            robot_exception=SimpleNamespace(value=1 if waking else 0),
            exceptions=[SimpleNamespace(exception_moudle=m, exception_code=c) for m, c in codes]))
        return self.tracker


def test_wake_is_tolerated_with_notices_already_present_at_rest():
    status, result = _run_waking(NoticeBase(wake_s=1.5, notices=UNLOCALIZED_NOTICES))
    assert status == "completed", result


def test_wake_does_not_tolerate_a_code_absent_at_rest():
    base = NoticeBase(wake_s=1.5, notices=UNLOCALIZED_NOTICES, wake_extra=[(122, 2)])
    status, result = _run_waking(base)
    assert status == "error" and "(122, 2)" in result["stop_reason"], result


def test_notices_are_not_tolerated_without_a_level_zero_sample():
    exceptions = worker.Exceptions()
    exceptions.on_state(SimpleNamespace(robot_exception=SimpleNamespace(value=1), exceptions=[
        SimpleNamespace(exception_moudle=m, exception_code=c) for m, c in [(2, 2), (311, 1)]]))
    assert exceptions.blocked(waking=True)


def _sample(exceptions, level, codes):
    exceptions.on_state(SimpleNamespace(robot_exception=SimpleNamespace(value=level), exceptions=[
        SimpleNamespace(exception_moudle=m, exception_code=c) for m, c in codes]))


def test_start_waits_for_a_braking_base_to_return_to_level_zero():
    # Seen on the robot (7ac807e): a move sent right after the previous one stopped was refused
    # because the new worker only saw the post-stop brake at level 1.
    exceptions, now = worker.Exceptions(), [0.0]
    braking = [(0, 1), (2, 2), (4, 1), (116, 1), (311, 1)]
    resting = [(0, 1), (2, 7), (4, 1), (116, 1), (311, 1)]
    _sample(exceptions, 1, braking)

    def sleep(dt):
        now[0] += dt
        if now[0] >= 1.5:
            _sample(exceptions, 0, resting)

    worker.wait_for_rest(exceptions, threading.Event(), clock=lambda: now[0], sleep=sleep)
    assert exceptions.blocked() is None and now[0] < 1.6
    _sample(exceptions, 1, braking)  # the wake that follows is now tolerated
    assert exceptions.blocked(waking=True) is None


def test_start_wait_gives_up_after_the_rest_window():
    exceptions, now = worker.Exceptions(), [0.0]
    _sample(exceptions, 1, [(2, 2), (311, 1)])

    def sleep(dt):
        now[0] += dt

    worker.wait_for_rest(exceptions, threading.Event(), clock=lambda: now[0], sleep=sleep)
    assert exceptions.blocked() and worker.REST_WAIT_S <= now[0] < worker.REST_WAIT_S + 0.1


def test_start_does_not_wait_on_a_level_two_fault():
    exceptions, now = worker.Exceptions(), [0.0]
    _sample(exceptions, 2, [(2, 2)])
    worker.wait_for_rest(exceptions, threading.Event(), clock=lambda: now[0],
                         sleep=lambda dt: now.__setitem__(0, now[0] + dt))
    assert now[0] == 0.0


def test_a_braking_base_with_only_wake_codes_starts_at_once():
    # Seen on the robot (4126c0a): after a stop the base holds (2, 2) at level 1 for more than
    # 4 s, so waiting for level 0 refused a move sent right after the previous one.
    exceptions, now = worker.Exceptions(), [0.0]
    _sample(exceptions, 1, [(2, 2), (116, 1)])
    worker.wait_for_rest(exceptions, threading.Event(), clock=lambda: now[0],
                         sleep=lambda dt: now.__setitem__(0, now[0] + dt))
    assert now[0] == 0.0 and exceptions.blocked(waking=True) is None


def test_carried_resting_notices_let_a_braking_base_start_at_once():
    exceptions, now = worker.Exceptions(resting=[(0, 1), (2, 7), (4, 1), (116, 1), (311, 1)]), [0.0]
    _sample(exceptions, 1, [(0, 1), (2, 2), (4, 1), (116, 1), (311, 1)])
    worker.wait_for_rest(exceptions, threading.Event(), clock=lambda: now[0],
                         sleep=lambda dt: now.__setitem__(0, now[0] + dt))
    assert now[0] == 0.0 and exceptions.blocked(waking=True) is None
    _sample(exceptions, 1, [(2, 2), (116, 1), (122, 2)])  # a code never seen at rest still stops
    assert exceptions.blocked(waking=True)


@pytest.mark.parametrize("raw, expected", [
    (None, None), ("null", None), ("[[311, 1], [116, 1]]", frozenset({(311, 1), (116, 1)})),
    ("[]", frozenset()), ("garbage", None), ("[[1]]", None), ("5", None)])
def test_carried_resting_parsing(raw, expected):
    environ = {} if raw is None else {worker.RESTING_ENV: raw}
    assert worker.carried_resting(environ) == expected


def _braking_worker(tmp_path, resting):
    lib = tmp_path / "lib"
    lib.mkdir()
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    (lib / "exception.py").write_text(textwrap.dedent("""
        import threading, time, types
        def has_exception_dev(): return True
        def exception_state(cb):
            codes = [types.SimpleNamespace(exception_moudle=m, exception_code=c)
                     for m, c in [(2, 2), (116, 1), (311, 1)]]
            def run():
                while True:  # still braking after the previous stop, with a resting notice
                    cb(types.SimpleNamespace(robot_exception=1, exceptions=codes))
                    time.sleep(0.05)
            threading.Thread(target=run, daemon=True).start()
    """))
    read_fd, write_fd = os.pipe()
    env = {**os.environ, "PYTHONPATH": os.pathsep.join((str(lib), str(DRIVER.parents[1])))}
    env.pop(worker.RESTING_ENV, None)
    if resting is not None:
        env[worker.RESTING_ENV] = json.dumps(resting)
    began = time.monotonic()
    proc = subprocess.run(
        [sys.executable, "-P", str(DRIVER / "relative_move_worker.py"), "127.0.0.1", "9003",
         "0", "0", "0", "0.3", "30", "20", str(write_fd)],
        env=env, pass_fds=(write_fd,), capture_output=True, timeout=30)
    os.close(write_fd)
    with os.fdopen(read_fd) as results:
        reply = json.loads(results.read())
    assert proc.returncode == 0, proc.stderr
    return reply, time.monotonic() - began


def test_worker_starts_on_a_braking_base_with_carried_resting_notices(tmp_path):
    reply, took = _braking_worker(tmp_path, [[2, 7], [116, 1], [311, 1]])
    assert reply["status"] == "completed", reply
    assert took < worker.REST_WAIT_S
    assert reply["resting_codes"] == [[2, 7], [116, 1], [311, 1]]  # handed on to the next worker


def test_worker_refuses_unknown_level_one_codes_without_a_resting_sample(tmp_path):
    reply, took = _braking_worker(tmp_path, None)
    assert reply["status"] == "error" and "(311, 1)" in reply["result"]["stop_reason"], reply
    assert took >= worker.REST_WAIT_S and "resting_codes" not in reply


def test_card_hands_the_last_resting_notices_to_the_next_worker():
    envs, procs = [], []
    replies = iter([
        {"status": "completed", "result": {"stop_reason": "target_reached", "stop_confirmed": True},
         "resting_codes": [[2, 7], [116, 1], [311, 1]]},
        {"status": "completed", "result": {"stop_reason": "target_reached", "stop_confirmed": True}},
        {"status": "completed", "result": {"stop_reason": "target_reached", "stop_confirmed": True}},
    ])

    def popen(argv, **kwargs):
        envs.append(kwargs["env"])
        procs.append(FakeProc(json.dumps(next(replies)) + "\n", int(argv[11])))
        procs[-1].done.set()
        return procs[-1]

    notified = []
    move = served(HeliosRelativeMove(dict(ENABLED), popen=popen, notify=lambda *a: notified.append(a)))
    for _ in range(3):
        assert move.dispatch("move", {"x_m": 0.1})["state"] == "running"
        assert wait_for(lambda: move._proc is None)
    assert json.loads(envs[0]["HELIOS_RESTING_CODES"]) is None
    assert json.loads(envs[1]["HELIOS_RESTING_CODES"]) == [[2, 7], [116, 1], [311, 1]]
    # A worker that reports none (e.g. it never connected) keeps the last known notices.
    assert json.loads(envs[2]["HELIOS_RESTING_CODES"]) == [[2, 7], [116, 1], [311, 1]]
    assert wait_for(lambda: len(notified) == 3)  # posted just after the worker is reaped
    assert all("resting_codes" not in n[2] for n in notified)  # internal only


def test_completion_waits_for_the_response_that_carries_the_action_id():
    # Review of e111fbc: a worker that finishes before the MCP response is sent must not post
    # its ACP completion first; Agent Core drops completions for unregistered action ids.
    notified, procs = [], []

    def popen(argv, **kwargs):
        procs.append(FakeProc('{"status": "error", "result": {"stop_reason": "feedback_unavailable", '
                              '"stop_confirmed": true}}\n', int(argv[11])))
        procs[-1].done.set()  # the worker has already exited
        return procs[-1]

    move = HeliosRelativeMove(dict(ENABLED), popen=popen, notify=lambda *a: notified.append(a))
    reply = move.dispatch("move", {"x_m": 0.1})
    # The handler only calls response_sent for strings that carry the mark.
    from common.vendor_runtime import marked_strings
    assert marked_strings(reply) == [reply["action_id"]]
    assert json.loads(json.dumps(reply))["action_id"] == reply["action_id"]
    assert wait_for(lambda: move._proc is None)  # the outcome is known ...
    threading.Event().wait(0.2)
    assert notified == []  # ... but held until the response is out
    move.response_sent(reply["action_id"])
    assert wait_for(lambda: len(notified) == 1)
    assert notified[0][0] == reply["action_id"] and notified[0][1] == "error"
    assert move._responses == {}


def test_completion_is_posted_even_if_response_sent_never_arrives(monkeypatch):
    monkeypatch.setattr("rokae.helios.relative_move.RESPONSE_WAIT_S", 0.2)
    notified = []

    def popen(argv, **kwargs):
        proc = FakeProc('{"status": "completed", "result": {"stop_confirmed": true}}\n', int(argv[11]))
        proc.done.set()
        return proc

    move = HeliosRelativeMove(dict(ENABLED), popen=popen, notify=lambda *a: notified.append(a))
    reply = move.dispatch("move", {"x_m": 0.1})
    assert wait_for(lambda: len(notified) == 1) and notified[0][0] == reply["action_id"]
    assert move._responses == {}


def test_bundle_calls_response_sent_after_the_mcp_reply():
    import http.client
    from http.server import ThreadingHTTPServer
    from common.vendor_runtime import DriverBundle, make_handler
    from rokae.helios.relative_move import ActionId

    order = []

    class Card:
        def get_tools(self):
            return [{"name": "act", "type": "actuator", "inputSchema": {}}]

        def dispatch(self, action, args):
            return {"state": "running", "action_id": ActionId("a1"), "note": "plain"}

        def response_sent(self, action_id):
            order.append(("response_sent", action_id))

    bundle = DriverBundle([Card()])
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(lambda: bundle, "t", "t"))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        conn = http.client.HTTPConnection("127.0.0.1", server.server_address[1], timeout=5)
        conn.request("POST", "/mcp", json.dumps({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                                                 "params": {"name": "act", "arguments": {"action": "go"}}}),
                     {"Content-Type": "application/json"})
        body = json.loads(conn.getresponse().read())
        order.append(("reply", None))
        assert json.loads(body["result"]["content"][0]["text"])["action_id"] == "a1"
        assert wait_for(lambda: ("response_sent", "a1") in order)
        assert [o for o in order if o[0] == "response_sent"] == [("response_sent", "a1")]  # only the marked id
    finally:
        server.shutdown()


def test_stop_move_returns_at_once_and_completes_through_acp(monkeypatch):
    # Review of 73725fb: a confirmed stop can take 10-15 s, beyond a synchronous call.
    move, _, procs, notified = card(hang=True)
    monkeypatch.setattr("rokae.helios.relative_move.STOP_GRACE_S", 0.3)
    move.dispatch("move", {"x_m": 0.3})
    started = time.monotonic()
    reply = move.dispatch("stop_move", {})
    assert time.monotonic() - started < 0.1
    assert reply["state"] == "stopping" and reply["action_id"].startswith("helios_stop_")
    assert move.dispatch("move", {"x_m": 0.1})["error"]  # the base stays busy while stopping
    assert wait_for(lambda: any(n[0] == reply["action_id"] for n in notified))
    assert procs[0].killed


class RestingBase(Base):
    """Robot-like base (see the 154ecbd field results): it brakes once at rest, discards commands
    for `wake_s` when started again, then follows them after a short dead time and lag. Localization
    arrives at 10 Hz, millimetre-quantized, optionally with Gaussian jitter."""

    def __init__(self, wake_s=2.0, dead_s=0.05, lag_s=0.08, jitter_m=0.0, seed=1, **kwargs):
        import random
        self.wake_s, self.dead_s, self.jitter = wake_s, dead_s, jitter_m
        self.rng = random.Random(seed)
        self.queue, self.asleep, self.wake_until, self.rest_since = [], True, None, None
        self.next_loc = 0.0
        super().__init__(lag_s=lag_s, **kwargs)

    def publish(self):
        super().publish()
        if self.now + 1e-9 >= self.next_loc:
            self.next_loc = self.now + 0.1
            j = self.jitter
            self.feedback.on_loc(SimpleNamespace(
                x=round(self.x + self.rng.gauss(0, j), 3), y=round(self.y + self.rng.gauss(0, j), 3),
                theta=round(math.remainder(self.yaw, math.tau), 4), timestamp_ns=self.stamp,
                status=0, confidence=1.0))

    def send(self, vx, vy, wz):
        if any((vx, vy, wz)) and self.asleep and self.wake_until is None:
            self.wake_until = self.now + self.wake_s
        if self.wake_until is not None:
            if self.now < self.wake_until:
                return True  # discarded while waking
            self.asleep, self.wake_until = False, None
        if self.asleep:
            return True
        if any((vx, vy, wz)):
            self.rest_since = None
        self.queue.append((self.now + self.dead_s, (vx, vy, wz)))
        return True

    def sleep(self, dt):
        while self.queue and self.queue[0][0] <= self.now:
            self.command = self.queue.pop(0)[1]
        super().sleep(dt)
        if not any(any(c) for _, c in self.queue) and not any(self.command) and max(map(abs, self.v)) < 1e-4:
            self.rest_since = self.now if self.rest_since is None else self.rest_since
            self.asleep = self.asleep or self.now - self.rest_since > 0.5
        else:
            self.rest_since = None

    def move(self, goal, coast=None):
        """One worker's move from where the base stands; returns status, result and the TRUE
        endpoint error (metres, degrees) once everything has come to rest."""
        self.feedback, self.next_loc = worker.Feedback(clock=lambda: self.now), 0.0
        self.publish()
        start = (self.x, self.y, self.yaw)
        status, result = self.run(*goal, tuning=(worker.POS_TOL, worker.YAW_TOL, coast or {}))
        for _ in range(150):
            self.send(0, 0, 0)
            self.sleep(0.02)
        forward, left = worker.rotate(self.x - start[0], self.y - start[1], -start[2])
        turned = math.degrees(math.remainder(self.yaw - start[2] - math.radians(goal[2]), math.tau))
        return status, result, math.hypot(forward - goal[0], left - goal[1]), turned


@pytest.mark.parametrize("calibration,goal", [
    ((1, 0, 0), (1, 0, 0)), ((-1, 0, 0), (-1, 0, 0)), ((0, 1, 0), (0, 1, 0)), ((0, -0.5, 0), (0, -0.5, 0)),
    ((0, 0, 90), (0, 0, 90)), ((0, 0, -90), (0, 0, -90)), ((1, 1, 90), (1, 1, 90)),
    # A turn this small never runs the LEARN_RUN_S a coast is learned from: calibrate on a larger one.
    ((0, 0, 30), (0, 0, 5)), ((0, 0, -30), (0, 0, -2))])
def test_the_next_move_zeroes_by_the_coast_the_last_one_measured(calibration, goal):
    # Previously translation zeroed 1 cm short and turns anywhere inside 1.5°: on a base that
    # coasts a few millimetres (154ecbd: 1 m ended 0.2-1.1 cm short, turns up to 1.25° off).
    base = RestingBase()
    status, first, *_ = base.move(calibration)
    assert status == "completed", first
    assert first["tolerance"] == {"position_m": worker.POS_TOL,
                                  "heading_deg": round(math.degrees(worker.YAW_TOL), 2)}
    assert first["pose_source"] == "localization"
    assert any(b["learned"] for b in first["brakes"]) and first["coast_lead_s"]
    status, second, position, heading = base.move(goal, learned(first))
    assert status == "completed" and second["corrections"] == 0, second
    assert second["startup_time_s"] >= 2.0  # the base had braked and woke again
    assert position <= 0.003 and abs(heading) <= 0.15, (position, heading)


def test_zero_allows_for_travel_since_the_last_localization_sample():
    base, coast, unseen = RestingBase(), {}, []
    for goal in [(1, 0, 0), (0.5, 0, 0), (0.3, 0, 0), (0, 0, 90), (0, 0, 45), (0, 0, 30)]:
        status, result, position, heading = base.move(goal, coast)
        assert status == "completed", result
        coast = learned(result) | coast
        unseen += [b["unseen"] / b["speed"] for b in result["brakes"]]
    # 10 Hz samples: up to one period (plus a loop) of travel at the commanded speed.
    assert any(u > 0 for u in unseen) and max(unseen) <= 0.1 + 2 / worker.RATE_HZ + 1e-9


def test_short_corrections_steer_this_move_but_are_not_learned():
    base = DelayedBase(0.5, lag_s=0.5)
    status, result = base.run(0.5, 0, 0)
    assert status == "completed" and result["corrections"] >= 1, result
    main, *corrections = result["brakes"]
    assert main["learned"] and not any(b["learned"] for b in corrections)
    # The correction zeroed by the coast measured on the main approach, not the 0.15 s default.
    assert corrections[0]["predicted_coast"] > 0.01
    assert result["coast_lead_s"] == {"forward": main["lead_s"]}


@pytest.mark.parametrize("goal", [(1, 0, 0), (0, -1, 0), (0, 0, 90), (0, 0, -2), (1, 1, 90)])
def test_jittery_localization_still_settles(goal):
    # Single-sample stillness checks never saw a 2 mm-jitter base as settled; window means do.
    base = RestingBase(jitter_m=0.002)
    status, result, position, heading = base.move(goal)
    assert status == "completed", result
    assert position <= worker.POS_TOL and abs(heading) <= math.degrees(worker.YAW_TOL)


def test_lead_time_falls_back_to_the_same_kind_then_the_default():
    base = Base()
    controller = worker.Controller(base.feedback, base.send, lambda waking=False: None,
                                   threading.Event(), 0.3, 1.0, tuning=(0.01, 0.01, {
                                       "forward": [0.2, 0.9, 0.3], "left": [0.5], "ccw": [0.4]}))
    assert controller.lead_s("forward") == 0.3          # median of its own
    assert controller.lead_s("left") == 0.5
    assert controller.lead_s("backward") == pytest.approx(0.4)  # median of all linear samples
    assert controller.lead_s("cw") == 0.4
    empty = worker.Controller(base.feedback, base.send, lambda waking=False: None,
                              threading.Event(), 0.3, 1.0, tuning=(0.01, 0.01, {}))
    assert empty.lead_s("right") == worker.DEFAULT_LEAD_S["linear"]
    assert empty.lead_s("cw") == worker.DEFAULT_LEAD_S["angular"]


@pytest.mark.parametrize("raw,expected", [
    (None, (worker.POS_TOL, worker.YAW_TOL, {})),
    ("not json", (worker.POS_TOL, worker.YAW_TOL, {})),
    ('[1, 2]', (worker.POS_TOL, worker.YAW_TOL, {})),
    ('{"position_tolerance_m": 0.02, "heading_tolerance_deg": 1}', (0.02, math.radians(1), {})),
    ('{"position_tolerance_m": 0.001, "heading_tolerance_deg": 10}', (worker.POS_TOL, worker.YAW_TOL, {})),
    ('{"position_tolerance_m": true, "heading_tolerance_deg": "1"}', (worker.POS_TOL, worker.YAW_TOL, {})),
    ('{"coast_lead_s": {"forward": [0.1, 0.2, 0.3, 0.4], "cw": [0.2, -1, 2, true, "x"], '
     '"up": [0.1], "left": 0.2, "right": []}}',
     (worker.POS_TOL, worker.YAW_TOL, {"forward": [0.2, 0.3, 0.4], "cw": [0.2]})),
])
def test_tuning_from_the_card_is_validated(raw, expected):
    environ = {} if raw is None else {worker.TUNING_ENV: raw}
    assert worker.carried_tuning(environ) == expected


def test_card_hands_tolerances_and_learned_coast_to_the_next_worker():
    envs, procs = [], []
    brakes = [{"axis": "forward", "lead_s": 0.31, "learned": True},
              {"axis": "backward", "lead_s": 0.9, "learned": False},     # a short correction
              {"axis": "ccw", "lead_s": 0.27, "learned": True},
              {"axis": "up", "lead_s": 0.2, "learned": True},            # unknown axis
              {"axis": "cw", "lead_s": 9.0, "learned": True},            # out of range
              {"axis": "left", "lead_s": True, "learned": True}, "junk"]
    replies = iter([{"status": "completed", "result": {"stop_confirmed": True, "brakes": brakes}}]
                   + [{"status": "completed", "result": {"stop_confirmed": True, "brakes": [
                       {"axis": "forward", "lead_s": v, "learned": True}]}} for v in (0.1, 0.2, 0.3)]
                   + [{"status": "completed", "result": {"stop_confirmed": True}}])

    def popen(argv, **kwargs):
        envs.append(json.loads(kwargs["env"]["HELIOS_RELATIVE_TUNING"]))
        procs.append(FakeProc(json.dumps(next(replies)) + "\n", int(argv[11])))
        procs[-1].done.set()
        return procs[-1]

    move = served(HeliosRelativeMove({"relative_position_tolerance_m": 0.015,
                                      "relative_heading_tolerance_deg": 0.8},
                                     popen=popen, notify=lambda *a: None))
    for _ in range(5):
        assert move.dispatch("move", {"x_m": 0.1})["state"] == "running"
        assert wait_for(lambda: move._proc is None)
    assert envs[0] == {"position_tolerance_m": 0.015, "heading_tolerance_deg": 0.8, "coast_lead_s": {}}
    assert envs[1]["coast_lead_s"] == {"forward": [0.31], "ccw": [0.27]}
    assert envs[4]["coast_lead_s"] == {"forward": [0.1, 0.2, 0.3], "ccw": [0.27]}  # the last three


@pytest.mark.parametrize("key,value", [("relative_position_tolerance_m", 0.001),
                                       ("relative_position_tolerance_m", 0.2),
                                       ("relative_heading_tolerance_deg", 0.1),
                                       ("relative_heading_tolerance_deg", 10),
                                       ("relative_heading_tolerance_deg", float("nan")),
                                       ("relative_position_tolerance_m", True)])
def test_rejects_tolerances_outside_what_the_worker_accepts(key, value):
    with pytest.raises(ValueError, match=key):
        HeliosRelativeMove({key: value})


def test_tool_description_states_the_configured_tolerances():
    tool = HeliosRelativeMove({"relative_position_tolerance_m": 0.02,
                               "relative_heading_tolerance_deg": 1}).get_tools()[0]
    assert "2 cm and 1°" in tool["description"]
    assert "2 cm and 1°" in tool["inputSchema"]["x-action-params"]["move"]["description"]
    assert "1 cm and 0.5°" in HeliosRelativeMove({}).get_tools()[0]["description"]
    # The card's bounds are the worker's.
    assert (worker.POS_TOL_BOUNDS[0], worker.POS_TOL_BOUNDS[1]) == (0.003, 0.05)
    assert [round(math.degrees(v), 6) for v in worker.YAW_TOL_BOUNDS] == [0.2, 5.0]
