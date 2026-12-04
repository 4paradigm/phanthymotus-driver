"""Closed-loop chassis tests run without vendor libraries, ROS or a robot."""

from collections import deque
import math
import json
import textwrap
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml


def test_card_is_packaged_and_registered():
    root = Path(__file__).resolve().parents[1] / "rokae/helios"
    cards = yaml.safe_load((root / "driver.yaml").read_text())["cards"]
    assert {"name": "loco_relative_move", "type": "actuator"} in cards
    assert "HeliosRelativeMove(" in (root / "main.py").read_text()
    for name in ("relative_move.py", "relative_controller.py", "relative_feedback.py"):
        assert name in (root / "Dockerfile").read_text()


class SimulatedSDK:
    """World truth plus wheel slip, stiction, lag and delayed 10 Hz laser poses."""

    Twist = Vector3 = SimpleNamespace

    def __init__(self):
        from rokae.helios.relative_feedback import Feedback, Pose

        self.ticks = 100
        self.start = self.truth = Pose(1.2, -0.7, 2.9)
        self.feedback = Feedback(clock=self.clock)
        self.command = (0, 0, 0)
        self.velocity = [0, 0, 0]
        self.history = []
        self.commands = []
        self.loc = self.odom = True
        self.frozen = self.disturb = self.disturbed = False
        self.skid_ticks = 0
        self.brake_limits = None
        self.status = 0
        self.confidence = 1.0
        self.exception = 0
        self.codes = frozenset()
        self.cancel_at = math.inf
        self.acquired = self.released = 0
        self.change = lambda: None
        self.events = []
        for _ in range(15):
            self.step(0.02)

    def clock(self):
        return self.ticks * 0.02

    def set_third_speed_ctrl(self):
        self.acquired += 1
        return True

    def close_third_speed_ctrl(self):
        self.released += 1

    def send_third_expected_speed(self, twist):
        self.command = (twist.linear.x, twist.linear.y, twist.angular.z)
        self.commands.append(self.command)
        return True

    def step(self, dt):
        from rokae.helios.relative_feedback import Pose

        self.ticks += 1
        self.change()
        # The wheel response remains above zero after braking; lateral travel
        # loses 13% to slip and the laser sees the actual world trajectory.
        for i, demand in enumerate(self.command):
            if abs(demand) < (0.01, 0.01, math.radians(0.8))[i]:
                demand = 0
            change = min(1, dt / 0.09) * (demand - self.velocity[i])
            if self.brake_limits and change * self.velocity[i] < 0:
                limit = self.brake_limits[i] * dt
                change = max(-limit, min(limit, change))
            self.velocity[i] += change
        if self.frozen:
            self.velocity = [0, 0, 0]
        vx, vy, w = self.velocity
        self.truth = self.truth.compose(dt * vx * 0.97, dt * vy * 0.87, dt * w * 1.08)
        if self.disturb and not self.disturbed and self.command == (0, 0, 0) and abs(w) > 0.01:
            self.skid_ticks = 10
            self.disturbed = True
        if self.skid_ticks:
            # An extra 5 cm and 12 degrees over 200 ms after braking.
            self.truth = self.truth.compose(0, 0.005, math.radians(1.2))
            self.skid_ticks -= 1
        self.history.append(self.truth)
        stamp = self.ticks * 20_000_000
        wheel = self.truth.relative_to(self.start)
        od = Pose(7, 4, -1.3).compose(wheel.x * 1.02, wheel.y * 1.03, wheel.yaw * 0.94)
        if self.odom:
            self.feedback.on_odom(
                SimpleNamespace(
                    timestamp_ns=stamp,
                    x=od.x,
                    y=od.y,
                    theta=math.remainder(od.yaw, 2 * math.pi),
                    vx=vx,
                    vy=vy,
                    w=w,
                )
            )
        if self.loc and self.ticks % 5 == 0 and len(self.history) > 2:
            laser = self.history[-3]
            noise = 0.00015 * math.sin(self.ticks)
            self.feedback.on_loc(
                SimpleNamespace(
                    timestamp_ns=stamp - 40_000_000,
                    x=laser.x + noise,
                    y=laser.y - noise,
                    theta=math.remainder(laser.yaw + noise, 2 * math.pi),
                    status=self.status,
                    confidence=self.confidence,
                )
            )

    def run(self, x=0, y=0, angle=0, budget=None, lateral=True, corrections=5):
        from dataclasses import asdict
        from rokae.helios.relative_sdk import SpeedSession
        from rokae.helios.relative_controller import Limits
        from rokae.helios.relative_worker import run_relative

        from rokae.helios.relative_sdk import Worker

        worker = Worker(self, self.events.append, 50, clock=self.clock)
        worker.relative_feedback = self.feedback
        worker._requires_exception_state = True

        def refresh():
            worker.exception_level = self.exception
            worker._active_exceptions = self.codes

        def step(dt):
            self.step(dt)
            refresh()

        self.refresh_exceptions = refresh
        worker._session = SpeedSession(self, 50, self.clock, step)
        refresh()
        limits = Limits(corrections=corrections)
        request = dict(
            limits=asdict(limits),
            duration_s=limits.budget(x, y, angle) if budget is None else budget,
            x_m=x,
            y_m=y,
            yaw_deg=angle,
            lateral=lateral,
        )
        stop = SimpleNamespace(is_set=lambda: self.clock() >= self.cancel_at)
        run_relative(worker, "sim", stop, request)
        done = self.events[-1]
        assert done["event"] == "move_done"
        if self.acquired:
            assert self.released == self.acquired
            assert self.commands[-5:] == [(0, 0, 0)] * 5
        return done["status"], done["relative_result"]


@pytest.mark.parametrize(
    "x,y,angle",
    [
        (0, 0, 30),
        (0, 0, -30),
        (0, 0, 90),
        (0, 0, -90),
        (0, 0, 180),
        (0, 0, -180),
        (0, 0, 360),
        (0, 0, -360),
        (1, 0, 0),
        (-0.5, 0, 0),
        (0, 0.5, 0),
        (0, -0.5, 0),
        (0.5, 0.5, 0),
        (0.5, -0.5, 90),
        (5, 0, 0),
        (0.05, 0, 0),
        (0, 0, 0),
    ],
)
def test_world_endpoint_against_independent_truth(x, y, angle):
    plant = SimulatedSDK()
    state, result = plant.run(x, y, angle)
    assert state == "completed", result
    actual = plant.truth.relative_to(plant.start)
    assert math.hypot(actual.x - x, actual.y - y) <= 0.03
    assert abs(math.degrees(actual.yaw) - angle) <= 1.5
    assert result["pose_source"] == "localization" and result["frame"] == "map"
    assert result["stop_reason"] == "target_reached" and "settle" in result["phases"]
    assert set(result["error"]) == {"position_m", "forward_m", "left_m", "yaw_deg"}
    assert max(math.hypot(a, b) for a, b, _ in plant.commands) <= 0.30001
    if angle:
        assert max(abs(w) for _, _, w in plant.commands) <= math.radians(30.0001)


def test_corrects_settled_skid_and_overshoot():
    plant = SimulatedSDK()
    plant.disturb = True
    status, result = plant.run(angle=90)
    assert plant.disturbed and status == "completed", result
    assert result["corrections"] >= 2 and "correct_position" in result["phases"]
    assert "correct_yaw" in result["phases"] and any(w < 0 for _, _, w in plant.commands)
    assert max(math.degrees(p.yaw - plant.start.yaw) for p in plant.history) > 97
    assert math.hypot(plant.truth.x - plant.start.x, plant.truth.y - plant.start.y) <= 0.03
    assert abs(math.degrees(plant.truth.yaw - plant.start.yaw) - 90) <= 1.5


@pytest.mark.parametrize(
    "cause",
    [
        "no_progress",
        "timeout",
        "cancelled",
        "chassis_exception",
        "feedback_unavailable",
        "tolerance_not_reached",
    ],
)
def test_errors_and_cancellation_always_release(cause):
    plant = SimulatedSDK()
    budget = None
    count = 5
    if cause == "no_progress":
        plant.frozen = True
    elif cause == "timeout":
        budget = 0.3
    elif cause == "cancelled":
        plant.cancel_at = plant.clock() + 0.4
    elif cause == "chassis_exception":
        plant.change = lambda: setattr(plant, "exception", int(plant.clock() > 3))
    elif cause == "feedback_unavailable":
        plant.change = lambda: setattr(plant, "odom", False) or setattr(plant, "loc", False)
    else:
        count, plant.disturb = 0, True
    status, result = plant.run(angle=90, budget=budget, corrections=count)
    assert result["stop_reason"] == cause
    assert status == ("cancelled" if cause == "cancelled" else "error")


@pytest.mark.parametrize("fault", ["status", "confidence", "stale", "jump"])
def test_source_switch_and_recovery_keep_target_and_pose_continuous(fault):
    plant = SimulatedSDK()

    def change():
        failed = 4 <= plant.clock() < 5
        if fault == "status":
            plant.status = 6 if failed else 0
        elif fault == "confidence":
            plant.confidence = 0.1 if failed else 1.0
        elif fault == "stale":
            plant.loc = not failed
        elif fault == "jump" and plant.ticks == 200:
            plant.feedback.on_loc(
                SimpleNamespace(
                    timestamp_ns=plant.ticks * 20_000_000 - 50_000_000,
                    x=16.0,
                    y=7.0,
                    theta=3.0,
                    status=0,
                    confidence=1.0,
                )
            )

    plant.change = change
    state, result = plant.run(x=1)
    assert state == "completed", result
    assert result["pose_sources"] == ["localization", "odometry"]
    progress = [e["result"] for e in plant.events if e["event"] == "relative_progress"]
    for p, q in zip(progress, progress[1:]):
        assert p["target"] == q["target"]
        a, b = p["final_pose"], q["final_pose"]
        assert math.hypot(a["x_m"] - b["x_m"], a["y_m"] - b["y_m"]) < 0.15


def test_odom_only_starts_at_local_origin_and_lateral_toggle():
    plant = SimulatedSDK()
    plant.loc = False
    for _ in range(20):
        plant.step(0.02)
    state, result = plant.run(x=-0.5, lateral=False)
    assert state == "completed" and result["frame"] == "start_odometry"
    assert result["start_pose"] == {"x_m": 0, "y_m": 0, "yaw_deg": 0}
    assert all(vy == 0 for _, vy, _ in plant.commands)


class FakeLink:
    def __init__(self):
        self.sent = []
        self.exception_level = 0
        self.exception_supported = True
        self.exception_seen = True
        self.started = 0
        self.killed = 0
        self.closed = 0
        self.available = (True, "/opt/vmr-sdk/lib")

    def sdk_status(self):
        return self.available

    def ensure_started(self):
        if not self.available[0]:
            raise RuntimeError(self.available[1])
        self.started += 1

    def running(self):
        return self.started > 0

    def wait_exception_state(self, timeout_s=None):
        return self.exception_seen

    def send(self, message):
        self.sent.append(message)

    def kill(self):
        self.killed += 1

    def close(self):
        self.closed += 1


def card(config=None):
    from rokae.helios.relative_move import HeliosRelativeMove
    link = FakeLink()
    notes = []
    relative = HeliosRelativeMove({"chassis_motion_enabled": True, **(config or {})},
                                 link=link, notify=lambda *args: notes.append(args))
    return relative, link, notes


def test_standard_plugin_constructor_and_tool_prefix():
    from rokae.helios.relative_move import HeliosRelativeMove

    relative = HeliosRelativeMove(plugin_config={}, namespace="helios", executor=object())
    assert relative.get_tools()[0]["name"] == relative.PREFIX == "loco_relative_move"


def test_canvas_stop_returns_idle_while_physical_cancellation_is_pending():
    relative, link, notes = card()
    try:
        move = relative.dispatch("rotate", {"angle_deg": 30})
        assert relative.dispatch("stop", {})["state"] == "idle"
        assert link.sent[-1] == {"op": "stop"}
        assert not notes
        assert "error" in relative.dispatch("move", {"x_m": 0.5})
        relative._on_move_done(move["action_id"], "cancelled", "", details={"stop_reason": "cancelled"})
        assert notes[-1][:2] == (move["action_id"], "cancelled")
        assert relative.dispatch("status", {})["state"] == "idle"
    finally:
        relative.stop()


def test_standalone_card_rejects_overlapping_motion_and_completes():
    from common.vendor_runtime import DriverBundle
    relative, link, notes = card()
    bundle = DriverBundle([relative])
    try:
        first = bundle.dispatch(relative.NAME, {"action": "rotate", "angle_deg": 90})
        assert first["expected_duration_s"] + 10 <= 3600
        assert "error" in bundle.dispatch(relative.NAME, {"action": "move", "x_m": 0.5})
        assert bundle.dispatch(relative.NAME, {"action": "status"})["state"] == "running"
        bundle.dispatch(relative.NAME, {"action": "stop_move"})
        assert link.sent[-1] == {"op": "stop"}
        relative._on_move_done(first["action_id"], "cancelled", "", details={"stop_reason": "cancelled"})
        assert notes[-1][:2] == (first["action_id"], "cancelled")
        assert relative.dispatch("status", {})["last_result"]["action_id"] == first["action_id"]
    finally:
        relative.stop()


@pytest.mark.parametrize(
    "action,args",
    [
        ("rotate", {}),
        ("rotate", {"angle_deg": 361}),
        ("rotate", {"angle_deg": float("nan")}),
        ("move", {"x_m": False}),
        ("move", {"x_m": 0.049}),
        ("move", {"y_m": 0.5}),
        ("move", {"x_m": 5.1}),
    ],
)
def test_validation_never_submits(action, args):

    base, link, _ = card()
    with pytest.raises(ValueError):
        base.dispatch(action, args)
    assert not link.sent


def test_replayed_samples_cannot_keep_a_pose_fresh():
    from rokae.helios.relative_feedback import AlignedFeedback, Feedback

    now = 1.0
    feed = Feedback(clock=lambda: now)
    tracker = AlignedFeedback(feed)
    loc = SimpleNamespace(timestamp_ns=100, x=1, y=2, theta=0, status=0, confidence=1.0)
    feed.on_loc(loc)
    now += 0.1
    loc.timestamp_ns += 100_000_000
    feed.on_loc(loc)
    assert tracker.read()[1] == "localization"
    for _ in range(5):
        now += 0.1
        feed.on_loc(loc)
    assert tracker.read() is None


def test_laser_only_invalid_jump_or_bad_status_stops_tracking():
    plant = SimulatedSDK()
    plant.odom = False
    for _ in range(20):
        plant.step(0.02)
    from rokae.helios.relative_feedback import AlignedFeedback

    frame = AlignedFeedback(plant.feedback)
    assert frame.read()[1] == "localization"
    plant.feedback.on_loc(
        SimpleNamespace(timestamp_ns=plant.ticks * 20_000_000, x=10, y=0, theta=0, status=0, confidence=1.0)
    )
    assert frame.read() is None


def test_laser_only_and_no_lateral_output():
    plant = SimulatedSDK()
    plant.odom = False
    for _ in range(20):
        plant.step(0.02)
    state, result = plant.run(x=0.4, angle=30, lateral=False)
    assert state == "completed", result
    assert result["pose_sources"] == ["localization"]
    assert all(y == 0 for _, y, _ in plant.commands)


def test_motion_disabled_and_core_timeout_budget():

    base, link, _ = card({"chassis_motion_enabled": False})
    with pytest.raises(RuntimeError, match="disabled"):
        base.dispatch("rotate", {"angle_deg": 30})
    slow, _, _ = card({"relative_max_lin": 0.0001})
    with pytest.raises(ValueError, match="budget"):
        slow.dispatch("move", {"x_m": 5})
    assert not link.sent


def test_stop_during_admission_cancels_and_second_action_is_refused():
    import threading

    base, link, _ = card()
    relative = base
    preparing = threading.Event()
    release = threading.Event()

    def wait_state():
        preparing.set()
        return release.wait(2)

    link.wait_exception_state = wait_state
    answer = []
    job = threading.Thread(target=lambda: answer.append(relative.dispatch("rotate", {"angle_deg": 90})))
    job.start()
    try:
        assert preparing.wait(1)
        assert "error" in base.dispatch("move", {"x_m": 0.5})
        relative.dispatch("stop_move", {})
    finally:
        release.set()
        job.join(2)
        base.stop()
    assert "interrupted" in answer[0]["error"]
    assert not any(c["op"] in ("move", "relative_move") for c in link.sent)


FAKE_SDK = {
    "py_client_common.py": """
        class ClientConfig:
            pass
        import os
        def _noise(text):  # native vendor code writes to fd 1, not always ending the line
            if os.environ.get("FAKE_SDK_STDOUT_NOISE"):
                os.write(1, text.encode())
        def init_client(conf):
            _noise("[client] connecting")
            return conf.ip == "127.0.0.1"
        def close_client():
            _noise("Operation aborted")
    """,
    "odometry.py": """
        class _O:
            x = 1.0; y = 2.0; theta = 0.0; vx = 0.1; vy = 0.0; w = 0.0
        def has_odom_dev():
            return True
        def odom_state(cb):
            import threading, time
            def run():
                o = _O()
                while True:
                    o.x += 0.002
                    cb(o)
                    time.sleep(0.02)
            threading.Thread(target=run, daemon=True).start()
    """,
    "exception.py": """
        class _Info:
            robot_exception = 0
            exceptions = []
        def has_exception_dev():
            return True
        def exception_state(cb):
            import threading
            threading.Timer(0.05, cb, args=(_Info(),)).start()
    """,
    "nav.py": """
        import json, os
        LOG = os.environ["FAKE_NAV_LOG"]
        class Vector3:
            pass
        class Twist:
            pass
        def _log(*item):
            with open(LOG, "a") as f:
                f.write(json.dumps(item) + "\\n")
        def has_nav_dev():
            return True
        def set_third_speed_ctrl():
            _log("acquire"); return True
        def close_third_speed_ctrl():
            _log("release"); return True
        def send_third_expected_speed(t):
            _log("speed", t.linear.x, t.angular.z); return True
    """,
}


def fake_sdk(tmp_path):
    lib = tmp_path / "sdk" / "lib"
    lib.mkdir(parents=True)
    for name, body in FAKE_SDK.items():
        (lib / name).write_text(textwrap.dedent(body))
    return tmp_path / "sdk"


def read_log(path):
    return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []


def test_card_worker_protocol_real_process_and_acp(tmp_path, monkeypatch):
    import json
    import sys
    import threading
    from rokae.helios.relative_move import HeliosRelativeMove

    sdk = fake_sdk(tmp_path)
    # Keep the physical fake modules in the child interpreter. Report actual
    # turns by integrating its received Twist; rotate through the full MCP path.
    lib = sdk / "lib"
    with (lib / "nav.py").open("a") as f:
        f.write("""
rate = 0.0
_original = send_third_expected_speed
def send_third_expected_speed(t):
    global rate
    rate = t.angular.z
    return _original(t)
""")
    (lib / "odometry.py").write_text("""
import math, nav, threading, time
from types import SimpleNamespace
def has_odom_dev():
    return True
def odom_state(cb):
    def stream():
        yaw, last = 0, time.monotonic()
        while True:
            now = time.monotonic()
            yaw += (now-last)*nav.rate
            last = now
            cb(SimpleNamespace(timestamp_ns=time.monotonic_ns(), x=0, y=0,
                               theta=yaw, vx=0, vy=0, w=nav.rate))
            time.sleep(0.02)
    threading.Thread(target=stream, daemon=True).start()
""")
    log = tmp_path / "nav.log"
    monkeypatch.setenv("FAKE_NAV_LOG", str(log))
    config = {
        "chassis_motion_enabled": True,
        "chassis_sdk_dir": str(sdk),
        "chassis_sdk_host": "127.0.0.1",
        "chassis_sdk_port": 9003,
        "chassis_sdk_python": sys.executable,
    }
    completed = threading.Event()
    payload = {}

    def acp(req, **kwargs):
        from contextlib import nullcontext

        payload.update(json.loads(req.data))
        completed.set()
        return nullcontext()

    monkeypatch.setattr("urllib.request.urlopen", acp)
    relative = HeliosRelativeMove(config)
    try:
        answer = relative.dispatch("rotate", {"angle_deg": 7})
        assert completed.wait(6)
        assert payload["action_id"] == answer["action_id"]
        assert payload["tool"] == "loco_relative_move" and payload["status"] == "completed"
        result = relative.dispatch("status", {})["last_result"]
        assert result["pose_source"] == "odometry"
        assert abs(result["error"]["yaw_deg"]) <= 1.5
        assert read_log(log)[-2:] == [["speed", 0, 0], ["release"]]
    finally:
        relative.stop()


def test_map_recovery_removes_accumulated_wheel_bias_before_success():
    from rokae.helios.relative_feedback import AlignedFeedback, Feedback

    now = 1.0
    feed = Feedback(clock=lambda: now)
    frame = AlignedFeedback(feed)

    def sample(world_x, wheel_x, laser_ok):
        nonlocal now
        now += 0.1
        stamp = round(now * 1e9)
        feed.on_odom(SimpleNamespace(timestamp_ns=stamp, x=wheel_x, y=0, theta=0, vx=0, vy=0, w=0))
        feed.on_loc(
            SimpleNamespace(
                timestamp_ns=stamp, x=world_x, y=0, theta=0, status=0 if laser_ok else 1, confidence=1.0
            )
        )
        return frame.read()

    sample(1, 0, True)
    sample(1, 0, True)
    for n in range(1, 11):
        last = sample(1 + n * 0.06, n * 0.05, False)
    assert last[1] == "odometry"
    last_x = last[0].x
    for _ in range(55):
        reading = sample(1.6, 0.5, True)
        assert abs(reading[0].x - last_x) < 0.02
        last_x = reading[0].x
    assert last_x == pytest.approx(1.6, abs=0.001)


def test_laser_and_wheel_incompatible_jump_fails_closed():
    from rokae.helios.relative_feedback import AlignedFeedback

    plant = SimulatedSDK()
    frame = AlignedFeedback(plant.feedback)
    assert frame.read()
    stamp = plant.ticks * 20_000_000 + 1
    jumped = SimpleNamespace(timestamp_ns=stamp, x=100, y=0, theta=0, status=0, confidence=1, vx=0, vy=0, w=0)
    plant.feedback.on_loc(jumped)
    plant.feedback.on_odom(jumped)
    assert frame.read() is None


def test_stall_at_brake_cannot_report_success():
    plant = SimulatedSDK()
    # The motion is physically stationary but the wheels report continuous
    # rotation. Both pose and measured velocity must be settled.
    original = plant.feedback.on_odom

    def turning(sample):
        sample.w = math.radians(1)
        original(sample)

    plant.feedback.on_odom = turning
    state, result = plant.run()
    assert state == "error" and result["stop_reason"] == "not_settled"


def test_relative_schema_and_tool_completion_budget(monkeypatch):

    monkeypatch.setenv("HELIOS_CHASSIS_ALLOW_LATERAL", "1")
    base, _, _ = card()
    relative = base
    schema = relative.get_tools()[0]["inputSchema"]
    assert schema["x-resource"] == "base"
    assert schema["x-hooks"]["on_interrupt_motion"]["action"] == "stop_move"
    assert schema["x-completion"]["actions"] == ["move", "rotate"]
    assert schema["x-action-params"]["move"]["params"] == ["x_m", "y_m", "yaw_deg"]
    answer = relative.dispatch("move", {"x_m": 5, "y_m": -5, "yaw_deg": 360})
    assert answer["expected_duration_s"] + schema["x-completion"]["grace"] <= 3600
    base._on_move_done(answer["action_id"], "cancelled", "", details={"stop_reason": "cancelled"})
    base.stop()


def test_worker_io_failure_zeroes_and_releases():
    plant = SimulatedSDK()
    send = plant.send_third_expected_speed

    def fail_on_motion(twist):
        accepted = send(twist)
        return accepted and not (twist.linear.x or twist.angular.z)

    plant.send_third_expected_speed = fail_on_motion
    status, result = plant.run(angle=30)
    assert status == "error" and result["stop_reason"] == "speed_command_failed"
    assert plant.commands[-5:] == [(0, 0, 0)] * 5


def test_missing_pose_refuses_before_acquisition():
    plant = SimulatedSDK()
    plant.loc = plant.odom = False
    for _ in range(20):
        plant.step(0.02)
    status, result = plant.run(x=0.5)
    assert status == "error" and result["stop_reason"] == "feedback_unavailable"
    assert result["start_pose"] is None and plant.acquired == 0 and not plant.commands


@pytest.mark.parametrize("left,angle", [(0.0, 180), (0.5, 90)])
def test_preview_long_braking_tail_finishes_all_phases(left, angle):
    # Replay a residual that develops during the first brake. Keep the
    # independent wheel feedback above the quiet threshold for 1.3 seconds.
    plant = SimulatedSDK()
    braking = None
    original = plant.feedback.on_odom

    def observe(sample):
        nonlocal braking
        if braking is None and plant.command == (0, 0, 0) and any(any(c) for c in plant.commands[:-1]):
            braking = plant.clock()
        if braking is not None and plant.clock() - braking < 1.3:
            if left:
                plant.truth = plant.truth.compose(0, 0.00135, 0)
                sample.vy += 0.0675
            else:
                plant.truth = plant.truth.compose(0, 0, math.radians(0.06))
                sample.w += math.radians(3)
        original(sample)

    plant.feedback.on_odom = observe
    status, result = plant.run(y=left, angle=angle)
    assert status == "completed", result["stop_reason"]
    assert "rotate" in result["phases"] and result["corrections"] > 0
    assert ("correct_position" if left else "correct_yaw") in result["phases"]
    assert result["braking"][0]["wait_s"] > 1.3
    assert all(brake["settled"] for brake in result["braking"])
    actual = plant.truth.relative_to(plant.start)
    assert abs(math.degrees(actual.yaw) - angle) <= 1.5
    assert math.hypot(actual.x, actual.y - left) <= 0.03


@pytest.mark.parametrize("wake", [True, False], ids=["motor-wake", "steering-delay"])
def test_preview_first_command_after_rest(wake):
    plant = SimulatedSDK()
    begin = plant.clock()

    def steer():
        elapsed = plant.clock() - begin
        plant.frozen = elapsed < 5.2
        plant.exception = int(wake and 0.4 < elapsed < 1.35)
        motor_code = 7 if elapsed < 0.4 else 1 if elapsed < 0.8 else 2
        plant.codes = {(2, motor_code), (116, 1)} if elapsed < 1.35 else set()

    plant.change = steer
    state, result = plant.run(y=0.5, angle=90)
    assert state == "completed", result["stop_reason"]
    assert plant.acquired == 1 and "rotate" in result["phases"]


@pytest.mark.parametrize("fault", ["persistent_brake", "moving_brake", "obstacle", "unknown", "level_2"])
def test_preview_wake_grace_rejects_faults(fault):
    plant = SimulatedSDK()
    begin = plant.clock()

    def report():
        elapsed = plant.clock() - begin
        plant.frozen = fault != "moving_brake"
        if elapsed > (1.3 if fault == "moving_brake" else 0.3):
            plant.exception = {"unknown": None, "level_2": 2}.get(fault, 1)
            plant.codes = {(2, 2), (122, 2)} if fault == "obstacle" else {(2, 2)}

    plant.change = report
    state, result = plant.run(x=1)
    assert (state, result["stop_reason"]) == ("error", "chassis_exception")
    cutoff = 2.6 if fault == "persistent_brake" else 1.6 if fault == "moving_brake" else 0.6
    assert plant.clock() - begin < cutoff
    if fault == "persistent_brake":
        assert plant.clock() - begin >= 2.3
        assert result["exception_level"] == 1
        assert result["exception_codes"] == [(2, 2)]


def test_preview_wake_during_acquire():
    plant = SimulatedSDK()
    acquire = plant.set_third_speed_ctrl

    def waking():
        plant.codes = {(2, 2), (116, 1)}
        plant.exception = 1
        plant.refresh_exceptions()
        return acquire()

    plant.set_third_speed_ctrl = waking
    begin = plant.clock()

    def wake():
        plant.frozen = plant.clock() - begin < 0.55
        plant.exception = int(bool(plant.codes) and plant.frozen)

    plant.change = wake
    state, result = plant.run(angle=30)
    assert state == "completed", result["stop_reason"]


@pytest.mark.parametrize("left,angle", [(0, 180), (0.5, 90)])
def test_preview_approach_limits_peak_overshoot(left, angle):
    plant = SimulatedSDK()
    # Slow brakes plus a 240 ms command/actuator lag. Check maximum excursion
    # against independent ground truth, even if corrections later reach the goal.
    plant.brake_limits = (0.25, 0.25, math.radians(29))
    pipeline = [(0, 0, 0)] * 12

    def delayed():
        pipeline.append(plant.command)
        plant.command = pipeline.pop(0)

    plant.change = delayed
    state, result = plant.run(y=left, angle=angle)
    trajectory = [p.relative_to(plant.start) for p in plant.history]
    yaw_overshoot = max(math.degrees(p.yaw) for p in trajectory) - angle
    left_overshoot = max(p.y for p in trajectory) - left
    assert yaw_overshoot < 1.5 and left_overshoot < 0.03, (
        yaw_overshoot,
        left_overshoot,
    )
    assert state == "completed", result["stop_reason"]


@pytest.mark.parametrize("x,y", [(0.5, 0), (-0.5, 0), (0, 0.5), (0.3, -0.4)])
def test_half_metre_translation_settles_once(x, y):
    # The forward field run first braked at 0.358 m/s and coasted 0.123 m.
    # Match that part of the response with delayed drive and finite deceleration.
    plant = SimulatedSDK()
    plant.brake_limits = (0.6, 0.6, math.radians(29))
    pipeline = deque([(0, 0, 0)] * 4)

    def delayed():
        vx, vy, w = plant.command
        pipeline.append((1.25 * vx, 1.25 * vy, w))
        plant.command = pipeline.popleft()

    plant.change = delayed
    state, result = plant.run(x=x, y=y)
    assert state == "completed", result
    brakes = result["braking"]
    assert len(brakes) == 1 and result["corrections"] == 0, brakes
    assert brakes[0]["settled"] and brakes[0]["speed_m_s"] < 0.07
    progress_commands = [vx * x + vy * y for vx, vy, _ in plant.commands]
    first_stop = progress_commands.index(0.0)
    assert first_stop > 0 and all(v > 0 for v in progress_commands[:first_stop])
    assert all(v == 0 for v in progress_commands[first_stop:])
    actual = plant.truth.relative_to(plant.start)
    assert math.hypot(x - actual.x, y - actual.y) <= 0.03
    assert abs(math.degrees(actual.yaw)) <= 1.5


def test_idle_stop_does_not_release_another_chassis_session():
    relative, link, _ = card()
    link.ensure_started()
    assert relative.dispatch("stop_move", {})["state"] == "idle"
    relative.stop()
    assert not link.sent and link.closed == 1


def test_late_timeout_and_worker_exit_do_not_clear_new_action():
    relative, link, notes = card()
    try:
        first = relative.dispatch("rotate", {"angle_deg": 30})["action_id"]
        relative._on_move_done(first, "completed", "")
        second = relative.dispatch("move", {"x_m": 0.5})["action_id"]
        relative._stop_timeout(first)
        relative._on_move_done(first, "error", "old worker exited")
        assert relative.dispatch("status", {})["action_id"] == second
        assert link.killed == 0 and len(notes) == 1
        relative._stop_timeout(second)
        assert link.killed == 1 and notes[-1][2]["stop_reason"] == "stop_timeout"
    finally:
        relative.stop()
