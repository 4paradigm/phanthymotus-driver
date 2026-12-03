"""Guarded chassis movement: limits, single active move, completion, stop and the SDK worker."""

import json
import math
import sys
import textwrap
import threading
import time

import pytest

from common.vendor_runtime import DriverBundle
from rokae.helios.chassis_move import HeliosChassisMove, SdkWorkerLink
from rokae.helios.chassis_sdk_worker import OdomTracker, SpeedSession, Worker


# ── fake vendor nav module ──────────────────────────────────────────────
class FakeNav:
    class Vector3:
        x = y = z = 0.0

    class Twist:
        linear = angular = None

    def __init__(self, acquire=True, send_ok=True):
        self.acquire = acquire
        self.send_ok = send_ok
        self.calls = []
        self.sent = []

    def set_third_speed_ctrl(self):
        self.calls.append("acquire")
        return self.acquire

    def close_third_speed_ctrl(self):
        self.calls.append("release")
        return True

    def send_third_expected_speed(self, twist):
        self.sent.append((twist.linear.x, twist.linear.y, twist.angular.z))
        return self.send_ok


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def session(nav, clock=None):
    clock = clock or FakeClock()
    return SpeedSession(nav, 50, clock=clock, sleep=clock.sleep), clock


def test_session_streams_until_deadline_then_zeroes_and_releases():
    nav = FakeNav()
    speed, _ = session(nav)
    status, _ = speed.run(0.1, 0.0, 0.2, 1.0, threading.Event())
    assert status == "completed"
    moving = [s for s in nav.sent if s != (0.0, 0.0, 0.0)]
    assert 45 <= len(moving) <= 51 and moving[0] == (0.1, 0.0, 0.2)
    assert nav.sent[-5:] == [(0.0, 0.0, 0.0)] * 5
    assert nav.calls == ["acquire", "release"]


def test_session_rate_must_exceed_vendor_minimum():
    with pytest.raises(ValueError):
        SpeedSession(FakeNav(), 20)


@pytest.mark.parametrize("cancel", [False, True])
def test_long_session_stops_at_deadline_or_on_cancel(cancel):
    nav = FakeNav()
    speed, clock = session(nav)
    stop = threading.Event()

    def blocked():
        if cancel and clock.now >= 12:
            stop.set()
        return None

    status, _ = speed.run(0.1, 0.1, 0.2, 36, stop, blocked=blocked)
    assert status == ("cancelled" if cancel else "completed")
    assert 12 <= clock.now < 13 if cancel else 36 <= clock.now < 37
    assert nav.sent[-5:] == [(0.0, 0.0, 0.0)] * 5
    assert nav.calls[-1] == "release"


def test_session_refuses_without_speed_control_and_never_sends():
    nav = FakeNav(acquire=False)
    speed, _ = session(nav)
    status, message = speed.run(0.1, 0, 0, 1.0, threading.Event())
    assert status == "error" and "set_third_speed_ctrl" in message and nav.sent == []
    assert nav.calls == ["acquire"] * 3 + ["release"]


def test_duration_starts_when_odometry_shows_motion():
    # Steerable wheels turn first after a direction change; time the move from real motion.
    nav = FakeNav()
    speed, clock = session(nav)
    status, _ = speed.run(0.05, 0, 0, 1.0, threading.Event(), moving=lambda: clock.now >= 0.8)
    moving_sends = [x for x in nav.sent if x != (0.0, 0.0, 0.0)]
    assert status == "completed" and speed.start_delay_s == 0.8
    assert 88 <= len(moving_sends) <= 92  # 0.8 s turning + 1.0 s driving at 50 Hz


def test_steering_wait_is_capped():
    nav = FakeNav()
    speed, clock = session(nav)
    speed.run(0.05, 0, 0, 1.0, threading.Event(), moving=lambda: False)
    assert 5.0 <= speed.start_delay_s <= 5.05 and clock.now < 6.5  # never waits longer than START_GRACE_S


def test_stop_during_steering_wait_cancels():
    nav = FakeNav()
    speed, clock = session(nav)
    stop = threading.Event()
    status, _ = speed.run(0.05, 0, 0, 1.0, stop, moving=lambda: stop.set() or False)
    assert status == "cancelled" and nav.calls[-1] == "release"


def test_moving_check_needs_real_displacement_not_speed_spikes():
    events = []
    worker = Worker(FakeNav(), events.append, 50, odom=OdomTracker(events.append))
    check = worker._moving_check(0.05, 0, 0)
    assert check() is True  # no odometry yet: do not extend the move

    def odom(x, y=0.0, th=0.0, vx=0.0):
        worker._odom.on_odom(type("O", (), {"x": x, "y": y, "theta": th, "vx": vx, "vy": 0.0, "w": 0.0})())
    check = worker._moving_check(0.05, 0, 0)
    odom(0.131)
    assert check() is False  # origin recorded
    odom(0.129, vx=0.018)  # wheel-turning spike seen on the robot: fast but going nowhere
    assert check() is False
    odom(0.136)
    assert check() is False  # 5 mm forward: still turning/creeping
    odom(0.142)
    assert check() is True  # 11 mm along the command

    turn = worker._moving_check(0, 0, -0.17)
    odom(0.142, th=0.0)
    assert turn() is False
    odom(0.142, th=-0.03)  # turned 1.7 degrees clockwise
    assert turn() is True


def test_session_retries_acquire_rpc_timeouts_then_moves():
    # Seen on the robot after a restart: the first call times out while the chassis wakes.
    nav = FakeNav()
    failures = [RuntimeError("RPC call timeout: set_third_speed_ctrl")] * 2

    def acquire():
        nav.calls.append("acquire")
        if failures:
            raise failures.pop()
        return True
    nav.set_third_speed_ctrl = acquire
    acquired = []
    speed, _ = session(nav)
    status, _ = speed.run(0.1, 0, 0, 1.0, threading.Event(), on_acquired=lambda: acquired.append(1))
    assert status == "completed" and acquired == [1] and nav.calls[:3] == ["acquire"] * 3


def test_session_reports_acquire_timeouts_instead_of_crashing():
    nav = FakeNav()

    def acquire():
        raise RuntimeError("RPC call timeout: set_third_speed_ctrl")
    nav.set_third_speed_ctrl = acquire
    speed, _ = session(nav)
    status, message = speed.run(0.1, 0, 0, 1.0, threading.Event(), on_acquired=lambda: pytest.fail("not acquired"))
    assert status == "error" and "RPC call timeout" in message and "waking" in message
    assert nav.sent == [] and nav.calls == ["release"]


def test_worker_always_reports_move_done_even_if_the_session_raises():
    events = []
    worker = Worker(FakeNav(), events.append, 50)
    worker._session.run = lambda *a, **k: (_ for _ in ()).throw(RuntimeError("boom"))
    worker._run("m1", threading.Event(), 0.1, 0, 0, 1.0)
    assert events[-1]["event"] == "move_done" and events[-1]["status"] == "error" and "boom" in events[-1]["message"]


def test_session_stops_on_cancel_block_send_failure_and_exception():
    nav = FakeNav()
    speed, _ = session(nav)
    stop = threading.Event()
    stop.set()
    assert speed.run(0.1, 0, 0, 5.0, stop)[0] == "cancelled"
    assert nav.sent == [] and nav.calls == ["release"]  # stopped before acquiring: nothing sent

    nav = FakeNav()
    speed, _ = session(nav)
    stop = threading.Event()
    speed.run(0.1, 0, 0, 5.0, stop, on_acquired=stop.set)  # cancelled after acquiring
    assert nav.sent == [(0.0, 0.0, 0.0)] * 5 and nav.calls == ["acquire", "release"]

    nav = FakeNav()
    speed, _ = session(nav)
    status, message = speed.run(0.1, 0, 0, 5.0, threading.Event(), blocked=lambda: "estop")
    assert (status, message) == ("error", "estop")

    nav = FakeNav(send_ok=False)
    speed, _ = session(nav)
    status, message = speed.run(0.1, 0, 0, 5.0, threading.Event())
    assert status == "error" and "repeatedly" in message and nav.calls[-1] == "release"

    nav = FakeNav()
    nav.send_third_expected_speed = lambda twist: (_ for _ in ()).throw(OSError("rpc down"))
    speed, _ = session(nav)
    status, message = speed.run(0.1, 0, 0, 5.0, threading.Event())
    assert status == "error" and "rpc down" in message and nav.calls[-1] == "release"


def test_worker_blocks_on_chassis_exception_level():
    events = []
    worker = Worker(FakeNav(), events.append, 50)
    item = type("E", (), {"exception_moudle": 720, "exception_code": 5})()
    worker._on_exception(type("Info", (), {"robot_exception": 2, "exceptions": [item]})())
    assert worker._blocked() == "chassis exception level 2"
    assert events[-1] == {"event": "exception", "level": 2, "exceptions": [{"module": 720, "code": 5}]}


# ── card logic with a fake link ─────────────────────────────────────────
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


CONFIG = {"chassis_max_linear_m_s": 0.2, "chassis_max_angular_deg_s": 15, "chassis_motion_enabled": True}


def card(config=CONFIG, clock=time.monotonic):
    notes = []
    link = FakeLink()
    move = HeliosChassisMove(dict(config), link=link,
                             notify=lambda *args: notes.append(args), clock=clock)
    return move, link, notes


def test_tool_contract_matches_guarded_base_drive():
    move, _, _ = card()
    [definition] = move.get_tools()
    assert definition["name"] == "base_drive" and definition["type"] == "actuator"
    schema = definition["inputSchema"]
    assert schema["x-resource"] == "base"
    assert schema["x-completion"]["actions"] == ["move"]
    assert schema["x-action-params"]["move"]["params"] == ["vx", "vyaw", "duration_s"]
    assert schema["properties"]["vx"]["maximum"] == 0.2
    assert schema["properties"]["vyaw"]["maximum"] == 15
    assert "vy" not in schema["properties"]
    lateral, _, _ = card({**CONFIG, "chassis_allow_lateral": True})
    assert "vy" in lateral.get_tools()[0]["inputSchema"]["properties"]


def test_lateral_follows_deployment_variable(monkeypatch):
    monkeypatch.setenv("HELIOS_CHASSIS_ALLOW_LATERAL", "1")
    move, _, _ = card()
    schema = move.get_tools()[0]["inputSchema"]
    assert "vy" in schema["properties"] and schema["x-action-params"]["move"]["params"] == ["vx", "vy", "vyaw", "duration_s"]
    assert move.dispatch("info", {})["limits"]["lateral_enabled"] is True
    monkeypatch.setenv("HELIOS_CHASSIS_ALLOW_LATERAL", "0")
    move, _, _ = card({**CONFIG, "chassis_allow_lateral": True})  # the variable wins over config
    assert "vy" not in move.get_tools()[0]["inputSchema"]["properties"]
    with pytest.raises(ValueError, match="HELIOS_CHASSIS_ALLOW_LATERAL"):
        move.dispatch("move", {"vy": 0.05, "duration_s": 1})


@pytest.mark.parametrize("args, match", [
    ({"vx": 0.1}, "duration_s"),
    ({"vx": 0.1, "duration_s": 0}, "duration_s"),
    ({"vx": 0.1, "duration_s": 0.049}, "duration_s"),
    ({"vx": 0.1, "duration_s": 3572.001}, "duration_s"),
    ({"vyaw": 10, "duration_s": 3600}, "duration_s"),
    ({"vx": 0.1, "duration_s": float("inf")}, "finite"),
    ({"vx": 0.1, "duration_s": float("nan")}, "finite"),
    ({"vx": 0.1, "duration_s": True}, "finite"),
    ({"vx": 0.3, "duration_s": 1}, "exceeds"),
    ({"vyaw": -20, "duration_s": 1}, "exceeds"),
    ({"vx": float("nan"), "duration_s": 1}, "finite"),
    ({"vx": True, "duration_s": 1}, "finite"),
    ({"vy": 0.1, "duration_s": 1}, "lateral"),
    ({"duration_s": 1}, "non-zero"),
])
def test_move_rejects_unsafe_or_ambiguous_commands(args, match):
    move, link, _ = card()
    with pytest.raises(ValueError, match=match):
        move.dispatch("move", args)
    assert link.sent == [] and link.started == 0


def test_hard_limit_cannot_be_raised_by_config():
    with pytest.raises(ValueError):
        card({"chassis_max_linear_m_s": 3.5})
    with pytest.raises(ValueError):
        card({"chassis_max_angular_deg_s": 200})


@pytest.mark.parametrize("velocity", [{"vx": 0.1}, {"vy": -0.1}, {"vyaw": 10},
                                      {"vx": 0.1, "vy": 0.1, "vyaw": 10}])
@pytest.mark.parametrize("duration", [0.05, 36, 120, 3572])
def test_all_directions_accept_finite_long_moves(velocity, duration):
    move, link, notes = card({**CONFIG, "chassis_allow_lateral": True})
    try:
        schema = move.get_tools()[0]["inputSchema"]
        assert schema["properties"]["duration_s"]["maximum"] == 3572
        assert move.dispatch("info", {})["limits"]["max_duration_s"] == 3572
        result = move.dispatch("move", {**velocity, "duration_s": duration})
        assert link.sent[-1]["duration_s"] == duration
        assert result["expected_duration_s"] == duration + 18
        completion = schema["x-completion"]
        assert completion["timeout"] == 3600
        assert result["expected_duration_s"] + completion["grace"] <= completion["timeout"]
        move._on_move_done(result["action_id"], "completed", "")
        assert notes[-1][:2] == (result["action_id"], "completed")
    finally:
        move.stop()


def test_default_limits_leave_speed_to_the_chassis():
    """Physical-limit tests need vx = 1, 2, 3 m/s; the chassis firmware applies its own limit."""
    from pathlib import Path
    import yaml
    shipped = yaml.safe_load((Path(__file__).resolve().parents[1] / "rokae/helios/config.yaml").read_text())
    assert shipped["chassis_max_linear_m_s"] == 3.0 and shipped["chassis_max_angular_deg_s"] == 180
    move, link, _ = card({"chassis_motion_enabled": True})
    schema = move.get_tools()[0]["inputSchema"]["properties"]
    assert schema["vx"]["maximum"] == 3.0 and schema["vyaw"]["maximum"] == 180
    move.dispatch("move", {"vx": 3.0, "vyaw": 90, "duration_s": 3})
    assert link.sent[-1]["vx"] == 3.0 and link.sent[-1]["wz"] == pytest.approx(math.pi / 2)


def test_move_sends_radians_and_completes_via_acp():
    move, link, notes = card()
    result = move.dispatch("move", {"vx": 0.1, "vyaw": 10, "duration_s": 2})
    assert result["state"] == "running"
    [sent] = link.sent
    assert sent["op"] == "move" and sent["id"] == result["action_id"]
    assert sent["wz"] == pytest.approx(math.radians(10)) and sent["duration_s"] == 2
    assert move.dispatch("move", {"vx": 0.1, "duration_s": 1})["error"].startswith("a timed base move")
    move._on_move_done(result["action_id"], "completed", "")
    assert notes == [(result["action_id"], "completed", {"target": result["target"], "stop_reason": "completed"})]
    assert move.dispatch("info", {})["state"] == "ready"


def test_move_refused_when_disabled_sdk_missing_or_chassis_in_exception(monkeypatch):
    move, link, _ = card({**CONFIG, "chassis_motion_enabled": False})
    with pytest.raises(RuntimeError, match="disabled"):
        move.dispatch("move", {"vx": 0.1, "duration_s": 1})
    monkeypatch.setenv("HELIOS_CHASSIS_MOTION_ENABLED", "0")
    move, link, _ = card()
    with pytest.raises(RuntimeError, match="disabled"):
        move.dispatch("move", {"vx": 0.1, "duration_s": 1})
    monkeypatch.delenv("HELIOS_CHASSIS_MOTION_ENABLED")

    move, link, _ = card()
    link.available = (False, "vendor chassis SDK missing from image at /opt/vmr-sdk/lib; rebuild the driver image")
    with pytest.raises(RuntimeError, match="missing from image"):
        move.dispatch("move", {"vx": 0.1, "duration_s": 1})
    info = move.dispatch("info", {})
    assert info["sdk_available"] is False and "missing from image" in info["sdk_detail"]

    move, link, _ = card()
    link.exception_level = 1
    with pytest.raises(RuntimeError, match="exception level 1"):
        move.dispatch("move", {"vx": 0.1, "duration_s": 1})
    assert link.sent == []


def test_motion_is_off_unless_the_deployment_opts_in(monkeypatch):
    monkeypatch.delenv("HELIOS_CHASSIS_MOTION_ENABLED", raising=False)
    move, link, _ = card({"chassis_max_linear_m_s": 0.2, "chassis_max_angular_deg_s": 15})
    with pytest.raises(RuntimeError, match="disabled"):
        move.dispatch("move", {"vx": 0.1, "duration_s": 1})
    assert move.dispatch("info", {})["motion_enabled"] is False and link.sent == []
    monkeypatch.setenv("HELIOS_CHASSIS_MOTION_ENABLED", "1")
    move, link, _ = card({"chassis_max_linear_m_s": 0.2, "chassis_max_angular_deg_s": 15})
    assert move.dispatch("move", {"vx": 0.1, "duration_s": 1})["state"] == "running"


def test_move_fails_closed_while_exception_state_is_unknown():
    move, link, _ = card()
    link.exception_level, link.exception_seen = None, False
    with pytest.raises(RuntimeError, match="not received"):
        move.dispatch("move", {"vx": 0.1, "duration_s": 1})
    link.exception_supported = False
    with pytest.raises(RuntimeError, match="no exception device"):
        move.dispatch("move", {"vx": 0.1, "duration_s": 1})
    assert link.sent == []


def test_worker_blocks_until_first_exception_report():
    class Module:
        def exception_state(self, cb):
            self.cb = cb
    module = Module()
    worker = Worker(FakeNav(), lambda e: None, 50, exception_module=module)
    assert worker._blocked() == "chassis exception state not received yet"
    module.cb(type("Info", (), {"robot_exception": 0, "exceptions": []})())
    assert worker._blocked() is None
    assert Worker(FakeNav(), lambda e: None, 50)._blocked() is None  # no device: parent refuses instead


def test_stop_cancels_active_move_and_worker_exit_finishes_it():
    move, link, notes = card()
    first = move.dispatch("move", {"vx": 0.1, "duration_s": 5})
    assert move.dispatch("stop", {})["cancelled_move"] == first["action_id"]
    assert link.sent[-1] == {"op": "stop"}
    move._on_move_done(first["action_id"], "cancelled", "")
    assert notes[-1][:2] == (first["action_id"], "cancelled")

    second = move.dispatch("move", {"vx": -0.1, "duration_s": 5})
    move._on_move_done(None, "error", "chassis SDK worker exited")
    assert notes[-1][:2] == (second["action_id"], "error")


def test_watchdog_allows_motor_wake_up_until_speed_control_is_acquired():
    clock = FakeClock()
    move, link, notes = card(clock=clock)
    result = move.dispatch("move", {"vx": 0.1, "duration_s": 1})
    clock.now = 11.0  # still acquiring (chassis waking): not cut off
    time.sleep(0.5)
    assert link.killed == 0 and not notes
    move._on_move_acquired(result["action_id"])  # acquired at t=11: 5 s start + 1 s move + 3 s margin
    clock.now = 19.5
    time.sleep(0.5)
    assert link.killed == 0 and not notes
    clock.now = 20.5
    for _ in range(50):
        if notes:
            break
        time.sleep(0.05)
    assert link.killed == 1 and notes[-1][:2] == (result["action_id"], "error")


@pytest.mark.parametrize("duration", [1, 36])
def test_watchdog_kills_worker_when_completion_never_arrives(duration):
    clock = FakeClock()
    move, link, notes = card(clock=clock)
    result = move.dispatch("move", {"vx": 0.1, "duration_s": duration})
    clock.now = duration + 30.0
    for _ in range(50):
        if notes:
            break
        time.sleep(0.05)
    assert link.killed == 1 and notes[-1][:2] == (result["action_id"], "error")


def test_bundle_routes_base_drive_alongside_other_cards():
    move, _, _ = card()
    bundle = DriverBundle([move])
    assert bundle.dispatch("base_drive", {"action": "info"})["limits"]["max_linear_m_s"] == 0.2


# ── end to end through a real worker process and a fake SDK ─────────────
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


def test_worker_process_moves_completes_and_stops_on_parent_exit(tmp_path, monkeypatch):
    sdk = fake_sdk(tmp_path)
    log = tmp_path / "nav.log"
    monkeypatch.setenv("FAKE_NAV_LOG", str(log))
    done = []
    link = SdkWorkerLink({"chassis_sdk_dir": str(sdk), "chassis_sdk_host": "127.0.0.1",
                          "chassis_sdk_port": 9003, "chassis_sdk_python": sys.executable},
                         lambda *event: done.append(event))
    link.ensure_started()
    assert link.running() and link.exception_supported
    assert link.wait_exception_state(2) and link.exception_level == 0
    link.send({"op": "move", "id": "m1", "vx": 0.1, "vy": 0.0, "wz": 0.1, "duration_s": 0.3})
    for _ in range(175):
        if done:
            break
        time.sleep(0.02)
    assert done[0][:2] == ("m1", "completed")
    odometry = done[0][3]
    assert odometry and odometry["forward_m"] > 0 and abs(odometry["left_m"]) < 1e-6
    assert link.odometry and link.odometry["y"] == 2.0
    entries = read_log(log)
    assert entries[0] == ["acquire"] and entries[-1] == ["release"]
    assert ["speed", 0.1, 0.1] in entries and entries[-2] == ["speed", 0.0, 0.0]

    # A long move is cut off when the Driver side goes away.
    link.send({"op": "move", "id": "m2", "vx": 0.1, "vy": 0.0, "wz": 0.0, "duration_s": 9})
    time.sleep(0.2)
    link.close()
    entries = read_log(log)
    assert entries[-1] == ["release"] and entries[-2] == ["speed", 0.0, 0.0]


def test_worker_reports_fatal_when_chassis_unreachable(tmp_path, monkeypatch):
    sdk = fake_sdk(tmp_path)
    monkeypatch.setenv("FAKE_NAV_LOG", str(tmp_path / "nav.log"))
    link = SdkWorkerLink({"chassis_sdk_dir": str(sdk), "chassis_sdk_host": "10.0.0.1",
                          "chassis_sdk_port": 9003, "chassis_sdk_python": sys.executable},
                         lambda *event: None)
    with pytest.raises(RuntimeError, match="cannot connect"):
        link.ensure_started(timeout_s=5)


def test_missing_sdk_is_reported_without_starting_a_process(tmp_path):
    link = SdkWorkerLink({"chassis_sdk_dir": str(tmp_path / "absent")}, lambda *e: None,
                         popen=lambda *a, **k: pytest.fail("must not spawn"))
    available, detail = link.sdk_status()
    assert not available and "missing from image" in detail
    with pytest.raises(RuntimeError, match="missing from image"):
        link.ensure_started()


def test_odometry_displacement_is_in_start_body_frame():
    start = {"x": 1.0, "y": 1.0, "theta": math.pi / 2}
    end = {"x": 1.0, "y": 1.5, "theta": math.pi / 2 + math.radians(10)}
    moved = OdomTracker.displacement(start, end)
    assert moved["forward_m"] == pytest.approx(0.5) and moved["left_m"] == pytest.approx(0.0, abs=1e-9)
    assert moved["distance_m"] == pytest.approx(0.5) and moved["yaw_deg"] == pytest.approx(10.0)
    assert OdomTracker.displacement(None, end) is None


def test_odom_tracker_throttles_and_expires():
    events, clock = [], FakeClock()
    tracker = OdomTracker(events.append, clock=clock, period_s=0.5)
    sample = type("O", (), {"x": 0.1, "y": 0.0, "theta": 0.0, "vx": 0.05, "vy": 0.0, "w": float("nan")})()
    for _ in range(10):
        tracker.on_odom(sample)
        clock.now += 0.1
    assert 2 <= len(events) <= 3 and "w" not in events[0]
    assert tracker.snapshot()["vx"] == 0.05
    clock.now += 2.0
    assert tracker.snapshot() is None


def test_odom_tracker_reports_signed_peak_speed_since_reset():
    tracker = OdomTracker(lambda e: None, clock=FakeClock())
    O = lambda vx, vy, w: type("O", (), {"x": 0.0, "y": 0.0, "theta": 0.0, "vx": vx, "vy": vy, "w": w})()
    tracker.on_odom(O(2.0, 0.0, 0.0))  # before the move: ignored
    tracker.reset_peak()
    for vx, vy, w in ((0.4, 0.0, 0.1), (0.9, -0.3, 0.2), (0.7, 0.1, -0.5)):
        tracker.on_odom(O(vx, vy, w))
    assert tracker.peak() == {"peak_vx_m_s": 0.9, "peak_vy_m_s": -0.3,
                              "peak_yaw_deg_s": round(math.degrees(-0.5), 1)}


def test_move_result_and_info_carry_odometry():
    move, link, notes = card()
    link.odometry = {"x": 0.5, "y": 0.0, "theta": 0.0, "vx": 0.0, "vy": 0.0, "w": 0.0,
                     "received_monotonic": time.monotonic()}
    assert move.dispatch("info", {})["odometry"]["x"] == 0.5
    result = move.dispatch("move", {"vx": 0.1, "duration_s": 1})
    move._on_move_done(result["action_id"], "completed", "", {"forward_m": 0.1, "yaw_deg": 0.0})
    assert notes[-1][2]["odometry"]["forward_m"] == 0.1


def test_missing_interpreter_is_reported(tmp_path):
    lib = tmp_path / "sdk" / "lib"
    lib.mkdir(parents=True)
    link = SdkWorkerLink({"chassis_sdk_dir": str(tmp_path / "sdk"), "chassis_sdk_host": "x",
                          "chassis_sdk_port": 1, "chassis_sdk_python": "/opt/absent/python3"},
                         lambda *e: None, popen=lambda *a, **k: pytest.fail("must not spawn"))
    with pytest.raises(RuntimeError, match="interpreter not found"):
        link.ensure_started()


def test_info_connects_read_only_and_reports_errors():
    move, link, _ = card()
    move.dispatch("info", {})
    assert link.started == 1 and link.sent == []  # connected, no speed command
    move, link, _ = card()
    link.ensure_started = lambda: (_ for _ in ()).throw(RuntimeError("cannot connect to chassis RPC"))
    assert "cannot connect" in move.dispatch("info", {})["connect_error"]


def test_stop_move_is_a_public_canvas_action_and_stops_like_stop():
    move, link, notes = card()
    schema = move.get_tools()[0]["inputSchema"]
    assert "stop_move" in schema["properties"]["action"]["enum"]
    assert "stop_move" in schema["x-action-params"]
    active = move.dispatch("move", {"vx": 0.1, "duration_s": 5})
    result = move.dispatch("stop_move", {})
    assert result["state"] == "stopping" and result["stopped"] is False
    assert result["stop_requested"] and result["cancelled_move"] == active["action_id"]
    assert link.sent[-1] == {"op": "stop"}


def test_lateral_field_is_listed_right_after_vx():
    move, _, _ = card({**CONFIG, "chassis_allow_lateral": True})
    schema = move.get_tools()[0]["inputSchema"]
    assert list(schema["properties"])[:5] == ["action", "vx", "vy", "vyaw", "duration_s"]
    assert schema["x-action-params"]["move"]["params"] == ["vx", "vy", "vyaw", "duration_s"]


def test_move_diagnostics_reach_the_result_and_info():
    nav = FakeNav()
    speed, clock = session(nav)
    speed.run(0.05, 0, 0, 1.0, threading.Event(), moving=lambda: clock.now >= 0.4)
    assert speed.stats["start_reason"] == "moving" and speed.stats["acquire_s"] == 0
    assert speed.stats["commands_sent"] >= 70 and 1.3 <= speed.stats["streamed_s"] <= 1.45
    speed, clock = session(FakeNav())
    speed.run(0.05, 0, 0, 1.0, threading.Event(), moving=lambda: False)
    assert speed.stats["start_reason"] == "grace"

    move, link, notes = card()
    result = move.dispatch("move", {"vx": 0.1, "duration_s": 1})
    move._on_move_done(result["action_id"], "completed", "", {"forward_m": 0.06}, 0.8,
                       {"start_reason": "distance", "commands_sent": 90})
    last = move.dispatch("info", {})["last_move"]
    assert last["status"] == "completed" and last["start_delay_s"] == 0.8
    assert last["diagnostics"]["start_reason"] == "distance" and last["odometry"]["forward_m"] == 0.06


def test_exception_history_keeps_only_changes():
    import io
    lines = [json.dumps({"event": "exception", "level": lvl, "exceptions": exc}) + "\n" for lvl, exc in
             [(0, [{"module": 2, "code": 7}]), (1, [{"module": 9, "code": 9}])] + [(0, [{"module": 116, "code": 1}])] * 20]
    link = SdkWorkerLink({}, lambda *a: None)
    link._read_events(io.StringIO("".join(lines)))
    assert [h["level"] for h in link.exception_history] == [0, 1, 0]


def _info(level, codes):
    items = [type("E", (), {"exception_moudle": m, "exception_code": c})() for m, c in codes]
    return type("Info", (), {"robot_exception": level, "exceptions": items})()


def test_wake_brake_is_tolerated_only_before_motion_and_only_briefly():
    class Module:
        def exception_state(self, cb):
            self.cb = cb
    clock = FakeClock()
    module = Module()
    worker = Worker(FakeNav(), lambda e: None, 50, exception_module=module, clock=clock)
    worker._session.stats = {"start_reason": None}  # still waiting for the base to move
    module.cb(_info(1, [(116, 1), (2, 2)]))  # brake while the motors wake (recorded on the robot)
    assert worker._blocked() is None
    clock.now = 1.9
    assert worker._blocked() is None
    clock.now = 2.1
    assert worker._blocked() == "chassis exception level 1"  # brake held too long
    module.cb(_info(0, [(116, 1)]))
    assert worker._blocked() is None

    module.cb(_info(1, [(116, 1), (311, 1)]))  # localisation timeout: never tolerated
    assert worker._blocked() == "chassis exception level 1"
    module.cb(_info(2, [(2, 2)]))  # emergency stop level: never tolerated
    assert worker._blocked() == "chassis exception level 2"
    worker._session.stats = {"start_reason": "distance"}  # already moving: any level stops
    module.cb(_info(1, [(116, 1), (2, 2)]))
    assert worker._blocked() == "chassis exception level 1"


def test_vendor_sdk_is_hash_pinned_in_image_without_host_mounts():
    from pathlib import Path
    root = Path(__file__).parents[1] / "rokae/helios"
    dockerfile = (root / "Dockerfile").read_text()
    assert "ARG VMR_SDK_URL=https://agi-phanthy-dev-1252788780.cos.ap-beijing.myqcloud.com/public/rokae/" in dockerfile
    assert "ARG VMR_SDK_SHA256=1f0f875c91455ce6bd274060cf2e435cfec94aabeb7019546290c54235f13784" in dockerfile
    assert "ARG SDK_PYTHON_SHA256=b6a41defec4975d94b4ff1950236e7383e5c02ba40ea48c9ec33c66087a35aab" in dockerfile
    assert "registry.npmmirror.com" in dockerfile and "github.com/astral-sh/python-build-standalone" in dockerfile
    assert 'sha256sum -c -' in dockerfile
    assert 'build_extract.py /tmp/vmr-sdk.zip /opt/vmr-sdk/lib' in dockerfile
    assert 'import nav, py_client_common, odometry, exception' in dockerfile
    service = (root / "deploy/service.yml").read_text()
    assert "HELIOS_SDK_PYTHON_DIR" not in service and "HELIOS_VMR_SDK_DIR" not in service
    assert ":/opt/sdk-python" not in service and ":/opt/vmr-sdk" not in service
    assert "HELIOS_CHASSIS_MOTION_ENABLED" in service and "HELIOS_CHASSIS_ALLOW_LATERAL" in service
    import yaml
    config = yaml.safe_load((root / "config.yaml").read_text())
    assert config["chassis_sdk_dir"] == "/opt/vmr-sdk" and config["chassis_sdk_python"] == "/opt/sdk-python/bin/python3.12"


def test_acp_failure_log_names_the_action(monkeypatch, capsys):
    import urllib.request as ur
    from rokae.helios import chassis_move
    monkeypatch.setattr(ur, "urlopen", lambda *a, **k: (_ for _ in ()).throw(OSError("refused")))
    chassis_move.acp_notify("helios_move_abc123", "completed", {})
    out = capsys.readouterr().out
    assert "action_id=helios_move_abc123" in out and "status=completed" in out and "/api/acp/complete" in out


def test_move_done_reports_displacement_and_peak_speed(monkeypatch):
    events = []
    worker = Worker(FakeNav(), events.append, 50, odom=OdomTracker(events.append))
    feed = lambda x, vx: worker._odom.on_odom(
        type("O", (), {"x": x, "y": 0.0, "theta": 0.0, "vx": vx, "vy": 0.0, "w": 0.0})())
    feed(0.0, 0.0)

    def run(vx, vy, wz, duration_s, stop_event, blocked, on_acquired=None, moving=None, correction=None):
        correction.begin()
        for x, v in ((0.2, 0.6), (0.9, 1.4), (1.6, 1.1), (1.9, 0.0)):
            feed(x, v)
        return "completed", ""
    worker._session.run = run
    original_sleep = time.sleep
    def fresh_sleep(seconds):
        original_sleep(seconds)
        feed(1.9, 0.0)
    worker._session._sleep = fresh_sleep
    worker._run("m1", threading.Event(), 2.0, 0.0, 0.0, 2.0)
    done = [e for e in events if e.get("event") == "move_done"][-1]
    assert done["odometry"]["forward_m"] == pytest.approx(1.9) and done["odometry"]["peak_vx_m_s"] == 1.4


def test_vendor_stdout_noise_cannot_corrupt_worker_events(tmp_path, monkeypatch, capfd):
    """Partial vendor lines on fd 1 used to be glued to the JSON events on the same pipe."""
    sdk = fake_sdk(tmp_path)
    monkeypatch.setenv("FAKE_NAV_LOG", str(tmp_path / "nav.log"))
    monkeypatch.setenv("FAKE_SDK_STDOUT_NOISE", "1")
    done = []
    link = SdkWorkerLink({"chassis_sdk_dir": str(sdk), "chassis_sdk_host": "127.0.0.1",
                          "chassis_sdk_port": 9003, "chassis_sdk_python": sys.executable},
                         lambda *event: done.append(event))
    link.ensure_started(timeout_s=5)  # the noise precedes "ready" without a newline
    assert link.wait_exception_state(2) and link.exception_level == 0
    link.send({"op": "move", "id": "n1", "vx": 0.1, "vy": 0.0, "wz": 0.0, "duration_s": 0.2})
    for _ in range(175):
        if done:
            break
        time.sleep(0.02)
    link.close()
    assert done and done[0][:2] == ("n1", "completed")
    assert "[client] connecting" in capfd.readouterr().out  # vendor output still reaches the logs


class SimulatedChassis(FakeNav):
    """Body-frame velocity response, world pose integration and zero-command braking."""

    def __init__(self, gain=1.3, response_s=0.12):
        super().__init__()
        self.clock = FakeClock()
        self.gain = gain
        self.response_s = response_s
        self.command = [0.0, 0.0, 0.0]
        self.velocity = [0.0, 0.0, 0.0]
        self.pose = [0.0, 0.0, 0.0]
        self.tracker = OdomTracker(lambda event: None, clock=self.clock)
        self.first_zero = None
        self.stop_event = threading.Event()
        self.cancel_at = None
        self.odom_until = float("inf")
        self.publish()

    def publish(self):
        if self.clock.now <= self.odom_until:
            from types import SimpleNamespace
            x, y, yaw = self.pose
            self.tracker.on_odom(SimpleNamespace(
                x=x, y=y, theta=math.atan2(math.sin(yaw), math.cos(yaw)),
                vx=self.velocity[0], vy=self.velocity[1], w=self.velocity[2]))

    def send_third_expected_speed(self, twist):
        super().send_third_expected_speed(twist)
        self.command = [twist.linear.x, twist.linear.y, twist.angular.z]
        if self.command == [0, 0, 0] and self.first_zero is None:
            self.first_zero = (self.clock.now, list(self.pose), list(self.velocity))
        return True

    def sleep(self, seconds):
        # Integrate at 500 Hz so tests do not alias the worker's 50 Hz loop.
        steps = max(1, math.ceil(seconds / 0.002))
        dt = seconds / steps
        for _ in range(steps):
            for axis, decel in enumerate((0.5, 0.5, math.radians(60))):
                speed = self.velocity[axis]
                if self.command[axis] == 0:
                    self.velocity[axis] = math.copysign(max(0, abs(speed) - decel * dt), speed)
                else:
                    goal = self.command[axis] * self.gain
                    self.velocity[axis] += (goal - speed) * (1 - math.exp(-dt / self.response_s))
            vx, vy, wz = self.velocity
            c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
            self.pose[0] += (c * vx - s * vy) * dt
            self.pose[1] += (s * vx + c * vy) * dt
            self.pose[2] += wz * dt
            self.clock.sleep(dt)
            self.publish()
            if self.cancel_at is not None and self.clock.now >= self.cancel_at:
                self.stop_event.set()


def simulate_corrected_move(monkeypatch, vx=0, vy=0, degrees=0, duration=3,
                            gain=1.3, response_s=0.12, odom=True, cancel_at=None,
                            odom_until=float("inf")):
    nav = SimulatedChassis(gain, response_s)
    nav.cancel_at, nav.odom_until = cancel_at, odom_until
    events = []
    worker = Worker(nav, events.append, 50, odom=nav.tracker if odom else None, clock=nav.clock)
    worker._session = SpeedSession(nav, 50, clock=nav.clock, sleep=nav.sleep)
    monkeypatch.setattr("rokae.helios.chassis_sdk_worker.time.sleep", nav.sleep)
    worker._run("simulation", nav.stop_event, vx, vy, math.radians(degrees), duration)
    return nav, worker, events[-1]


@pytest.mark.parametrize("degrees,duration", [(10, 9), (30, 3), (-30, 3), (10, 36), (-30, 24), (60, 1.5)])
def test_correction_rotation_model_reaches_nominal_angle(monkeypatch, degrees, duration):
    nav, _, result = simulate_corrected_move(monkeypatch, degrees=degrees, duration=duration)
    assert abs(math.degrees(nav.pose[2]) - degrees * duration) <= 2
    assert result["status"] == "completed"
    assert result["stop_reason"] == "target_reached"
    assert result["target"]["yaw_deg"] == degrees * duration
    assert result["error"]["yaw_deg"] == pytest.approx(math.degrees(nav.pose[2]) - degrees * duration, abs=0.1)


@pytest.mark.parametrize("vx,vy,duration", [(0.5, 0, 2), (-0.5, 0, 2), (0, 0.3, 5/3), (0, -0.3, 5/3)])
def test_correction_translation_model(monkeypatch, vx, vy, duration):
    nav, _, result = simulate_corrected_move(monkeypatch, vx=vx, vy=vy, duration=duration)
    assert abs(nav.pose[0] - vx * duration) <= 0.03
    assert abs(nav.pose[1] - vy * duration) <= 0.03
    assert result["stop_reason"] == "target_reached"
    assert result["stats"]["settled"] is True


def test_correction_combination_waits_for_slowest_axis(monkeypatch):
    nav, _, result = simulate_corrected_move(monkeypatch, vx=0.3, degrees=10, duration=3)
    assert result["stop_reason"] == "target_reached"
    assert nav.pose[0] >= 0.87
    assert math.degrees(nav.pose[2]) >= 28
    assert result["target"] == {"forward_m": 0.9, "left_m": 0.0, "yaw_deg": 30.0}


def test_correction_slow_acceleration_uses_bounded_extension(monkeypatch):
    nav, _, result = simulate_corrected_move(monkeypatch, vx=0.5, duration=2, gain=1, response_s=0.8)
    start_delay = result["start_delay_s"]
    assert 2 < nav.first_zero[0] - start_delay <= 2.52
    assert result["stop_reason"] in ("target_reached", "time_limit")
    assert result["stats"]["extension_s"] <= 0.5


@pytest.mark.parametrize("odom,odom_until", [(False, float("inf")), (True, 0.2)])
def test_correction_missing_or_stale_odometry_uses_original_time(monkeypatch, odom, odom_until):
    nav, _, result = simulate_corrected_move(monkeypatch, vx=0.5, duration=2,
                                             odom=odom, odom_until=odom_until)
    assert nav.first_zero[0] - result["start_delay_s"] == pytest.approx(2, abs=0.03)
    assert result["stop_reason"] == "no_odometry"
    assert result["error"] is None


def test_correction_cancel_zeroes_without_extension(monkeypatch):
    nav, _, result = simulate_corrected_move(monkeypatch, vx=0.5, duration=10, cancel_at=1)
    assert nav.first_zero[0] <= 1.03
    assert result["status"] == "cancelled"
    assert result["stop_reason"] == "cancelled"
    assert nav.calls[-1] == "release"


@pytest.mark.parametrize("duration", [2, 8])
def test_correction_unreachable_target_stops_at_extension_cap(monkeypatch, duration):
    nav, _, result = simulate_corrected_move(monkeypatch, vx=0.5, duration=duration, gain=0.1)
    assert result["stop_reason"] == "time_limit"
    extension = min(0.25 * duration, 1)
    assert nav.first_zero[0] - result["start_delay_s"] == pytest.approx(duration + extension, abs=0.02)
    assert result["stats"]["extension_s"] == pytest.approx(extension, abs=0.001)
    assert nav.clock.now < result["start_delay_s"] + duration + 3


def test_correction_calibration_uses_measured_zero_speed_and_coast(monkeypatch):
    _, _, result = simulate_corrected_move(monkeypatch, vx=0.5, duration=3)
    stats = result["stats"]
    assert stats["settled"]
    speed, coast = stats["zero_velocity"]["forward_m_s"], stats["coast"]["forward_m"]
    assert speed > 0.5 and coast > 0
    assert speed ** 2 / (2 * coast) == pytest.approx(0.5, abs=0.01)


def test_correction_stale_quiet_sample_does_not_confirm_settled():
    from types import SimpleNamespace
    clock = FakeClock()
    tracker = OdomTracker(lambda event: None, clock=clock)
    tracker.on_odom(SimpleNamespace(x=0, y=0, theta=0, vx=0, vy=0, w=0))
    events = []
    worker = Worker(FakeNav(), events.append, 50, odom=tracker, clock=clock)
    worker._session = SpeedSession(FakeNav(), 50, clock=clock, sleep=clock.sleep)
    def run(*args, correction=None, **kwargs):
        if correction is not None:
            correction.begin()
        worker._session.stats = {}
        return "completed", ""
    worker._session.run = run
    worker._run("quiet", threading.Event(), 0.1, 0, 0, 1)
    assert events[-1]["stats"].get("settled", True) is False
    assert events[-1]["error"] is None


@pytest.mark.parametrize("value", [0, -1, float("nan"), float("inf"), True])
@pytest.mark.parametrize("key", ["chassis_linear_decel_m_s2", "chassis_angular_decel_deg_s2"])
def test_correction_invalid_deceleration_rejected(key, value):
    with pytest.raises(ValueError):
        HeliosChassisMove({key: value})


@pytest.mark.parametrize("status,message", [("completed", ""), ("error", "chassis exception")])
def test_correction_terminal_details_reach_acp_and_info(status, message):
    import io
    move, _, notes = card()
    try:
        response = move.dispatch("move", {"vx": 0.1, "duration_s": 1})
        target = {"forward_m": 0.1, "left_m": 0, "yaw_deg": 0}
        error = {"forward_m": 0.01, "left_m": 0, "yaw_deg": 0}
        assert response["target"] == target
        event = {"event": "move_done", "id": response["action_id"], "status": status,
                 "message": message, "target": target, "error": error,
                 "stop_reason": "target_reached" if status == "completed" else "chassis_exception",
                 "stats": {"settled": True, "extension_s": 0}, "odometry": {"forward_m": 0.11}}
        reader = SdkWorkerLink({}, move._on_move_done)
        reader._read_events(io.StringIO(json.dumps(event) + "\n"))
        last = move.dispatch("info", {})["last_move"]
        assert last["target"] == target
        assert last["stop_reason"] == event["stop_reason"]
        assert last["diagnostics"] == event["stats"]
        assert last["error" if status == "completed" else "tracking_error"] == error
        if status == "error":
            assert last["error"] == message
        assert len(notes) == 1 and notes[0][1] == status
        assert notes[0][2]["target"] == target
    finally:
        move.stop()


class DeferredStopTimer:
    pending = []

    def __init__(self, interval, function, args=(), kwargs=None):
        self.function, self.args, self.kwargs = function, args, kwargs or {}

    def start(self):
        self.pending.append(self)

    def fire(self):
        self.function(*self.args, **self.kwargs)


def test_stop_timeout_kills_blocked_sdk_before_terminal_result(tmp_path, monkeypatch):
    sdk = fake_sdk(tmp_path)
    nav_path = sdk / "lib/nav.py"
    with nav_path.open("a") as f:
        f.write("\n_original_send = send_third_expected_speed\n"
                "def send_third_expected_speed(t):\n"
                "    _original_send(t)\n"
                "    if t.linear.x != 0:\n"
                "        import time\n"
                "        while True: time.sleep(1)\n"
                "    return True\n")
    log = tmp_path / "blocked-nav.log"
    monkeypatch.setenv("FAKE_NAV_LOG", str(log))
    notes = []
    move = HeliosChassisMove({**CONFIG, "chassis_sdk_dir": str(sdk),
                             "chassis_sdk_host": "127.0.0.1", "chassis_sdk_port": 9003,
                             "chassis_sdk_python": sys.executable},
                            notify=lambda *args: notes.append((args, proc.poll())))
    proc = None
    try:
        result = move.dispatch("move", {"vx": 0.1, "duration_s": 120})
        proc = move.link._proc
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if any(row[0] == "speed" and row[1] != 0 for row in read_log(log)):
                break
            time.sleep(0.01)
        else:
            pytest.fail("fake SDK never entered the blocking send")
        DeferredStopTimer.pending = []
        monkeypatch.setattr("rokae.helios.chassis_move.threading.Timer", DeferredStopTimer)
        move.dispatch("stop_move", {})
        assert move._active is not None and not notes
        DeferredStopTimer.pending[-1].fire()
        assert proc.poll() is not None, "stop fallback must terminate the blocked worker before completion"
        assert notes and notes[0][0][:2] == (result["action_id"], "error")
        assert notes[0][1] is not None
        assert move._last_move["stop_reason"] == "stop_timeout"
    finally:
        if proc is not None and proc.poll() is None:
            proc.kill()
            proc.wait(timeout=3)
        move.stop()


def test_old_stop_timer_does_not_kill_a_later_move(monkeypatch):
    DeferredStopTimer.pending = []
    monkeypatch.setattr("rokae.helios.chassis_move.threading.Timer", DeferredStopTimer)
    move, link, notes = card()
    first = move.dispatch("move", {"vx": 0.1, "duration_s": 5})
    move.dispatch("stop_move", {})
    timer = DeferredStopTimer.pending[-1]
    move._on_move_done(first["action_id"], "cancelled", "")
    second = move.dispatch("move", {"vx": 0.1, "duration_s": 5})
    timer.fire()
    assert link.killed == 0 and move._active["id"] == second["action_id"]
    assert len(notes) == 1
    move._on_move_done(second["action_id"], "completed", "")
    move.stop()


def test_old_worker_eof_cannot_finish_a_new_move():
    import io
    move, _, notes = card()
    first = move.dispatch("move", {"vx": 0.1, "duration_s": 5})
    move._on_move_done(first["action_id"], "cancelled", "")
    second = move.dispatch("move", {"vx": 0.1, "duration_s": 5})
    old_reader = SdkWorkerLink({}, move._on_move_done)
    old_reader._read_events(io.StringIO(json.dumps({"event": "move_started", "id": first["action_id"]}) + "\n"))
    assert move._active is not None and move._active["id"] == second["action_id"]
    assert len(notes) == 1
    move._on_move_done(second["action_id"], "completed", "")
    move.stop()
