"""Bumi waist contract through the real card and SDK-shaped test doubles."""
import importlib.util
import json
import math
import os
from pathlib import Path
import queue
import threading
import time
from types import SimpleNamespace

import pytest


ROOT = Path(__file__).resolve().parents[1]
BUMI = ROOT / "noetix/bumi"


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


card_module = load("waist_card_test", BUMI / "waist_control.py")
worker = load("waist_worker_test", BUMI / "waist_worker.py")


LOOKS = ["look_left", "look_right", "look_around", "look_forward"]


@pytest.fixture
def standing(monkeypatch):
    """Inject only the local reader result. Never accept posture via MCP."""
    monkeypatch.syspath_prepend(str(BUMI))
    import waist_check
    def sample(cancel):
        return {"state": "sampled", "message": "站姿样本",
                "standing_screen": {"passed": True, "last_arrival_ns": time.monotonic_ns()}}, None
    monkeypatch.setattr(waist_check, "capture", sample)
    return queue.Queue()


def finish(card, action, args):
    events = queue.Queue()
    card._notify = lambda *event: events.put(event)
    queued = card.dispatch(action, args)
    assert queued["state"] == "queued" and not queued["hardware_command"]
    aid, status, result, tool = events.get(timeout=3)
    assert aid == queued["action_id"] == result["action_id"] and tool == "waist_control"
    assert status == "completed" and result["state"] == "simulated"
    return result


@pytest.mark.parametrize("angle", [-90, -30, 0, 30, 90])
def test_run_accepts_full_task_range(angle, standing):
    card = card_module.WaistControlPlugin({}, "test", None)
    result = finish(card, "run", {"angle_deg": angle})
    assert result["state"] == "simulated"
    assert result["position_verified"] is False and "未向机器人" in result["message"]
    assert result["angle_deg"] == angle
    assert result["backend"] == "simulation"
    assert result["hardware_command"] is False


@pytest.mark.parametrize("angle", [None, "30", True, False, -90.1, 90.1, float("nan"), float("inf")])
def test_invalid_run_never_opens_session(angle):
    def forbidden():
        pytest.fail("invalid input opened a controller")
    card = card_module.WaistControlPlugin({}, "test", None, session_factory=forbidden)
    with pytest.raises(ValueError):
        card.dispatch("run", {"angle_deg": angle})


@pytest.mark.parametrize("angle", [None, "bad", 999, True, float("nan")])
def test_reset_ignores_angle(angle, standing):
    card = card_module.WaistControlPlugin({}, "test", None)
    result = finish(card, "reset", {"angle_deg": angle})
    assert result["requested_angle_deg"] == result["angle_deg"] == 0
    assert finish(card, "reset", {})["state"] == "simulated"
    assert finish(card, "run", {"angle_deg": 30, "mode": "reset"})["angle_deg"] == 30


def test_standing_feedback_is_read_only_and_separate_from_simulated_target(standing):
    reads = []
    states = [SimpleNamespace(motor_id=i, error=0, pos=0.0) for i in range(21)]
    states[20].pos = -math.radians(3)

    def joints():
        reads.append(1)
        return reversed(states)

    high = SimpleNamespace(get_mode=lambda: 2, get_joint_state=joints,
                           publish_cmd=lambda *a: pytest.fail("chassis command"))
    card = card_module.WaistControlPlugin({}, "test", None, high)
    card.start()
    for backend in ("sdk", "standing"):
        blocked = card.dispatch("run", {"angle_deg": 90, "backend": backend, "confirm": True})
        assert blocked["state"] == "error" and blocked["hardware_command"] is False
    assert not reads
    info = card.dispatch("info", {})
    actual = info["waist_feedback"]
    assert "当前仅模拟" in info["description"]
    assert "3.00°" in info["description"] and "模式 2" in info["description"]
    assert len(reads) == 1 and actual["workmode"] == 2 and actual["available"]
    assert actual["right_positive_deg"] == pytest.approx(3)
    assert not actual["position_verified"] and not actual["standing_waist_supported"]
    assert not actual["timestamp_available"]
    result = finish(card, "run", {"angle_deg": 90})
    info = card.dispatch("info", {})
    assert info["last_result"] == result and not result["position_verified"]
    assert result["angle_deg"] == 90 and not result["hardware_command"]
    assert "90.00°" in info["description"] and "上次模拟目标" in info["description"]
    assert not info["waist_feedback"]["available"] and len(reads) == 1


@pytest.mark.parametrize("problem", ["raw_error", "duplicate", "missing", "nan", "range", "offline"])
def test_unreliable_observation_never_reports_measured_degrees(problem):
    states = [SimpleNamespace(motor_id=i, error=0, pos=0.0) for i in range(21)]
    high = SimpleNamespace(get_mode=lambda: 3, get_joint_state=lambda: states)
    if problem == "raw_error":
        states[20].error = 1
    elif problem == "duplicate":
        states[2].motor_id = 20
    elif problem == "missing":
        states.pop()
    elif problem == "nan":
        states[20].pos = float("nan")
    elif problem == "range":
        states[20].pos = math.pi
    else:
        high = None
    card = card_module.WaistControlPlugin({}, "test", None, high)
    info = card.dispatch("info", {})
    feedback = info["waist_feedback"]
    assert feedback["reason"] in info["description"]
    assert not feedback["available"] and "right_positive_deg" not in feedback
    assert not feedback["position_verified"]
    if problem == "raw_error":
        assert feedback["raw_error"] == 1
        assert "状态码 1" in info["description"]


def test_canvas_actions_and_lifecycle_never_reuse_a_saved_mode(standing):
    sessions = []
    def factory():
        session = card_module.SimulatedWaistSession()
        sessions.append(session)
        return session
    card = card_module.WaistControlPlugin({}, "test", None, session_factory=factory)
    card.start()
    for legacy in ("config", "execute"):
        assert card.dispatch(legacy, {"mode": "reset", "confirm": True})["state"] == "error"
    assert sessions == []
    finish(card, "reset", {})
    assert len(sessions) == 1
    card.stop()
    assert sessions[0].closed
    assert card.dispatch("info", {})["state"] == "idle"
    schema = card.get_tool()
    assert "configSchema" not in schema
    assert "mode" not in schema["inputSchema"]["properties"]
    assert schema["inputSchema"]["properties"]["action"]["enum"] == [
        "run", "reset", "check", "info", "start", "stop", *LOOKS]
    assert schema["inputSchema"]["x-action-params"]["check"]["params"] == []
    assert schema["inputSchema"]["properties"]["angle_deg"]["minimum"] == -90
    assert schema["inputSchema"]["properties"]["angle_deg"]["maximum"] == 90


@pytest.mark.parametrize("action", ["run", "reset"])
@pytest.mark.parametrize("config,high", [
    ({"backend": "sdk"}, SimpleNamespace(get_mode=lambda: 0)),
    ({"backend": "sdk", "supported_low_level_bench": True}, None),
    ({"backend": "sdk", "supported_low_level_bench": True}, SimpleNamespace(get_mode=lambda: 2)),
    ({"backend": "sdk", "supported_low_level_bench": True}, SimpleNamespace(get_mode=lambda: 3)),
    ({"backend": "sdk", "supported_low_level_bench": True}, SimpleNamespace(get_mode=lambda: 26)),
])
def test_sdk_preflight_blocks_before_any_worker(config, high, action):
    def forbidden():
        pytest.fail("unready SDK control opened a process")
    card = card_module.WaistControlPlugin(config, "test", None, high, session_factory=forbidden)
    card._notify = lambda *args: pytest.fail("refused request sent ACP")
    result = card.dispatch(action, {"angle_deg": 10, "confirm": True})
    assert "action_id" not in result
    assert result["state"] == "error"
    assert result["hardware_command"] is False


def test_stop_cancels_inflight_move_and_busy_requests_do_not_queue(standing):
    entered, release = threading.Event(), threading.Event()
    class Session(card_module.SimulatedWaistSession):
        def move(self, angle):
            entered.set()
            assert release.wait(2)
            return {"state": "completed", "hardware_command": True}
        def close(self):
            super().close()
            release.set()
    session = Session()
    card = card_module.WaistControlPlugin({}, "test", None, session_factory=lambda: session)
    card._notify = lambda *event: standing.put(event)
    queued = card.dispatch("run", {"angle_deg": 20})
    assert entered.wait(2)
    assert card.dispatch("run", {"angle_deg": 30})["state"] == "busy"
    card.stop()
    aid, status, result, _ = standing.get(timeout=3)
    assert aid == queued["action_id"] and status == result["state"] == "cancelled"
    assert card.dispatch("info", {})["state"] == "idle"


def test_stop_during_preflight_does_not_restart_worker():
    entered, release = threading.Event(), threading.Event()
    def mode():
        entered.set()
        assert release.wait(2)
        return 0
    def forbidden():
        pytest.fail("stop was followed by a late SDK start")
    card = card_module.WaistControlPlugin(
        {"backend": "sdk", "supported_low_level_bench": True}, "test", None,
        SimpleNamespace(get_mode=mode), session_factory=forbidden)
    results = []
    thread = threading.Thread(target=lambda: results.append(
        card.dispatch("run", {"angle_deg": 20, "confirm": True})))
    thread.start()
    assert entered.wait(2)
    card.stop()
    release.set()
    thread.join(2)
    assert results == [{"state": "cancelled", "hardware_command": False}]
    assert card.dispatch("info", {})["state"] == "idle"


def sdk_card(factory):
    return card_module.WaistControlPlugin(
        {"backend": "sdk", "supported_low_level_bench": True}, "test", None,
        SimpleNamespace(get_mode=lambda: 0), session_factory=factory)


@pytest.mark.parametrize("mode", ["run", "reset"])
def test_sdk_confirmation_is_strict_per_action_and_not_configurable(mode):
    card = sdk_card(lambda: pytest.fail("unconfirmed SDK session"))
    card.dispatch("config", {"mode": mode, "confirm": True})
    for attrs in [{}, *({"confirm": v} for v in (None, False, 1, 1.0, "true", [True]))]:
        reply = card.dispatch(mode, {"angle_deg": 1, **attrs})
        assert reply["state"] == "error" and "confirm" in reply["error"]
        assert "action_id" not in reply and reply["hardware_command"] is False
    assert card.dispatch("info", {})["active_action_id"] is None


def test_backend_specific_form_and_completion_contract():
    sim = card_module.WaistControlPlugin({}, "test", None)
    for card in (sim, sdk_card(lambda: pytest.fail("schema must not open a session"))):
        schema = card.get_tool()["inputSchema"]
        actions = schema["x-action-params"]
        assert set(actions) == set(schema["properties"]["action"]["enum"])
        assert all(actions[name]["params"] == [] for name in ("start", "stop", "info"))
        assert "config" not in actions and "execute" not in actions
        assert schema["x-is-dangerous"] is True
        if card is sim:
            assert schema["x-completion"] == {"actions": ["check", "run", "reset", *LOOKS], "timeout": 15}
            assert all(not actions[name]["params"] for name in LOOKS)
            assert actions["run"]["required"] == ["angle_deg"]
            assert "confirm" not in schema["properties"]
            assert actions["run"]["params"] == ["angle_deg"]
            assert not actions["reset"]["params"]
        else:
            assert schema["x-completion"] == {"actions": ["run", "reset", "check"], "timeout": 60}
            assert actions["reset"]["params"] == ["confirm"]
            assert actions["run"]["params"] == ["angle_deg", "confirm"]
            assert schema["properties"]["confirm"]["default"] is False
            assert schema["properties"]["confirm"]["type"] == "boolean"
            assert schema["properties"]["confirm"]["enum"] == [False, True]


def test_sdk_terminal_post_success_error_cancel_and_next_action(monkeypatch):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    events = queue.Queue()

    class Receiver(BaseHTTPRequestHandler):
        def do_POST(self):
            data = self.rfile.read(int(self.headers["Content-Length"]))
            events.put((self.path, json.loads(data)))
            self.send_response(200)
            self.end_headers()

    class Session:
        def __init__(self):
            self.entered, self.closed = threading.Event(), threading.Event()

        def move(self, angle):
            self.entered.set()
            if angle == 10:
                raise RuntimeError("test fault")
            if angle == 20:
                assert self.closed.wait(3)
            return {"state": "completed", "angle_deg": angle, "position_verified": False}

        def close(self):
            self.closed.set()

    with ThreadingHTTPServer(("127.0.0.1", 0), Receiver) as server:
        monkeypatch.setenv("AGENT_CORE_URL", f"http://127.0.0.1:{server.server_port}/")
        monkeypatch.setenv("no_proxy", "127.0.0.1")
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        seen = set()
        sessions = queue.Queue()
        card = sdk_card(sessions.get_nowait)
        try:
            for angle, status in [(0, "completed"), (10, "error"), (20, "cancelled"), (30, "completed")]:
                session = Session()
                sessions.put(session)
                args = {"angle_deg": angle, "confirm": True}
                reply = card.dispatch("run", args)
                assert reply["state"] == "queued"
                action_id = reply["action_id"]
                assert action_id and action_id not in seen
                seen.add(action_id)
                assert session.entered.wait(2)
                if status == "cancelled":
                    assert card.dispatch("info", {})["active_action_id"] == action_id
                    assert card.dispatch("run", args) == {"state": "busy", "hardware_command": False}
                    card.stop()
                    card.stop()
                path, event = events.get(timeout=4)
                assert path == "/api/acp/complete"
                assert session.closed.is_set()
                assert (event["action_id"], event["status"], event["tool"]) == (action_id, status, "waist_control")
                assert event["result"]["state"] == status
                assert event["result"]["requested_angle_deg"] == angle
                info = card.dispatch("info", {})
                assert info["active_action_id"] is None
                if status == "cancelled":
                    assert info["state"] == "idle" and info["last_result"]["action_id"] != action_id
                else:
                    assert info["last_result"] == event["result"]
                assert card.dispatch("run", {"angle_deg": angle})["state"] == "error"
        finally:
            card.stop()
            server.shutdown()
            thread.join(3)
        assert events.empty()


def test_thread_start_failure_leaves_slot_available(monkeypatch):
    card = sdk_card(lambda: pytest.fail("failed worker opened a session"))
    def fail_start(self):
        raise RuntimeError("cannot start worker")
    monkeypatch.setattr(threading.Thread, "start", fail_start)
    for _ in range(2):
        reply = card.dispatch("run", {"angle_deg": 10, "confirm": True})
        assert reply["state"] == "error" and "action_id" not in reply
        assert card.dispatch("info", {})["active_action_id"] is None


def test_sdk_shutdown_failure_retains_sender_until_stop_succeeds():
    class Session:
        attempts = 0
        def move(self, angle):
            return {"state": "completed"}
        def close(self):
            self.attempts += 1
            if self.attempts <= 2:
                raise RuntimeError("still running")
    session = Session()
    card = sdk_card(lambda: session)
    events = queue.Queue()
    card._notify = lambda *args: events.put(args)
    args = {"confirm": True, "angle_deg": 10}
    first = card.dispatch("run", args)
    action_id, status, terminal, _ = events.get(timeout=2)
    assert (action_id, status) == (first["action_id"], "error")
    assert terminal["control_released"] is False
    assert card.stop()["control_released"] is False
    assert card.dispatch("run", args)["control_released"] is False
    assert card.stop()["control_released"] is True
    second = card.dispatch("reset", {"confirm": True, "angle_deg": 999})
    action_id, status, terminal, _ = events.get(timeout=2)
    assert (action_id, status) == (second["action_id"], "completed")
    assert terminal["requested_angle_deg"] == 0 and events.empty()


class Clock:
    def __init__(self):
        self.now = 0.0
    def __call__(self):
        return self.now
    def sleep(self, seconds):
        self.now += seconds


class Controller:
    def __init__(self):
        self.positions = [0.01 * index for index in range(20)] + [0.0]
        self.commands = []
    def get_joint_state(self):
        return [SimpleNamespace(motor_id=i, pos=q, error=0) for i, q in enumerate(self.positions)]
    def set_joint(self, commands):
        self.commands.append(commands)
        self.positions = [command.pos for command in commands]


@pytest.mark.parametrize("angle", [-90, -30, 0, 30, 90])
def test_sdk_contract_sign_rate_limit_and_twenty_joints_preserved(angle):
    controller, clock = Controller(), Clock()
    initial = list(controller.positions)
    result = worker.move_waist(controller, SimpleNamespace, angle, clock=clock, sleep=clock.sleep)
    target = max(-1.57, min(1.57, -math.radians(angle)))
    assert result["position_verified"] is False  # no feedback timestamp from the SDK
    assert result["feedback_in_tolerance"] is True
    assert result["commanded_joint_rad"] == target
    assert result["model_limit_applied"] == (abs(angle) == 90)
    previous = 0.0
    for batch in controller.commands:
        assert len(batch) == 21
        assert [c.motor_id for c in batch] == list(range(21))
        assert [c.pos for c in batch[:20]] == initial[:20]
        assert abs(batch[20].pos - previous) <= math.radians(20) * 0.02 + 1e-9
        previous = batch[20].pos


@pytest.mark.parametrize("kind", ["error", "missing", "duplicate", "nan"])
def test_malformed_joint_feedback_never_sends(kind):
    controller = Controller()
    original = controller.get_joint_state
    def invalid():
        states = original()
        if kind == "error":
            states[3].error = 1
        elif kind == "missing":
            states.pop()
        elif kind == "duplicate":
            states[20].motor_id = 0
        else:
            states[20].pos = float("nan")
        return states
    controller.get_joint_state = invalid
    with pytest.raises(ValueError):
        worker.move_waist(controller, SimpleNamespace, 10)
    assert controller.commands == []


def test_feedback_timeout_is_not_reported_completed():
    controller, clock = Controller(), Clock()
    controller.set_joint = lambda commands: controller.commands.append(commands)
    with pytest.raises(TimeoutError):
        worker.move_waist(controller, SimpleNamespace, 30, clock=clock, sleep=clock.sleep)


def test_factory_mode_change_stops_further_joint_writes():
    controller, clock = Controller(), Clock()
    modes = iter([0, 0, 26])
    with pytest.raises(RuntimeError, match="workmode changed"):
        worker.move_waist(controller, SimpleNamespace, 30, clock=clock, sleep=clock.sleep,
                          mode_reader=lambda: next(modes))
    assert len(controller.commands) == 2


@pytest.mark.parametrize("mode_change", [False, True])
def test_sdk_sender_is_one_shot_and_checks_parent_mode(tmp_path, monkeypatch, mode_change):
    (tmp_path / "highcontrol_py.py").write_text(
        "raise ImportError('high and low bindings must remain separate')\n", encoding="utf-8")
    (tmp_path / "lowcontrol_py.py").write_text(
        "from types import SimpleNamespace\n"
        "from common import logsafe\n"
        "assert logsafe._installed\n"
        "class MotorCmd: pass\n"
        "class LowController:\n"
        "    @classmethod\n"
        "    def instance(cls): return cls()\n"
        "    def init(self):\n"
        "        self.positions = [0.0] * 21\n"
        "        return True\n"
        "    def get_joint_state(self):\n"
        "        return [SimpleNamespace(motor_id=i, pos=q, error=0) for i,q in enumerate(self.positions)]\n"
        "    def set_joint(self, commands):\n"
        "        self.positions = [c.pos for c in commands]\n", encoding="utf-8")
    child = tmp_path / "stub_process.py"
    child.write_text(
        "from common import logsafe\n"
        "logsafe.install(check_fd=False)\n"
        "from lowcontrol_py import LowController, MotorCmd\n"
        "from waist_worker import serve\n"
        "fake = LowController.instance()\n"
        "assert fake.init()\n"
        "serve(fake, MotorCmd)\n", encoding="utf-8")
    monkeypatch.setenv("PYTHONPATH", os.pathsep.join((str(tmp_path), str(ROOT), str(BUMI))))
    checks = []
    def mode():
        checks.append(1)
        return 26 if mode_change and len(checks) > 1 else 0
    session = worker.SDKWaistSession(mode, child)
    try:
        if mode_change:
            with pytest.raises(RuntimeError, match="workmode changed"):
                session.move(3)
        else:
            result = session.move(3)
            assert result["feedback_in_tolerance"] is True
            assert result["position_verified"] is False
            assert result["holding"] is False
            assert result["commanded_joint_rad"] == pytest.approx(-math.radians(3))
        assert len(checks) > 1
        assert session._process.poll() is not None
    finally:
        session.close()
    assert session._process.poll() is not None
    assert not session._reader.is_alive()


def test_real_http_mcp_contract_for_canvas_actions(monkeypatch, standing):
    import sys
    from http.server import ThreadingHTTPServer
    from urllib.request import Request, urlopen
    fake_ros = SimpleNamespace(executors=SimpleNamespace())
    monkeypatch.setitem(sys.modules, "rclpy", fake_ros)
    monkeypatch.setitem(sys.modules, "rclpy.executors", fake_ros.executors)
    monkeypatch.syspath_prepend(str(BUMI))
    main = load("waist_http_bundle_test", BUMI / "main.py")
    monkeypatch.delenv("CONFIG_PATH", raising=False)
    cfg = main._load_config()
    waist = cfg["plugins"]["waist_control"]
    assert waist["enabled"] is True and waist["backend"] == "simulation"
    assert waist["supported_low_level_bench"] is False
    # Isolate all other hardware plugins without overriding the waist settings.
    main._bundle = main.BumiDeviceBundle(
        {"plugins": {"waist_control": waist}}, "test", None, None, None)
    server = ThreadingHTTPServer(("127.0.0.1", 0), main.make_handler())
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        def rpc(method, params):
            request = Request(f"http://127.0.0.1:{server.server_port}/mcp",
                              data=json.dumps({"jsonrpc": "2.0", "id": 1, "method": method,
                                               "params": params}).encode(),
                              headers={"Content-Type": "application/json"})
            with urlopen(request, timeout=3) as response:
                return json.load(response)
        assert rpc("tools/list", {})["result"]["tools"][0]["name"] == "waist_control"
        def call(arguments):
            response = rpc("tools/call", {"name": "waist_control", "arguments": arguments})
            return json.loads(response["result"]["content"][0]["text"])
        main._bundle._plugins[0]._notify = lambda *event: standing.put(event)
        for action, path in [("run", [-90]), ("reset", [0]), ("look_left", [-30]),
                             ("look_right", [30]), ("look_forward", [0]), ("look_around", [-30, 30, 0])]:
            queued = call({"action": action, "angle_deg": -90 if action == "run" else "ignored"})
            assert queued["state"] == "queued" and not queued["hardware_command"]
            aid, status, reply, tool = standing.get(timeout=3)
            assert (aid, status, tool) == (queued["action_id"], "completed", "waist_control")
            assert reply["sequence_deg"] == path and reply["backend"] == "simulation"
            assert reply["state"] == "simulated" and reply["position_verified"] is False
            assert not reply["hardware_command"] and reply["angle_deg"] == path[-1]
        assert call({"action": "stop"})["control_released"] is True
    finally:
        server.shutdown()
        server.server_close()
        thread.join(3)
        main._bundle.stop_all()


@pytest.mark.parametrize("action", ["run", "reset", "check", *LOOKS])
def test_fast_failure_waits_for_queued_mcp_response(monkeypatch, action):
    import sys
    from http.server import ThreadingHTTPServer
    from urllib.request import Request, urlopen

    fake_ros = SimpleNamespace(executors=SimpleNamespace())
    monkeypatch.setitem(sys.modules, "rclpy", fake_ros)
    monkeypatch.setitem(sys.modules, "rclpy.executors", fake_ros.executors)
    monkeypatch.syspath_prepend(str(BUMI))
    main = load("waist_ordering_test", BUMI / "main.py")
    main._bundle = main.BumiDeviceBundle({}, "test", None, None, None)
    failed, accepted, notified = threading.Event(), threading.Event(), threading.Event()
    replies, completions = queue.Queue(), queue.Queue()

    def fail_immediately():
        failed.set()
        raise RuntimeError("SDK failed before HTTP reply")

    if action == "check" or action in LOOKS:
        import waist_check
        card = card_module.WaistControlPlugin({}, "test", None)
        monkeypatch.setattr(waist_check, "capture", lambda cancel: fail_immediately())
    else:
        card = sdk_card(fail_immediately)
    main._bundle._plugins.append(card)

    def notify(action_id, status, result, tool):
        completions.put((action_id, status, result, tool, accepted.is_set()))
        notified.set()

    card._notify = notify

    class PausedHandler(main.make_handler()):
        def _send(self, status, body):
            # Force the worker to fail before writing any response bytes.
            assert failed.wait(2)
            replies.put(notified.wait(0.2))
            super()._send(status, body)
            # The client can now record the ID before the write hook runs.
            assert accepted.wait(3)

    with ThreadingHTTPServer(("127.0.0.1", 0), PausedHandler) as server:
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            rpc = {"jsonrpc": "2.0", "method": "tools/call", "id": 1,
                   "params": {"name": "waist_control",
                              "arguments": {"action": action, "confirm": True, "angle_deg": 1}}}
            req = Request(f"http://127.0.0.1:{server.server_port}/mcp",
                          data=json.dumps(rpc).encode(), headers={"Content-Type": "application/json"})
            with urlopen(req, timeout=5) as response:
                queued = json.loads(json.load(response)["result"]["content"][0]["text"])
                assert queued["state"] == "queued" and queued["action_id"]
                assert queued["action"] == action
                if action == "check" or action in LOOKS:
                    assert "requested_angle_deg" not in queued and not queued["hardware_command"]
                else:
                    assert queued["requested_angle_deg"] == (1 if action == "run" else 0)
                accepted.set()
            assert not replies.get(timeout=2), "ACP overtook the admission reply"
            action_id, status, result, tool, after_reply = completions.get(timeout=2)
            assert after_reply and (action_id, status, tool) == (queued["action_id"], "error", "waist_control")
            if action == "check" or action in LOOKS:
                assert result["state"] == ("unavailable" if action == "check" else "error")
                assert result["reason"] == "CHECK_FAILED"
            else:
                assert result["error"] == "SDK failed before HTTP reply"
            assert completions.empty()
        finally:
            accepted.set()
            server.shutdown()
            thread.join(3)
            card.stop()


def test_waist_image_excludes_sender_and_low_level_binding():
    packaging = load("waist_packaging_test", ROOT / "tests/test_dockerfile_copies.py")
    packaging.test_every_copied_path_exists(BUMI / "Dockerfile")
    docker = (BUMI / "Dockerfile").read_text(encoding="utf-8")
    assert "COPY waist_control.py /work/" in docker
    assert "waist_worker" not in docker and "lowcontrol_py" not in docker
    assert "highcontrol_py mediacontrol_py" in docker
    assert card_module.WaistControlPlugin.PREFIX == "waist_control"
    assert card_module.WaistControlPlugin({}, "test", None).get_tool()["name"] == "waist_control"
    assert not hasattr(card_module, "SDKWaistSession")
    assert "from lowcontrol_py import" not in (BUMI / "waist_worker.py").read_text()


@pytest.mark.parametrize("bench", [False, True])
def test_even_confirmed_sdk_config_cannot_open_a_sender(bench):
    legacy = card_module.WaistControlPlugin(
        {"backend": "sdk", "supported_low_level_bench": bench, "confirm": True},
        "test", None, SimpleNamespace(get_mode=lambda: 0))
    schema = legacy.get_tool()["inputSchema"]
    assert schema["properties"]["action"]["enum"] == ["check", "info", "start", "stop"]
    assert schema["x-completion"] == {"actions": ["check"], "timeout": 15}
    assert set(schema["properties"]) == {"action"}
    for action in ("run", "reset"):
        for backend in ("simulation", "sdk", "read_only"):
            reply = legacy.dispatch(action, {"backend": backend, "confirm": True, "angle_deg": 1})
            assert reply["state"] == "error" and reply["hardware_command"] is False
            assert legacy._session is None
    card = card_module.WaistControlPlugin({}, "test", None, SimpleNamespace(get_mode=lambda: 0))
    for action in ("run", "reset"):
        result = card.dispatch(action, {"angle_deg": 1, "backend": "sdk", "confirm": True})
        assert result["state"] == "error" and result["hardware_command"] is False
        assert card._session is None


def test_local_bundle_wires_real_card_and_prohibits_mixed_sdk_writers(monkeypatch, tmp_path, standing):
    import sys
    fake_ros = SimpleNamespace(executors=SimpleNamespace())
    monkeypatch.setitem(sys.modules, "rclpy", fake_ros)
    monkeypatch.setitem(sys.modules, "rclpy.executors", fake_ros.executors)
    monkeypatch.syspath_prepend(str(BUMI))
    main = load("waist_real_bundle_test", BUMI / "main.py")
    config_path = tmp_path / "mounted.yaml"
    monkeypatch.setenv("CONFIG_PATH", str(config_path))
    config_path.write_text("plugins: {}", encoding="utf-8")
    legacy = main.BumiDeviceBundle(main._load_config(), "test", None, None, None)
    assert legacy.dispatch("waist_control", {"action": "info"})["backend"] == "simulation"
    for attrs in ({"enabled": False}, {"backend": "sdk", "supported_low_level_bench": True}):
        cfg = {"plugins": {"waist_control": attrs}}
        config_path.write_text(json.dumps(cfg), encoding="utf-8")
        assert main._load_config() == cfg
        assert main.BumiDeviceBundle(main._load_config(), "test", None, None, None).get_all_tools() == []
    for disabled in (False, "false", "true", 1):
        cfg = {"plugins": {"waist_control": {"enabled": disabled}}}
        assert main.BumiDeviceBundle(cfg, "test", None, None, None).get_all_tools() == []
    bundle = main.BumiDeviceBundle({"plugins": {"waist_control": {"enabled": True}}}, "test", None, None, None)
    assert [t["name"] for t in bundle.get_all_tools()] == ["waist_control"]
    bundle._plugins[0]._notify = lambda *event: standing.put(event)
    for action, angle in [("run", 30), ("reset", 0)]:
        assert bundle.dispatch("waist_control", {"action": action, "angle_deg": 30})["state"] == "queued"
        assert standing.get(timeout=3)[2]["angle_deg"] == angle
    # With no vendor controller, loco is inactive. Its presence in old config
    # must not prevent bundle startup, and never allows a waist writer.
    mounted = main.BumiDeviceBundle(
        {"plugins": {"waist_control": {"enabled": True, "backend": "sdk"},
                     "loco": {"enabled": True}}}, "test", None, None, None)
    assert mounted.dispatch("waist_control", {"action": "info"})["backend"] == "read_only"
    assert mounted.dispatch("waist_control", {"action": "run", "confirm": True})["state"] == "error"
