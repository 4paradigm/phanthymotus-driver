"""Bumi waist contract through the real card with synthetic feedback."""
import importlib.util
import json
import math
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


LOOKS = ["look_left", "look_right", "look_around", "look_forward"]


@pytest.fixture
def standing(monkeypatch):
    """Inject only the local reader result. Never accept posture via MCP."""
    monkeypatch.syspath_prepend(str(BUMI))
    import waist_check
    def sample(cancel):
        return {"state": "sampled", "message": "站姿样本", "last_waist_deg_right_positive": -12.5,
                "standing_screen": {"passed": True, "last_arrival_ns": time.monotonic_ns()}}
    monkeypatch.setattr(waist_check, "capture", sample)
    return queue.Queue()


def finish(card, action, args):
    events = queue.Queue()
    card._notify = lambda *event: events.put(event)
    queued = card.dispatch(action, args)
    assert queued["state"] == "queued" and not queued["hardware_command"]
    card.response_sent(queued["action_id"])
    aid, status, result, tool = events.get(timeout=3)
    assert aid == queued["action_id"] == result["action_id"] and tool == "waist_control"
    assert status == "completed" and result["state"] == "previewed" and result["reason"] == "PREVIEW_ONLY"
    return result


@pytest.mark.parametrize("angle", [-90, -30, 0, 30, 90])
def test_run_accepts_full_task_range(angle, standing):
    card = card_module.WaistControlPlugin({"backend": "simulation"}, "test", None)
    result = finish(card, "run", {"angle_deg": angle})
    assert result["reason"] == "PREVIEW_ONLY"
    assert result["position_verified"] is False and "未向机器人" in result["message"]
    assert result["sequence_deg"] == [angle]
    assert result["backend"] == "simulation"
    assert result["hardware_command"] is False


@pytest.mark.parametrize("angle", [None, "30", True, False, -90.1, 90.1, float("nan"), float("inf")])
def test_invalid_run_rejected_before_capture(angle):
    card = card_module.WaistControlPlugin({"backend": "simulation"}, "test", None)
    with pytest.raises(ValueError):
        card.dispatch("run", {"angle_deg": angle})


@pytest.mark.parametrize("angle", [None, "bad", 999, True, float("nan")])
def test_reset_ignores_angle(angle, standing):
    card = card_module.WaistControlPlugin({"backend": "simulation"}, "test", None)
    result = finish(card, "reset", {"angle_deg": angle})
    assert result["sequence_deg"] == [0]
    assert finish(card, "reset", {})["sequence_deg"] == [0]
    assert finish(card, "run", {"angle_deg": 30, "mode": "reset"})["sequence_deg"] == [30]


def test_standing_feedback_is_read_only_and_separate_from_simulated_target(standing):
    reads = []
    states = [SimpleNamespace(motor_id=i, error=0, pos=0.0) for i in range(21)]
    states[20].pos = -math.radians(3)

    def joints():
        reads.append(1)
        return reversed(states)

    high = SimpleNamespace(get_mode=lambda: 2, get_joint_state=joints,
                           publish_cmd=lambda *a: pytest.fail("chassis command"))
    card = card_module.WaistControlPlugin({"backend": "simulation"}, "test", None, high)
    card.start()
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
    assert result["sequence_deg"] == [90] and not result["hardware_command"]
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
    card = card_module.WaistControlPlugin({"backend": "simulation"}, "test", None, high)
    info = card.dispatch("info", {})
    feedback = info["waist_feedback"]
    assert feedback["reason"] in info["description"]
    assert not feedback["available"] and "right_positive_deg" not in feedback
    assert not feedback["position_verified"]
    if problem == "raw_error":
        assert feedback["raw_error"] == 1
        assert "状态码 1" in info["description"]


def test_canvas_actions_and_lifecycle_never_reuse_a_saved_mode(standing):
    card = card_module.WaistControlPlugin({"backend": "simulation"}, "test", None)
    card.start()
    assert card.dispatch("info", {})["active_action_id"] is None
    finish(card, "reset", {})
    card.stop()
    assert card.dispatch("info", {})["state"] == "idle"
    schema = card.get_tool()
    assert not schema["configSchema"].get("required")
    assert set(schema["configSchema"]["properties"]) == {"simulation"}
    assert schema["configSchema"]["properties"]["simulation"]["default"] is False
    assert schema["configSchema"]["properties"]["simulation"]["scope"] == "instance"
    assert "mode" not in schema["inputSchema"]["properties"]
    assert schema["inputSchema"]["properties"]["action"]["enum"] == [
        "check", "info", "start", "stop", "run", "reset", *LOOKS]
    assert schema["inputSchema"]["x-action-params"]["check"]["params"] == ["angle_deg"]
    assert schema["inputSchema"]["properties"]["angle_deg"]["minimum"] == -90
    assert schema["inputSchema"]["properties"]["angle_deg"]["maximum"] == 90


def test_backend_specific_form_and_completion_contract():
    sim = card_module.WaistControlPlugin({"backend": "simulation"}, "test", None)
    schema = sim.get_tool()["inputSchema"]
    actions = schema["x-action-params"]
    assert set(actions) == set(schema["properties"]["action"]["enum"])
    assert all(actions[name]["params"] == [] for name in ("start", "stop", "info", "reset", *LOOKS))
    assert all("仅模拟" in actions[name]["description"] for name in ("run", "reset", *LOOKS))
    assert "config" not in actions and "execute" not in actions
    assert schema["x-resource"] == ["waist_control"]
    assert schema["x-completion"] == {"actions": ["check", "run", "reset", *LOOKS], "timeout": 15}
    assert actions["run"]["required"] == actions["run"]["params"] == ["angle_deg"]
    assert "confirm" not in schema["properties"]


def test_comparison_uses_one_actual_reading_and_identifies_preview(standing):
    card = card_module.WaistControlPlugin({"backend": "simulation"}, "test", None)
    reply = finish(card, "look_around", {})
    assert reply["sequence_deg"] == [-30, 30, 0]
    assert reply["sample_deg"] == -12.5
    assert reply["delta_from_sample_deg"] == [-17.5, 42.5, 12.5]
    assert "未转头" in reply["message"] and not reply["hardware_command"]
    assert reply["preview_only"] and "preview_only_no_motion" in reply["action_id"]
    card.stop()
    info = card.dispatch("info", {})
    assert info["last_check"]["action_id"] == reply["action_id"]
    assert "-17.50°" in info["description"]


def test_only_matching_admission_releases_completion(standing):
    card = card_module.WaistControlPlugin({"backend": "simulation"}, "test", None)
    card._notify = lambda *e: standing.put(e)
    first = card.dispatch("look_left", {})["action_id"]
    from common.vendor_runtime import marked_strings
    assert marked_strings({"action_id": first}) == [first]
    assert marked_strings({"action_id": str(first), "state": "queued"}) == []
    assert marked_strings(card.dispatch("info", {})) == []
    card.response_sent("unrelated")
    for _ in range(200):
        if card.dispatch("info", {})["active_action_id"] is None:
            break
        time.sleep(.005)
    second = card.dispatch("look_right", {})["action_id"]
    card.response_sent(second)
    assert standing.get(timeout=2)[0] == second
    card.response_sent(first)
    assert standing.get(timeout=2)[0] == first
    card.response_sent(first)
    assert standing.empty()


@pytest.mark.parametrize("preview", [False, True], ids=["default-read-only", "manual-preview"])
def test_real_http_mcp_contract_for_canvas_actions(monkeypatch, standing, preview):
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
    assert waist == {"enabled": True, "backend": "read_only"}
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
        tools = rpc("tools/list", {})["result"]["tools"]
        assert [(t["name"], t["type"]) for t in tools] == [("waist_control", "actuator")]
        assert "转腰" in tools[0]["description"]
        assert "run" in tools[0]["inputSchema"]["x-action-params"]
        assert "只读" in tools[0]["title"]

        def call(arguments):
            response = rpc("tools/call", {"name": "waist_control",
                                           "arguments": {"instance_id": "canvas-1", **arguments}})
            return json.loads(response["result"]["content"][0]["text"])
        main._bundle._plugins[0]._notify = lambda *event: standing.put(event)
        if not preview:
            schema = tools[0]["inputSchema"]
            assert_default_form(schema)
            info = call({"action": "info", "simulation": True})
            assert info["backend"] == "read_only" and info["standing_waist_supported"] is False
            for action in ("run", "reset", *LOOKS):
                reply = call({"action": action, "backend": "simulation", "angle_deg": 30})
                assert reply["state"] == "error" and reply["hardware_command"] is False
            queued = call({"action": "check"})
            assert queued["state"] == "queued"
            aid, status, result, name = standing.get(timeout=3)
            assert (aid, status, name) == (queued["action_id"], "completed", "waist_control")
            assert result["state"] == "sampled" and result["hardware_command"] is False
            assert call({"action": "info"})["last_check"]["action_id"] == aid
            return
        for bad in (1, "true", None):
            assert call({"action": "config", "simulation": bad})["state"] == "error"
        assert call({"action": "info"})["backend"] == "read_only"
        assert call({"action": "config", "simulation": True})["state"] == "configured"
        assert call({"action": "look_right", "instance_id": "other"})["state"] == "error"
        enabled = rpc("tools/list", {})["result"]["tools"][0]
        assert "模拟" in enabled["title"]
        assert "config" not in enabled["inputSchema"]["x-action-params"]
        assert "run" in enabled["inputSchema"]["x-action-params"]
        for action, path in [("run", [-90]), ("reset", [0]), ("look_left", [-30]),
                             ("look_right", [30]), ("look_forward", [0]), ("look_around", [-30, 30, 0])]:
            queued = call({"action": action, "angle_deg": -90 if action == "run" else "ignored"})
            assert queued["state"] == "queued" and not queued["hardware_command"]
            aid, status, reply, tool = standing.get(timeout=3)
            assert (aid, status, tool) == (queued["action_id"], "completed", "waist_control")
            assert queued["preview_only"] and "不会驱动" in queued["message"]
            assert reply["sequence_deg"] == path and reply["backend"] == "simulation"
            assert reply["reason"] == "PREVIEW_ONLY" and reply["position_verified"] is False
            assert not reply["hardware_command"] and "未转头" in reply["message"]
        assert call({"action": "config", "simulation": False})["backend"] == "read_only"
        assert rpc("tools/list", {})["result"]["tools"] == tools
        assert call({"action": "run", "angle_deg": 30})["state"] == "error"
        assert call({"action": "info"})["last_result"] is None
        assert call({"action": "stop"})["control_released"] is True
    finally:
        server.shutdown()
        server.server_close()
        thread.join(3)
        main._bundle.stop_all()


@pytest.mark.parametrize("action", ["check", "look_left"])
def test_disabling_preview_cancels_only_preview(monkeypatch, standing, action):
    import waist_check
    card = card_module.WaistControlPlugin({}, "test", None)
    card._notify = lambda *event: standing.put(event)
    started, release = threading.Event(), threading.Event()
    sample = waist_check.capture

    def capture(cancel):
        started.set()
        assert release.wait(3)
        return sample(cancel)

    monkeypatch.setattr(waist_check, "capture", capture)
    card.dispatch("config", {"simulation": True, "instance_id": "first"})
    queued = card.dispatch(action, {"instance_id": "first"})
    card.response_sent(queued["action_id"])
    try:
        assert started.wait(2)
        card.dispatch("config", {"simulation": False, "instance_id": "first"})
    finally:
        release.set()
    aid, status, result, _ = standing.get(timeout=3)
    assert aid == queued["action_id"]
    assert status == ("cancelled" if action == "look_left" else "completed")
    assert "sequence_deg" not in result and result["hardware_command"] is False
    info = card.dispatch("info", {})
    assert info["backend"] == "read_only"
    assert info["state"] == "ready" and info["active_action_id"] is None


def test_single_card_manual_execute_and_new_instance_default(standing):
    card = card_module.WaistControlPlugin({}, "test", None)
    assert card.dispatch("config", {"simulation": True})["state"] == "error"
    assert card.dispatch("config", {"instance_id": "first", "simulation": True})["backend"] == "simulation"
    assert card.dispatch("start", {"instance_id": "first"})["backend"] == "simulation"
    assert finish(card, "run", {"angle_deg": 30})["sequence_deg"] == [30]
    assert card.dispatch("look_right", {"instance_id": "other"})["state"] == "error"
    assert card.dispatch("start", {"instance_id": "new"})["backend"] == "read_only"
    assert_default_form(card.get_tool()["inputSchema"])
    assert card.dispatch("run", {"angle_deg": 30})["state"] == "error"
    card.dispatch("config", {"instance_id": "new", "simulation": True})
    card.dispatch("stop", {"instance_id": "new"})
    assert card.dispatch("run", {"angle_deg": 30})["state"] == "error"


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
        raise RuntimeError("capture failed before HTTP reply")

    import waist_check
    card = card_module.WaistControlPlugin({"backend": "simulation"}, "test", None)
    monkeypatch.setattr(waist_check, "capture", lambda cancel: fail_immediately())
    def broken_hook(action_id):
        raise RuntimeError("bad hook")

    main._bundle._plugins.extend([SimpleNamespace(get_tools=lambda: [], response_sent=broken_hook), card])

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
                assert "requested_angle_deg" not in queued and not queued["hardware_command"]
                accepted.set()
            assert not replies.get(timeout=2), "ACP overtook the admission reply"
            action_id, status, result, tool, after_reply = completions.get(timeout=2)
            assert after_reply and (action_id, status, tool) == (queued["action_id"], "error", "waist_control")
            assert result["state"] == ("unavailable" if action == "check" else "error")
            assert result["reason"] == "CHECK_FAILED"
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
    assert card_module.WaistControlPlugin({"backend": "simulation"}, "test", None).get_tool()["name"] == "waist_control"
    assert not hasattr(card_module, "SDKWaistSession")
    assert not (BUMI / "waist_worker.py").exists()


def assert_default_form(schema):
    props = schema["properties"]
    actions = schema["x-action-params"]
    assert set(props) == {"angle_deg", "action"}
    assert props["angle_deg"]["type"] == "number"
    assert (props["angle_deg"]["minimum"], props["angle_deg"]["maximum"]) == (-90, 90)
    assert props["action"]["enum"] == ["check", "info", "start", "stop", "run", "reset"]
    assert set(actions) == set(props["action"]["enum"])
    assert actions["check"]["params"] == ["angle_deg"] and not actions["check"].get("required")
    assert actions["run"]["params"] == actions["run"]["required"] == ["angle_deg"]
    assert actions["reset"]["params"] == []
    assert schema["x-completion"] == {"actions": ["check"], "timeout": 15}


def test_read_only_rejects_every_preview_even_with_argument_override():
    card = card_module.WaistControlPlugin({}, "test", None)
    schema = card.get_tool()["inputSchema"]
    assert_default_form(schema)
    for action in ("run", "reset", *LOOKS):
        reply = card.dispatch(action, {"backend": "simulation", "angle_deg": 1})
        assert reply["state"] == "error" and reply["hardware_command"] is False


def test_bundle_requires_explicit_preview_configuration(monkeypatch, tmp_path, standing):
    import sys
    fake_ros = SimpleNamespace(executors=SimpleNamespace())
    monkeypatch.setitem(sys.modules, "rclpy", fake_ros)
    monkeypatch.setitem(sys.modules, "rclpy.executors", fake_ros.executors)
    monkeypatch.syspath_prepend(str(BUMI))
    main = load("waist_real_bundle_test", BUMI / "main.py")
    config_path = tmp_path / "mounted.yaml"
    monkeypatch.setenv("CONFIG_PATH", str(config_path))
    for plugins in ({}, {"waist_control": {}}, {"waist_control": {"enabled": True}},
                    {"waist_control": {"enabled": True, "backend": "simulation",
                                       "supported_low_level_bench": False}}):
        original = json.dumps({"plugins": plugins})
        config_path.write_text(original, encoding="utf-8")
        legacy = main.BumiDeviceBundle(main._load_config(), "test", None, None, None)
        assert [t["name"] for t in legacy.get_all_tools()] == ["waist_control"]
        assert_default_form(legacy.get_all_tools()[0]["inputSchema"])
        assert legacy.dispatch("waist_control", {"action": "info"})["backend"] == "read_only"
        assert legacy.dispatch("waist_control", {"action": "run"})["state"] == "error"
        assert config_path.read_text(encoding="utf-8") == original
    for attrs in ({"enabled": False}, {"enabled": False, "backend": "simulation"},
                  {"enabled": True, "backend": "unsupported"}, None, "false"):
        cfg = {"plugins": {"waist_control": attrs}}
        config_path.write_text(json.dumps(cfg), encoding="utf-8")
        assert main._load_config() == cfg
        assert main.BumiDeviceBundle(main._load_config(), "test", None, None, None).get_all_tools() == []
        assert json.loads(config_path.read_text(encoding="utf-8")) == cfg
    for disabled in (False, "false", "true", 1):
        cfg = {"plugins": {"waist_control": {"enabled": disabled}}}
        assert main.BumiDeviceBundle(cfg, "test", None, None, None).get_all_tools() == []
    config_path.write_text("plugins:\n  waist_control:\n    enabled: true\n    backend: simulation\n",
                           encoding="utf-8")
    bundle = main.BumiDeviceBundle(main._load_config(), "test", None, None, None)
    assert [t["name"] for t in bundle.get_all_tools()] == ["waist_control"]
    bundle._plugins[0]._notify = lambda *event: standing.put(event)
    for action, angle in [("run", 30), ("reset", 0)]:
        queued = bundle.dispatch("waist_control", {"action": action, "angle_deg": 30})
        assert queued["state"] == "queued"
        bundle.action_response_sent(queued["action_id"])
        assert standing.get(timeout=3)[2]["sequence_deg"] == [angle]
    read_only = main.BumiDeviceBundle({"plugins": {"waist_control": {"enabled": True}}}, "test", None, None, None)
    assert read_only.dispatch("waist_control", {"action": "info"})["backend"] == "read_only"
    assert read_only.dispatch("waist_control", {"action": "run"})["state"] == "error"
