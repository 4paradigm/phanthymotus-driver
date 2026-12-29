"""Bumi bundle plugin wiring, without ROS, SDK modules, or robot hardware."""

from __future__ import annotations

import sys
import types
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]
BUMI = ROOT / "noetix" / "bumi"


class FakeHighCtrl:
    def publish_cmd(self, *_args):  # pragma: no cover - a safety tripwire
        raise AssertionError("bundle registration must not send motion commands")


class FakeLocoPlugin:
    def __init__(self, plugin_config, namespace, executor, high_ctrl):
        self.plugin_config = plugin_config
        self.namespace = namespace
        self.executor = executor
        self.high_ctrl = high_ctrl
        self.servo = None
        self.started = False
        self.stopped = False

    def attach_servo(self, servo):
        self.servo = servo

    def is_moving(self):
        return False

    def get_tools(self):
        return [{"name": "loco", "type": "actuator"}]

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def dispatch(self, action, _args):
        return {"state": action}


class FakeSpeakerPlugin:
    def __init__(self, plugin_config, namespace, executor, media_ctrl):
        self.media_ctrl = media_ctrl

    def get_tool(self):
        return {"name": "speaker", "type": "actuator"}

    def start(self):
        pass

    def stop(self):
        pass


@pytest.fixture
def bundle_module(monkeypatch):
    """Load the real bundle and servo card with hardware imports replaced."""
    fake_rclpy = types.ModuleType("rclpy")
    fake_executors = types.ModuleType("rclpy.executors")
    fake_rclpy.executors = fake_executors
    monkeypatch.setitem(sys.modules, "rclpy", fake_rclpy)
    monkeypatch.setitem(sys.modules, "rclpy.executors", fake_executors)

    fake_device = types.ModuleType("device")
    fake_device.LocoPlugin = FakeLocoPlugin
    fake_device.SpeakerPlugin = FakeSpeakerPlugin
    monkeypatch.setitem(sys.modules, "device", fake_device)
    monkeypatch.syspath_prepend(str(BUMI))
    previous_loco_servo = sys.modules.pop("loco_servo", None)

    # The host test runner is Python 3.9 while the Bumi image is Python 3.10+.
    # Postponing annotations lets this test execute the unchanged bundle source
    # without weakening the production runtime requirement.
    source = (BUMI / "main.py").read_text()
    if "from __future__ import annotations" not in source:
        source = "from __future__ import annotations\n" + source
    module = types.ModuleType("bumi_main_for_test")
    module.__file__ = str(BUMI / "main.py")
    exec(compile(source, module.__file__, "exec"), module.__dict__)
    yield module
    sys.modules.pop("loco_servo", None)
    if previous_loco_servo is not None:
        sys.modules["loco_servo"] = previous_loco_servo


def _config(*, loco=True, loco_servo=True, servo_config=None):
    return {
        "plugins": {
            "loco": {"enabled": loco},
            "loco_servo": {
                "enabled": loco_servo,
                **(servo_config or {}),
            },
        }
    }


def test_enabled_loco_servo_registers_and_reuses_loco(bundle_module):
    high_ctrl = FakeHighCtrl()
    executor = object()
    config = _config(servo_config={"dry_run": True, "expected_hz": 10})

    bundle = bundle_module.BumiDeviceBundle(
        config, "bumi_test", executor, high_ctrl, media_ctrl=None)

    loco, servo = bundle._plugins
    assert isinstance(loco, FakeLocoPlugin)
    assert servo.PREFIX == "locoservo"
    assert servo._loco is loco
    assert loco.servo is servo
    assert servo._ns == "bumi_test"
    assert servo._executor is executor
    assert servo._high_ctrl is high_ctrl
    assert servo._dry_run is True
    assert [tool["name"] for tool in bundle.get_all_tools()] == [
        "loco", "loco_servo"]


def test_loco_servo_enablement_is_not_coupled_to_loco_card(bundle_module):
    bundle = bundle_module.BumiDeviceBundle(
        _config(loco=False), "bumi_test", object(), FakeHighCtrl(), None)

    assert [tool["name"] for tool in bundle.get_all_tools()] == ["loco_servo"]
    assert bundle._plugins[0]._loco is None


@pytest.mark.parametrize(
    ("enabled", "high_ctrl"),
    [(False, FakeHighCtrl()), (True, None)],
)
def test_loco_servo_is_skipped_when_disabled_or_controller_missing(
        bundle_module, enabled, high_ctrl):
    bundle = bundle_module.BumiDeviceBundle(
        _config(loco=False, loco_servo=enabled),
        "bumi_test", object(), high_ctrl, None)

    assert bundle.get_all_tools() == []


def test_bundle_lifecycle_and_dispatch_include_loco_servo(bundle_module):
    bundle = bundle_module.BumiDeviceBundle(
        _config(), "bumi_test", object(), FakeHighCtrl(), None)
    loco, servo = bundle._plugins

    bundle.start_all()
    assert loco.started is True
    assert bundle.dispatch("loco_servo", {"action": "info"})["dry_run"] is True

    bundle.stop_all()
    assert loco.stopped is True
    assert servo._running is False


def test_existing_bumi_plugin_loading_is_unchanged(bundle_module):
    config = _config()
    config["plugins"]["speaker"] = {"enabled": True}

    bundle = bundle_module.BumiDeviceBundle(
        config, "bumi_test", object(), FakeHighCtrl(), media_ctrl=object())

    assert [tool["name"] for tool in bundle.get_all_tools()] == [
        "loco", "loco_servo", "speaker"]


@pytest.mark.parametrize("section", [
    None, {}, {"dry_run": True}, {"dry_run": False, "require_standing": False}, "packaged",
])
def test_navi_default_and_legacy_registration_is_inert(bundle_module, section):
    import yaml

    if section == "packaged":
        section = yaml.safe_load((BUMI / "config.yaml").read_text())["plugins"]["loco_servo"]
    cfg = {"plugins": {} if section is None else {"loco_servo": section}}
    bundle = bundle_module.BumiDeviceBundle(cfg, "", object(), FakeHighCtrl(), None)
    assert [t["name"] for t in bundle.get_all_tools()] == ["loco_servo"]
    bundle.start_all()
    info = bundle.dispatch("loco_servo", {"action": "info"})
    assert info["state"] == "idle" and info["dry_run"] is True
    assert info["require_standing"] is True
    assert info["topic_in"] == [] and info["published"] == 0


@pytest.mark.parametrize("enabled", ["true", "false", 1, None])
def test_loco_servo_reports_invalid_enabled_and_stays_disabled(bundle_module, capsys, enabled):
    bundle = bundle_module.BumiDeviceBundle(
        _config(loco=False, loco_servo=enabled), "bumi_test", object(), FakeHighCtrl(), None)
    assert bundle.get_all_tools() == []
    assert "loco_servo.enabled" in capsys.readouterr().out


def test_bumi_mcp_config_replay_start_pause_and_stop(bundle_module, monkeypatch):
    import io
    import json
    import time
    cfg = {"plugins": {"loco": {"enabled": True},
                       "loco_servo": {"dry_run": False, "require_standing": False}}}
    controller = FakeHighCtrl()
    controller.get_mode = lambda: 2
    bundle = bundle_module.BumiDeviceBundle(cfg, "", object(), controller, None)
    monkeypatch.setattr(bundle_module, "_bundle", bundle)
    card = bundle._plugins[-1]
    sent = []
    card._loco.publish_velocity = lambda *v: sent.append(v)
    card._open = lambda _: object()
    card._start_repeat = lambda: None
    wall = [10000]
    monkeypatch.setattr(time, "time", lambda: wall[0] / 1000)

    def rpc(action, **extra):
        # Exercise the real tools/call handler with an in-memory HTTP body.
        raw = json.dumps({"jsonrpc": "2.0", "id": 71, "method": "tools/call",
                          "params": {"name": "loco_servo", "arguments": {"action": action, **extra}}}).encode()
        handler = object.__new__(bundle_module.make_handler())
        handler.path, handler.rfile = "/mcp", io.BytesIO(raw)
        handler.headers = {"Content-Length": str(len(raw))}
        replies = []
        handler._send = lambda status, body: replies.append((status, json.loads(body)))
        handler.do_POST()
        status, reply = replies[0]
        assert status == 200 and reply["id"] == 71
        return reply if "error" in reply else json.loads(reply["result"]["content"][0]["text"])

    def frame(seq):
        wall[0] += 10
        body = {"schema": "motus.control/1", "mode": "twist", "dof": 6,
                "source": "mcp__actucore__navi", "stamp_ms": wall[0], "obs_stamp_ms": wall[0],
                "ttl_ms": 200, "priority": 50, "seq": seq, "values": [.2, 0, 0, 0, 0, .1]}
        card._on_message(types.SimpleNamespace(data=json.dumps(body)), card._sub_node)
    try:
        assert rpc("info")["dry_run"] and rpc("info")["require_standing"]
        assert rpc("start", input_topic="/nav/cmd", instance_id="body")["dry_run"]
        frame(1)
        assert not sent and rpc("info")["applied"] == 1
        assert rpc("stop")["state"] == "idle"
        # Core aborts start only for an actual JSON-RPC error, not a text
        # result containing ok=false. An old saved row cannot enable motion.
        rejected = rpc("config", dry_run=False, require_standing=False)
        assert "error" in rejected and "confirm" in rejected["error"]["message"]
        assert rpc("info")["state"] == "idle" and rpc("info")["dry_run"] and not sent
        old = rpc("config", dry_run=False, require_standing=True, confirm=True)
        assert old["error"]["code"] == -32602 and "confirm" in old["error"]["message"]
        assert rpc("info")["dry_run"] and not sent
        live = {"config": {"dry_run": False, "require_standing": True}, "confirm": True}
        assert rpc("config", **live)["error"]["code"] == -32602
        assert rpc("request_confirmation", config=live["config"])["error"]["code"] == -32602
        assert rpc("start", input_topic="/nav/cmd", instance_id="body")["dry_run"]
        offer = rpc("request_confirmation", config=live["config"])
        assert offer["input"] == "/nav/cmd" and offer["config"] == live["config"]
        live["confirmation_id"] = offer["confirmation_id"]
        assert live["confirmation_id"] not in json.dumps(rpc("info"))
        assert rpc("config", **live)["ok"]
        assert not rpc("info")["dry_run"]
        frame(1)
        assert sent[-1][0] > 0
        assert rpc("config", rotate_only=False)["ok"]  # Safe replay before model pause.
        assert rpc("pause")["state"] == "paused" and sent[-1] == (0, 0, 0)
        assert rpc("resume")["state"] == "running"  # canvas action
        frame(2)
        assert sent[-1][0] > 0
        # Core also replays saved settings before pause. A rejected replay
        # must brake here since the subsequent pause will not be dispatched.
        assert "error" in rpc("config", require_standing=False)
        assert sent[-1] == (0, 0, 0) and rpc("info")["state"] == "paused"
        assert rpc("stop")["state"] == "idle" and not rpc("info")["topic_in"]
        previous = len(sent)
        assert rpc("config", **live)["error"]["code"] == -32602
        assert rpc("start", input_topic="/nav/cmd", instance_id="body")["dry_run"]
        frame(1)
        assert rpc("info")["require_standing"] and len(sent) == previous
        assert rpc("stop")["state"] == "idle"
        params = card.get_tool()["inputSchema"]["x-action-params"]
        assert set(params) == {"pause", "info"}
    finally:
        bundle.stop_all()


@pytest.mark.parametrize("section, field", [
    ({"enabled": True, "dry_run": "false"}, "dry_run"),
    ({"enabled": True, "require_standing": 1}, "require_standing"),
    ({"enabled": True, "rotate_only": None}, "rotate_only"),
    ({"rotate_only": "true"}, "rotate_only"),
    ({"enabled": True, "full_scale_vx_mps": 0}, "full_scale_vx_mps"),
    ({"min_vy_mps": .20}, "min_vy_mps"),
    ({"calibration_source": "bad"}, "calibration_source"),
    ({"min_vx_mps": True}, "min_vx_mps"),
    ({"full_scale_wz_rads": 10**400}, "full_scale_wz_rads"),
    ({"expected_hz": 99}, "expected_hz"),
    ({"expected_hz": False}, "expected_hz"),
    ({"expected_hz": True}, "expected_hz"),
    ({"expected_hz": []}, "expected_hz"),
    ({"expected_hz": None}, "expected_hz"),
    ({"expected_hz": "bad"}, "expected_hz"),
    ({"expected_hz": 10**400}, "expected_hz"),
    ({"expected_hz": float("nan")}, "expected_hz"),
    ({"expected_hz": float("inf")}, "expected_hz"),
    (None, "loco_servo"),
    (["bad"], "loco_servo"),
])
def test_bad_servo_settings_disable_only_the_servo(bundle_module, capsys, section, field):
    cfg = _config()
    cfg["plugins"]["loco_servo"] = section
    cfg["plugins"]["speaker"] = {"enabled": True}
    bundle = bundle_module.BumiDeviceBundle(cfg, "", object(), FakeHighCtrl(), object())
    assert [t["name"] for t in bundle.get_all_tools()] == ["loco", "speaker"]
    assert field in capsys.readouterr().out
    assert bundle._plugins[0].servo is None
    bundle.start_all()
    try:
        assert bundle.dispatch("loco", {"action": "info"}) == {"state": "info"}
        assert bundle.dispatch("loco_servo", {"action": "start"}) is None
    finally:
        bundle.stop_all()


def test_legacy_servo_override_is_visible_in_startup_log(bundle_module, capsys):
    cfg = {"plugins": {"loco_servo": {"dry_run": False, "require_standing": False}}}
    bundle = bundle_module.BumiDeviceBundle(cfg, "", object(), FakeHighCtrl(), None)
    text = capsys.readouterr().out
    assert "loco_servo.enabled" in text and "dry_run=true" in text and "require_standing=true" in text
    info = bundle.dispatch("loco_servo", {"action": "info"})
    assert info["dry_run"] and info["require_standing"] and not info["published"]


def test_enabled_legacy_yaml_does_not_grant_persistent_live_output(bundle_module):
    cfg = _config(servo_config={"confirm": True, "dry_run": False, "require_standing": False})
    bundle = bundle_module.BumiDeviceBundle(cfg, "", object(), FakeHighCtrl(), None)
    servo = bundle._plugins[-1]
    servo._open = lambda _: object()
    servo._start_repeat = lambda: None
    try:
        result = bundle.dispatch("loco_servo", {"action": "start", "input_topic": "/nav/cmd"})
        assert result["dry_run"] and servo._info()["require_standing"]
        assert not servo._info()["published"]
    finally:
        bundle.stop_all()

