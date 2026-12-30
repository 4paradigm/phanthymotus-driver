"""Offline contracts for independent manual NOS SLAM Card; no real SSH."""
import importlib.util
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "deep_robotics/lynx_m20"))
def load(name, filename):
    spec = importlib.util.spec_from_file_location(name, ROOT / "deep_robotics/lynx_m20" / filename)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

mapping = load("test_m20_mapping_contract", "mapping.py")
native_mod = load("test_m20_mapping_native", "basic_server.py")
device = load("test_m20_mapping_device", "device.py")


def report(cmd, items):
    return {"PatrolDevice": {"Type": 1002, "Command": cmd, "Items": items}}


def fixture():
    client = native_mod.BasicServerClient({})
    basic = dict(Version="PRO", MotionState=17, Charge=0, Sleep=0, HES=0, ControlUsageMode=0)
    client._remember(report(6, {"BasicStatus": basic}))
    client._remember(report(7, {"NavStatus": {"Status": 0}, "LocationStatus": {"Location": 1}}))
    nodes = SimpleNamespace(native=client, lock=threading.Lock(),
                            _received_at={"motion_info":time.monotonic()},
                            values={"motion_info":{"data":{"vel_x":0., "vel_y":0., "vel_yaw":0.}}})
    backend = Mock()
    old = {"mapping":"inactive", "localization":"active", "maps":{"old":True}, "active_map":"old"}
    backend.status.return_value = old
    card = mapping.M20MappingPlugin(nodes, {}, backend)
    return card, backend, nodes, basic, old


def begin(card, activate=False, name="test", operator_confirmed=True):
    return card.dispatch("begin", dict(name=name, activate=activate, operator_confirmed=operator_confirmed))


@pytest.mark.parametrize("activate", [True, False])
def test_manual_session_save_and_activation(activate):
    card, backend, nodes, basic, old = fixture()
    started = dict(old, mapping="active", localization="inactive",
                   maps={"old":True, "test-date":False})
    saved = dict(old, maps={"old":True, "test-date":True},
                 active_map="test-date" if activate else "old")
    backend.status.side_effect = [old, started, started, saved]
    assert begin(card, activate)["state"] == "mapping"
    backend.begin.assert_called_once_with("test", activate)
    result = card.dispatch("save", {"operator_confirmed":True})
    assert result["state"] == "saved" and result["saved_map"] == "test-date"
    backend.save.assert_called_once()
    assert result["maps"]["old"]


def test_false_positives_unconfirmed():
    card, b, _, _, old = fixture()
    b.status.side_effect = [old, dict(old, mapping="active", localization="inactive",
                                    maps={"old":True, "test-date":False})]
    assert begin(card)["state"] == "mapping"
    b.status.side_effect = None
    b.status.return_value = dict(old, maps={"old":True, "test-date":False})
    assert card.status()["state"] == "unconfirmed"
    b.status.return_value = dict(old, maps={"old":True,"test-date":True},active_map="test-date")
    assert card.status()["state"] == "unconfirmed"  # wrong activation
    with pytest.raises(ValueError):
        card.require_navigation_idle()


@pytest.mark.parametrize("name", ["", "../test", "name;echo", "a b", "x"*49, "old"])
def test_invalid_or_existing_name(name):
    card, b, *_ = fixture()
    with pytest.raises(ValueError):
        begin(card, name=name)
    b.begin.assert_not_called()


@pytest.mark.parametrize("key,value", [("HES",1),("Charge",2),("Sleep",1),("MotionState",16),
                                      ("ControlUsageMode",1),("Version","STANDARD")])
def test_safety_basic_gate(key,value):
    card, b, nodes, basic, _ = fixture()
    basic[key] = value
    nodes.native._remember(report(6, {"BasicStatus":basic}))
    with pytest.raises(ValueError):
        begin(card)
    b.begin.assert_not_called()


def test_stale_motion_or_moving_or_nav_active():
    card, b, nodes, _, _ = fixture()
    nodes._received_at["motion_info"] -= 2
    with pytest.raises(ValueError):
        begin(card)
    nodes._received_at["motion_info"] = time.monotonic()
    nodes.values["motion_info"]["data"]["vel_x"] = .2
    with pytest.raises(ValueError):
        begin(card)
    nodes.values["motion_info"]["data"]["vel_x"] = 0.
    nodes.native._remember(report(7, {"NavStatus":{"Status":1},"LocationStatus":{"Location":0}}))
    with pytest.raises(ValueError):
        begin(card)
    b.begin.assert_not_called()


def test_bad_query_reply_does_not_refresh_real_report():
    card, b, nodes, _, _ = fixture()
    before = nodes.native.report(1002,6)
    nodes.native._remember(report(6, {"ErrorCode":57347}))
    assert nodes.native.report(1002,6) == before
    assert nodes.native.read_report("1002:6", since=0, max_age=3)["PatrolDevice"]["Items"] == {"ErrorCode":57347}
    nodes.native._report_received_at["1002:6"] -= 4
    with pytest.raises(ValueError):
        begin(card)
    b.begin.assert_not_called()
    nodes.native.close()
    assert nodes.native.report(1002,6) == (None,None)
    assert nodes.native.read_report("1002:6", since=0, max_age=3) is None


def test_confirmation_and_external_mapping():
    card, b, _, _, old = fixture()
    with pytest.raises(ValueError):
        begin(card, operator_confirmed=False)
    b.status.return_value = dict(old,mapping="active",localization="inactive")
    assert card.status()["state"] == "external_mapping"
    with pytest.raises(ValueError):
        card.dispatch("save", {"operator_confirmed":True})
    card.stop()
    b.save.assert_not_called()
    b.begin.assert_not_called()


def test_command_timeout_keeps_session_unconfirmed_no_auto_retry():
    card,b,_,_,old = fixture()
    b.begin.side_effect = subprocess.TimeoutExpired("ssh",60)
    with pytest.raises(subprocess.TimeoutExpired):
        begin(card)
    assert card.status()["state"] == "unconfirmed"
    with pytest.raises(ValueError):
        begin(card,name="another")
    assert b.begin.call_count == 1


def test_secure_fixed_remote_commands(monkeypatch):
    config = {"host":"10.21.31.106", "user":"user",
              "identity_file":"/run/secrets/key","known_hosts":"/run/secrets/known"}
    backend = mapping.NosMappingBackend(config)
    proc = Mock(return_value=SimpleNamespace(returncode=0,stdout=""))
    monkeypatch.setattr(mapping.subprocess,"run",proc)
    backend.begin("safe-map",False)
    command = proc.call_args.args[0]
    assert command[-1] == "sudo -n drmap mapping -n safe-map -s -b"
    assert "StrictHostKeyChecking=yes" in command and "BatchMode=yes" in command
    assert "IdentitiesOnly=yes" in command and command[-2] == "user@10.21.31.106"
    assert not proc.call_args.kwargs.get("shell",False)
    backend.save()
    assert proc.call_args.args[0][-1] == "sudo -n drmap stop_mapping"
    with pytest.raises(ValueError):
        backend.begin("bad;command",True)
    with pytest.raises(ValueError):
        mapping.NosMappingBackend(dict(config,host="127.0.0.1"))


def test_navigation_interlock_while_mapping():
    card,b,nodes,_,old = fixture()
    nodes.mapping = card
    nodes.native.request = Mock()
    navigation = device.M20ProNavigationPlugin(nodes)
    b.status.return_value = dict(old,mapping="active",localization="inactive")
    with pytest.raises(ValueError):
        navigation.dispatch("goal", {"x":0,"y":0,"yaw":0})
    with pytest.raises(ValueError):
        navigation.dispatch("localize", {"x":0,"y":0,"yaw":0})
    nodes.native.request.assert_not_called()
    navigation.dispatch("cancel",{})
    nodes.native.request.assert_called_once_with(1004,1)


def test_tool_has_only_mapping_actions():
    card,*_ = fixture()
    spec = card.get_tool()
    assert spec["name"] == "map_building"
    assert set(spec["inputSchema"]["properties"]["action"]["enum"]) == {"begin","save","status"}
