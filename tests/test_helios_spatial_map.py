"""Contracts for the two SDK station classes and the Helios sensor lifecycle."""

import asyncio
import io
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from queue import Queue
import ssl
import struct
import subprocess
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from common import logsafe
from common.vendor_runtime import DriverBundle
from rokae.helios import spatial_map_worker as worker
from rokae.helios.controlled_spatial import NavigationCompletion
from rokae.helios.spatial_map import HeliosSpatialMap
from test_helios_joints import wait_for


def test_station_ids_types_and_empty_map():
    manager = Mock()
    manager.get_current_map_name.return_value = "lab"
    reader = Mock()
    reader.get_work_points.return_value = []
    reader.get_charge_points.return_value = []
    assert worker.read_stations(manager, reader) == ("lab", [])
    reader.get_work_points.return_value = [SimpleNamespace(id=0, name="取件")]
    reader.get_charge_points.return_value = [SimpleNamespace(id=14, name="一号桩")]
    assert worker.read_stations(manager, reader) == ("lab", [
        {"id": 0, "name": "取件", "type": "work"}, {"id": 14, "name": "一号桩", "type": "charge"},
    ])
    manager.get_current_map_name.side_effect = ["lab", "other"]
    with pytest.raises(ValueError, match="changed maps"):
        worker.read_stations(manager, reader)


def test_location_zero_code_exact_stamp_and_frozen_source(monkeypatch):
    clock = Mock(return_value=20)
    monkeypatch.setattr(worker.time, "monotonic", clock)
    feedback = worker.LocationFeedback()
    source = SimpleNamespace(status=0, confidence=1.0, x=0.05, y=-0.36, theta=-0.012,
                             timestamp_ns=1795671335195000064)
    feedback.receive(source)
    assert feedback.fresh()["status_code"] == 0
    assert feedback.fresh()["timestamp_ns"] == "1795671335195000064"
    clock.return_value = 24
    feedback.receive(source)
    assert feedback.fresh() is None
    source.timestamp_ns += 1
    feedback.receive(source)
    assert feedback.fresh()["confidence"] == 1


def test_canvas_read_start_stop_without_vendor_runtime(monkeypatch, tmp_path):
    monkeypatch.setenv("HELIOS_SDK_PYTHON_DIR", str(tmp_path))
    plugin = HeliosSpatialMap({})  # Existing user configs predate the map SDK settings.
    bundle = DriverBundle([plugin])
    definition, control = bundle.get_all_tools()
    assert control["name"] == "controlled_spatial" and "topic_out" not in control
    assert (definition["name"], definition["type"], definition["multiInstance"]) == ("spatial_map", "actuator", False)
    assert definition["topic_out"] == [{"topic": "/rokae_helios/state/spatial_map", "format": "sensor/mapping"},
                                       {"topic": "/rokae_helios/state/spatial_map/status", "format": "data/json"}]
    assert bundle.dispatch("spatial_map", {"action": "info"})["preview_topic"] == definition["topic_out"][0]["topic"]
    assert bundle.dispatch("spatial_map", {"action": "read"})["data"] == {
        "state": "idle", "stations": None, "map_name": None, "localization": None,
    }
    with pytest.raises(ValueError, match="runtime mounts"):
        bundle.dispatch("spatial_map", {"action": "start"})
    assert bundle.dispatch("spatial_map", {"action": "stop"})["state"] == "idle"


def test_preview_action_schema_covers_all_actions():
    schema = HeliosSpatialMap({}).get_tool()["inputSchema"]
    params = schema["x-action-params"]
    assert set(params) == set(schema["properties"]["action"]["enum"])
    assert params["select_map"]["params"] == params["select_map"]["required"] == ["map_name"]
    assert all(not spec["params"] for action, spec in params.items() if action != "select_map")
    assert "x-workbench" not in schema
    action = schema["properties"]["action"]
    assert action["enum"][0] == "select_map"
    assert [item["const"] for item in action["oneOf"]] == action["enum"]
    assert [item["title"] for item in action["oneOf"]] == [
        "Select map", "Follow current map", "View preview status", "Refresh map list",
        "Read current map and pose", "Start map preview", "Stop map preview", "View card details",
    ]


def test_canvas_map_choices_before_sdk_start(monkeypatch):
    sensor = HeliosSpatialMap({})
    fetch = Mock(side_effect=[io.BytesIO(b'{"code":200,"data":[{"name":"1"},{"name":"lab"}]}'),
                              OSError("offline"), io.BytesIO(b'{"code":200,"data":[]}')])
    monkeypatch.setattr("rokae.helios.spatial_map.urlopen", fetch)
    def map_field():
        return sensor.get_tool()["inputSchema"]["properties"]["map_name"]

    sensor._refresh_map_names()
    assert map_field()["enum"] == ["1", "lab"]
    fetch.assert_called_once_with(sensor.cloud.origin + "/tool/rob/getRunMaps", timeout=2)
    sensor._refresh_map_names()
    assert map_field()["enum"] == ["1", "lab"]
    sensor._refresh_map_names()
    assert "enum" not in map_field()
    assert sensor._process is None


def test_worker_logs_and_full_station_snapshot_use_separate_pipes(tmp_path, monkeypatch, capfd):
    (tmp_path / "py_client_common.py").write_text(
        "import os, sys\n"
        "from common.logsafe import LineAtomicStream\n"
        "class ClientConfig: pass\n"
        "def init_client(config):\n"
        "    assert isinstance(sys.stderr, LineAtomicStream)\n"
        "    os.write(2, b'native\\x00 diagnostic\\n')\n"
        "    print('SDK ready', flush=True)\n"
        "    return True\n"
        "def close_client(): pass\n")
    (tmp_path / "map_manager.py").write_text(
        "def has_map_manager(): return True\ndef get_current_map_name(): return 'lab'\n")
    (tmp_path / "nav.py").touch()
    (tmp_path / "point_cloud.py").touch()
    (tmp_path / "localization.py").write_text("def has_location_dev(): return False\n")
    (tmp_path / "map_reader.py").write_text(
        "from types import SimpleNamespace\n"
        "def has_map_reader(): return True\n"
        "def get_work_points(): return [SimpleNamespace(id=i, name=f'工位{i}') for i in range(256)]\n"
        "def get_charge_points(): return []\n")
    monkeypatch.setattr(sys, "stderr", logsafe.LineAtomicStream(2))
    sensor = HeliosSpatialMap({})
    sensor._python, sensor._sdk = Path(sys.executable), tmp_path
    try:
        sensor._launch()
        wait_for(lambda: sensor.payload()["stations"] is not None)
        stations = sensor.payload()["stations"]
        assert len(stations) == 256 and stations[-1] == {"id": 255, "name": "工位255", "type": "work"}
        assert len(json.dumps(stations, ensure_ascii=False).encode()) > logsafe.PIPE_BUF
        logs = []

        def diagnostics_received():
            logs.extend(capfd.readouterr().err.splitlines())
            return "native diagnostic" in logs and "SDK ready" in logs

        wait_for(diagnostics_received)
        assert not any("工位" in line for line in logs)
    finally:
        sensor.stop()


@pytest.fixture(scope="module")
def core_certs(tmp_path_factory):
    directory = tmp_path_factory.mktemp("core-certs")
    pairs = {}
    for name in ("phanthy-motus", "other-core"):
        cert, key = directory / f"{name}.pem", directory / f"{name}.key"
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1",
                        "-subj", f"/CN={name}", "-out", str(cert), "-keyout", str(key)],
                       check=True, capture_output=True, timeout=15)
        pairs[name] = cert, key
    return pairs


@pytest.fixture
def acp_posts(monkeypatch, core_certs, request):
    received = Queue()

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            received.put((self.path, body))
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b'{"ok":true}')

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        cert, key = core_certs[getattr(request, "param", "phanthy-motus")]
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(cert, key)
        server.socket = context.wrap_socket(server.socket, server_side=True)
        monkeypatch.setenv("AGENT_CORE_URL", f"https://127.0.0.1:{server.server_port}")
        monkeypatch.setenv("AGENT_CORE_CA_CERT", str(cert))
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        try:
            yield received
        finally:
            server.shutdown()
            thread.join()


@pytest.mark.parametrize("acp_posts, trusted", [("phanthy-motus", "other-core"), ("other-core", "other-core")],
                         indirect=["acp_posts"], ids=["untrusted-certificate", "wrong-hostname"])
def test_acp_rejects_unverified_peer(acp_posts, trusted, core_certs, monkeypatch, capsys):
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(core_certs[trusted][0]))
    asyncio.run(NavigationCompletion().send({"action_id": "tls-check", "state": "completed"}))
    assert acp_posts.empty()
    assert "CERTIFICATE_VERIFY_FAILED" in capsys.readouterr().err


@pytest.mark.parametrize("setting", ["unset", "missing-file", "invalid-pem", "http"])
def test_navigation_rejects_invalid_callback_configuration(vmr_sensor, monkeypatch, tmp_path, setting):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])
    bundle.dispatch("controlled_spatial", {"action": "start"})
    wait_for(lambda: sensor.payload()["state"] == "online")
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    if setting == "http":
        monkeypatch.setenv("AGENT_CORE_URL", "http://127.0.0.1:15678")
    elif setting != "unset":
        cert = tmp_path / "ca.pem"
        if setting == "invalid-pem":
            cert.write_text("not a certificate")
        monkeypatch.setenv("AGENT_CORE_CA_CERT", str(cert))
    with pytest.raises((ValueError, OSError)):
        bundle.dispatch("controlled_spatial", {"action": "navigate_to_pose", "confirm": True, "x": 1, "y": 0, "yaw": 0})
    assert bundle.dispatch("controlled_spatial", {"action": "status"})["navigation"]["state"] == "idle"


@pytest.fixture
def vmr_sensor(tmp_path):
    (tmp_path / "py_client_common.py").write_text(
        "class ClientConfig: pass\ndef init_client(c): return True\ndef close_client(): pass\n")
    (tmp_path / "localization.py").write_text(
        "from types import SimpleNamespace\ndef has_location_dev(): return True\n"
        "def loc_state(cb): cb(SimpleNamespace(status=0,confidence=1,x=0,y=0,theta=0,timestamp_ns=123))\n")
    (tmp_path / "map_reader.py").write_text(
        "def has_map_reader(): return True\ndef get_work_points(): return []\ndef get_charge_points(): return []\n")
    (tmp_path / "point_cloud.py").write_text("def has_point_cloud_dev(): return False\n")
    (tmp_path / "map_manager.py").write_text(
        "class MapInfo: pass\nactive='lab'\nmaps=['lab']\n"
        "def has_map_manager(): return True\ndef get_current_map_name(): return active\n"
        "def get_map_list(): return maps\n"
        "def start_mapping(info): maps.append(info.name); return ''\ndef stop_mapping(): return ''\n"
        "def async_change_map(name):\n import asyncio\n from types import SimpleNamespace as NS\n"
        " global active\n active=name\n f=asyncio.get_running_loop().create_future()\n"
        " f.set_result(NS(err_code=0,data='',err_message='')); return NS(future=f)\n")
    (tmp_path / "nav.py").write_text(
        "import asyncio\nfrom types import SimpleNamespace as NS\n"
        "class NavigateParams: pass\nclass Pose: pass\n"
        "def async_NavigateTo(params):\n loop=asyncio.get_running_loop(); f=loop.create_future()\n"
        " x=params.target_position.x\n"
        " if x==1: loop.call_soon(f.set_result, NS(err_code=0,err_message=''))\n"
        " if x==3: loop.call_soon(f.set_result, NS(err_code=8,err_message='no route'))\n"
        " def cancel():\n"
        "  if x==4: loop.call_later(.1, f.cancel)\n"
        "  else: loop.call_later(.1, f.set_result, NS(err_code=12,err_message='cancelled'))\n"
        " return NS(id=4,future=f,cancel=cancel)\n")
    sensor = HeliosSpatialMap({"spatial_db": str(tmp_path / "tags.db")})
    sensor._python, sensor._sdk = Path(sys.executable), tmp_path
    sensor.chassis = Mock()
    sensor.chassis.snapshot.return_value = {"available": True, "chassis": {"located": True, "mapping": False}}
    try:
        yield sensor
    finally:
        sensor.stop()


def test_controlled_map_commands(vmr_sensor, monkeypatch):
    bundle = DriverBundle([vmr_sensor])

    def control(action, **args):
        return bundle.dispatch("controlled_spatial", {"action": action, **args})

    def preview(action, **args):
        return bundle.dispatch("spatial_map", {"action": action, **args})

    monkeypatch.setattr("rokae.helios.spatial_cloud.fetch_map", lambda origin, name: ("pcd", struct.pack("<fff", 1, 2, 3)))
    for action in ("info", "config", "start"):
        assert "topic_out" not in control(action)
    vmr_sensor._map_publisher = Mock()
    vmr_sensor._publisher = Mock()
    vmr_sensor._message = vmr_sensor._cloud_message = SimpleNamespace
    vmr_sensor._tick()
    vmr_sensor._map_publisher.publish.assert_not_called()
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    preview("select_map", map_name="lab")
    with pytest.raises(ValueError, match="already in use"):
        control("start_mapping", map_name="lab", confirm=True)
    assert control("start_mapping", map_name="lab2", confirm=True)["state"] == "mapping"
    assert preview("info")["inputSchema"]["properties"]["map_name"]["enum"] == ["lab2"]
    assert (preview("inspect")["display_map"], preview("inspect")["map_format"]) == ("lab2", "scan")
    with pytest.raises(ValueError, match="锁定"):
        preview("select_map", map_name="lab")
    assert preview("follow_current")["display_map"] == "lab2"
    assert control("stop_mapping", confirm=True)["state"] == "mapping_stopped"
    wait_for(lambda: preview("inspect")["map_format"] == "pcd")
    assert preview("inspect")["display_map"] == "lab2"
    preview("select_map", map_name="lab")
    with pytest.raises(ValueError):
        control("load_map", map_name="missing", confirm=True)
    assert preview("inspect")["display_map"] == "lab"
    assert control("list_maps")["maps"] == ["lab", "lab2"]
    assert control("load_map", map_name="lab2", confirm=True)["state"] == "map_loaded"
    assert preview("inspect")["display_map"] == "lab2"
    assert "topic_out" not in control("stop")
    assert preview("inspect")["display_map"] == "lab2"


def test_picker_previews_saved_map_without_switching_chassis(vmr_sensor, monkeypatch):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])
    active_xyz = struct.pack("<fff", 1, 2, 3)
    saved_xyz = struct.pack("<fff", 5, 6, 0)
    maps = {"lab": ("pcd", active_xyz), "1": ("grid", saved_xyz)}

    def preview(action, **args):
        return bundle.dispatch("spatial_map", {"action": action, **args})

    monkeypatch.setattr("rokae.helios.spatial_cloud.fetch_map", lambda origin, name: maps[name])
    preview("start")
    bundle.dispatch("controlled_spatial", {"action": "start"})
    wait_for(lambda: sensor.payload()["state"] == "online")
    sensor.command = Mock(return_value={"maps": list(maps)})
    assert preview("list_maps")["maps"] == ["lab", "1"]
    schema = preview("info")["inputSchema"]
    assert schema["properties"]["map_name"]["enum"] == ["lab", "1"]
    with pytest.raises(ValueError, match="请选择"):
        preview("select_map")
    assert preview("select_map", map_name="1")["display_map"] == "1"
    wait_for(lambda: preview("inspect")["cloud_points"] == 1)
    snapshot = preview("inspect")
    assert "监控" in snapshot["提示"] and "xyz" not in snapshot
    with pytest.raises(ValueError, match="机载目录中没有"):
        preview("select_map", map_name="missing")
    assert preview("inspect")["selected_map"] == "1"

    sensor._publisher = Mock()
    sensor._map_publisher = Mock()
    sensor._message = sensor._cloud_message = SimpleNamespace

    def frame():
        sensor._tick()
        return bytes(sensor._map_publisher.publish.call_args.args[0].data)

    published = frame()
    assert published[17:29] == saved_xyz
    meta = json.loads(published[33:])
    assert meta["active_map"] == "1" and not meta["robot"]["pose_available"]
    status = json.loads(sensor._publisher.publish.call_args.args[0].data)
    assert (status["map_name"], status["display_map"], status["map_format"]) == ("lab", "1", "grid")
    assert preview("follow_current")["display_map"] == "lab"
    wait_for(lambda: frame()[17:29] == active_xyz)
    assert sensor.control.selected is None
    assert all(call.args == ("list_maps",) for call in sensor.command.call_args_list)

    preview("select_map", map_name="1")
    preview("stop")
    assert preview("start")["state"] == "ready"
    assert preview("inspect")["selected_map"] is None


def test_chassis_mode_changes_and_navigation_require_explicit_confirmation(vmr_sensor):
    bundle = DriverBundle([vmr_sensor])
    schema = bundle.dispatch("controlled_spatial", {"action": "info"})["inputSchema"]
    assert schema["x-is-dangerous"] is True
    assert schema["properties"]["confirm"]["type"] == "boolean"
    vmr_sensor.command = Mock()
    for action in ("start_mapping", "stop_mapping", "load_map", "navigate_to_tag", "navigate_to_pose"):
        assert "confirm" in schema["x-action-params"][action]["required"]
        for args in ({}, {"confirm": False}, {"confirm": "true"}, {"confirm": 1}):
            with pytest.raises(ValueError, match="requires confirm=true"):
                bundle.dispatch("controlled_spatial", {"action": action, **args})
    vmr_sensor.command.assert_not_called()
    bundle.dispatch("controlled_spatial", {"action": "stop_nav"})
    vmr_sensor.command.assert_called_once_with("stop_nav")


def test_canvas_navigation_reports_acp_outcome(vmr_sensor, acp_posts):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])

    def control(action, **args):
        return bundle.dispatch("controlled_spatial", {"action": action, **args})

    def completion(accepted, expected):
        path, body = acp_posts.get(timeout=3)
        assert path == "/api/acp/complete"
        assert (body["tool"], body["action_id"], body["status"]) == (
            "controlled_spatial", accepted["action_id"], expected)
        assert body["result"]["state"] == expected
        assert body["result"]["id"] == accepted["id"]
        return body["result"]

    assert control("info")["inputSchema"]["x-completion"]["actions"] == ["navigate_to_tag", "navigate_to_pose"]
    assert bundle.dispatch("spatial_map", {"action": "start"})["state"] == "ready"
    assert control("start")["state"] == "ready"
    bundle.dispatch("spatial_map", {"action": "stop"})
    wait_for(lambda: sensor.payload()["state"] == "online")
    control("tag_place", name="取件")
    tag = control("navigate_to_tag", confirm=True, tag_name="取件")
    assert tag["state"] == "navigating"
    with pytest.raises(ValueError, match="Navigation active"):
        control("navigate_to_pose", confirm=True, x=1, y=0, yaw=0)
    assert control("stop_nav")["state"] == "cancel_requested"
    assert completion(tag, "cancelled")["code"] == 12
    goal = control("navigate_to_pose", confirm=True, x=1, y=0, yaw=0)
    assert goal["action_id"] != tag["action_id"]  # VMR reused id=4.
    assert completion(goal, "completed")["code"] == 0
    failed = control("navigate_to_pose", confirm=True, x=3, y=0, yaw=0)
    assert completion(failed, "error")["message"] == "no route"
    assert control("status")["navigation"]["action_id"] == failed["action_id"]
    delayed = control("navigate_to_pose", confirm=True, x=4, y=0, yaw=0)
    assert control("stop")["state"] == "idle"
    completion(delayed, "cancelled")
    sensor._tick()
    assert sensor._process is None
    assert acp_posts.empty()


@pytest.mark.parametrize("tick_before_stop", [False, True])
def test_stop_after_worker_exit_releases_card_and_reports_unknown_navigation(vmr_sensor, acp_posts, tick_before_stop):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])
    bundle.dispatch("controlled_spatial", {"action": "start"})
    wait_for(lambda: sensor.payload()["state"] == "online")
    accepted = bundle.dispatch("controlled_spatial", {"action": "navigate_to_pose", "confirm": True, "x": 2, "y": 0, "yaw": 0})
    sensor._process.kill()
    sensor._process.wait(timeout=3)
    if tick_before_stop:
        sensor._tick()
    assert bundle.dispatch("controlled_spatial", {"action": "stop"})["state"] == "idle"
    assert sensor.control.db is None
    assert sensor._users == set()
    sensor.chassis.stop.assert_called_once()
    sensor._tick()
    assert sensor._process is None
    _, payload = acp_posts.get(timeout=3)
    assert payload["action_id"] == accepted["action_id"]
    assert payload["status"] == "error"
    assert "outcome was known" in payload["result"]["message"]


def test_stop_with_disconnected_worker_preserves_other_map_card(vmr_sensor):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])
    for name in ("spatial_map", "controlled_spatial"):
        bundle.dispatch(name, {"action": "start"})
    sensor._process.kill()
    sensor._process.wait(timeout=3)
    assert bundle.dispatch("controlled_spatial", {"action": "stop"})["state"] == "idle"
    assert sensor._users == {"spatial_map"}
    assert sensor.control.db is not None
    sensor.chassis.stop.assert_not_called()
    assert bundle.dispatch("spatial_map", {"action": "stop"})["state"] == "idle"
    assert sensor.control.db is None
