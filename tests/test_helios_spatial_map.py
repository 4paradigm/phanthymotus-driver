"""Helios spatial cards exercised through the driver and a simulated VMR runtime."""

import asyncio
import base64
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeout
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import Request, urlopen
from zipfile import ZipFile
import io
import json
import os
from pathlib import Path
from queue import Queue
import sqlite3
import ssl
import struct
import subprocess
import sys
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import pytest

from common.vendor_runtime import DriverBundle, make_handler
from rokae.helios import spatial_map_worker as worker
from rokae.helios.chassis_move import HeliosChassisMove
from rokae.helios.controlled_spatial import NavigationCompletion
from rokae.helios.relative_move import HeliosRelativeMove
from rokae.helios.spatial_map import HeliosSpatialMap, NavigationId
from rokae.helios.spatial_cloud import XYZ, read_pcd, save_pcd
from rokae.helios.spatial_state import ChassisMapState, UiDatagram
from test_helios_chassis_move import FakeProc, UNCONFIRMED, completed
from test_helios_joints import wait_for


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


def test_helios_spatial_card_contracts():
    view, control = DriverBundle([HeliosSpatialMap({}, namespace="robot")]).get_all_tools()
    assert (view["name"], view["type"]) == ("controlled_spatial_map", "sensor")
    assert view["topic_out"] == [{"topic": "/robot/controlled_spatial/map", "format": "sensor/mapping"}]
    schema = view["inputSchema"]
    assert schema["x-workbench"] == {
        "protocol": "motus.workbench/1", "entry": "open_relocalization",
        "title": "地图重定位", "actions": ["info", "stop", "inspect", "relocalize"],
    }
    action_property = schema["properties"]["action"]
    assert {"const": "open_relocalization", "title": "重定位"} in action_property["oneOf"]
    actions = schema["x-action-params"]
    assert set(actions) == set(action_property["enum"]) == {
        "start", "stop", "info", "open_relocalization", "refresh", "select_map",
        "list_maps", "save_cloud", "record_cloud", "stop_record_cloud",
    }
    for action, meta in actions.items():
        if action in ("select_map", "record_cloud"):
            assert meta["params"] == (["map_name", "overwrite"] if action == "record_cloud" else ["map_name"])
            assert meta["required"] == ["map_name"]
        else:
            assert meta["params"] == meta.get("required", []) == []
    assert schema["properties"]["overwrite"]["default"] is False

    assert (control["name"], control["type"]) == ("controlled_spatial", "actuator")
    schema = control["inputSchema"]
    actions = schema["x-action-params"]
    assert set(actions) == set(schema["properties"]["action"]["enum"]) == {
        "start_mapping", "stop_mapping", "load_map", "delete_map", "list_maps", "relocalize",
        "tag_place", "untag_place", "list_tags", "navigate_to_tag", "navigate_to_pose",
        "pause_nav", "resume_nav", "stop_nav",
    }
    factor = schema["properties"]["speed_factor"]
    assert (factor["type"], factor["minimum"], factor["maximum"], factor["default"]) == ("number", .05, .2, .1)
    stall = schema["properties"]["stall_timeout"]
    assert (stall["exclusiveMinimum"], stall["maximum"], stall["default"]) == (0, 10, 5)
    assert schema["x-resource"] == "base"
    assert schema["x-completion"] == {"actions": ["navigate_to_tag", "navigate_to_pose"], "timeout": 630}
    for action in schema["x-completion"]["actions"]:
        assert {"speed_factor", "stall_timeout", "mode", "speed"} <= set(actions[action]["params"])
    assert schema["properties"]["confirm_inactive"]["type"] == "boolean"
    assert actions["stop_nav"]["params"] == ["confirm_inactive"]
    assert actions["navigate_to_pose"]["required"] == ["x", "y", "yaw"]
    assert actions["relocalize"]["required"] == ["map_name", "x", "y", "yaw"]
    assert schema["x-hooks"] == {
        "on_interrupt_motion": {"action": "stop_nav"},
        "on_interrupt_all": {"action": "stop_nav"},
    }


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
    received.statuses = []

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            received.put((self.path, body))
            status = received.statuses.pop(0) if received.statuses else 200
            self.send_response(status)
            if status == 307:
                self.send_header("Location", "/unexpected")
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


def test_navigation_completion_pins_core_and_retries_without_redirect(acp_posts, monkeypatch):
    callback = NavigationCompletion()
    monkeypatch.setenv("AGENT_CORE_URL", "https://localhost.example:15678")
    assert NavigationCompletion().server_hostname == "localhost.example"
    acp_posts.statuses[:] = [307, 503, 200]
    result = {"action_id": "move", "state": "completed"}
    callback.notify(result)
    first = acp_posts.get_nowait()
    assert first[0] == "/api/acp/complete" and first[1]["result"] == result
    assert acp_posts.get_nowait() == acp_posts.get_nowait() == first
    assert acp_posts.empty()
    callback.notify(dict(result, x=float("nan")))
    assert acp_posts.empty()


@pytest.mark.parametrize("acp_posts, trusted", [("phanthy-motus", "other-core"), ("other-core", "other-core")],
                         indirect=["acp_posts"], ids=["untrusted-certificate", "wrong-hostname"])
def test_acp_rejects_unverified_peer(vmr_sensor, acp_posts, trusted, core_certs, monkeypatch, capsys):
    monkeypatch.setenv("AGENT_CORE_CA_CERT", str(core_certs[trusted][0]))
    bundle = DriverBundle([vmr_sensor])
    bundle.dispatch("controlled_spatial", {"action": "start"})
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    reply = bundle.dispatch("controlled_spatial", {"action": "navigate_to_pose", "x": 1, "y": 0, "yaw": 0})
    goal = reply["action_id"]
    assert goal.terminal.result(timeout=3)["state"] == "completed"
    bundle.action_response_sent(goal)
    vmr_sensor._callbacks.submit(lambda: None).result(timeout=8)
    assert acp_posts.empty()
    assert "CERTIFICATE_VERIFY_FAILED" in capsys.readouterr().out


@pytest.mark.parametrize("setting", ["unset", "missing-file", "invalid-pem", "http", "bad-port", "query", "fragment"])
def test_navigation_rejects_invalid_callback_configuration(vmr_sensor, monkeypatch, tmp_path, core_certs, setting):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])
    bundle.dispatch("controlled_spatial", {"action": "start"})
    wait_for(lambda: sensor.payload()["state"] == "online")
    monkeypatch.delenv("AGENT_CORE_CA_CERT", raising=False)
    invalid_urls = {"http": "http://127.0.0.1:15678", "bad-port": "https://127.0.0.1:65536",
                    "query": "https://127.0.0.1:15678?path=wrong", "fragment": "https://127.0.0.1:15678#"}
    if setting in invalid_urls:
        monkeypatch.setenv("AGENT_CORE_CA_CERT", str(core_certs["phanthy-motus"][0]))
        monkeypatch.setenv("AGENT_CORE_URL", invalid_urls[setting])
    elif setting != "unset":
        cert = tmp_path / "ca.pem"
        if setting == "invalid-pem":
            cert.write_text("not a certificate")
        monkeypatch.setenv("AGENT_CORE_CA_CERT", str(cert))
    result = bundle.dispatch("controlled_spatial", {"action": "navigate_to_pose", "x": 1, "y": 0, "yaw": 0})
    assert "error" in result and sensor._navigation is None


@pytest.fixture
def vmr_sensor(tmp_path, monkeypatch):
    monkeypatch.delenv("HELIOS_SPATIAL_NAV_ENABLED", raising=False)
    (tmp_path / "py_client_common.py").write_text(
        "class ClientConfig: pass\ndef init_client(c): return True\ndef is_client_connected(): return True\ndef close_client(): pass\n")
    (tmp_path / "localization.py").write_text("""import asyncio, time
from types import SimpleNamespace
class ReLocationInfo: pass
pose = (0, 0, 0)
def relocate(seed):
    if seed.timestamp_ns <= 0: raise ValueError("missing seed timestamp")
    global pose
    pose = seed.x, seed.y, seed.theta
def has_location_dev(): return True
def loc_state(cb):
    if pose is not None:
        x, y, theta = pose
        cb(SimpleNamespace(status=0,confidence=1,x=x,y=y,theta=theta,timestamp_ns=time.monotonic_ns()))
    asyncio.get_running_loop().call_later(.025,loc_state,cb)
""")
    (tmp_path / "point_cloud.py").write_text("""import asyncio, time
from types import SimpleNamespace as NS
def has_point_cloud_dev(): return True
def point_cloud_pub(cb, x=1):
    cb(NS(timestamp_ns=time.monotonic_ns(),location="front",points=[NS(x=x,y=2,z=3)]))
    asyncio.get_running_loop().call_later(.05,point_cloud_pub,cb,x+1)
""")
    (tmp_path / "map_manager.py").write_text(
        "class MapInfo: pass\nactive='lab'\nmaps=['lab']\n"
        "def has_map_manager(): return True\ndef get_current_map_name(): return active\n"
        "def get_map_list(): return maps\ndef delete_map(name): maps.remove(name); return ''\n"
        "def start_mapping(info): maps.append(info.name); return ''\ndef stop_mapping(): return ''\n"
        "def async_change_map(name):\n import asyncio\n from types import SimpleNamespace as NS\n"
        " global active\n active=name\n f=asyncio.get_running_loop().create_future()\n"
        " f.set_result(NS(err_code=0,data='',err_message='')); return NS(future=f)\n")
    (tmp_path / "nav.py").write_text(
        "import asyncio\nfrom types import SimpleNamespace as NS\n"
        "class NavigateParams: pass\nclass Pose: pass\n"
        "def ctrl_speed_factor(factor): return True\n"
        "def async_NavigateTo(params):\n loop=asyncio.get_running_loop(); f=loop.create_future()\n"
        " x=params.target_position.x\n"
        " if x==1: loop.call_soon(f.set_result, NS(err_code=0,err_message=''))\n"
        " if x==3: loop.call_soon(f.set_result, NS(err_code=8,err_message='no route'))\n"
        " def cancel():\n"
        "  if x==4: loop.call_later(.1, f.cancel)\n"
        "  else: loop.call_later(.1, f.set_result, NS(err_code=12,err_message='cancelled'))\n"
        " return NS(id=4,future=f,cancel=cancel)\n")
    sensor = HeliosSpatialMap({"spatial_db": str(tmp_path / "tags.db"), "spatial_navigation_enabled": True})
    sensor._python, sensor._sdk = Path(sys.executable), tmp_path
    sensor.chassis = Mock()
    sensor.chassis.snapshot.return_value = {"available": True, "chassis": {"located": True, "mapping": False}}
    try:
        yield sensor
    finally:
        sensor.stop()


@pytest.mark.parametrize("flag, setting, enabled", [(None, False, False), ("", "false", False),
                                                   ("0", True, False), ("1", False, True), ("", True, True)])
def test_navigation_requires_explicit_opt_in(monkeypatch, flag, setting, enabled):
    monkeypatch.setenv("HELIOS_CHASSIS_MOTION_ENABLED", "1")
    if flag is None:
        monkeypatch.delenv("HELIOS_SPATIAL_NAV_ENABLED", raising=False)
    else:
        monkeypatch.setenv("HELIOS_SPATIAL_NAV_ENABLED", flag)
    sensor = HeliosSpatialMap({} if flag is None else {"spatial_navigation_enabled": setting})
    bundle = DriverBundle([sensor])
    assert bundle.dispatch("controlled_spatial", {"action": "info"})["navigation_enabled"] is enabled
    if not enabled:
        for action in ("navigate_to_pose", "navigate_to_tag", "resume_nav"):
            result = bundle.dispatch("controlled_spatial", {"action": action})
            assert "HELIOS_SPATIAL_NAV_ENABLED" in result["error"]
        assert bundle.dispatch("controlled_spatial", {"action": "stop_nav"}) == {"status": "stopped"}
        assert sensor._process is None and not sensor._users


def test_shutdown_allows_cancel_rpc_and_latches_unconfirmed_motion(vmr_sensor):
    proc = vmr_sensor._process = Mock()
    proc.wait.side_effect = [subprocess.TimeoutExpired("worker", 8), 0]
    reader, vmr_sensor._stop_writer = os.pipe()
    os.close(reader)
    goal = vmr_sensor._navigation = NavigationId("running")
    vmr_sensor._end_process()
    vmr_sensor._wait_for_exit()
    assert proc.wait.call_args_list[0].kwargs["timeout"] > 2
    proc.kill.assert_called_once()
    assert goal.terminal.result(timeout=1)["outcome_unknown"]
    assert vmr_sensor._navigation_uncertain


@pytest.mark.parametrize("restart_from_receiver", [False, True])
def test_worker_can_drain_before_cancel_on_shutdown(vmr_sensor, restart_from_receiver):
    # Exceed the kernel pipe capacity before the worker can observe stdin EOF.
    sensor = vmr_sensor
    reader, writer = os.pipe()
    stop_reader, sensor._stop_writer = os.pipe()
    os.close(stop_reader)
    program = """
import os, sys
with os.fdopen(int(sys.argv[1]), "w") as out:
    print('{"state":"partial","localization_epoch":1}', file=out, flush=True)
    for _ in range(64):
        print('{"scan":"' + 'A' * 65536 + '"}', file=out)
sys.stdin.read()
print("cancel and close", flush=True)
"""
    with sensor._lock:
        proc = sensor._process = subprocess.Popen(
            [sys.executable, "-c", program, str(writer)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            pass_fds=(writer,), text=True)
        os.close(writer)
        receive = threading.Thread(target=sensor._receive, args=(proc, reader), daemon=True)
        receive.start()
        if not restart_from_receiver:
            sensor._end_process()
    receive.join(timeout=12)
    sensor._wait_for_exit()
    assert not receive.is_alive()
    assert proc.returncode == 0
    assert proc.stdout.read().strip() == "cancel and close"
    proc.stdout.close()
    assert sensor._data["state"] != "partial"


@pytest.mark.parametrize("key, missing", [("controlled_spatial_map", "map_manager"), ("controlled_spatial", "point_cloud")])
def test_incomplete_spatial_sdk_reports_the_missing_module(vmr_sensor, key, missing):
    sensor = vmr_sensor
    module = sensor._sdk / f"{missing}.py"
    content = module.read_text()
    module.unlink()
    bundle = DriverBundle([sensor])
    error = bundle.dispatch(key, {"action": "start"})["error"]
    assert missing in error and "HELIOS_VMR_SDK_DIR" in error
    assert sensor._process is None and not sensor._users
    for _ in range(2):
        info = bundle.dispatch(key, {"action": "info"})
        assert info["state"] == "unavailable" and info["startup_error"] == error
        sensor._tick()
    assert bundle.dispatch(key, {"action": "stop"})["state"] == "idle"
    assert "error" in bundle.dispatch(key, {"action": "start"})
    module.write_text(content)
    assert "error" not in bundle.dispatch(key, {"action": "start"})
    wait_for(lambda: sensor.payload()["state"] == "online")
    assert not bundle.dispatch(key, {"action": "info"}).get("startup_error")


def test_worker_recovery_keeps_status_responsive_and_interlocks_base(vmr_sensor, base_cards, monkeypatch):
    sensor = vmr_sensor
    reader, sensor._stop_writer = os.pipe()
    os.close(reader)
    waiting, release = threading.Event(), threading.Event()
    proc = sensor._process = Mock()
    proc.poll.return_value = None
    sensor._users.add(sensor.PREFIX)
    sensor._last_map_read = -15
    launch = Mock()
    monkeypatch.setattr(sensor, "_launch", launch)

    def slow_exit(timeout):
        waiting.set()
        assert release.wait(6)
        return 0

    proc.wait.side_effect = slow_exit
    with ThreadPoolExecutor(max_workers=2) as pool:
        restart = pool.submit(sensor._tick)
        try:
            assert waiting.wait(2)
            info = pool.submit(sensor.dispatch, "info", {}).result(timeout=1)
            assert info["busy"] and info["state"] == "unavailable"
            for card, move in base_cards:
                assert "another card" in pool.submit(card.dispatch, "move", move).result(timeout=1)["error"]
            sensor._next_attempt = 0
            pool.submit(sensor._tick).result(timeout=1)
            assert "error" in pool.submit(sensor.dispatch, "start", {}).result(timeout=1)
            launch.assert_not_called()
        finally:
            release.set()
        restart.result(timeout=2)
    wait_for(lambda: not sensor.base_blocker())


def test_shutdown_never_restarts_saved_mapping_from_queued_tick(vmr_sensor, monkeypatch):
    sensor = vmr_sensor
    sensor.control.building = "survey"
    launch = Mock()
    monkeypatch.setattr(sensor, "_launch", launch)
    sensor.stop()
    sensor._schedule_tick()
    sensor._tick()
    assert "error" in sensor.dispatch("start", {})
    launch.assert_not_called()


def test_spatial_maps_use_configured_vmr_endpoint():
    sensor = HeliosSpatialMap({"odometry_sdk_host": "controller.local", "odometry_sdk_port": 9012})
    assert (sensor._host, sensor._port) == ("controller.local", 9012)


def test_map_update_does_not_queue_ticks_or_block_ros(vmr_sensor, monkeypatch):
    entered, release = threading.Event(), threading.Event()

    def tick():
        entered.set()
        assert release.wait(4)

    update = Mock(side_effect=tick)
    monkeypatch.setattr(vmr_sensor, "_tick", update)
    try:
        vmr_sensor._schedule_tick()
        assert entered.wait(2)
        vmr_sensor._schedule_tick()
    finally:
        release.set()
    vmr_sensor._last_tick.result(timeout=2)
    update.assert_called_once_with()


def test_map_update_logs_once_per_failure_period(vmr_sensor, monkeypatch, capsys):
    tick = Mock(side_effect=[RuntimeError("offline"), RuntimeError("offline"), None, RuntimeError("offline"), None])
    monkeypatch.setattr(vmr_sensor, "_tick", tick)
    for _ in range(5):
        vmr_sensor._schedule_tick()
        vmr_sensor._last_tick.exception(timeout=2)
    assert capsys.readouterr().err.count("spatial map update failed: offline") == 2


def test_bad_worker_line_does_not_lose_the_next_snapshot(vmr_sensor, capsys):
    reader, writer = os.pipe()
    with os.fdopen(writer, "w") as output:
        print("invalid", file=output)
        print(json.dumps({"state": "online", "map_name": "lab"}), file=output)
    vmr_sensor._receive(None, reader)
    assert "invalid spatial worker reply" in capsys.readouterr().err
    assert vmr_sensor.payload()["map_name"] == "lab"


def test_worker_timeout_is_a_card_error(vmr_sensor, monkeypatch):
    sensor = vmr_sensor
    future = Mock()
    future.result.side_effect = FutureTimeout()
    monkeypatch.setattr("rokae.helios.spatial_map.Future", lambda: future)
    assert "VMR command timed out" in sensor.dispatch("list_maps", {})["error"]
    assert not sensor._pending


@pytest.mark.parametrize("action", ["relocalize", "load_map", "start_mapping"])
def test_localization_change_timeout_reaps_worker_before_releasing_base(vmr_sensor, monkeypatch, action):
    reader, vmr_sensor._stop_writer = os.pipe()
    proc = vmr_sensor._process = Mock()
    proc.poll.return_value = None
    release = threading.Event()
    proc.wait.side_effect = lambda timeout: release.wait(4)
    future = Mock()
    future.result.side_effect = FutureTimeout()
    monkeypatch.setattr("rokae.helios.spatial_map.Future", lambda: future)
    try:
        with pytest.raises(RuntimeError, match="timed out"):
            vmr_sensor.command(action)
        os.set_blocking(reader, False)
        assert os.read(reader, 1) == b""
        assert vmr_sensor.base_blocker()
        assert vmr_sensor.dispatch("info", {})["busy"] is True
    finally:
        release.set()
        os.close(reader)
    if action == "relocalize":
        assert 10 < future.result.call_args.kwargs["timeout"] < 20
    vmr_sensor._wait_for_exit()
    proc.wait.assert_called_once()
    assert vmr_sensor._process is None and not vmr_sensor.base_blocker()


def test_cloud_snapshot_excludes_writes_until_packing_finishes(vmr_sensor):
    sensor = vmr_sensor
    reading, release = threading.Event(), threading.Event()

    class Voxels(dict):
        def values(self):
            points = iter(super().values())
            yield next(points)
            reading.set()
            assert release.wait(3)
            yield from points

    sensor.recording = "survey"
    first, second = XYZ.pack(1, 2, 3), XYZ.pack(4, 5, 6)
    sensor.voxels = Voxels({(10, 20, 30): first})
    with ThreadPoolExecutor(max_workers=1) as pool:
        snapshot = pool.submit(sensor._points, "survey")
        try:
            assert reading.wait(2)
            assert not sensor._lock.acquire(blocking=False)
        finally:
            release.set()
        with sensor._lock:
            sensor.voxels[(40, 50, 60)] = second
        assert snapshot.result(timeout=2) == first
    assert sensor._points("survey") == first + second


def test_card_info_tracks_each_user_of_the_worker(vmr_sensor):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])

    def states():
        return [bundle.dispatch(key, {"action": "info"})["state"] for key in ("controlled_spatial", sensor.PREFIX)]

    assert states() == ["idle", "idle"]
    for binding in sensor.get_tools()[1]["inputSchema"]["x-hooks"].values():
        assert bundle.dispatch("controlled_spatial", binding) == {"status": "stopped"}
    assert sensor._process is None and not sensor._users
    bundle.dispatch("controlled_spatial", {"action": "start"})
    assert states() == ["ready", "idle"]
    bundle.dispatch(sensor.PREFIX, {"action": "start"})
    assert states() == ["ready", "running"]
    bundle.dispatch("controlled_spatial", {"action": "stop"})
    assert states() == ["idle", "running"]
    sensor._process.kill()
    sensor._process.wait(timeout=3)
    assert states() == ["idle", "unavailable"]
    bundle.dispatch(sensor.PREFIX, {"action": "stop"})
    assert states() == ["idle", "idle"] and sensor._process is None


def test_map_rpc_survives_localization_service_restart(vmr_sensor):
    sensor = vmr_sensor
    sdk = sensor._sdk
    generation = sdk / "generation"
    generation.write_text("1")
    with (sdk / "py_client_common.py").open("a") as file:
        file.write("""
from pathlib import Path
from types import SimpleNamespace
generation = Path(__file__).with_name("generation")
session = generation.read_text()
def get_sub_server_details():
    return SimpleNamespace(details=[SimpleNamespace(namespace_name="localization",
        start_time=int(generation.read_text()))])
""")
    source = sdk / "localization.py"
    source.write_text(source.read_text().replace("    cb(", "    from py_client_common import generation, session\n"
                                                 "    if generation.read_text() != session: return\n    cb("))
    bundle = DriverBundle([sensor])
    def call(action, **params):
        return bundle.dispatch("controlled_spatial", {"action": action, **params})
    call("start")
    wait_for(lambda: sensor.payload()["state"] == "online")
    call("tag_place", name="desk")
    first = sensor._process
    generation.write_text("2")
    wait_for(lambda: sensor.payload()["state"] == "partial", timeout=6)
    assert call("list_maps")["maps"][0]["name"] == "lab"
    assert "distance" not in call("list_tags")["tags"][0]
    def recovered():
        sensor._tick()
        return sensor._process is not first and sensor.payload()["state"] == "online"
    wait_for(recovered, timeout=16)
    tag = call("list_tags")["tags"][0]
    assert (tag["name"], tag["distance"], tag["bearing"]) == ("desk", 0, "front")


@pytest.mark.parametrize("end", ["stop", "pause-then-stop", "stall"])
def test_recovers_map_rpc_after_vmr_restart_during_navigation(vmr_sensor, mcp_http, acp_posts, end, base_cards):
    sensor = vmr_sensor
    marker = sensor._sdk / "service-restarted"
    manager = sensor._sdk / "map_manager.py"
    with manager.open("a") as file:
        file.write("""
from pathlib import Path
restarted = Path(__file__).with_name("service-restarted")
connected_after_restart = restarted.exists()
def get_current_map_name():
    if restarted.exists() and not connected_after_restart:
        raise RuntimeError("RPC call timeout: get_current_map_name")
    return active
""")
    control, _ = mcp_http
    control("start")
    wait_for(lambda: sensor.payload()["state"] == "online")
    control("tag_place", name="desk")
    accepted = control("navigate_to_pose", x=2, y=0, yaw=0, stall_timeout=4 if end == "stall" else 10)
    if end == "pause-then-stop":
        assert control("pause_nav") == {"status": "paused"}
    first = sensor._process
    marker.touch()
    wait_for(lambda: sensor.payload()["state"] == "unavailable")
    assert sensor._process is first
    assert "RPC call timeout" in control("list_tags")["error"]
    with sensor._lock:
        sensor._last_map_read -= 15
    sensor._tick()
    assert sensor._process is first and first.poll() is None
    for card, move in base_cards:
        assert "another card" in card.dispatch("move", move)["error"]
    if end != "stall":
        assert control("stop_nav") == {"status": "stopped"}
    _, completion = acp_posts.get(timeout=7)
    assert completion["action_id"] == accepted["action_id"]
    if end == "stall":
        assert completion["status"] == "error" and completion["result"]["error"] == "stall_timeout"
    else:
        assert completion["status"] == "cancelled"
    assert not sensor._navigation_uncertain and sensor._navigation is None

    def recovered():
        sensor._tick()
        return sensor._process is not first and sensor.payload()["state"] == "online"

    wait_for(recovered, timeout=20)
    assert acp_posts.empty()
    tags = control("list_tags")
    assert tags["map"] == "lab" and tags["tags"][0]["distance"] == 0
    assert sensor._navigation is None


def test_helios_mapping_workflow(vmr_sensor, monkeypatch):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])
    def control(action, **args):
        return bundle.dispatch("controlled_spatial", {"action": action, **args})
    def view(action, **args):
        return bundle.dispatch("controlled_spatial_map", {"action": action, **args})
    monkeypatch.setattr("rokae.helios.spatial_cloud.fetch_map", lambda *_: ("pcd", struct.pack("<fff", 1, 2, 3)))
    sensor._map_publisher, sensor._cloud_message = Mock(), SimpleNamespace
    assert control("start") == {"state": "ready"}
    wait_for(lambda: sensor.payload()["state"] == "online")
    assert control("delete_map", map_name="lab").get("error")
    assert control("start_mapping", map_name="hall") == {"status": "mapping", "map_name": "hall"}
    assert view("start")["active_map"] == "hall"
    assert "error" in view("select_map", map_name="lab")
    wait_for(lambda: control("tag_place", name="door").get("status") == "tagged")
    assert control("list_tags")["tags"][0]["distance"] == 0
    assert control("stop_mapping")["status"] == "stopped"
    assert control("load_map", map_name="hall")["status"] == "loaded"
    assert view("select_map", map_name="lab")["active_map"] == "lab"
    wait_for(lambda: sensor._points("lab") == XYZ.pack(1, 2, 3))
    sensor._tick()
    frame = bytes(sensor._map_publisher.publish.call_args.args[0].data)
    assert struct.unpack("<fffBIfff", frame) == (0, 0, 0, 3, 1, 1, 2, 3)
    catalog = view("list_maps")
    assert catalog["active_map"] == "lab"
    tags = {row["name"]: [t["name"] for t in row["tags"]] for row in catalog["maps"]}
    assert tags == {"lab": [], "hall": ["door"]}
    assert "current map" in control("delete_map", map_name="hall")["error"]
    assert control("list_tags")["map"] == "hall"
    assert control("load_map", map_name="lab")["status"] == "loaded"
    assert control("delete_map", map_name="hall") == {"status": "deleted", "map_name": "hall"}
    assert [row["name"] for row in control("list_maps")["maps"]] == ["lab"]
    assert not sensor.control.tags("hall")

    assert view("record_cloud", map_name="survey")["status"] == "recording"
    wait_for(lambda: bool(sensor.voxels))
    assert view("save_cloud")["saved"]
    stopped = view("stop_record_cloud")
    assert stopped["was_recording"] and stopped["saved"]
    assert "error" in view("record_cloud", map_name="survey", overwrite=False)
    assert view("select_map", map_name="survey")["active_map"] == "survey"
    with sensor.cloud_path("survey").open("rb") as cloud:
        expected = read_pcd(cloud)
    wait_for(lambda: sensor._points("survey") == expected)
    assert "preview-only" in control("load_map", map_name="survey")["error"]
    assert "error" in control("delete_map", map_name="survey")
    assert view("stop")["state"] == "idle"
    assert control("stop")["state"] == "idle"
    assert sensor._process is None


@pytest.mark.parametrize("action", ["tag_place", "list_tags"])
def test_preview_tick_skips_busy_tag_connection(vmr_sensor, action):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])
    bundle.dispatch(sensor.PREFIX, {"action": "start"})
    wait_for(lambda: sensor.payload()["state"] == "online")
    sensor._map_publisher = Mock()
    sensor._cloud_message = SimpleNamespace
    sensor.cloud.read = Mock(return_value=XYZ.pack(1, 2, 3))
    busy, release = threading.Event(), threading.Event()
    statement = "COMMIT" if action == "tag_place" else "SELECT name, description, x, y, yaw FROM tags"

    def trace(sql):
        if sql.startswith(statement):
            busy.set()
            release.wait(5)

    sensor.control.db.set_trace_callback(trace)
    with ThreadPoolExecutor(max_workers=2) as pool:
        request = pool.submit(bundle.dispatch, "controlled_spatial", {"action": action, "name": "desk"})
        try:
            assert busy.wait(3)
            pool.submit(sensor._tick).result(timeout=2)
            sensor._map_publisher.publish.assert_not_called()
        finally:
            release.set()
        assert "error" not in request.result(timeout=3)
    sensor.control.db.set_trace_callback(None)
    sensor._tick()
    sensor._map_publisher.publish.assert_called_once()
    assert [t["name"] for t in sensor._last_preview[3]] == (["desk"] if action == "tag_place" else [])


def test_sqlite_failure_returns_a_card_error(vmr_sensor, monkeypatch):
    monkeypatch.setattr(vmr_sensor.control, "open", Mock(side_effect=sqlite3.OperationalError("db unavailable")))
    assert vmr_sensor.dispatch("start", {}) == {"error": "db unavailable"}


def test_info_does_not_query_the_tag_transaction(vmr_sensor):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])
    control = "controlled_spatial"
    bundle.dispatch(control, {"action": "start"})
    wait_for(lambda: sensor.payload()["state"] == "online")
    save_pcd(sensor.cloud_path("preview"), XYZ.pack(1, 2, 3))
    catalog = bundle.dispatch(sensor.PREFIX, {"action": "list_maps"})
    assert catalog["map_count"] == 2

    committing, release = threading.Event(), threading.Event()
    def trace(statement):
        if statement == "COMMIT":
            committing.set()
            release.wait(5)

    sensor.control.db.set_trace_callback(trace)
    with ThreadPoolExecutor(max_workers=2) as pool:
        tag = pool.submit(bundle.dispatch, control, {"action": "tag_place", "name": "desk"})
        try:
            assert committing.wait(3)
            info = pool.submit(bundle.dispatch, sensor.PREFIX, {"action": "info"}).result(timeout=2)
            assert info["state"] == "running" and info["map_count"] == catalog["map_count"]
        finally:
            release.set()
        assert tag.result(timeout=3)["status"] == "tagged"
    assert bundle.dispatch(control, {"action": "list_tags"})["tags"][0]["name"] == "desk"


@pytest.mark.parametrize("field", ["SIZE", "TYPE", "COUNT", "POINTS", "empty_points"])
def test_inspect_returns_card_error_for_incomplete_pcd_header(vmr_sensor, field):
    path = vmr_sensor.native_path("lab")
    path.parent.mkdir(parents=True, exist_ok=True)
    header = ["FIELDS x y z", "SIZE 4 4 4", "TYPE F F F", "COUNT 1 1 1", "POINTS 1", "DATA binary"]
    if field == "empty_points":
        header[4] = "POINTS"
    else:
        header = [line for line in header if not line.startswith(field)]
    path.write_bytes(("\n".join(header) + "\n").encode() + XYZ.pack(1, 2, 3))
    result = DriverBundle([vmr_sensor]).dispatch(vmr_sensor.PREFIX, {"action": "inspect"})
    assert "PCD" in result["error"]


def test_inspect_bounds_workbench_map_without_truncating_cache(vmr_sensor):
    path = vmr_sensor.native_path("lab")
    path.parent.mkdir()
    points = b"".join(XYZ.pack(i, 0, 0) for i in range(80000))
    save_pcd(path, points)
    result = DriverBundle([vmr_sensor]).dispatch(vmr_sensor.PREFIX, {"action": "inspect"})
    preview = base64.b64decode(result["xyz_f32le"])
    assert len(preview) == 16000 * XYZ.size
    assert XYZ.unpack_from(preview, -XYZ.size)[0] == 79995
    with path.open("rb") as stream:
        assert read_pcd(stream) == points


@pytest.mark.parametrize("damage", ["zip", "yaml", "missing-image", "missing-pgm"])
def test_inspect_returns_card_error_for_damaged_map_archive(vmr_sensor, monkeypatch, damage):
    archive = io.BytesIO()
    if damage == "zip":
        archive.write(b"truncated")
    else:
        with ZipFile(archive, "w") as package:
            package.writestr("lab.yaml", {"yaml": "image: [", "missing-image": "resolution: 0.5",
                                          "missing-pgm": "image: lab.pgm"}[damage])
    archive.seek(0)
    monkeypatch.setattr("rokae.helios.spatial_cloud.urlopen", lambda *a, **kw: archive)
    bundle = DriverBundle([vmr_sensor])
    result = bundle.dispatch(vmr_sensor.PREFIX, {"action": "inspect"})
    assert "lab" in result["error"]
    assert bundle.dispatch(vmr_sensor.PREFIX, {"action": "info"})["busy"] is False


@pytest.mark.parametrize("caller", ["controlled_spatial", "controlled_spatial_map"])
def test_workbench_info_during_relocalization(vmr_sensor, mcp_http, caller, base_cards):
    sensor = vmr_sensor
    marker = sensor._sdk / "relocating"
    release = sensor._sdk / "release"
    with (sensor._sdk / "localization.py").open("a") as sdk:
        sdk.write(f"""
from pathlib import Path
original = relocate
def relocate(seed):
    Path({str(marker)!r}).touch()
    deadline = time.monotonic() + 6
    while not Path({str(release)!r}).exists() and time.monotonic() < deadline:
        time.sleep(.01)
    original(seed)
""")
    control, _ = mcp_http
    def info():
        return control("info", tool_name=sensor.PREFIX)
    assert info()["busy"] is False and sensor._process is None
    with ThreadPoolExecutor(max_workers=2) as pool:
        task = pool.submit(control, "relocalize", tool_name=caller, map_name="lab", x=2, y=-1, yaw=0)
        try:
            wait_for(marker.exists)
            assert pool.submit(info).result(timeout=2)["busy"] is True
            for card, move in base_cards:
                assert "relocaliz" in card.dispatch("move", move)["error"]
        finally:
            release.touch()
        assert task.result(timeout=3)["status"] == "localized"
    assert info()["busy"] is False


def test_relocalization_workbench_uses_the_active_native_map_without_an_initial_pose(vmr_sensor, mcp_http, monkeypatch):
    sensor = vmr_sensor
    sdk = sensor._sdk / "localization.py"
    sdk.write_text(sdk.read_text().replace("pose = (0, 0, 0)", "pose = None"))
    control, _ = mcp_http

    def view(action, **args):
        return control(action, tool_name="controlled_spatial_map", **args)

    points = XYZ.pack(1, 2, 3)
    monkeypatch.setattr("rokae.helios.spatial_cloud.fetch_map", lambda *_: ("pcd", points))
    sensor.chassis.snapshot.return_value = {"available": True, "chassis": {"located": False, "mapping": False}}
    save_pcd(sensor.cloud_path("lab"), XYZ.pack(8, 9, 0))
    save_pcd(sensor.cloud_path("survey"), XYZ.pack(3, 4, 0))
    assert view("select_map", map_name="survey")["active_map"] == "survey"
    page = view("open_relocalization")
    assert page["protocol"] == "motus.workbench/1" and "确认重定位" in page["html"]
    assert sensor.payload()["localization"] is None
    data = view("inspect")
    assert data["map_name"] == "lab" and base64.b64decode(data["xyz_f32le"]) == points

    coords = {"x": 2.5, "y": -1.5, "yaw": 1.2}
    assert "active chassis map" in view("relocalize", map_name="survey", **coords)["error"]
    assert "finite" in view("relocalize", map_name="lab", x=2.5)["error"]
    assert view("relocalize", map_name="lab", **coords) == {
        "status": "localized", "map_name": "lab", "pose": coords,
    }
    assert control("start_mapping", map_name="hall")["status"] == "mapping"
    assert "Finish mapping" in view("relocalize", map_name="lab", **coords)["error"]


@pytest.mark.parametrize("updates", [False, True])
def test_relocalize_rejects_stale_and_unrelated_sdk_poses(monkeypatch, updates):
    location = worker.LocationFeedback()
    sample = SimpleNamespace(timestamp_ns=1, status=0, confidence=1, x=0 if updates else 3, y=4, theta=0)
    location.receive(sample)
    sdk = SimpleNamespace(ReLocationInfo=SimpleNamespace, relocate=Mock())
    monkeypatch.setitem(sys.modules, "localization", sdk)
    manager = SimpleNamespace(get_current_map_name=lambda: "lab")
    maps = worker.VmrMaps(None, manager, location, None)

    async def unrelated_update(_):
        if updates:
            sample.timestamp_ns += 1
        location.receive(sample)

    monkeypatch.setattr(worker.asyncio, "sleep", unrelated_update)
    with pytest.raises(ValueError, match="did not confirm localization"):
        asyncio.run(maps.relocalize({"map_name": "lab", "x": 3, "y": 4, "yaw": 0}))
    assert sdk.relocate.call_args.args[0].x == 3


@pytest.mark.parametrize("stop_mapping_first", [True, False])
def test_mapping_and_recording_share_scans_until_both_stop(vmr_sensor, monkeypatch, stop_mapping_first):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])
    def control(action, **args):
        return bundle.dispatch("controlled_spatial", {"action": action, **args})
    def view(action, **args):
        return bundle.dispatch("controlled_spatial_map", {"action": action, **args})
    fetch = Mock(return_value=("pcd", struct.pack("<fff", 0, 0, 0)))
    monkeypatch.setattr("rokae.helios.spatial_cloud.fetch_map", fetch)
    assert control("start_mapping", map_name="shared")["status"] == "mapping"
    wait_for(lambda: bool(sensor.voxels))
    with sensor._lock:
        before_record = set(sensor.voxels)
        recorded_points = set(XYZ.iter_unpack(sensor._points("shared")))
    assert view("record_cloud", map_name="shared")["status"] == "recording"
    assert before_record <= sensor.voxels.keys()
    if stop_mapping_first:
        assert control("stop_mapping")["status"] == "stopped"
        after_stop = set(sensor.voxels)
        assert before_record <= after_stop
        wait_for(lambda: bool(sensor.voxels.keys() - after_stop))
        assert view("stop_record_cloud")["saved"]
    else:
        assert view("stop_record_cloud")["saved"]
        after_stop = set(sensor.voxels)
        assert before_record <= after_stop
        wait_for(lambda: bool(sensor.voxels.keys() - after_stop))
        assert control("stop_mapping")["status"] == "stopped"
    assert not sensor.voxels
    with sensor.cloud_path("shared").open("rb") as recorded:
        saved_points = read_pcd(recorded)
        assert recorded_points <= set(XYZ.iter_unpack(saved_points))
    wait_for(lambda: sensor._points("shared") == saved_points)
    assert fetch.call_count == 1


def test_loaded_map_tags_and_exported_preview(vmr_sensor, monkeypatch):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])
    def control(action, **args):
        return bundle.dispatch("controlled_spatial", {"action": action, **args})
    fetch = Mock(return_value=("pcd", struct.pack("<fff", 4, 5, 6)))
    monkeypatch.setattr("rokae.helios.spatial_cloud.fetch_map", fetch)
    assert control("load_map", map_name="lab")["status"] == "loaded"
    sensor.chassis.snapshot.return_value["chassis"]["located"] = False
    assert "localization" in control("tag_place", name="desk")["error"]
    assert control("list_tags")["tags"] == []
    sensor.chassis.snapshot.return_value["chassis"]["located"] = True
    sensor.chassis.snapshot.return_value["chassis"]["mapping"] = None
    assert "mapping state" in control("tag_place", name="desk")["error"]
    assert "mapping state" in control("navigate_to_pose", x=1, y=0, yaw=0)["error"]
    sensor.chassis.snapshot.return_value["chassis"]["mapping"] = False
    assert control("tag_place", name="desk")["status"] == "tagged"

    sensor._cloud_message, sensor._map_publisher = SimpleNamespace, Mock()
    assert bundle.dispatch(sensor.PREFIX, {"action": "start"})["state"] == "running"
    assert bundle.dispatch(sensor.PREFIX, {"action": "refresh"})["state"] == "ready"
    wait_for(lambda: sensor._points("lab") == struct.pack("<fff", 4, 5, 6))
    assert fetch.call_count == 1

    assert control("start_mapping", map_name="hall")["status"] == "mapping"
    sensor.chassis.snapshot.return_value["chassis"]["located"] = False
    wait_for(lambda: control("tag_place", name="door").get("status") == "tagged")


@pytest.fixture
def mcp_http(vmr_sensor):
    bundle = DriverBundle([vmr_sensor])
    handler = make_handler(lambda: bundle, "helios", "rokae-helios-driver")
    with ThreadingHTTPServer(("127.0.0.1", 0), handler) as server:
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        def call(action, *, tool_name="controlled_spatial", **args):
            rpc = {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                   "params": {"name": tool_name, "arguments": {"action": action, **args}}}
            request = Request(f"http://127.0.0.1:{server.server_port}/mcp", data=json.dumps(rpc).encode())
            with urlopen(request, timeout=12) as response:
                return json.loads(json.load(response)["result"]["content"][0]["text"])
        try:
            yield call, handler
        finally:
            server.shutdown()
            thread.join()


def test_vmr_navigation_receives_results_for_consecutive_goals(vmr_sensor, mcp_http, acp_posts):
    sdk = vmr_sensor._sdk
    with (sdk / "py_client_common.py").open("a") as source:
        source.write("""
import sys
def init_client(config):
    global nav_results_registered
    nav_results_registered = "nav" in sys.modules
    return True
""")
    nav = sdk / "nav.py"
    nav.write_text("import py_client_common as rpc\n" + nav.read_text().replace(
        "if x==1:", "if x in (1, 6) and rpc.nav_results_registered:"))

    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    for x in (1, 6):
        accepted = call("navigate_to_pose", x=x, y=0, yaw=0)
        _, completion = acp_posts.get(timeout=4)
        assert (completion["action_id"], completion["status"]) == (accepted["action_id"], "completed")
    assert acp_posts.empty()


def test_fast_navigation_waits_for_mcp_response(vmr_sensor, mcp_http, acp_posts, monkeypatch):
    call, handler = mcp_http
    assert call("start")["state"] == "ready"
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    terminal, writing, release = threading.Event(), threading.Event(), threading.Event()
    finish, send = vmr_sensor._finish_navigation, handler.send_json
    def finished(result):
        finish(result)
        terminal.set()
    def send_after_release(self, status, payload):
        writing.set()
        assert release.wait(5)
        send(self, status, payload)
    monkeypatch.setattr(vmr_sensor, "_finish_navigation", finished)
    monkeypatch.setattr(handler, "send_json", send_after_release)
    with ThreadPoolExecutor(max_workers=1) as pool:
        reply = pool.submit(call, "navigate_to_pose", x=1, y=0, yaw=0)
        try:
            assert writing.wait(4) and terminal.wait(4)
            # Drain callbacks already scheduled while the response is held.
            vmr_sensor._callbacks.submit(lambda: None).result(timeout=3)
            assert acp_posts.empty()
        finally:
            release.set()
        action_id = reply.result(timeout=4)["action_id"]
    path, payload = acp_posts.get(timeout=4)
    assert (path, payload["action_id"], payload["status"]) == ("/api/acp/complete", action_id, "completed")
    assert acp_posts.empty()


@pytest.mark.parametrize("x, state", [(1, "completed"), (2, "cancelled")])
def test_failed_mcp_write_does_not_publish_navigation(vmr_sensor, mcp_http, acp_posts, monkeypatch, x, state):
    from http.client import RemoteDisconnected
    call, handler = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    finished = Queue()
    original = vmr_sensor._finish_navigation
    def finish(result):
        original(result)
        finished.put(result["state"])
    def broken_write(self, status, payload):
        raise BrokenPipeError("MCP client disconnected")
    monkeypatch.setattr(vmr_sensor, "_finish_navigation", finish)
    monkeypatch.setattr(handler, "send_json", broken_write)
    with pytest.raises(RemoteDisconnected):
        call("navigate_to_pose", x=x, y=0, yaw=0)
    assert finished.get(timeout=4) == state
    vmr_sensor._callbacks.submit(lambda: None).result(timeout=3)
    assert acp_posts.empty()


def test_sdk_output_and_startup_error(vmr_sensor, capfd):
    sensor = vmr_sensor
    (sensor._sdk / "py_client_common.py").write_text("""import os
class ClientConfig: pass
def init_client(config):
    os.write(1, b'vendor telemetry stdout\\n')
    os.write(2, b'vendor telemetry stderr\\n')
    raise RuntimeError('map service is offline\\n' + 'x' * 300 + 'tail')
""")
    bundle = DriverBundle([sensor])
    bundle.dispatch("controlled_spatial", {"action": "start"})
    wait_for(lambda: sensor.payload()["state"] == "unavailable")
    assert bundle.dispatch(sensor.PREFIX, {"action": "info"})["startup_error"] == "map service is offline\n" + "x" * 300 + "tail"
    out, err = capfd.readouterr()
    assert r"map service is offline\n" in out and "tail" not in out
    assert "vendor telemetry stdout" in out and "vendor telemetry stderr" in err


def test_navigation_with_sparse_chassis_mapping_flag(vmr_sensor, mcp_http, acp_posts):
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    parse = ChassisMapState()
    base = UiDatagram()
    location = base.robot_base.locate
    location.locate = 1
    location.current_state.x = 0

    def feedback(pool):
        location.update_time += 1
        base.robot_base.data_pool = json.dumps(pool)
        state = parse(base.SerializeToString())
        vmr_sensor.chassis.snapshot.return_value = {"available": True, "chassis": state}

    feedback({"map_scan_plane": "0"})
    assert call("tag_place", name="desk")["status"] == "tagged"
    goal = call("navigate_to_tag", tag_name="desk")
    assert call("pause_nav")["status"] == "paused"
    for flag in ("1", 1):
        feedback({"mapping": flag})
        assert "mapping" in call("resume_nav")["error"]
    for pool in ({}, {"mapping": "unknown"}, {"mapping": None}):
        feedback(pool)
        assert "mapping state" in call("resume_nav")["error"]
    feedback({"map_scan_plane": "0"})
    vmr_sensor.chassis.snapshot.return_value["available"] = False
    assert "localization" in call("resume_nav")["error"]
    location.locate = 3
    feedback({"map_scan_plane": "0"})
    assert "localization" in call("resume_nav")["error"]
    location.locate = 1
    feedback({"map_scan_plane": "0"})
    assert call("resume_nav")["status"] == "resumed"
    assert call("stop_nav")["status"] == "stopped"
    assert acp_posts.get(timeout=4)[1]["action_id"] == goal["action_id"]
    assert call("start_mapping", map_name="survey")["status"] == "mapping"
    assert "mapping" in call("navigate_to_pose", x=1, y=0, yaw=0)["error"]


@pytest.mark.parametrize("message", [None, "", "task ended"])
def test_cancel_uses_request_and_current_handle(vmr_sensor, mcp_http, acp_posts, message):
    sdk = vmr_sensor._sdk / "nav.py"
    sdk.write_text(sdk.read_text().replace("err_message='cancelled'", f"err_message={message!r}")
                   .replace("no route", "cannot cancel route"))
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    goal = call("navigate_to_pose", x=2, y=0, yaw=0)
    assert call("pause_nav") == {"status": "paused"}
    assert acp_posts.empty()
    assert call("resume_nav") == {"status": "resumed"}
    assert call("stop_nav") == {"status": "stopped"}
    _, result = acp_posts.get(timeout=4)
    assert (result["action_id"], result["status"]) == (goal["action_id"], "cancelled")
    failed = call("navigate_to_pose", x=3, y=0, yaw=0)
    _, result = acp_posts.get(timeout=4)
    assert (result["action_id"], result["status"]) == (failed["action_id"], "error")


@pytest.mark.parametrize("message", [None, ""])
def test_vmr_error_without_text_is_terminal(vmr_sensor, mcp_http, acp_posts, message):
    sdk = vmr_sensor._sdk / "nav.py"
    sdk.write_text(sdk.read_text().replace("err_message='no route'", f"err_message={message!r}"))
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    failed = call("navigate_to_pose", x=3, y=0, yaw=0)
    _, reply = acp_posts.get(timeout=4)
    assert (reply["action_id"], reply["status"]) == (failed["action_id"], "error")
    assert reply["result"]["error"] == "VMR navigation failed (code 8)"
    assert not reply["result"].get("outcome_unknown")
    next_goal = call("navigate_to_pose", x=1, y=0, yaw=0)
    _, reply = acp_posts.get(timeout=4)
    assert (reply["action_id"], reply["status"]) == (next_goal["action_id"], "completed")


def test_mcp_cloud_save_serializes_recording_finalization(vmr_sensor, mcp_http, monkeypatch):
    control, _ = mcp_http
    def view(action, **args):
        return control(action, tool_name=vmr_sensor.PREFIX, **args)

    view("record_cloud", map_name="survey")
    wait_for(lambda: bool(vmr_sensor.voxels))
    writing, release, queued = threading.Event(), threading.Event(), threading.Event()
    writes = []
    operations = vmr_sensor._operations

    def save(path, points):
        writes.append(points)
        if len(writes) == 1:
            writing.set()
            assert release.wait(5)
        save_pcd(path, points)

    def enter():
        if writing.is_set():
            queued.set()
        return operations.__enter__()

    gate = MagicMock(wraps=operations)
    gate.__enter__.side_effect = enter
    gate.__exit__.side_effect = operations.__exit__
    monkeypatch.setattr(vmr_sensor, "_operations", gate)
    monkeypatch.setattr("rokae.helios.spatial_map.save_pcd", save)
    with ThreadPoolExecutor(max_workers=2) as pool:
        saving = pool.submit(view, "save_cloud")
        try:
            assert writing.wait(3)
            stopping = pool.submit(view, "stop_record_cloud")
            assert queued.wait(3)
            assert len(writes) == 1 and vmr_sensor.recording == "survey"
        finally:
            release.set()
        assert saving.result(timeout=3)["saved"]
        assert stopping.result(timeout=3)["saved"]
    assert len(writes) == 2
    with vmr_sensor.cloud_path("survey").open("rb") as stream:
        assert read_pcd(stream) == writes[-1]


def test_record_cloud_requires_explicit_overwrite(vmr_sensor):
    path = vmr_sensor.cloud_path("survey")
    save_pcd(path, XYZ.pack(1, 2, 3))
    original = path.read_bytes()
    for args in ({}, {"overwrite": False}, {"overwrite": "true"}, {"overwrite": 1}):
        result = vmr_sensor.dispatch("record_cloud", {"map_name": "survey", **args})
        assert "overwrite" in result["error"]
        assert vmr_sensor.recording is None and path.read_bytes() == original
    result = vmr_sensor.dispatch("record_cloud", {"map_name": "survey", "overwrite": True})
    assert result["status"] == "recording"
    wait_for(lambda: bool(vmr_sensor.voxels))
    assert vmr_sensor.dispatch("stop_record_cloud", {})["saved"]
    assert path.read_bytes() != original


def test_static_preview_only_publishes_changes_and_refreshes(vmr_sensor, monkeypatch):
    sensor = vmr_sensor
    sensor._users.add(sensor.PREFIX)
    publisher = sensor._map_publisher = Mock()
    sensor._cloud_message = SimpleNamespace
    publisher.get_subscription_count.return_value = 1
    sensor.preview_map = "lab"
    pose = {"x": 1, "y": 2, "theta": 0, "timestamp_ns": "1"}
    sensor._data = {"map_name": "lab", "localization": pose, "state": "waiting"}
    points = Mock(return_value=XYZ.pack(0, 0, 0) * 80000)
    monkeypatch.setattr(sensor, "_points", points)
    tags = Mock(return_value=[])
    monkeypatch.setattr(sensor.control, "tags", tags)
    sensor._publish()
    assert len(publisher.publish.call_args.args[0].data) == 192017
    pose["timestamp_ns"] = "2"
    sensor._publish()
    publisher.publish.assert_called_once()
    pose["x"] = 3
    sensor._publish()
    tags.return_value = [{"x": 1, "y": 2, "yaw": 0}]
    sensor._publish()
    points.return_value = XYZ.pack(3, 4, 5)
    sensor._publish()
    assert publisher.publish.call_count == 4
    publisher.get_subscription_count.return_value = 2
    sensor._publish()
    sensor._publish()
    assert publisher.publish.call_count == 5
    monkeypatch.setattr(sensor, "maps", Mock(return_value=[]))
    sensor._preview("refresh", {})
    assert publisher.publish.call_count == 6


def test_saving_selected_cloud_reports_loading(vmr_sensor, monkeypatch):
    reading, release = threading.Event(), threading.Event()

    def fetch(*args):
        reading.set()
        assert release.wait(5)
        return "pcd", XYZ.pack(1, 2, 3)

    monkeypatch.setattr("rokae.helios.spatial_cloud.fetch_map", fetch)
    vmr_sensor._map_publisher, vmr_sensor._cloud_message = Mock(), SimpleNamespace
    try:
        vmr_sensor.dispatch("select_map", {"map_name": "lab"})
        assert reading.wait(3)
        result = vmr_sensor.dispatch("save_cloud", {})
        assert result["state"] == "loading" and not result["saved"]
        assert not vmr_sensor.cloud_path("lab").exists()
    finally:
        release.set()
    wait_for(lambda: vmr_sensor._points("lab"))
    assert vmr_sensor.dispatch("save_cloud", {})["saved"]


def test_repeat_record_keeps_the_same_unsaved_points(vmr_sensor, monkeypatch):
    sensor = vmr_sensor
    command = Mock(wraps=sensor.command)
    monkeypatch.setattr(sensor, "command", command)
    args = {"map_name": "survey", "overwrite": False}
    first = sensor.dispatch("record_cloud", args)
    assert first["status"] == "recording"
    wait_for(lambda: bool(sensor.voxels))
    before = set(XYZ.iter_unpack(sensor._points("survey")))
    assert sensor.dispatch("record_cloud", args) == first
    assert "error" in sensor.dispatch("record_cloud", {"map_name": "other"})
    assert sensor.dispatch("save_cloud", {})["saved"]
    assert sensor.dispatch("record_cloud", args) == first
    command.assert_called_once_with("record_cloud")
    assert sensor.dispatch("stop_record_cloud", {})["saved"]
    with sensor.cloud_path("survey").open("rb") as saved:
        assert before <= set(XYZ.iter_unpack(read_pcd(saved)))


@pytest.mark.parametrize("stop, retry", [("stop_record_cloud", "stop_record_cloud"), ("stop", "save_cloud")])
def test_failed_save_retains_stopped_cloud_for_retry(vmr_sensor, monkeypatch, stop, retry):
    sensor = vmr_sensor
    assert sensor.dispatch("record_cloud", {"map_name": "survey"})["status"] == "recording"
    wait_for(lambda: bool(sensor.voxels))
    failure = Mock(side_effect=OSError(28, "disk full"))
    with monkeypatch.context() as patch:
        patch.setattr("rokae.helios.spatial_map.save_pcd", failure)
        assert "disk full" in sensor.dispatch(stop, {})["error"]
    path, frozen = failure.call_args.args
    assert path == sensor.cloud_path("survey") and frozen
    info = sensor.dispatch("info", {})
    assert info["unsaved_cloud"] == "survey" and not info["recording"]
    if stop == "stop":
        assert sensor._process is None and info["state"] == "idle"
    else:
        assert "error" in sensor.dispatch("record_cloud", {"map_name": "other"})
    assert sensor.dispatch(retry, {})["saved"]
    assert sensor.dispatch("info", {})["unsaved_cloud"] is None
    if stop == "stop":
        assert sensor._process is None
    with path.open("rb") as saved:
        assert read_pcd(saved) == frozen


def test_stopping_disconnected_recording_preserves_buffer(vmr_sensor):
    sensor = vmr_sensor
    bundle = DriverBundle([sensor])
    assert bundle.dispatch(sensor.PREFIX, {"action": "record_cloud", "map_name": "survey"})["status"] == "recording"
    wait_for(lambda: bool(sensor.voxels))
    sensor._process.kill()
    sensor._process.wait(timeout=3)
    assert "error" in bundle.dispatch(sensor.PREFIX, {"action": "stop"})
    assert sensor.recording is None and sensor._process is None
    with sensor.cloud_path("survey").open("rb") as cloud:
        assert read_pcd(cloud)
    assert bundle.dispatch(sensor.PREFIX, {"action": "start"})["recording"] is False


@pytest.mark.parametrize("hook, operation", [
    ("on_interrupt_motion", "inspect"), ("on_interrupt_all", "save_cloud"), ("on_interrupt_motion", "refresh"),
])
def test_interrupt_cancels_navigation_during_cloud_io(vmr_sensor, mcp_http, acp_posts, monkeypatch, hook, operation):
    sensor = vmr_sensor
    control, _ = mcp_http
    entered, release = threading.Event(), threading.Event()

    def blocked(*args):
        entered.set()
        assert release.wait(6)
        return XYZ.pack(1, 2, 3)

    control("start")
    wait_for(lambda: sensor.payload()["state"] == "online")
    if operation == "save_cloud":
        control("record_cloud", tool_name=sensor.PREFIX, map_name="survey")
        wait_for(lambda: bool(sensor.voxels))
        monkeypatch.setattr("rokae.helios.spatial_map.save_pcd", blocked)
    elif operation == "refresh":
        sensor._map_publisher, sensor._cloud_message = Mock(), SimpleNamespace
        monkeypatch.setattr("rokae.helios.spatial_map.mapping_frame", blocked)
        monkeypatch.setattr("rokae.helios.spatial_cloud.fetch_map", lambda *_: ("pcd", XYZ.pack(1, 2, 3)))
    else:
        monkeypatch.setattr("rokae.helios.spatial_map.load_native_cloud", blocked)
    accepted = control("navigate_to_pose", x=2, y=0, yaw=0)
    binding = sensor.get_tools()[1]["inputSchema"]["x-hooks"][hook]
    with ThreadPoolExecutor(max_workers=2) as pool:
        preview = pool.submit(control, operation, tool_name=sensor.PREFIX)
        try:
            assert entered.wait(3)
            assert pool.submit(control, **binding).result(timeout=3) == {"status": "stopped"}
            _, completion = acp_posts.get(timeout=2)
            assert (completion["action_id"], completion["status"]) == (accepted["action_id"], "cancelled")
            if operation == "inspect":
                stopped = pool.submit(control, "stop", tool_name=sensor.PREFIX).result(timeout=2)
                assert stopped["state"] == "idle"
            assert not preview.done()
        finally:
            release.set()
        assert "error" not in preview.result(timeout=3)


def test_interrupt_discards_a_goal_waiting_for_map_io(vmr_sensor, mcp_http, acp_posts, monkeypatch):
    sensor = vmr_sensor
    control, _ = mcp_http
    control("start")
    wait_for(lambda: sensor.payload()["state"] == "online")
    operations = sensor._operations
    queued = threading.Event()

    def enter():
        queued.set()
        return operations.__enter__()

    gate = MagicMock(wraps=operations)
    gate.__enter__.side_effect = enter
    gate.__exit__.side_effect = operations.__exit__
    with ThreadPoolExecutor(max_workers=2) as pool:
        with operations, monkeypatch.context() as patch:
            patch.setattr(sensor, "_operations", gate)
            goal = pool.submit(control, "navigate_to_pose", x=2, y=0, yaw=0)
            assert queued.wait(3)
            assert pool.submit(control, "stop_nav").result(timeout=3) == {"status": "stopped"}
        assert "interrupted" in goal.result(timeout=3)["error"]
    assert sensor._navigation is None and acp_posts.empty()
    accepted = control("navigate_to_pose", x=1, y=0, yaw=0)
    _, result = acp_posts.get(timeout=3)
    assert (result["action_id"], result["status"]) == (accepted["action_id"], "completed")


def test_stop_during_pose_lookup_prevents_dispatch(vmr_sensor, mcp_http, acp_posts, monkeypatch):
    control, _ = mcp_http
    control("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    command = vmr_sensor.command
    reading, release = threading.Event(), threading.Event()

    def slow_pose(action, **args):
        if action == "pose":
            reading.set()
            assert release.wait(5)
        return command(action, **args)

    monkeypatch.setattr(vmr_sensor, "command", slow_pose)
    with ThreadPoolExecutor(max_workers=2) as pool:
        goal = pool.submit(control, "navigate_to_pose", x=2, y=0, yaw=0)
        try:
            assert reading.wait(3)
            assert pool.submit(control, "stop_nav").result(timeout=2) == {"status": "stopped"}
        finally:
            release.set()
        assert "interrupted" in goal.result(timeout=3)["error"]
    assert vmr_sensor._navigation is None and acp_posts.empty()


@pytest.mark.parametrize("resume", [False, True])
def test_interrupt_during_speed_setup_prevents_vmr_launch(vmr_sensor, mcp_http, acp_posts, resume, base_cards):
    sdk = vmr_sensor._sdk
    with (sdk / "nav.py").open("a") as file:
        file.write("""
from pathlib import Path
import time
root = Path(__file__).parent
launch = async_NavigateTo
def async_NavigateTo(params):
    (root / "launched").touch()
    return launch(params)
def ctrl_speed_factor(factor):
    if (root / "block").exists():
        (root / "setting").touch()
        deadline = time.monotonic() + 6
        while (root / "block").exists() and time.monotonic() < deadline:
            time.sleep(.01)
    return True
""")
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    if resume:
        first = call("navigate_to_pose", x=2, y=0, yaw=0)
        assert call("pause_nav") == {"status": "paused"}
        (sdk / "launched").unlink()
    (sdk / "block").touch()
    with ThreadPoolExecutor(max_workers=2) as pool:
        goal = pool.submit(call, "resume_nav") if resume else pool.submit(call, "navigate_to_pose", x=2, y=0, yaw=0)
        try:
            wait_for((sdk / "setting").exists)
            for card, move in base_cards:
                assert "another card" in card.dispatch("move", move)["error"]
            stop = pool.submit(call, "stop_nav")
            wait_for(lambda: any(a == "stop_nav" for a, _ in vmr_sensor._pending.values()), timeout=2)
        finally:
            (sdk / "block").unlink()
        assert "interrupted" in goal.result(timeout=3)["error"]
        assert stop.result(timeout=3) == {"status": "stopped"}
    assert not (sdk / "launched").exists()
    if resume:
        _, result = acp_posts.get(timeout=3)
        assert (result["action_id"], result["status"]) == (first["action_id"], "cancelled")
    assert acp_posts.empty()
    assert call("navigate_to_pose", x=1, y=0, yaw=0)["status"] == "navigating"
    assert acp_posts.get(timeout=3)[1]["status"] == "completed"


def test_stop_without_interrupt_byte_still_cancels_active_navigation():
    async def stop(reader):
        # Turn an accidental blocking read into an immediate test failure.
        os.set_blocking(reader, False)
        stream = io.StringIO()
        nav = worker.Navigation(None, None, None, stream, reader)
        nav.goal = {"id": "running", "target": "lab"}
        nav.started = 0
        future = asyncio.get_running_loop().create_future()
        nav.handle = SimpleNamespace(future=future, cancel=future.cancel)
        future.add_done_callback(nav.finished)
        assert await nav.command("stop_nav", {"interrupt_pending": True}) == {"status": "stopped"}
        assert future.cancelled()
        result = json.loads(stream.getvalue())["navigation_finished"]
        assert (result["action_id"], result["state"]) == ("running", "cancelled")

    reader, writer = os.pipe()
    with os.fdopen(reader, "rb"), os.fdopen(writer, "wb"):
        asyncio.run(stop(reader))


@pytest.fixture
def base_cards(vmr_sensor, monkeypatch):
    monkeypatch.setenv("HELIOS_CHASSIS_MOTION_ENABLED", "1")

    def popen(argv, **kwargs):
        proc = FakeProc(completed(), int(argv[11]))
        if argv[-1] == "stop_only":
            proc.done.set()
        return proc

    drive, relative = [cls({}, popen=popen, notify=lambda *args: None)
                       for cls in (HeliosChassisMove, HeliosRelativeMove)]
    HeliosRelativeMove.share_base(relative, drive, vmr_sensor)
    return [(drive, {"vx": .5, "duration_s": 2}), (relative, {"x_m": .5})]


@pytest.fixture
def linked_home(vmr_sensor, base_cards, monkeypatch, tmp_path):
    from rokae.helios.home import HomeCard
    from test_helios_home import BlockingJob, FakeCharger, FakeClient

    job = BlockingJob()
    client = FakeClient(job)
    monkeypatch.setattr("rokae.helios.home.VmrClient", lambda config: client)
    home = HomeCard({"db_path": str(tmp_path / "home.db"), "default_dock": "main"},
                    notify=lambda *args: None, charger=FakeCharger())
    HeliosRelativeMove.share_base(*(card for card, _ in base_cards), vmr_sensor, home)
    home.start()
    try:
        home.dispatch("register_dock", {"name": "main"})
        yield home, client, job
    finally:
        job.release.set()
        home.stop()


def test_home_and_navigation_share_base_in_both_directions(vmr_sensor, mcp_http, acp_posts, base_cards, linked_home):
    home, client, job = linked_home
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    dock = {"name": "main", "confirm_move": True}
    goal = call("navigate_to_pose", x=2, y=0, yaw=0)
    assert "action_id" in goal
    with pytest.raises(RuntimeError, match="stop_nav"):
        home.dispatch("go_home", dock)
    assert "status" in call("pause_nav")
    with pytest.raises(RuntimeError, match="stop_nav"):
        home.dispatch("undock", {"confirm_move": True})
    assert client.charged is None and client.undocked is None
    assert call("stop_nav") == {"status": "stopped"}
    assert acp_posts.get(timeout=4)[1]["action_id"] == goal["action_id"]

    reply = home.dispatch("go_home", dock)
    home.response_sent(reply["action_id"])
    assert job.entered.wait(3)
    assert "another card" in call("navigate_to_pose", x=2, y=0, yaw=0)["error"]
    assert "another card" in call("start_mapping", map_name="survey")["error"]
    for card, move in base_cards:
        assert "another card" in card.dispatch("move", move)["error"]
    assert client.cancelled == [] and home.busy()
    job.release.set()
    wait_for(lambda: not home.busy())
    assert "action_id" in call("navigate_to_pose", x=2, y=0, yaw=0)
    assert call("stop_nav") == {"status": "stopped"}


def test_navigation_and_drive_exclude_each_other_until_stopped(vmr_sensor, mcp_http, acp_posts, base_cards, monkeypatch):
    fetch = Mock(return_value=("pcd", XYZ.pack(1, 2, 3)))
    monkeypatch.setattr("rokae.helios.spatial_cloud.fetch_map", fetch)
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    call("tag_place", name="desk")
    for card, move in base_cards:
        reply = card.dispatch("move", move)
        card.response_sent(reply["action_id"])
        assert "another card" in call("navigate_to_tag", tag_name="desk")["error"]
        assert "another card" in call("relocalize", map_name="lab", x=0, y=0, yaw=0)["error"]
        assert "another card" in call("load_map", map_name="lab")["error"]
        assert "another card" in call("start_mapping", map_name="survey")["error"]
        assert call("stop_nav") == {"status": "stopped"}
        assert card.busy()
        card._proc.reply = json.dumps(UNCONFIRMED)
        card._proc.done.set()
        wait_for(lambda: not card.busy())
        assert "unconfirmed" in call("navigate_to_pose", x=1, y=0, yaw=0)["error"]
        assert "unconfirmed" in call("load_map", map_name="lab")["error"]
        assert "unconfirmed" in call("start_mapping", map_name="survey")["error"]
        assert card.dispatch("stop", {})["stopped"]
    fetch.assert_not_called()
    goal = call("navigate_to_pose", x=2, y=0, yaw=0)
    for action in (None, "pause_nav", "resume_nav"):
        if action:
            assert "status" in call(action)
        assert "Navigation active" in call("start_mapping", map_name="survey")["error"]
        assert not vmr_sensor.control.building
        for card, move in base_cards:
            assert "another card" in card.dispatch("move", move)["error"]
            assert card.dispatch("stop_move", {}) == {"state": "idle", "stopped": False}
    assert call("stop_nav") == {"status": "stopped"}
    assert acp_posts.get(timeout=4)[1]["action_id"] == goal["action_id"]
    for card, move in base_cards:
        reply = card.dispatch("move", move)
        card.response_sent(reply["action_id"])
        card._proc.done.set()
        wait_for(lambda: not card.busy())


@pytest.mark.parametrize("action, name, expected", [("load_map", "lab", "loaded"),
                                                    ("start_mapping", "survey", "mapping")])
def test_map_frame_change_reserves_base_until_worker_reply(vmr_sensor, mcp_http, base_cards, monkeypatch,
                                                           action, name, expected):
    sdk = vmr_sensor._sdk
    with (sdk / "map_manager.py").open("a") as manager:
        manager.write("""
import time
from pathlib import Path
root = Path(__file__).parent
def block(fn):
    def wrapped(value):
        (root / "changing").touch()
        deadline = time.monotonic() + 6
        while not (root / "continue").exists() and time.monotonic() < deadline:
            time.sleep(.01)
        return fn(value)
    return wrapped
start_mapping = block(start_mapping)
async_change_map = block(async_change_map)
""")
    monkeypatch.setattr("rokae.helios.spatial_cloud.fetch_map", lambda *_: ("pcd", XYZ.pack(1, 2, 3)))
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    with ThreadPoolExecutor(max_workers=1) as pool:
        task = pool.submit(call, action, map_name=name)
        try:
            wait_for((sdk / "changing").exists)
            assert call("info", tool_name=vmr_sensor.PREFIX)["busy"] is True
            for card, move in base_cards:
                assert "another card" in card.dispatch("move", move)["error"]
                assert not card.busy()
        finally:
            (sdk / "continue").touch()
        assert task.result(timeout=4)["status"] == expected
    assert vmr_sensor.base_blocker() is None
    assert call("info", tool_name=vmr_sensor.PREFIX)["busy"] is False
    if action == "start_mapping":
        assert call("stop_mapping")["status"] == "stopped"
    for card, move in base_cards:
        reply = card.dispatch("move", move)
        card.response_sent(reply["action_id"])
        card._proc.done.set()
        wait_for(lambda: not card.busy())


@pytest.mark.parametrize("include_home", [False, True])
def test_concurrent_base_requests_accept_only_one(
        vmr_sensor, mcp_http, acp_posts, base_cards, monkeypatch, request, include_home):
    if include_home:
        home, _, job = request.getfixturevalue("linked_home")
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    ready = threading.Barrier(4 if include_home else 3, timeout=4)
    command = vmr_sensor.command

    def submit(action, **kwargs):
        if action == "navigate":
            ready.wait()
        return command(action, **kwargs)

    def move(card, args):
        ready.wait()
        return card.dispatch("move", args)

    def go_home():
        ready.wait()
        try:
            return home.dispatch("go_home", {"name": "main", "confirm_move": True})
        except RuntimeError as exc:
            return {"error": str(exc)}

    monkeypatch.setattr(vmr_sensor, "command", submit)
    with ThreadPoolExecutor(max_workers=3) as pool:
        moves = [pool.submit(move, *pair) for pair in base_cards]
        if include_home:
            moves.append(pool.submit(go_home))
        goal = call("navigate_to_pose", x=2, y=0, yaw=0)
        results = [task.result(timeout=3) for task in moves]
    if include_home and "action_id" in results[-1]:
        home.response_sent(results[-1]["action_id"])
        job.release.set()
        wait_for(lambda: not home.busy())
    for (card, _), result in zip(base_cards, results):
        if "action_id" in result:
            card.response_sent(result["action_id"])
            card._proc.done.set()
            wait_for(lambda: not card.busy())
    if "action_id" in goal:
        assert call("stop_nav") == {"status": "stopped"}
        assert acp_posts.get(timeout=4)[1]["action_id"] == goal["action_id"]
    assert sum("action_id" in r for r in [goal, *results]) == 1
    assert sum("another card" in r.get("error", "") for r in [goal, *results]) == len(results)


def test_submission_and_stop_timeout_keep_base_reserved(vmr_sensor, monkeypatch, base_cards, linked_home):
    reader, vmr_sensor._stop_writer = os.pipe()
    proc = vmr_sensor._process = Mock()
    proc.poll.return_value = None
    vmr_sensor._completion = Mock()
    future = Mock()
    future.result.side_effect = FutureTimeout()
    monkeypatch.setattr("rokae.helios.spatial_map.Future", lambda: future)
    try:
        with pytest.raises(RuntimeError, match="timed out"):
            vmr_sensor.command("navigate")
        assert [json.loads(c.args[0])["action"] for c in proc.stdin.write.call_args_list] == ["navigate", "stop_nav"]
        assert not vmr_sensor._pending and vmr_sensor._navigation_uncertain
        for card, move in base_cards:
            assert "outcome unknown" in card.dispatch("move", move)["error"]
        home, client, _ = linked_home
        with pytest.raises(RuntimeError, match="outcome unknown"):
            home.dispatch("dock_here", {"name": "main", "confirm_move": True})
        assert client.charged is None
    finally:
        os.close(reader)


@pytest.mark.parametrize("submission", ["raise ConnectionError('RPC disconnected')", "return None",
                                         "return NS(future=asyncio.get_running_loop().create_future())"])
def test_lost_submission_reply_never_reports_stopped(vmr_sensor, mcp_http, acp_posts, base_cards, submission):
    with (vmr_sensor._sdk / "nav.py").open("a") as file:
        file.write(f"\ndef async_NavigateTo(params): {submission}\n")
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    error = call("navigate_to_pose", x=1, y=0, yaw=0)["error"]
    assert "outcome unknown" in error
    if "disconnected" in submission:
        assert "RPC disconnected" in error
    assert "original VMR handle unavailable" in call("stop_nav")["error"]
    assert "outcome unknown" in call("navigate_to_pose", x=1, y=0, yaw=0)["error"]
    assert acp_posts.empty()
    for card, move in base_cards:
        assert "outcome unknown" in card.dispatch("move", move)["error"]
    assert call("stop_nav", confirm_inactive=True)["confirmed_by"] == "operator"
    assert not vmr_sensor.base_blocker()


def test_resume_without_result_channel_retries_cancel_and_keeps_base(vmr_sensor, mcp_http, acp_posts, base_cards):
    marker = vmr_sensor._sdk / "cancel-attempt"
    with (vmr_sensor._sdk / "nav.py").open("a") as file:
        file.write(f"""
from pathlib import Path
original = async_NavigateTo
def async_NavigateTo(params):
    global async_NavigateTo
    async_NavigateTo = lambda p: NS(cancel=Path({str(marker)!r}).touch)
    return original(params)
""")
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    goal = call("navigate_to_pose", x=2, y=0, yaw=0)
    assert call("pause_nav") == {"status": "paused"}
    assert "outcome unknown" in call("resume_nav")["error"]
    assert marker.is_file()
    _, result = acp_posts.get(timeout=4)
    assert (result["action_id"], result["status"]) == (goal["action_id"], "error")
    assert result["result"]["outcome_unknown"]
    marker.unlink()
    assert "cancel attempt" in call("stop_nav")["error"] and marker.is_file()
    for card, move in base_cards:
        assert "outcome unknown" in card.dispatch("move", move)["error"]


def test_card_stop_releases_only_control_when_cancel_fails(vmr_sensor, mcp_http, acp_posts):
    nav = vmr_sensor._sdk / "nav.py"
    nav.write_text(nav.read_text().replace(" def cancel():", " def cancel():\n  raise ConnectionError('lost')"))
    call, _ = mcp_http
    call("start", tool_name=vmr_sensor.PREFIX)
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    goal = call("navigate_to_pose", x=2, y=0, yaw=0)
    stopped = call("stop")
    assert stopped["state"] == "idle" and stopped["outcome_unknown"] is True
    assert "status" not in stopped and "error" not in stopped
    assert call("info")["state"] == "idle"
    assert call("info", tool_name=vmr_sensor.PREFIX)["state"] == "running"
    _, terminal = acp_posts.get(timeout=3)
    assert terminal["action_id"] == goal["action_id"] and terminal["result"]["outcome_unknown"]
    assert "outcome unknown" in call("stop_nav")["error"]
    assert "outcome unknown" in call("navigate_to_pose", x=1, y=0, yaw=0)["error"]
    assert acp_posts.empty()


def test_disconnect_retries_original_handle_and_blocks_new_motion(vmr_sensor, mcp_http, acp_posts):
    sdk = vmr_sensor._sdk
    with (sdk / "py_client_common.py").open("a") as file:
        file.write("""
from pathlib import Path
def is_client_connected():
    return not Path(__file__).with_name("offline").exists()
""")
    nav = sdk / "nav.py"
    nav.write_text(nav.read_text().replace(" def cancel():", """ def cancel():
  with open(__file__ + ".log", "a") as f:
   print(x, file=f)
  raise ConnectionError("no acknowledgement")"""))
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    first = call("navigate_to_pose", x=2, y=0, yaw=0)
    (sdk / "offline").touch()
    _, reply = acp_posts.get(timeout=4)
    assert reply["action_id"] == first["action_id"] and reply["result"]["outcome_unknown"]
    assert "outcome unknown" in call("stop_nav")["error"]
    attempts = (sdk / "nav.py.log").read_text
    assert len(attempts().splitlines()) == 2
    (sdk / "offline").unlink()
    wait_for(lambda: len(attempts().splitlines()) == 3)
    assert "outcome unknown" in call("navigate_to_pose", x=1, y=0, yaw=0)["error"]
    assert acp_posts.empty()


def test_navigation_requires_exact_tag_in_active_map(vmr_sensor, mcp_http, acp_posts, monkeypatch):
    control, _ = mcp_http
    control("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    for name in ("p1", "p10", "p11"):
        assert control("tag_place", name=name)["status"] == "tagged"
    assert control("navigate_to_tag", tag_name="p1")["target"] == "p1"
    assert control("stop_nav")["status"] == "stopped"
    assert acp_posts.get(timeout=3)[1]["status"] == "cancelled"
    assert control("untag_place", name="p1")["status"] == "deleted"
    commands = Mock(wraps=vmr_sensor.command)
    monkeypatch.setattr(vmr_sensor, "command", commands)
    for tag in ("p1", "p%", "p1_"):
        assert control("navigate_to_tag", tag_name=tag) == {
            "error": f"Tag '{tag}' not found", "available": ["p10", "p11"]}
    assert all(call.args[0] == "pose" for call in commands.call_args_list)


def test_navigation_rejects_non_numeric_inputs_before_submission(vmr_sensor, mcp_http, acp_posts, monkeypatch):
    control, _ = mcp_http
    control("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    assert control("tag_place", name="desk")["status"] == "tagged"
    commands = Mock(wraps=vmr_sensor.command)
    monkeypatch.setattr(vmr_sensor, "command", commands)
    pose = {"x": 1, "y": -0.5, "yaw": 0}
    for key in pose:
        for value in (True, False, "1", None, float("nan")):
            result = control("navigate_to_pose", **{**pose, key: value})
            assert key in result["error"] and "action_id" not in result
    for action, target in (("navigate_to_pose", pose), ("navigate_to_tag", {"tag_name": "desk"})):
        for value in (True, False, "3", None, 0, -1, 10.01, 30, 599, float("inf")):
            result = control(action, **target, stall_timeout=value)
            assert "stall_timeout" in result["error"] and "action_id" not in result
    assert not any(call.args[0] == "navigate" for call in commands.call_args_list)
    assert acp_posts.empty()

    accepted = control("navigate_to_pose", **pose, stall_timeout=2.5)
    assert accepted["target_pose"] == pose
    assert commands.call_args.kwargs["stall_timeout"] == 2.5
    _, completion = acp_posts.get(timeout=4)
    assert (completion["action_id"], completion["status"]) == (accepted["action_id"], "completed")


def test_navigation_requires_complete_pose(vmr_sensor, mcp_http, acp_posts, monkeypatch):
    control, _ = mcp_http
    control("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    commands = Mock(wraps=vmr_sensor.command)
    monkeypatch.setattr(vmr_sensor, "command", commands)
    origin = {"x": 0, "y": 0, "yaw": 0}
    for missing in origin:
        partial = {k: v for k, v in origin.items() if k != missing}
        assert "requires x, y and yaw" in control("navigate_to_pose", **partial)["error"]
    assert "requires x, y and yaw" in control("navigate_to_pose")["error"]
    assert not any(call.args[0] == "navigate" for call in commands.call_args_list)
    assert control("navigate_to_pose", **origin)["target_pose"] == origin
    assert control("stop_nav") == {"status": "stopped"}
    assert acp_posts.get(timeout=4)[1]["status"] == "cancelled"


@pytest.mark.parametrize("window", [5, 10])
def test_navigation_stall_window_cancels_once_on_first_expired_poll(monkeypatch, window):
    clock = Mock(return_value=0)
    monkeypatch.setattr(worker, "time", SimpleNamespace(monotonic=clock))
    nav = worker.Navigation(None, None, Mock(), None)
    nav.started = nav.last_move = 0
    nav.goal = {"id": "stalled", "target": "door", "stall_timeout": window}
    nav.last_pose = {"x": 0, "y": 0, "yaw": 0}
    nav.handle = Mock()
    nav.handle.future.done.return_value = False
    nav.location.fresh.return_value = {"x": .051, "y": 0, "theta": 0}
    clock.return_value = window - 1
    nav.check_progress()
    assert nav.last_move == window - 1
    clock.return_value = nav.last_move + window - .01
    nav.check_progress()
    nav.handle.cancel.assert_not_called()
    clock.return_value = nav.last_move + window
    nav.check_progress()
    nav.check_progress()
    nav.handle.cancel.assert_called_once_with()
    assert nav.reason == "stall_timeout"


@pytest.mark.parametrize("paused", [False, True], ids=["moving", "paused"])
def test_navigation_total_timeout(monkeypatch, paused):
    clock = Mock(return_value=0)
    monkeypatch.setattr(worker.time, "monotonic", clock)
    nav = worker.Navigation(None, None, Mock(), None)
    nav.started = nav.last_move = 0
    nav.goal = {"id": "long-route", "target": "check1", "stall_timeout": worker.Navigation.DEFAULT_STALL_S}
    nav.complete = Mock()
    nav.paused = paused
    handle = Mock()
    handle.future.done.return_value = False
    nav.handle = None if paused else handle
    nav.last_pose = None

    for elapsed in (181, 599, 600):
        clock.return_value = elapsed
        nav.location.fresh.return_value = {"x": elapsed * .05, "y": 0, "theta": 0}
        nav.check_progress()
        if elapsed < 600:
            handle.cancel.assert_not_called()
            nav.complete.assert_not_called()

    if not paused:
        handle.cancel.assert_called_once_with()
        handle.future.result.return_value = SimpleNamespace(err_code=12, err_message="cancelled")
        nav.finished(handle.future)
    nav.complete.assert_called_once_with("error", error="timeout_600s")


def test_resume_does_not_restart_motion_if_speed_setup_crosses_deadline(monkeypatch):
    clock = Mock(return_value=599)
    monkeypatch.setattr(worker, "time", SimpleNamespace(monotonic=clock))
    sdk, manager, location = Mock(), Mock(), Mock()
    manager.get_current_map_name.return_value = "lab"
    location.fresh.return_value = {"x": 0, "y": 0, "theta": 0}

    def set_speed(factor):
        clock.return_value = 600
        return True

    sdk.ctrl_speed_factor.side_effect = set_speed
    stream = io.StringIO()
    nav = worker.Navigation(sdk, manager, location, stream)
    nav.started, nav.paused = 0, True
    nav.goal = {"id": "paused", "target": "door", "map_name": "lab",
                "x": 1, "y": 2, "yaw": 0, "speed_factor": .2}
    with pytest.raises(ValueError, match="timeout_600s"):
        asyncio.run(nav.command("resume_nav", {}))
    sdk.async_NavigateTo.assert_not_called()
    nav.check_progress()
    result = json.loads(stream.getvalue())["navigation_finished"]
    assert (result["action_id"], result["state"], result["error"]) == ("paused", "error", "timeout_600s")
    assert nav.goal is None


@pytest.mark.parametrize("stall_timeout", [.1, 10], ids=["stall", "operator-stop"])
def test_missing_cancel_result_settles_without_starting_another_goal(vmr_sensor, mcp_http, acp_posts, stall_timeout):
    sdk_nav = vmr_sensor._sdk / "nav.py"
    sdk_nav.write_text(sdk_nav.read_text().replace(" def cancel():", " def cancel():\n  if x==5: return"))
    call, _ = mcp_http
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    first = call("navigate_to_pose", x=5, y=0, yaw=0, stall_timeout=stall_timeout)
    if stall_timeout == 10:
        assert "outcome unknown" in call("stop_nav")["error"]
    _, completion = acp_posts.get(timeout=15)
    assert (completion["action_id"], completion["status"]) == (first["action_id"], "error")
    assert completion["result"]["outcome_unknown"] is True
    assert "outcome unknown" in call("navigate_to_pose", x=1, y=0, yaw=0)["error"]
    assert "outcome unknown" in call("stop_nav")["error"]
    stopped = call("stop")
    assert stopped["state"] == "idle" and stopped["outcome_unknown"]
    assert "outcome unknown" in stopped["warning"]
    assert "cancel attempt" in call("stop_nav")["error"]
    assert call("info")["state"] == "idle"
    assert "controlled_spatial" not in vmr_sensor._users
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    assert "outcome unknown" in call("navigate_to_pose", x=1, y=0, yaw=0)["error"]
    assert acp_posts.empty()

    assert call("stop_nav", confirm_inactive=True) == {"status": "stopped", "confirmed_by": "operator"}
    call("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    second = call("navigate_to_pose", x=1, y=0, yaw=0)
    _, completion = acp_posts.get(timeout=4)
    assert (completion["action_id"], completion["status"]) == (second["action_id"], "completed")


def test_navigation_speed_factor(vmr_sensor, acp_posts, mcp_http):
    control, _ = mcp_http
    log = vmr_sensor._sdk / "speed.log"
    with (vmr_sensor._sdk / "nav.py").open("a") as sdk:
        sdk.write(f"""
navigate = async_NavigateTo
def ctrl_speed_factor(factor):
    with open({str(log)!r}, "a") as f:
        print(factor, file=f)
    return factor != 0.15

def async_NavigateTo(params):
    with open({str(log)!r}, "a") as f:
        print("navigate", file=f)
    return navigate(params)
""")
    control("start")
    wait_for(lambda: vmr_sensor.payload()["state"] == "online")
    control("tag_place", name="station")
    for invalid in (-0.1, 0, .049, 0.201, 1.0, 1.1, True, "0.2", None):
        assert "speed_factor" in control("navigate_to_tag", tag_name="station", speed_factor=invalid)["error"]
    assert not log.exists()
    assert "speed_factor" in control("navigate_to_pose", x=1, y=0, yaw=0, speed_factor=0.15)["error"]
    assert log.read_text().splitlines() == ["0.15"]
    assert acp_posts.empty()

    first = control("navigate_to_tag", tag_name="station", speed_factor=0.2)
    assert first["speed_factor"] == 0.2
    assert control("pause_nav") == {"status": "paused"}
    assert control("resume_nav") == {"status": "resumed"}
    control("stop_nav")
    assert acp_posts.get(timeout=4)[1]["action_id"] == first["action_id"]
    second = control("navigate_to_pose", x=1, y=0, yaw=0)
    assert second["speed_factor"] == 0.1
    assert acp_posts.get(timeout=4)[1]["status"] == "completed"
    for factor in (0.05, 0.2):
        goal = control("navigate_to_pose", x=1, y=0, yaw=0, speed_factor=factor)
        assert goal["speed_factor"] == factor
        assert acp_posts.get(timeout=4)[1]["action_id"] == goal["action_id"]
    assert log.read_text().splitlines() == [
        "0.15", "0.2", "navigate", "0.2", "navigate", "0.1", "navigate", "0.05", "navigate", "0.2", "navigate",
    ]


def test_helios_navigation_workflow(vmr_sensor, acp_posts, mcp_http):
    sensor = vmr_sensor
    control, _ = mcp_http
    def outcome(accepted, expected):
        path, body = acp_posts.get(timeout=4)
        assert path == "/api/acp/complete"
        assert (body["tool"], body["action_id"], body["status"]) == ("controlled_spatial", accepted["action_id"], expected)
        return body["result"]
    assert control("start") == {"state": "ready"}
    wait_for(lambda: sensor.payload()["state"] == "online")
    assert control("tag_place", name="station")["pose"] == {"x": 0, "y": 0, "yaw": 0}
    for args in ({"speed": .5}, {"mode": 1}):
        assert "error" in control("navigate_to_tag", tag_name="station", **args)
    first = control("navigate_to_tag", tag_name="station", mode=0)
    assert first["target"] == "station"
    assert control("info", tool_name=sensor.PREFIX)["busy"] is True
    assert control("pause_nav") == {"status": "paused"}
    assert acp_posts.empty()
    assert control("info", tool_name=sensor.PREFIX)["busy"] is True
    assert control("resume_nav") == {"status": "resumed"}
    assert control("stop_nav") == {"status": "stopped"}
    outcome(first, "cancelled")
    assert control("info", tool_name=sensor.PREFIX)["busy"] is False
    second = control("navigate_to_pose", x=1, y=0, yaw=0)
    assert second["target_pose"] == {"x": 1, "y": 0, "yaw": 0}
    assert outcome(second, "completed")["pose"]["x"] == 0
    failed = control("navigate_to_pose", x=3, y=0, yaw=0)
    assert outcome(failed, "error")["error"] == "no route"
    stuck = control("navigate_to_pose", x=2, y=0, yaw=0, stall_timeout=.1)
    assert "stall_timeout" in outcome(stuck, "error")["error"]
    old = control("navigate_to_pose", x=2, y=0, yaw=0)
    new = control("navigate_to_pose", x=1, y=0, yaw=0)
    outcome(old, "cancelled")
    outcome(new, "completed")
    live = control("navigate_to_pose", x=2, y=0, yaw=0)
    sensor._process.kill()
    sensor._process.wait(timeout=3)
    sensor._tick()
    outcome(live, "error")
    assert "original VMR handle unavailable" in control("stop_nav")["error"]
    control("start")
    wait_for(lambda: sensor.payload()["state"] == "online")
    assert "original VMR handle unavailable" in control("stop_nav")["error"]
    assert "outcome unknown" in control("navigate_to_pose", x=1, y=0, yaw=0)["error"]
    assert acp_posts.empty()


def test_spatial_cards_share_mapping_session_and_tags(vmr_sensor, monkeypatch):
    helios = DriverBundle([vmr_sensor])
    mock_cloud = struct.pack("<fff", 1, 2, 3)
    monkeypatch.setattr("rokae.helios.spatial_cloud.fetch_map", lambda *_: ("pcd", mock_cloud))
    workflow = [
        ("controlled_spatial", {"action": "start_mapping", "map_name": "lab1"}, "status", "mapping"),
        ("controlled_spatial", {"action": "tag_place", "name": "desk"}, "status", "tagged"),
        ("controlled_spatial", {"action": "list_tags"}, "map", "lab1"),
        ("controlled_spatial", {"action": "stop_mapping"}, "status", "stopped"),
        ("controlled_spatial", {"action": "load_map", "map_name": "lab1"}, "status", "loaded"),
        ("controlled_spatial_map", {"action": "list_maps"}, "map_count", None),
        ("controlled_spatial", {"action": "untag_place", "name": "desk"}, "status", "deleted"),
    ]
    for tool, arguments, key, expected in workflow:
        result = helios.dispatch(tool, arguments)
        if expected is None:
            assert result[key] >= 1 and any(m["name"] == "lab1" for m in result["maps"])
        else:
            assert result[key] == expected, result
        if arguments["action"] == "start_mapping":
            wait_for(lambda: vmr_sensor.command("pose")["pose"])
