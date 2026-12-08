import asyncio
from contextlib import asynccontextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import socket
import ssl
import subprocess
from threading import Event, Thread
from urllib.request import Request, urlopen

import aiohttp
import pytest

from common.vendor_runtime import DriverBundle, make_handler, marked_strings
from rokae.helios.arm_teach import ArmTeach, core_tls_context, notify_core
from rokae.helios.teach_inex import ESTOP, JOINT, PLAN, SYSTEM, TeachSession


class Robot:
    def __init__(self):
        self.angles = {"left": [1.0] * 7, "right": [9.0] * 7}
        self.calls = []
        self.powered = 3
        self.owner = True
        self.drag = False
        self.running = False
        self.finish = Event()
        self.started = Event()
        self.released = Event()
        self.limits = 90
        self.track = {}
        self.reject_start = False

    @asynccontextmanager
    async def connect(self, url, side):
        sock = Wire(self)
        session = TeachSession(sock, side)
        await session.wait_for({JOINT, SYSTEM, PLAN, ESTOP})
        yield session


class Wire:
    def __init__(self, robot):
        self.robot = robot
        self.pending = []

    async def send_json(self, message):
        robot = self.robot
        method, params = message["method"], message["params"]
        robot.calls.append((method, params))
        result = {"status": 0}
        if method == "session/acquire":
            result = {"mine": robot.owner}
        elif method == "robot/get_soft_limits":
            result.update(n=7, q_min_deg=[-robot.limits] * 7, q_max_deg=[robot.limits] * 7)
        elif method == "robot/plan_limits":
            result["max_waypoints"] = 20
        elif method == "robot/set_motion_profile":
            robot.drag = params["profile"] == 5
        elif method == "robot/load_joint_waypoints":
            robot.track = params
        elif method == "robot/start_joint_waypoint_path":
            if robot.reject_start:
                result.update(status=1, reject_reason=12)
            else:
                robot.running = True
                robot.started.set()
        elif method == "robot/halt":
            robot.running = False
        elif method == "session/release":
            robot.released.set()
        self.pending.append({"id": message["id"], "result": result})

    async def receive_json(self, timeout=None):
        if not self.pending:
            await asyncio.sleep(0.001)
            r = self.robot
            if r.running and r.finish.is_set():
                r.running = False
                side = "left" if r.track["part"] == 1 else "right"
                r.angles[side] = r.track["waypoints"][-1]["joints"]
            plan = {"plan_mode": 3 if r.running else 0, "planner_state": int(r.running), "waypoint_idx": 0}
            states = {
                JOINT: {"pos": {"left_arm": list(map(math.radians, r.angles["left"])),
                                "right_arm": list(map(math.radians, r.angles["right"])), "head": [0]*2, "waist": [0]*4}},
                SYSTEM: {"state": 2 if r.running else 1, "powered_mask": r.powered},
                ESTOP: {"estop_active": 0},
                PLAN: {"global_active": int(r.running), "left_arm": plan, "right_arm": plan},
            }
            self.pending.extend({"method": name, "params": data} for name, data in states.items())
        return self.pending.pop(0)


@pytest.fixture
def rig(tmp_path):
    robot = Robot()
    completed, results = Event(), []
    async def callback(result):
        results.append(result)
        completed.set()
    def card():
        return ArmTeach({"state_url": "ws://localhost/ws"}, store_path=tmp_path / "teach.db",
                        connect=robot.connect, completion=callback)
    plugin = card()
    bundle = DriverBundle([plugin])
    def call(action, side="left", **fields):
        result = bundle.dispatch("point2point_teach", dict(action=action, side=side, **fields))
        for marked in marked_strings(result):
            bundle.action_response_sent(marked)
        return result
    yield robot, plugin, call, card, completed, results
    plugin.stop()


def test_schema_and_library(rig):
    robot, plugin, call, card, _, _ = rig
    schema = plugin.get_tool()["inputSchema"]
    assert schema["x-completion"]["actions"] == ["play"]
    assert schema["properties"]["blend_deg"]["default"] == 0
    assert "begin_drag" in schema["x-action-params"]
    call("record_point", name="A")
    call("record_point", side="right", name="A")
    robot.angles["left"] = [12.0] * 7
    call("record_point", name="B")
    call("save_sequence", name="show", point_names='["B","A","B"]')
    with pytest.raises(ValueError):
        call("save_sequence", name="show", point_names='["A","missing"]')
    assert card().store.list("left")["sequences"] == {"show": ["B","A","B"]}
    assert call("preview", side="right", name="A")["points"][0]["joints_deg"] == pytest.approx([9]*7)
    assert call("preview", name="show", kind="sequence")["points"][1]["delta_deg"] == pytest.approx([-11]*7)
    with pytest.raises(ValueError):
        call("delete", name="A")
    call("delete", name="show", kind="sequence")
    call("delete", name="A")
    assert call("list")["points"] == ["B"]
    assert all(method == "robot/get_soft_limits" for method, _ in robot.calls)


def test_drag_keeps_single_arm_and_can_record(rig):
    robot, _, call, _, _, _ = rig
    assert call("begin_drag", side="right", confirm=True)["state"] == "dragging"
    with pytest.raises(ValueError):
        call("record_point", name="wrong")
    call("record_point", side="right", name="R1")
    assert call("end_drag")["state"] == "drag_ended"
    assert [p for m,p in robot.calls if m == "robot/set_motion_profile"] == [
        {"part": 2, "profile": 5}, {"part": 2, "profile": 1}]


@pytest.mark.parametrize("blend", [0, 2])
def test_sequence_play_and_acp(rig, blend):
    robot, _, call, _, completed, results = rig
    call("record_point", name="A")
    robot.angles["left"] = [24] * 7
    call("record_point", name="B")
    robot.angles["left"] = [0] * 7
    call("save_sequence", name="AB", point_names=["A","B"])
    accepted = call("play", confirm=True, kind="sequence", name="AB", blend_deg=blend)
    assert robot.started.wait(2)
    assert [w["blend_deg"] for w in robot.track["waypoints"]] == [blend,0]
    assert robot.track["part"] == 1 and robot.track["speed_scale"] == 0.05
    for _ in range(200):
        if "waypoint_index" in call("status"):
            break
        completed.wait(0.01)
    robot.finish.set()
    assert completed.wait(2)
    assert results[0]["action_id"] == accepted["action_id"]
    assert results[0]["state"] == "completed" and results[0]["max_error_deg"] == pytest.approx(0)
    assert robot.angles["right"] == [9.0] * 7


def test_stop_active_native_path(rig):
    robot, _, call, _, completed, results = rig
    call("record_point", name="P")
    robot.angles["left"] = [0]*7
    call("play", confirm=True, name="P")
    assert robot.started.wait(2)
    with pytest.raises(RuntimeError):
        call("begin_drag", side="right", confirm=True)
    assert call("stop_motion")["state"] == "cancelled"
    assert not robot.running and completed.wait(2)
    assert ("robot/halt", {"part": 1, "brake_level": 0}) in robot.calls
    assert results[0]["state"] == "cancelled"


@pytest.mark.parametrize("failure", ["power", "owner", "limits", "start"])
def test_declined_motion(rig, failure):
    robot, _, call, _, completed, results = rig
    call("record_point", name="P")
    robot.angles["left"] = [0]*7
    if failure == "power":
        robot.powered = 0
    elif failure == "owner":
        robot.owner = False
    elif failure == "limits":
        robot.limits = 0
    else:
        robot.reject_start = True
    call("play", confirm=True, name="P")
    assert completed.wait(2) and results[0]["state"] == "error"
    assert not robot.started.is_set()
    assert not any("power_on" in m for m,p in robot.calls)
    if failure in ("power","owner","limits"):
        assert not any(m in ("robot/load_joint_waypoints","robot/set_motion_profile","robot/halt") for m,p in robot.calls)


def test_exactly_current_point_finishes_without_starting_path(rig):
    robot, _, call, _, completed, results = rig
    call("record_point", name="here")
    call("play", confirm=True, name="here")
    assert completed.wait(2)
    assert results[0]["already_at_target"] and not robot.started.is_set()
    assert not any(m == "robot/set_motion_profile" for m, _ in robot.calls)


def test_drag_timeout_does_not_fail_the_next_project_start(rig):
    robot, plugin, call, _, _, _ = rig

    def offline(url, side):
        raise TimeoutError("iNex timed out")

    plugin.connect = offline
    failure = call("begin_drag", confirm=True)
    assert failure["state"] == "error" and failure["message"] == "iNex timed out"
    assert call("start") == {"state": "ready"}
    assert call("config") == {"state": "configured"}
    for action in ("end_drag", "stop_motion", "stop"):
        assert call(action)["state"] == "idle"
    assert call("status") == {"state": "idle", "last_operation": failure}
    assert robot.calls == []


def test_start_during_drag_preserves_the_session(rig):
    robot, _, call, _, _, _ = rig
    assert call("begin_drag", side="right", confirm=True)["state"] == "dragging"
    assert call("start") == {"state": "ready"}
    assert call("status")["side"] == "right" and robot.drag
    assert call("end_drag")["state"] == "drag_ended"


@pytest.mark.parametrize("action", ["begin_drag", "play"])
def test_motion_requires_literal_confirmation(rig, action):
    robot, plugin, call, _, completed, _ = rig
    for arguments in ({}, {"confirm": False}, {"confirm": None}, {"confirm": "true"}, {"confirm": 1}):
        with pytest.raises(ValueError, match="confirm"):
            call(action, name="P", **arguments)
    assert robot.calls == [] and plugin.thread is None and not completed.is_set()


def test_canvas_confirmation_contract(rig):
    _, plugin, _, _, _, _ = rig
    schema = plugin.get_tool()["inputSchema"]
    confirm = schema["properties"]["confirm"]
    assert confirm["type"] == "boolean" and confirm["default"] is False
    for action, fields in schema["x-action-params"].items():
        needs_confirmation = action in ("begin_drag", "play")
        assert ("confirm" in fields["params"]) == needs_confirmation
        assert ("confirm" in fields["required"]) == needs_confirmation


@pytest.mark.parametrize("host", ["127.0.0.1", "custom-core.test"])
def test_play_posts_acp_to_pinned_cn_only_core(rig, tmp_path, monkeypatch, host):
    _, plugin, call, _, _, _ = rig
    cert, key = tmp_path / "core.pem", tmp_path / "key.pem"
    subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1",
                    "-subj", "/CN=phanthy-motus", "-keyout", str(key), "-out", str(cert)],
                   check=True, capture_output=True)
    assert "Subject Alternative Name" not in subprocess.check_output(
        ["openssl", "x509", "-in", str(cert), "-noout", "-text"], text=True)
    received = Event()
    posts = []

    class Core(BaseHTTPRequestHandler):
        def do_POST(self):
            payload = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            posts.append((self.path, payload))
            self.send_response(200)
            self.end_headers()
            received.set()

    with ThreadingHTTPServer(("127.0.0.1", 0), Core) as server:
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.load_cert_chain(cert, key)
        server.socket = tls.wrap_socket(server.socket, server_side=True)
        worker = Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            # Resolve the deployment alias locally while preserving it for the TLS handshake.
            original_getaddrinfo = socket.getaddrinfo

            def resolve(name, *args, **kwargs):
                return original_getaddrinfo("127.0.0.1" if name == "custom-core.test" else name,
                                            *args, **kwargs)

            monkeypatch.setattr(socket, "getaddrinfo", resolve)
            monkeypatch.setattr(aiohttp.connector, "DefaultResolver", aiohttp.ThreadedResolver)
            endpoint = f"https://{host}:{server.server_port}"
            monkeypatch.setenv("AGENT_CORE_URL", endpoint)
            monkeypatch.setenv("AGENT_CORE_CA_CERT", str(cert))
            plugin.completion = None
            call("record_point", name="here")
            accepted = call("play", name="here", confirm=True)
            assert received.wait(4), "Core did not receive the playback completion"

            untrusted = tmp_path / "unrelated.pem"
            subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1",
                            "-subj", "/CN=phanthy-motus", "-keyout", str(tmp_path / "unrelated.key"),
                            "-out", str(untrusted)], check=True, capture_output=True)
            monkeypatch.setenv("AGENT_CORE_CA_CERT", str(untrusted))
            pinned = core_tls_context(endpoint)
            assert not pinned.check_hostname and pinned.verify_mode == ssl.CERT_REQUIRED
            with pytest.raises(aiohttp.ClientConnectorCertificateError):
                asyncio.run(notify_core({"action_id": "untrusted", "state": "completed"}, endpoint, pinned))
        finally:
            server.shutdown()
            worker.join()
    (path, payload), = posts
    assert path == "/api/acp/complete"
    assert payload["action_id"] == accepted["action_id"]
    assert payload["tool"] == "point2point_teach" and payload["status"] == "completed"


@pytest.mark.parametrize("owner, expected", [(True, "completed"), (False, "error")])
def test_acp_waits_for_mcp_reply_on_immediate_play(rig, monkeypatch, owner, expected):
    robot, plugin, call, _, completed, results = rig
    call("record_point", name="here")
    robot.owner = owner
    bundle = DriverBundle([plugin])
    worker_finished = Event()
    original_run = plugin.run

    def observe_worker(*args):
        try:
            original_run(*args)
        finally:
            worker_finished.set()

    monkeypatch.setattr(plugin, "run", observe_worker)
    before_write = []

    class DelayedReply(make_handler(lambda: bundle, "helios", "helios")):
        def send_json(self, status, payload):
            assert worker_finished.wait(3)
            # A status poll can echo the same ID while its dispatch reply is still pending.
            assert not marked_strings(bundle.dispatch("point2point_teach", {"action": "status"}))
            before_write.append(completed.is_set())
            super().send_json(status, payload)

    with ThreadingHTTPServer(("127.0.0.1", 0), DelayedReply) as server:
        worker = Thread(target=server.handle_request)
        worker.start()
        request = Request(f"http://127.0.0.1:{server.server_port}/mcp", data=json.dumps({
            "jsonrpc": "2.0", "id": 1, "method": "tools/call",
            "params": {"name": "point2point_teach", "arguments": {
                "action": "play", "side": "left", "name": "here", "confirm": True}},
        }).encode(), headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=5) as reply:
            accepted = json.loads(json.load(reply)["result"]["content"][0]["text"])
        worker.join()
        assert before_write == [False]
        assert completed.wait(2)
        result, = results
        assert result["state"] == expected and result["action_id"] == accepted["action_id"]
