"""Comprehensive tests for the decoupled S4 RUA `robot` module and its 18 actions."""

from __future__ import annotations

import asyncio
from collections import deque
from contextlib import nullcontext
import io
import json
import math
from pathlib import Path
import socket
import time
from types import SimpleNamespace
from typing import Any, Dict, List
from unittest.mock import AsyncMock, Mock
import zipfile
import zlib

import aiohttp
from aiohttp import web
from fastapi.testclient import TestClient
import httpx
import numpy as np
from PIL import Image
import pytest
import uvicorn

from limx.tron2.rua.core import MotionTrace, ToolError as CoreToolError, TOOL_KIND_LABELS as CORE_LABELS
from limx.tron2.rua.core import active_trace, create_shell
from limx.tron2.rua.modules.robot import Robot, controller as ctrl_mod, rotation
from limx.tron2.rua.modules.robot.actions import (
    TOOL_KIND_LABELS,
    ToolError,
    create_actions,
)
from limx.tron2.rua.modules.robot.actions.algorithms import (
    camera_geometry,
    rgbd_scene as rgbd,
    station as station_mod,
    upright,
)
from limx.tron2.rua.modules.robot.actions.algorithms.orientation import build_semantic_orientation
from limx.tron2.rua.modules.robot.actions.algorithms.preview_ik import _Chain, park_transition, preview
from limx.tron2.rua.modules.robot.actions.algorithms.tabletop import Bench
from limx.tron2.rua.modules.robot.actions.library import (
    _common,
    annotate_image_grid,
    control_left_gripper,
    control_right_gripper,
    move_arm_above_pixel,
    pick_top_down,
    pixel_to_3d,
    place_top_down,
    rehearse_move,
    tabletop_tools,
    zoom_camera_roi,
)
from limx.tron2.rua.modules.robot.actions.registry import _validate_against_schema
from limx.tron2.rua.modules.robot.cameras import (
    WS_FRAME_HEADER,
    decode_ws_camera_frame,
    encode_ws_camera_frame,
    parse_jpeg_dimensions,
)
from limx.tron2.rua.modules.robot.config import AppConfig
from limx.tron2.rua.modules.robot.constants import (
    DEFAULT_LEFT_ARM_DEG,
    DEFAULT_RIGHT_ARM_DEG,
    gripper_mm_to_raw,
)
from limx.tron2.rua.modules.robot.routes import _parse_fps_param
from limx.tron2.rua.modules.robot.transport import (
    RobotControlError,
    Tron2Transport,
    moveh_uses_yaw_first,
    validate_movep_pose,
)


# ── Synthetic test helpers ────────────────────────────────────────────────────

TEST_ROBOT_SERIAL = "DACH_TRON2A_TEST01"
TEST_CAMERA_SERIAL = "TEST_CAM_SERIAL_01"

# Synthetic orthonormal head camera extrinsics (pitched down 50 deg in base_Link).
_PITCH = math.radians(50.0)
TEST_HEAD_R = np.array([
    [0.0, -math.sin(_PITCH), math.cos(_PITCH)],
    [-1.0, 0.0, 0.0],
    [0.0, -math.cos(_PITCH), -math.sin(_PITCH)],
])
TEST_HEAD_T = np.array([170.0, 0.0, 360.0])


def _make_station_dict(
    *,
    robot_serial: str = TEST_ROBOT_SERIAL,
    camera_serial: str = TEST_CAMERA_SERIAL,
    head_pose_deg: tuple[float, float] = (-50.0, 0.0),
    head_pose_tol_deg: float = 0.25,
) -> Dict[str, Any]:
    return {
        "robot_serial": robot_serial,
        "camera_serial": camera_serial,
        "head_pose_deg": list(head_pose_deg),
        "head_pose_tol_deg": head_pose_tol_deg,
        "head_r": TEST_HEAD_R.tolist(),
        "head_t": TEST_HEAD_T.tolist(),
    }


def _make_station_config(**kwargs) -> station_mod.StationConfig:
    return station_mod.parse_station_config(_make_station_dict(**kwargs))


def _write_station(directory: Path, **kwargs) -> Path:
    path = directory / "station.json"
    path.write_text(json.dumps(_make_station_dict(**kwargs)), encoding="utf-8")
    return path


def _make_test_jpeg(color: tuple[int, int, int] = (40, 120, 220), size: tuple[int, int] = (64, 48)) -> bytes:
    img = Image.new("RGB", size, color=color)
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=85)
    return buf.getvalue()


class MockTron2Server:
    """In-process mock LimX TRON2 (WS + HTTP 8888 + camera HTTP 59001)."""

    def __init__(self) -> None:
        self.accid = TEST_ROBOT_SERIAL
        self.sw_version = "robot-tron2-r-2.7.16.20261030202447"
        self.vr_follow_head = False
        self.working_mode = "developer_mode"
        self.q: List[float] = [0.0] * 14 + [math.radians(20.0), 0.0]
        self.poses: Dict[str, List[float]] = {
            "left": [0.45, 0.25, -0.25, 1.0, 0.0, 0.0, 0.0],
            "right": [0.45, -0.25, -0.25, 1.0, 0.0, 0.0, 0.0],
        }
        self.grippers: Dict[str, float] = {"left": 50.0, "right": 50.0}
        self.dq: List[float] = [0.0] * 16
        self.contact_stop_left_raw: float | None = None
        self.received_commands: List[Dict[str, Any]] = []
        self._jpeg = _make_test_jpeg()
        self._runners: List[web.AppRunner] = []
        self.ws_port = 0
        self.head_port = 0
        self.cam_port = 0

    async def start(self) -> None:
        ws_app = web.Application()
        ws_app.router.add_get("/", self._ws_handler)
        ws_runner = web.AppRunner(ws_app)
        await ws_runner.setup()
        ws_site = web.TCPSite(ws_runner, "127.0.0.1", 0)
        await ws_site.start()
        self.ws_port = ws_site._server.sockets[0].getsockname()[1]
        self._runners.append(ws_runner)

        head_app = web.Application()
        head_app.router.add_get("/get_robot_info", self._head_info_handler)
        head_runner = web.AppRunner(head_app)
        await head_runner.setup()
        head_site = web.TCPSite(head_runner, "127.0.0.1", 0)
        await head_site.start()
        self.head_port = head_site._server.sockets[0].getsockname()[1]
        self._runners.append(head_runner)

        cam_app = web.Application()
        cam_app.router.add_get("/snapshot", self._cam_snapshot_handler)
        cam_app.router.add_get("/stream", self._cam_stream_handler)
        cam_runner = web.AppRunner(cam_app)
        await cam_runner.setup()
        cam_site = web.TCPSite(cam_runner, "127.0.0.1", 0)
        await cam_site.start()
        self.cam_port = cam_site._server.sockets[0].getsockname()[1]
        self._runners.append(cam_runner)

    async def stop(self) -> None:
        for runner in self._runners:
            await runner.cleanup()
        self._runners.clear()

    def build_config(self) -> AppConfig:
        return AppConfig(
            host="127.0.0.1",
            port=0,
            robot_ws_url=f"ws://127.0.0.1:{self.ws_port}",
            head_http_port=self.head_port,
            camera_http_port=self.cam_port,
            poll_interval_s=0.1,
            pose_poll_interval_s=0.2,
            response_timeout_s=3.0,
            stale_after_s=5.0,
            tron4_bridge_enabled=False,
        )

    async def _head_info_handler(self, _request: web.Request) -> web.Response:
        return web.json_response(
            {
                "working_mode": self.working_mode,
                "working_mode_valid": True,
                "enable_vr_follow_head": self.vr_follow_head,
                "enable_vr_follow_head_valid": True,
            }
        )

    async def _cam_snapshot_handler(self, _request: web.Request) -> web.Response:
        return web.Response(body=self._jpeg, content_type="image/jpeg")

    async def _cam_stream_handler(self, request: web.Request) -> web.StreamResponse:
        resp = web.StreamResponse(
            status=200,
            headers={"Content-Type": "multipart/x-mixed-replace; boundary=boundarydonotcross"},
        )
        await resp.prepare(request)
        try:
            for _ in range(3):
                part = (
                    b"--boundarydonotcross\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(self._jpeg)}\r\n\r\n".encode("ascii")
                    + self._jpeg
                    + b"\r\n"
                )
                await resp.write(part)
                await asyncio.sleep(0.05)
        except Exception:
            pass
        return resp

    async def _ws_handler(self, request: web.Request) -> web.WebSocketResponse:
        ws = web.WebSocketResponse()
        await ws.prepare(request)

        async def _send_info() -> None:
            await ws.send_json(
                {
                    "title": "notify_robot_info",
                    "accid": self.accid,
                    "timestamp": int(time.time() * 1000),
                    "data": {
                        "accid": self.accid,
                        "battery": "98",
                        "bms_current": "0",
                        "bms_current_valid": True,
                        "bms_charging_cycle": 12,
                        "motor": "OK",
                        "imu": "OK",
                        "camera": "OK",
                        "sw_version": self.sw_version,
                        "working_mode": self.working_mode,
                        "working_mode_valid": True,
                        "collision_enable": True,
                        "collision_enable_valid": True,
                        "compliant_enable": False,
                        "compliant_enable_valid": True,
                    },
                }
            )

        await _send_info()

        async def _heartbeat() -> None:
            try:
                while not ws.closed:
                    await asyncio.sleep(1.0)
                    if not ws.closed:
                        await _send_info()
            except Exception:
                pass

        hb_task = asyncio.create_task(_heartbeat())
        try:
            async for msg in ws:
                if msg.type != aiohttp.WSMsgType.TEXT:
                    continue
                body = json.loads(msg.data)
                title = body.get("title")
                guid = body.get("guid")
                data = body.get("data") or {}
                now_ms = int(time.time() * 1000)

                if title == "request_get_joint_state":
                    await ws.send_json(
                        {
                            "title": "response_get_joint_state",
                            "accid": self.accid,
                            "guid": guid,
                            "data": {
                                "result": "success",
                                "timestamp": time.monotonic(),
                                "names": [],
                                "q": list(self.q),
                                "dq": list(self.dq),
                                "tau": [0.0] * 16,
                            },
                        }
                    )
                elif title == "request_get_move_pose":
                    await ws.send_json(
                        {
                            "title": "response_get_move_pose",
                            "accid": self.accid,
                            "guid": guid,
                            "data": {
                                "result": "success",
                                "timestamp": time.monotonic(),
                                "left_position": self.poses["left"][:3],
                                "left_quat": self.poses["left"][3:],
                                "right_position": self.poses["right"][:3],
                                "right_quat": self.poses["right"][3:],
                            },
                        }
                    )
                elif title == "request_get_limx_2fclaw_state":
                    await ws.send_json(
                        {
                            "title": "response_get_limx_2fclaw_state",
                            "accid": self.accid,
                            "guid": guid,
                            "data": {
                                "result": "success",
                                "timestamp": now_ms,
                                "left_opening": self.grippers["left"],
                                "left_speed": 0,
                                "left_force": 0,
                                "right_opening": self.grippers["right"],
                                "right_speed": 0,
                                "right_force": 0,
                            },
                        }
                    )
                elif title == "request_movej":
                    self.received_commands.append(body)
                    self.q[:14] = list(data["joint"])
                    await ws.send_json(
                        {"title": "response_movej", "accid": self.accid, "guid": guid, "data": {"result": "success"}}
                    )
                elif title == "request_moveh":
                    self.received_commands.append(body)
                    wire_j = data["joint"]
                    if moveh_uses_yaw_first(self.sw_version):
                        self.q[14], self.q[15] = wire_j[1], wire_j[0]
                    else:
                        self.q[14], self.q[15] = wire_j[0], wire_j[1]
                    await ws.send_json(
                        {"title": "response_moveh", "accid": self.accid, "guid": guid, "data": {"result": "accepted"}}
                    )
                elif title == "request_movep":
                    self.received_commands.append(body)
                    pos = data["pos"]
                    self.poses["left"] = list(pos[:7])
                    self.poses["right"] = list(pos[7:14])
                    await ws.send_json(
                        {"title": "response_movep", "accid": self.accid, "guid": guid, "data": {"result": "success"}}
                    )
                elif title == "request_set_limx_2fclaw_cmd":
                    self.received_commands.append(body)
                    if "left_opening" in data:
                        target = float(data["left_opening"])
                        if self.contact_stop_left_raw is not None and target < self.contact_stop_left_raw:
                            self.grippers["left"] = self.contact_stop_left_raw
                        else:
                            self.grippers["left"] = target
                    if "right_opening" in data:
                        self.grippers["right"] = float(data["right_opening"])
                    await ws.send_json(
                        {
                            "title": "response_set_limx_2fclaw_cmd",
                            "accid": self.accid,
                            "guid": guid,
                            "data": {"result": "success"},
                        }
                    )
        finally:
            hb_task.cancel()
            await asyncio.gather(hb_task, return_exceptions=True)
        return ws


# ── 1. Config, decoupling, and open-control guarantees ────────────────────────


def test_config_from_env_defaults_and_precedence(monkeypatch) -> None:
    for var in (
        "RUA_HOST",
        "RUA_PORT",
        "TRON2_RUA_HOST",
        "TRON2_RUA_PORT",
        "TRON2_RUA_ROBOT_URL",
        "TRON2_WS_URL",
        "TRON2_ROBOT_URL",
        "TRON2_RUA_ROBOT_SERIAL",
        "TRON2_SERIAL",
        "TRON2_RUA_RGBD_HOST",
        "TRON4_BRIDGE_HOST",
    ):
        monkeypatch.delenv(var, raising=False)

    cfg = AppConfig.from_env()
    assert cfg.port == 15795
    assert cfg.robot_ws_url == "ws://10.192.1.2:5000"
    assert cfg.robot_serial == ""
    assert cfg.tron4_bridge_host == "10.192.1.4"

    monkeypatch.setenv("TRON2_ROBOT_URL", "ws://10.0.0.3:5000")
    monkeypatch.setenv("TRON2_SERIAL", "SER_BASE")
    monkeypatch.setenv("TRON4_BRIDGE_HOST", "10.0.0.4")
    cfg = AppConfig.from_env()
    assert cfg.robot_ws_url == "ws://10.0.0.3:5000"
    assert cfg.robot_serial == "SER_BASE"
    assert cfg.tron4_bridge_host == "10.0.0.4"

    monkeypatch.setenv("TRON2_WS_URL", "ws://10.0.0.2:5000")
    assert AppConfig.from_env().robot_ws_url == "ws://10.0.0.2:5000"

    monkeypatch.setenv("TRON2_RUA_ROBOT_URL", "ws://10.0.0.1:5000")
    monkeypatch.setenv("TRON2_RUA_ROBOT_SERIAL", "SER_RUA")
    monkeypatch.setenv("TRON2_RUA_RGBD_HOST", "10.0.0.9")
    cfg = AppConfig.from_env()
    assert cfg.robot_ws_url == "ws://10.0.0.1:5000"
    assert cfg.robot_serial == "SER_RUA"
    assert cfg.tron4_bridge_host == "10.0.0.9"


def test_core_port_identity_and_no_ip_allowlist(tmp_path) -> None:
    assert ToolError is CoreToolError
    assert TOOL_KIND_LABELS is CORE_LABELS
    robot = Robot(AppConfig.from_env(), tmp_path)
    assert not hasattr(robot, "allowed")

    client = TestClient(create_shell([robot.module()]))
    # /state always exposes can_control=True for any LAN client.
    res = client.get("/api/robot/state")
    assert res.status_code == 200
    assert res.json()["can_control"] is True

    # Mutation routes do NOT reject with 403 when X-RUA-Control header is absent.
    # (Here transport is disconnected, so controller returns 503 rather than 403.)
    res = client.post("/api/robot/joints/default", json={})
    assert res.status_code == 503


# ── 2. Full Robot HTTP/WS/RGBD route integration ──────────────────────────────


@pytest.mark.asyncio
async def test_robot_routes_end_to_end() -> None:
    mock = MockTron2Server()
    await mock.start()
    robot_mod = Robot(mock.build_config())
    app = create_shell([robot_mod.module()])
    await robot_mod.start()
    try:
        deadline = time.monotonic() + 3.0
        while not robot_mod.transport.connected and time.monotonic() < deadline:
            await asyncio.sleep(0.05)
        assert robot_mod.transport.connected

        transport = httpx.ASGITransport(app=app)
        # Deliberately omit X-RUA-Control header to verify open LAN console control.
        async with httpx.AsyncClient(transport=transport, base_url="http://test") as client:
            r = await client.get("/api/modules")
            assert r.status_code == 200
            assert [m["id"] for m in r.json()["modules"]] == ["robot"]

            r = await client.get("/api/robot/state?fresh=true")
            assert r.status_code == 200
            state = r.json()
            assert state["connected"] is True
            assert state["can_control"] is True
            assert state["serial"] == TEST_ROBOT_SERIAL
            assert state["head"]["pitch_deg"] == pytest.approx(-20.0, abs=0.1)

            # Default head (-50, 0) + firmware >= 2.7.16 [yaw, pitch] wire order
            r = await client.post("/api/robot/head/default", json={"duration_s": 0.1})
            assert r.status_code == 200
            res = r.json()
            assert res["status"] == "completed"
            assert res["actual"]["pitch_deg"] == pytest.approx(-50.0, abs=0.1)
            last_head_cmd = [c for c in mock.received_commands if c["title"] == "request_moveh"][-1]
            assert last_head_cmd["data"]["joint"][0] == pytest.approx(0.0, abs=1e-5)
            assert last_head_cmd["data"]["joint"][1] == pytest.approx(math.radians(50.0), abs=1e-5)

            # VR head follow safety rejection
            mock.vr_follow_head = True
            r = await client.post("/api/robot/head/move", json={"pitch_deg": -10.0, "yaw_deg": 10.0, "duration_s": 0.1})
            assert r.status_code == 409
            assert r.json()["detail"]["code"] == "head_vr_follow_enabled"
            mock.vr_follow_head = False

            # Default joints
            r = await client.post("/api/robot/joints/default", json={"arm": "both", "duration_s": 0.1})
            assert r.status_code == 200
            jres = r.json()
            assert jres["status"] == "completed"
            for actual, expected in zip(jres["actual_deg"]["left"], DEFAULT_LEFT_ARM_DEG):
                assert actual == pytest.approx(expected, abs=0.05)
            for actual, expected in zip(jres["actual_deg"]["right"], DEFAULT_RIGHT_ARM_DEG):
                assert actual == pytest.approx(expected, abs=0.05)

            # Single-arm nudge preserves peer arm
            r = await client.post(
                "/api/robot/joints/nudge",
                json={"arm": "left", "joint_index": 1, "delta_deg": 5.0, "duration_s": 0.1},
            )
            assert r.status_code == 200
            assert r.json()["actual_deg"]["left"][0] == pytest.approx(-35.0, abs=0.05)
            assert r.json()["actual_deg"]["right"][0] == pytest.approx(-40.0, abs=0.05)

            # EEF delta + absolute pose
            r = await client.post(
                "/api/robot/eef/delta",
                json={"arm": "left", "frame": "base", "dx_mm": 35.0, "dz_mm": 20.0},
            )
            assert r.status_code == 200
            assert r.json()["actual"]["position_m"][0] == pytest.approx(0.485, abs=0.002)
            assert r.json()["actual"]["position_m"][2] == pytest.approx(-0.230, abs=0.002)

            r = await client.post(
                "/api/robot/eef/pose",
                json={"arm": "right", "position_m": [0.48, -0.22, -0.20], "euler_deg": [0.0, 0.0, 15.0]},
            )
            assert r.status_code == 200
            assert r.json()["actual"]["euler_deg"][2] == pytest.approx(15.0, abs=0.5)

            # Gripper default & contact detection
            r = await client.post("/api/robot/gripper/default", json={"side": "both"})
            assert r.status_code == 200
            assert r.json()["grippers"]["left"]["opening_mm"] == pytest.approx(0.0, abs=0.2)

            await client.post("/api/robot/gripper/set", json={"side": "left", "opening_mm": 60.0})
            mock.contact_stop_left_raw = gripper_mm_to_raw(30.0)
            r = await client.post("/api/robot/gripper/set", json={"side": "left", "opening_mm": 0.0})
            assert r.status_code == 200
            assert r.json()["contact_likely"]["left"] is True
            mock.contact_stop_left_raw = None

            # Cameras: snapshot (full & half), capture + crop, MJPEG generator
            r = await client.get("/api/robot/cameras/head/snapshot")
            assert r.status_code == 200 and r.headers["x-camera-width"] == "64"

            r = await client.get("/api/robot/cameras/head/snapshot?scale=half")
            assert r.status_code == 200 and r.headers["x-camera-width"] == "32"

            r = await client.post(
                "/api/robot/cameras/capture",
                json={"cameras": ["head"], "bbox": [0.25, 0.25, 0.75, 0.75]},
            )
            assert r.status_code == 200
            assert r.json()["images"][0]["width"] == 32

            assert _parse_fps_param("native") is None
            assert _parse_fps_param("5") == 5.0

            gen = robot_mod.cameras.get_relay("head").iter_mjpeg(max_fps=None, scale="half")
            try:
                chunk = await asyncio.wait_for(gen.__anext__(), timeout=3.0)
                soi = chunk.index(b"\xff\xd8")
                eoi = chunk.rindex(b"\xff\xd9") + 2
                assert parse_jpeg_dimensions(chunk[soi:eoi]) == (32, 24)
            finally:
                await gen.aclose()

            r = await client.get("/api/robot/history")
            assert r.status_code == 200 and len(r.json()["items"]) >= 5
    finally:
        await robot_mod.stop()
        await mock.stop()


def test_ws_camera_frame_pack_and_rgbd_zip(tmp_path, monkeypatch) -> None:
    jpeg = _make_test_jpeg((10, 200, 30), size=(80, 60))
    for cam_id, cam in enumerate(("left_wrist", "head", "right_wrist")):
        pkt = encode_ws_camera_frame(cam, "half", 80, 60, 42, jpeg)
        assert pkt[:2] == b"RC" and pkt[2] == cam_id and pkt[3] == 1
        assert len(pkt) == WS_FRAME_HEADER.size + len(jpeg)
        assert decode_ws_camera_frame(pkt) == (cam, "half", 80, 60, 42, jpeg)

    robot = Robot(AppConfig.from_env(), tmp_path)
    client = TestClient(create_shell([robot.module()]))
    pair = ((100, 64, 48, jpeg, 0), (101, zlib.compress(b"\x34\x12" * 640 * 480), time.monotonic()))
    monkeypatch.setattr(robot.bridge, "latest_pair", lambda _cam: pair)

    resp = client.get("/api/robot/rgbd/head/capture.zip")
    assert resp.status_code == 200
    with zipfile.ZipFile(io.BytesIO(resp.content)) as archive:
        assert archive.read("rgb.jpg") == jpeg
        assert Image.open(io.BytesIO(archive.read("depth.png"))).getpixel((0, 0)) == 0x1234
        assert json.loads(archive.read("camera.json"))["depth_ns"] == "101"


@pytest.mark.asyncio
async def test_camera_ws_multiplex_live_config_and_cleanup() -> None:
    mock = MockTron2Server()
    await mock.start()
    robot_mod = Robot(mock.build_config())
    app = create_shell([robot_mod.module()])
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("127.0.0.1", 0))
    sock.listen(16)
    port = sock.getsockname()[1]

    server = uvicorn.Server(
        uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning", access_log=False)
    )
    serve_task = asyncio.create_task(server.serve(sockets=[sock]))
    try:
        deadline = time.monotonic() + 5.0
        while not server.started and time.monotonic() < deadline:
            await asyncio.sleep(0.05)
        assert server.started

        ws_url = f"ws://127.0.0.1:{port}/api/robot/cameras/ws?fps=native&scale=full&cameras=left_wrist,head,right_wrist"
        async with aiohttp.ClientSession(trust_env=False) as session:
            async with session.ws_connect(ws_url, timeout=5.0) as ws:
                hello = await asyncio.wait_for(ws.receive_json(), timeout=3.0)
                assert hello["type"] == "hello" and hello["cameras"] == ["left_wrist", "head", "right_wrist"]
                seen = {}
                deadline = time.monotonic() + 4.0
                while len(seen) < 3 and time.monotonic() < deadline:
                    msg = await asyncio.wait_for(ws.receive(), timeout=2.0)
                    if msg.type == aiohttp.WSMsgType.BINARY:
                        cam, scale, w, h, _seq, jpg = decode_ws_camera_frame(msg.data)
                        assert parse_jpeg_dimensions(jpg) == (64, 48)
                        seen[cam] = (scale, w, h)
                assert set(seen) == {"left_wrist", "head", "right_wrist"}

                await ws.send_json({"type": "config", "scale": "half", "fps": "native", "cameras": ["head"]})
                got_ack = got_half = False
                deadline = time.monotonic() + 4.0
                while not (got_ack and got_half) and time.monotonic() < deadline:
                    msg = await asyncio.wait_for(ws.receive(), timeout=2.0)
                    if msg.type == aiohttp.WSMsgType.TEXT and json.loads(msg.data).get("type") == "config_ack":
                        got_ack = True
                    elif msg.type == aiohttp.WSMsgType.BINARY:
                        cam, scale, w, h, _seq, _jpg = decode_ws_camera_frame(msg.data)
                        if cam == "head" and scale == "half" and (w, h) == (32, 24):
                            got_half = True
                assert got_ack and got_half
                assert robot_mod.cameras.get_relay("left_wrist")._viewers == 0

        await asyncio.sleep(0.15)
        assert all(robot_mod.cameras.get_relay(c)._viewers == 0 for c in ("left_wrist", "head", "right_wrist"))
    finally:
        server.should_exit = True
        await asyncio.wait_for(serve_task, timeout=5.0)
        sock.close()
        await mock.stop()


# ── 3. Controller exclusivity, cancellation, active_trace & payload_sag_mm ────


class SimArm:
    def __init__(self, x=0.400, z=0.000, *, arm="left", sag_scale=1.0, reject=0):
        self.arm = arm
        self.poses = {side: [x, 0.1, z, 0.0, 0.0, 0.0, 1.0] for side in ("left", "right")}
        self.sag_scale = sag_scale
        self.reject = reject
        self.commands: List[List[float]] = []
        self.measured: List[List[float]] = []

    def fast_poll_lease(self):
        return nullcontext()

    def ensure_motion_ready(self):
        pass

    async def get_move_pose(self):
        return {side: pose.copy() for side, pose in self.poses.items()}

    async def get_joint_state(self):
        return {"dq": [0.0] * 14}

    async def send_movep(self, left, right, _duration):
        for side, dest in (("left", left), ("right", right)):
            validate_movep_pose(side, dest)
            start = self.poses[side]
            assert math.dist(start[:3], dest[:3]) <= 0.020 + 1e-10
            assert rotation.angle_between(start[3:], dest[3:]) <= 0.1 + 1e-10
            if side != self.arm:
                assert dest == start
        command = left if self.arm == "left" else right
        self.commands.append(command.copy())
        if self.reject:
            self.reject -= 1
            self.poses[self.arm][0] -= 0.006
            raise RobotControlError("busy", code="movep_remote_rejected")
        x = command[0] * 1000.0
        drop = 8 + 3 * (x - 400) / 100 if x <= 500 else 11 + 6 * (x - 500) / 165
        measured = command.copy()
        measured[2] -= min(18.0, self.sag_scale * drop) / 1000.0
        self.measured.append(measured)
        self.poses[self.arm] = measured


@pytest.mark.asyncio
async def test_controller_payload_sag_compensation_and_exclusivity(monkeypatch) -> None:
    now = 0.0

    async def fake_wait(_event, delay_s):
        nonlocal now
        now += delay_s

    monkeypatch.setattr(ctrl_mod, "_wait_interruptible", fake_wait)
    monkeypatch.setattr(ctrl_mod, "time", SimpleNamespace(time=lambda: now, monotonic=lambda: now))

    # Loaded level crossing holds clearance & tracks orientation
    sim = SimArm(0.4, 0.028, arm="left", sag_scale=1.0)
    driver = ctrl_mod.RobotController(sim, None)
    res = await driver.move_eef_pose(arm="left", position_m=[0.665, 0.1, 0.028], payload_sag_mm=11.0, euler_deg=[0.0, 0.0, 90.0])
    assert res["target_reached"] and res["settled"]
    assert res["position_error_mm"] == 0.0 and res["angle_error_deg"] == 0.0
    assert all(p[2] == pytest.approx(0.028) for p in sim.measured)
    assert sim.commands[-1][2] == pytest.approx(0.028 + 0.017)

    # Long loaded vertical rise gets extended step/time budget
    sim_rise = SimArm(0.665, -0.320, sag_scale=1.0)
    res_rise = await ctrl_mod.RobotController(sim_rise, None).move_eef_pose(
        arm="left", position_m=[0.665, 0.1, 0.02], payload_sag_mm=11.0
    )
    assert res_rise["elapsed_s"] > ctrl_mod.MAX_SEGMENT_LOOP_S
    assert res_rise["target_reached"] and res_rise["settled"]

    # Retry replans from measurement with full bias on half-step
    sim_retry = SimArm(0.665, reject=2)
    res_retry = await ctrl_mod.RobotController(sim_retry, None).move_eef_pose(
        arm="left", position_m=[0.59, 0.1, 0.0], payload_sag_mm=11.0
    )
    assert res_retry["target_reached"] and res_retry["segments_sent"] == len(sim_retry.commands) - 2
    assert all(p[2] == pytest.approx(0.0) for p in sim_retry.measured)

    # Invalid payload_sag_mm fails closed before sending
    for bad in (-1.0, math.inf, math.nan, True):
        with pytest.raises(RobotControlError, match="payload_sag_mm"):
            await driver.move_eef_pose(arm="left", position_m=[0.44, 0.1, 0.0], payload_sag_mm=bad)

    # Claim/release exclusivity prevents concurrent motion from another task
    stop_evt = asyncio.Event()
    driver.claim(stop_evt)
    try:
        async def rival():
            return await driver.move_eef_pose(arm="left", position_m=[0.44, 0.1, 0.0])

        with pytest.raises(RobotControlError) as err:
            await asyncio.create_task(rival())
        assert err.value.code == "motion_busy" and err.value.http_status == 409

        await driver.cancel_motion()
        assert stop_evt.is_set()
    finally:
        driver.release()
    assert driver.operator_task is None


@pytest.mark.asyncio
async def test_controller_cancel_lost_ack_and_active_trace(monkeypatch) -> None:
    now = 100.0

    async def fake_wait(_event, delay_s):
        nonlocal now
        now += delay_s

    monkeypatch.setattr(ctrl_mod, "_wait_interruptible", fake_wait)
    monkeypatch.setattr(ctrl_mod, "time", SimpleNamespace(time=lambda: now, monotonic=lambda: now))

    poses = {arm: [0.4, 0.1, 0.0, 0.0, 0.0, 0.0, 1.0] for arm in ("left", "right")}
    joints = {"q": [0.0] * 16, "dq": [0.0] * 16}
    grippers = {arm: {"opening_mm": 80.0} for arm in ("left", "right")}

    transport = Tron2Transport(SimpleNamespace(robot_serial="fake", response_timeout_s=0.05))
    transport._ws = SimpleNamespace(closed=False, send_json=AsyncMock())
    transport.connected = True
    transport.ensure_motion_ready = lambda: {}
    transport.get_move_pose = AsyncMock(return_value=poses)
    transport.get_joint_state = AsyncMock(return_value=joints)
    transport.get_gripper_state = AsyncMock(return_value=grippers)
    robot = ctrl_mod.RobotController(transport, None)

    # Missing ACK on MoveP is never replayed or certified
    transport.send_movep = AsyncMock(side_effect=RobotControlError("timeout", code="rpc_timeout", motion_sent=None))
    res = await robot.move_eef_delta(arm="left", dx_m=0.010)
    transport.send_movep.assert_awaited_once()
    assert res["status"] == "error" and res["motion_sent"] is None and not res["settled"]

    # Stop while waiting for _send_lock prevents socket write
    async with transport._send_lock:
        task = asyncio.create_task(robot.set_gripper(side="left", opening_mm=0, wait=False))
        await asyncio.sleep(0)
        assert transport._pending
        robot._cancel_event.set()
    res_cancel = await task
    transport._ws.send_json.assert_not_awaited()
    assert not transport._pending
    assert res_cancel["status"] == "cancelled" and res_cancel["motion_sent"] is False

    # active_trace receives sent() on gripper/movep RPC
    trace = MotionTrace()
    token = active_trace.set(trace)
    try:
        async def immediate_reply(payload):
            guid = payload["guid"]
            title = payload["title"].replace("request_", "response_", 1)
            transport._handle_message({"title": title, "guid": guid, "data": {"result": "success"}})

        transport._ws.send_json = AsyncMock(side_effect=immediate_reply)
        await transport.send_gripper(left=(10.0, 30, 30))
        assert trace.segments == 1 and trace.first_command_ns > 0
    finally:
        active_trace.reset(token)


# ── 4. All 18 actions discovery & ToolRegistryPort head calibration ──────────


@pytest.mark.asyncio
async def test_create_actions_18_tools_and_head_calibration_port(tmp_path) -> None:
    mock = MockTron2Server()
    await mock.start()
    robot = Robot(mock.build_config(), tmp_path)
    await robot.start()
    try:
        deadline = time.monotonic() + 3.0
        while not robot.transport.connected and time.monotonic() < deadline:
            await asyncio.sleep(0.05)
        assert robot.transport.connected

        svc = create_actions(robot)
        all_tools = svc.list_tools(include_disabled=True)
        assert len(all_tools) == 18
        assert svc.context.station_path == tmp_path / "station.json"

        # Calibration-required tools start disabled
        cal_tool_names = {t.name for t in all_tools if t.requires_calibration}
        assert cal_tool_names == {"pixel_to_3d", "move_arm_above_pixel", "rehearse_move"}
        assert all(not svc.get_tool(n).enabled for n in cal_tool_names)
        assert svc.get_head_calibration() == {"calibrated": False, "points": []}

        # Cannot enable calibration tool before calibration
        with pytest.raises(CoreToolError) as err:
            svc.set_tool_enabled("pixel_to_3d", True)
        assert err.value.code == "calibration_required" and err.value.http_status == 409

        # Sample head calibration
        sample = await svc.sample_head_calibration()
        assert sample["pose"]["serial"] == TEST_ROBOT_SERIAL
        assert "left" in sample["tcp"] and "right" in sample["tcp"]
        assert sample["image"]["mime_type"] == "image/jpeg"

        # Generate 6+ synthetic non-coplanar 3D<->2D points well inside [0, 1]^2
        K = np.array([[400.0, 0.0, 320.0], [0.0, 400.0, 240.0], [0.0, 0.0, 1.0]])
        pts_3d = [
            [480, 150, -390], [650, 150, -390], [480, -150, -390], [650, -150, -390],
            [480, 150, -240], [650, 150, -240], [480, -150, -240], [650, -150, -240],
        ]
        cal_points = []
        for xyz in pts_3d:
            cam_pt = (np.array(xyz, dtype=float) - TEST_HEAD_T) @ TEST_HEAD_R
            uv_h = K @ cam_pt
            u = float((uv_h[0] / uv_h[2]) / 640.0)
            v = float((uv_h[1] / uv_h[2]) / 480.0)
            assert 0.05 < u < 0.95 and 0.05 < v < 0.95
            cal_points.append({"base_xyz_mm": xyz, "u": u, "v": v, "arm": "left"})

        # Degenerate / too-few points rejected with 422
        with pytest.raises(CoreToolError) as err:
            await svc.solve_head_calibration(points=cal_points[:2], pose=sample["pose"])
        assert err.value.http_status == 422

        # Solve head calibration -> saves + auto-enables calibration tools
        solved = await svc.solve_head_calibration(
            points=cal_points,
            pose=sample["pose"],
            image_width=640,
            image_height=480,
            default_table_z_mm=-390.0,
            auto_enable_tools=True,
        )
        assert solved["calibration"]["calibrated"] is True
        assert solved["calibration"]["model_type"] == "full_3d"
        assert solved["calibration"]["rmse_px"] < 0.5
        assert all(svc.get_tool(n).enabled for n in cal_tool_names)
        assert svc.get_head_calibration()["calibrated"] is True

        # 4-point coplanar calibration -> planar_homography
        planar = await svc.solve_head_calibration(
            points=cal_points[:4],
            pose=sample["pose"],
            image_width=640,
            image_height=480,
            default_table_z_mm=-390.0,
            auto_enable_tools=True,
        )
        assert planar["calibration"]["model_type"] == "planar_homography"

        # Re-save full_3d for 3D projection & rehearsal tests
        await svc.solve_head_calibration(
            points=cal_points,
            pose=sample["pose"],
            image_width=640,
            image_height=480,
            default_table_z_mm=-390.0,
            auto_enable_tools=True,
        )

        # Invoke pixel_to_3d & rehearse_move & annotate_image_grid & zoom_camera_roi through call_tool
        p_res = await svc.call_tool("pixel_to_3d", {"u": cal_points[0]["u"], "v": cal_points[0]["v"], "surface_z_mm": -390.0})
        assert p_res["status"] == "completed"
        np.testing.assert_allclose(p_res["result"]["base_xyz_mm"], pts_3d[0], atol=2.0)

        r_res = await svc.call_tool("rehearse_move", {"arm": "left", "mode": "delta", "dx_mm": 20.0})
        assert r_res["status"] == "completed" and r_res["result"]["motion_sent"] is False
        assert len(r_res["images_preview"]) == 1

        g_res = await svc.call_tool("annotate_image_grid", {"camera": "head", "step": 0.1})
        assert g_res["status"] == "completed" and len(g_res["images_preview"]) == 1

        z_res = await svc.call_tool("zoom_camera_roi", {"camera": "head", "preset": "center"})
        assert z_res["status"] == "completed" and len(z_res["images_preview"]) == 1

        # Multi-format exports
        assert len(svc.export_mcp_tools()) == 18
        assert len(svc.export_anthropic_tools()) == 18
        assert len(svc.export_tools("openai")) == 18

        # Recorder hook registration via ToolRegistryPort
        dummy_hook = AsyncMock()
        svc.set_transfer_recorder(dummy_hook)
        assert svc.context.record_upper is dummy_hook

        # Active operator_task blocks clear_head_calibration & solve_head_calibration
        robot.controller.claim(asyncio.Event())
        try:
            with pytest.raises(CoreToolError) as err:
                svc.clear_head_calibration()
            assert err.value.http_status == 409
            with pytest.raises(CoreToolError) as err:
                await svc.solve_head_calibration(points=cal_points, pose=sample["pose"])
            assert err.value.http_status == 409
        finally:
            robot.controller.release()

        # Pose mismatch rejected on solve_head_calibration
        bad_pose = {**sample["pose"], "pitch_deg": sample["pose"]["pitch_deg"] + 5.0}
        with pytest.raises(CoreToolError) as err:
            await svc.solve_head_calibration(points=cal_points, pose=bad_pose)
        assert err.value.http_status == 409

        # Clear calibration disables calibration-dependent tools again
        cleared = svc.clear_head_calibration()
        assert cleared["cleared"] is True
        assert all(not svc.get_tool(n).enabled for n in cal_tool_names)
        assert svc.get_head_calibration() == {"calibrated": False, "points": []}
    finally:
        await robot.stop()
        await mock.stop()


@pytest.mark.asyncio
async def test_sample_head_calibration_error_guards(tmp_path) -> None:
    base_state = {
        "connected": True,
        "serial": TEST_ROBOT_SERIAL,
        "head": {"pitch_deg": -50.0, "yaw_deg": 0.0},
        "motion": {"busy": False},
        "eef": {
            "left": {"position_mm": [450.0, 250.0, -250.0]},
            "right": {"position_mm": [450.0, -250.0, -250.0]},
        },
    }
    fake_frame = {"images": [{"mime_type": "image/jpeg", "data_base64": "AA=="}]}

    def make_svc(states, capture_mock=None):
        controller = SimpleNamespace(
            operator_task=None,
            get_state=AsyncMock(side_effect=states),
            capture_cameras=capture_mock or AsyncMock(return_value=fake_frame),
        )
        fake_robot = SimpleNamespace(controller=controller, cameras=None, bridge=None, directory=tmp_path)
        return create_actions(fake_robot)

    # Busy -> 409
    svc = make_svc([{**base_state, "motion": {"busy": True}}])
    with pytest.raises(CoreToolError) as err:
        await svc.sample_head_calibration()
    assert err.value.http_status == 409

    # Camera capture timeout -> 503
    svc = make_svc([base_state], AsyncMock(side_effect=asyncio.TimeoutError("cam timeout")))
    with pytest.raises(CoreToolError) as err:
        await svc.sample_head_calibration()
    assert err.value.http_status == 503

    # Head pose shifted during capture -> 409
    moved_head = {**base_state, "head": {"pitch_deg": -48.0, "yaw_deg": 0.0}}
    svc = make_svc([base_state, moved_head])
    with pytest.raises(CoreToolError) as err:
        await svc.sample_head_calibration()
    assert err.value.http_status == 409

    # TCP drifted > 2 mm during capture -> 409
    drifted_tcp = {
        **base_state,
        "eef": {
            "left": {"position_mm": [455.0, 250.0, -250.0]},
            "right": {"position_mm": [450.0, -250.0, -250.0]},
        },
    }
    svc = make_svc([base_state, drifted_tcp])
    with pytest.raises(CoreToolError) as err:
        await svc.sample_head_calibration()
    assert err.value.http_status == 409


@pytest.mark.asyncio
async def test_pick_top_down_full_close_and_explicit_descent() -> None:
    class FakeRobot:
        def __init__(self):
            self.transport = self
            self.pose = [0.4, 0.1, -0.26, 0.0, 0.0, 1.0, 0.0]
            self.moves = []
            self.openings = []
            self.measured = 26.0
            self.reached = True

        def ensure_motion_ready(self):
            pass

        async def get_move_pose(self):
            return {"left": self.pose}

        async def get_state(self, *, fresh):
            return {"grippers": {"left": {"opening_mm": 0}}}

        async def set_gripper(self, *, side, opening_mm):
            self.openings.append((side, opening_mm))
            width = opening_mm or self.measured
            return dict(
                status="completed",
                settled=True,
                grippers={side: dict(opening_mm=width)},
                contact_likely={side: width > opening_mm + 3},
            )

        async def move_eef_pose(self, *, position_m, quaternion_xyzw, **kwargs):
            self.moves.append(position_m)
            self.pose = [*position_m, *quaternion_xyzw]
            return dict(status="completed", settled=True, target_reached=self.reached, clipped=False)

    ctx = SimpleNamespace(robot=FakeRobot(), cameras=None)
    tool = pick_top_down.create_tool()
    args = _validate_against_schema(tool.input_schema, dict(arm="left", target_z_mm=-350, open_width_mm=82, grasp_width_mm=30))
    res = await tool.execute(args, ctx)
    assert ctx.robot.openings == [("left", 82), ("left", 0)]
    assert res["target_grasp_width_mm"] == 0 and res["ignored_grasp_width_mm"] == 30

    # Missing descent rejected without sending commands
    ctx2 = SimpleNamespace(robot=FakeRobot(), cameras=None)
    with pytest.raises(CoreToolError):
        await tool.execute({"arm": "left"}, ctx2)
    assert not ctx2.robot.openings and not ctx2.robot.moves


# ── 5. station.json & RGBD scene decode / projection / observe ───────────────


def _rgbd_meta(serial_number: str = TEST_CAMERA_SERIAL) -> Dict[str, Any]:
    k = [400, 0, 320, 0, 400, 240, 0, 0, 1]
    return dict(
        serial_number=serial_number,
        depth_scale_m=0.001,
        depth_aligned_to_rgb=False,
        rgb_intrinsics=dict(width=640, height=480, K=k, D=[0] * 5, distortion_model="plumb_bob"),
        depth_intrinsics=dict(
            native_width=640,
            native_height=480,
            native_K=k,
            D=[0] * 5,
            resize_interpolation="none",
        ),
        depth_to_color=dict(rotation=np.eye(3).tolist(), translation=[0, 0, 0]),
    )


def _rgbd_frame(depth: np.ndarray, ts: int = 1, ds: int | None = None, received: float = 0.0):
    jpeg = io.BytesIO()
    Image.new("RGB", (640, 480)).save(jpeg, format="JPEG")
    data = zlib.compress(depth.astype("<u2").tobytes())
    return (ts, 640, 480, jpeg.getvalue(), received), (ts if ds is None else ds, data, received)


def test_station_json_loading_and_validation(tmp_path) -> None:
    # Missing station.json -> ToolError(409, code="rgbd_unavailable")
    with pytest.raises(CoreToolError, match="station.json") as err:
        station_mod.load_station(tmp_path / "station.json")
    assert err.value.code == "rgbd_unavailable" and err.value.http_status == 409

    # Malformed JSON
    bad = tmp_path / "station.json"
    bad.write_text("{broken", encoding="utf-8")
    with pytest.raises(CoreToolError) as err:
        station_mod.load_station(bad)
    assert err.value.code == "rgbd_unavailable" and err.value.http_status == 409

    # Non-orthonormal head_r rejected
    bad_r = _make_station_dict()
    bad_r["head_r"] = [[2, 0, 0], [0, 1, 0], [0, 0, 1]]
    bad.write_text(json.dumps(bad_r), encoding="utf-8")
    with pytest.raises(CoreToolError) as err:
        station_mod.load_station(bad)
    assert err.value.code == "rgbd_unavailable" and err.value.http_status == 409

    # Valid station.json loads cleanly
    _write_station(tmp_path)
    loaded = station_mod.load_station(tmp_path / "station.json")
    assert loaded.robot_serial == TEST_ROBOT_SERIAL
    assert loaded.camera_serial == TEST_CAMERA_SERIAL
    assert loaded.head_pose_deg == (-50.0, 0.0)
    assert loaded.head_pose_tol_deg == 0.25
    np.testing.assert_allclose(loaded.head_r, TEST_HEAD_R)
    np.testing.assert_allclose(loaded.head_t, TEST_HEAD_T)


def test_rgbd_scene_decode_projection_and_consensus() -> None:
    meta = _rgbd_meta()
    station = _make_station_config()
    meta["depth_to_color"] = dict(rotation=[[0, 1, 0], [-1, 0, 0], [0, 0, 1]], translation=[0.025, -0.05, 0])
    depth = np.zeros((480, 640), dtype="<u2")
    depth[235:246, 335:346] = 1000

    # Head decode without station fails closed
    with pytest.raises(CoreToolError, match="station.json") as err:
        rgbd.Scene.decode("head", [_rgbd_frame(depth, ts) for ts in range(3)], meta)
    assert err.value.code == "rgbd_unavailable" and err.value.http_status == 409

    # Head decode with station projects optical (25, 0, 1000) into base_Link
    scene = rgbd.Scene.decode("head", [_rgbd_frame(depth, ts) for ts in range(3)], meta, station=station)
    expected_xyz = np.array([25.0, 0.0, 1000.0]) @ TEST_HEAD_R.T + TEST_HEAD_T
    point = scene.query(330 / 639, 240 / 479)
    np.testing.assert_allclose(point["xyz_mm"], expected_xyz, atol=0.15)
    np.testing.assert_allclose(scene.pixel(point["xyz_mm"]), [330, 240], atol=0.1)
    assert scene.query(340 / 639, 240 / 479)["xyz_mm"] is None

    overlay = scene.overlay([("sample", (330, 240), "white")])
    with Image.open(io.BytesIO(overlay["jpeg_bytes"])) as marked:
        assert marked.size == (640, 480) and marked.getpixel((330, 240))[0] > 150

    # Wrong camera serial rejected
    wrong_meta = _rgbd_meta(serial_number="OTHER_CAM")
    with pytest.raises(CoreToolError) as err:
        rgbd.Scene.decode("head", [_rgbd_frame(depth, ts) for ts in range(3)], wrong_meta, station=station)
    assert err.value.code == "rgbd_unavailable"

    # Wrist camera decodes WITHOUT station and preserves optical coordinates
    wrist_meta = _rgbd_meta()
    wrist_meta["depth_intrinsics"].update(
        native_width=848, resize_interpolation="INTER_NEAREST", native_K=[400, 0, 424, 0, 400, 240, 0, 0, 1]
    )
    w_depth = np.zeros((480, 640), dtype="<u2")
    w_depth[240, 323] = 800
    w_scene = rgbd.Scene.decode("left_wrist", [_rgbd_frame(w_depth, ts) for ts in range(3)], wrist_meta)
    np.testing.assert_allclose(w_scene.xyz, [[6, 0, 800]])


@pytest.mark.asyncio
async def test_rgbd_observe_uses_station_json_and_rechecks_pose(tmp_path, monkeypatch) -> None:
    clock = SimpleNamespace(now=10.0)
    clock.monotonic = lambda: clock.now
    monkeypatch.setattr(rgbd, "time", clock)

    meta = _rgbd_meta()
    depth = np.full((480, 640), 800, dtype="<u2")
    ready_state = dict(
        connected=True,
        serial=TEST_ROBOT_SERIAL,
        motion={"busy": False},
        head=dict(pitch_deg=-50.0, yaw_deg=0.0),
    )

    def make_ctx(stamps, station_path, states=None):
        stream = iter(stamps)

        def receive(camera, max_age):
            assert camera == "head" and max_age <= 0.25
            item = next(stream, None)
            if item is None:
                clock.now += 3.0
                return None
            ts, ds, delay = item
            clock.now += 0.05
            return _rgbd_frame(depth, ts * 1_000_000, ds * 1_000_000, clock.now - delay)

        bridge = Mock(latest_pair=receive)
        bridge.get_metadata.return_value = {"cameras": {"head": meta}}
        get_state = AsyncMock(side_effect=states) if states is not None else AsyncMock(return_value=ready_state)
        return SimpleNamespace(bridge=bridge, robot=SimpleNamespace(get_state=get_state), station_path=station_path)

    # Missing station.json rejected immediately before capture
    ctx_missing = make_ctx([(10, 10, 0), (60, 60, 0), (110, 110, 0)], tmp_path / "missing.json")
    with pytest.raises(CoreToolError, match="station.json") as err:
        await rgbd.observe(ctx_missing)
    assert err.value.code == "rgbd_unavailable" and err.value.http_status == 409

    # Valid station.json succeeds
    station_path = _write_station(tmp_path)
    ctx_ok = make_ctx([(10, 10, 0), (60, 60, 0), (110, 110, 0)], station_path)
    scene = await rgbd.observe(ctx_ok)
    assert scene.camera == "head" and scene.station is not None
    assert ctx_ok.robot.get_state.await_count == 2

    # Head pose change mid-capture rejected
    ctx_moved = make_ctx(
        [(10, 10, 0), (60, 60, 0), (110, 110, 0)],
        station_path,
        states=[ready_state, {**ready_state, "head": dict(pitch_deg=-48.0, yaw_deg=0.0)}],
    )
    with pytest.raises(CoreToolError, match="视角"):
        await rgbd.observe(ctx_moved)


# ── 6. preview_ik geometry & feasibility checks ──────────────────────────────


MEASURED_DEFAULT = {
    "left": (
        [-40.03, 59.8, -60.04, -59.7, 30.09, -30.0, -30.02],
        [472.7, 378.0, -274.51],
        [-0.014971, -0.564723, -0.497071, 0.658623],
    ),
    "right": (
        [-40.09, -59.83, 60.09, -60.06, -29.84, -29.81, 29.82],
        [472.89, -376.55, -273.98],
        [0.014491, -0.564552, 0.49858, 0.657639],
    ),
}


@pytest.mark.parametrize("arm", ["left", "right"])
def test_preview_ik_forward_and_transfer_path(arm: str) -> None:
    angles, expected, quat = MEASURED_DEFAULT[arm]
    xyz, rot, _ = _Chain(arm).forward(np.deg2rad(angles))
    assert np.linalg.norm(xyz - expected) < 0.2
    assert rotation.angle_between(rotation.matrix_to_quat(rot), quat) < 0.001

    sign = 1 if arm == "left" else -1
    points = [
        (299.3, 139.4, -323), (399, 92.9, -323), (399, 92.9, -293),
        (455, 100, -195), (500, 100, -115), (500, 100, 0),
        (661, 118.9, 0), (661, 118.9, -40), (561.3, 165.4, -40),
        (480, 220, -40), (470, 280, -175),
    ]
    grasp, _ = build_semantic_orientation(arm, "horizontal", heading_yaw_deg=-25 * sign)
    path = [([x, sign * y, z], grasp) for x, y, z in points]
    path.append((expected, [-v for v in quat]))
    check = preview(arm, angles, path)
    assert check["ok"] and check["steps"] > 70 and check["min_margin_deg"] > 6.0


def test_preview_ik_rejects_limits_jumps_and_invalid_inputs() -> None:
    grasp, _ = build_semantic_orientation("left", "horizontal", heading_yaw_deg=-25)
    bad_lift = preview("left", MEASURED_DEFAULT["left"][0], [([300, 100, -300], grasp), ([370, 100, -300], grasp), ([370, 100, 0], grasp)])
    assert not bad_lift["ok"] and bad_lift["reason"] == "joint_limit_margin" and bad_lift["waypoint_index"] == 2

    grasp_jump, _ = build_semantic_orientation("left", "horizontal", heading_yaw_deg=-45)
    bad_jump = preview("left", DEFAULT_LEFT_ARM_DEG, [([680, 0, -250], grasp_jump)])
    assert not bad_jump["ok"] and bad_jump["reason"] == "joint_discontinuity"

    assert preview("both", DEFAULT_LEFT_ARM_DEG, [])["reason"] == "invalid_arm"
    assert preview("left", DEFAULT_LEFT_ARM_DEG, [])["reason"] == "empty_path"
    assert preview("left", DEFAULT_LEFT_ARM_DEG, [([900, 0, 0], [0, 0, 0, 1])])["reason"] == "outside_workspace"
    assert park_transition(upright.LEFT_PARK_DEG) is False
    assert park_transition(DEFAULT_LEFT_ARM_DEG) is None


# ── 7. Tabletop & upright bidirectional transfer logic ────────────────────────


LOW_BASE = np.array([420.0, 100.0, -430.0])
HIGH_BASE = np.array([672.0, 100.0, -147.0])


def _surface(start, stop, height):
    x, y = np.mgrid[start:stop:3, -270:271:3]
    return np.column_stack((x.ravel(), y.ravel(), np.full(x.size, height)))


_SYNTH_TABLE = np.vstack((_surface(315, 555, LOW_BASE[2]), _surface(598, 790, HIGH_BASE[2])))


def _synth_scene(stamp: int, station: station_mod.StationConfig, *bases):
    floor = _SYNTH_TABLE
    objects = []
    for base in bases:
        floor = floor[np.sum((floor[:, :2] - base[:2]) ** 2, axis=1) > 32**2]
        x, y = np.mgrid[-14:15:2, -14:15:2]
        mask = x * x + y * y <= 14**2
        rim = np.linspace(0, 2 * np.pi, 80, endpoint=False)
        objects.extend([
            base + np.column_stack((x[mask], y[mask], np.full(mask.sum(), 230.0))),
            base + np.column_stack((31 * np.cos(rim), 31 * np.sin(rim), np.full(len(rim), 198.0))),
        ])
    return SimpleNamespace(
        stamp=stamp,
        xyz=np.vstack([floor, *objects]),
        station=station,
        head_r=station.head_r,
        head_t=station.head_t,
        pixel=lambda xyz: np.array([320 - xyz[1] / 2, 480 - xyz[0] / 2]),
        overlay=lambda marks: {"key": "synthetic", "stamp": stamp},
    )


class _UprightSimController:
    def __init__(self):
        self.actions = []
        self.width = 0.0
        self.close_width = 58.0
        self.contact = True
        self.landing_fault = None

    async def get_state(self, *, fresh):
        assert fresh
        return dict(
            connected=True,
            serial=TEST_ROBOT_SERIAL,
            motion={"busy": False},
            head=dict(pitch_deg=-50.0, yaw_deg=0.0),
            motion_readiness={"ready": True},
            robot_status=dict(collision_enable=True, collision_enable_valid=True),
            joints=dict(dq=[0.0] * 14, left_deg=DEFAULT_LEFT_ARM_DEG),
            grippers=dict(left=dict(opening_mm=self.width)),
            eef=dict(
                left=dict(position_mm=[473.0, 378.0, -275.0], quaternion_xyzw=[-0.015, -0.565, -0.497, 0.659]),
                right=dict(position_mm=[473.0, -378.0, -275.0]),
            ),
        )

    async def set_gripper(self, *, side, opening_mm):
        assert side == "left"
        self.actions.append(("grip", opening_mm))
        closing = opening_mm < self.width
        self.width = self.close_width if closing else opening_mm
        return dict(
            status="completed",
            settled=True,
            contact_likely={side: closing and self.contact},
            grippers={side: dict(opening_mm=self.width)},
        )

    async def move_eef_pose(self, *, arm, position_m, quaternion_xyzw, clip_to_workspace, payload_sag_mm=0):
        assert arm == "left" and not clip_to_workspace
        xyz = np.round(np.asarray(position_m) * 1000.0, 2).tolist()
        self.actions.append(("move", xyz))
        result = dict(
            status="completed",
            target_reached=True,
            settled=True,
            clipped=False,
            angle_error_deg=0.0,
            actual=dict(position_mm=xyz.copy()),
        )
        if self.landing_fault == "gap" and self.width == self.close_width and xyz[0] > 600 and xyz[2] < HIGH_BASE[2] + 148:
            result["actual"]["position_mm"][2] += 7.0
        return result


@pytest.mark.asyncio
@pytest.mark.parametrize("reverse", [False, True])
async def test_tabletop_and_upright_bidirectional_transfer_and_recorder_hook(monkeypatch, reverse: bool) -> None:
    station = _make_station_config()
    ctrl = _UprightSimController()
    inspect_tool, transfer_tool = tabletop_tools.create_tools()
    frames = deque()
    stamp = 0
    recorded_calls = []

    async def fake_observe(ctx, camera="head"):
        nonlocal stamp
        assert camera == "head"
        stamp += 1
        return _synth_scene(stamp, station, *frames.popleft())

    async def fake_recorder(fn):
        recorded_calls.append("recorded")
        return await fn()

    monkeypatch.setattr(tabletop_tools, "observe", fake_observe)
    monkeypatch.setattr(upright, "observe", fake_observe)

    ctx = SimpleNamespace(robot=ctrl, cameras=None, record_upper=fake_recorder)
    source, target = (HIGH_BASE, LOW_BASE) if reverse else (LOW_BASE, HIGH_BASE)
    frames.append((source,))
    inspected = await inspect_tool.execute({"destination": "lower" if reverse else "upper"}, ctx)
    assert "plan_id" in inspected["data"], inspected["data"]
    plan_id = inspected["data"]["plan_id"]

    frames.extend([(source,)] * 3)
    frames.append((source + [0, 0, 27 if reverse else 35],))
    frames.extend([(target,)] * 5)

    res = await transfer_tool.execute({"plan_id": plan_id}, ctx)
    assert res["status"] == "completed"
    assert res["data"]["verification"]["status"] == "verified"
    assert res["data"]["released"] is True and res["data"]["grasp"] == "empty"
    assert ("grip", 0) in ctrl.actions
    assert not frames
    # Recorder hook triggers only on lower -> upper transfer
    assert recorded_calls == ([] if reverse else ["recorded"])

    # Plan token is single-use
    with pytest.raises(CoreToolError):
        await transfer_tool.execute({"plan_id": plan_id}, ctx)


@pytest.mark.asyncio
async def test_upright_empty_grasp_and_isolated_return(monkeypatch) -> None:
    station = _make_station_config()
    ctrl = _UprightSimController()
    ctrl.contact = False
    ctrl.close_width = 0.0
    inspect_tool, transfer_tool = tabletop_tools.create_tools()
    frames = deque()
    stamp = 0

    async def fake_observe(ctx, camera="head"):
        nonlocal stamp
        stamp += 1
        return _synth_scene(stamp, station, *frames.popleft())

    monkeypatch.setattr(tabletop_tools, "observe", fake_observe)
    monkeypatch.setattr(upright, "observe", fake_observe)

    ctx = SimpleNamespace(robot=ctrl, cameras=None, record_upper=None)
    frames.append((LOW_BASE,))
    inspected = await inspect_tool.execute({"destination": "upper"}, ctx)
    plan_id = inspected["data"]["plan_id"]
    frames.extend([(LOW_BASE,)] * 7)

    res = await transfer_tool.execute({"plan_id": plan_id}, ctx)
    assert res["status"] == "empty_grasp"
    assert res["data"]["verification"]["status"] == "failed"
    assert res["data"]["grasp"] == "empty" and not res["data"]["released"]

    # isolated_return parameterized by head_t
    obj = upright.Upright("upper", np.array([673.6, 94.0, 87.0]), -144.0)
    hits = np.array([[589.0, 81.0, -19.0]]) + np.random.default_rng(17).uniform(-3, 3, (48, 3))
    assert upright.isolated_return(hits, hits, obj, TEST_HEAD_T)
    assert not upright.isolated_return(hits, hits, obj, None)
    assert not upright.isolated_return(hits, hits + [0, 50, 0], obj, TEST_HEAD_T)
    assert not upright.isolated_return(hits, hits, upright.Upright("lower", obj.top, obj.floor), TEST_HEAD_T)


def test_curved_overhang_multi_bottle_slots_and_dual_arm_planning() -> None:
    """Verify curved overhang polynomial fit, non-fragmenting upper slots, and dual-arm planning."""
    station = _make_station_config()
    # Build synthetic curved overhang upper counter + flat lower counter
    low = _surface(315, 555, -427.0)
    y_grid, x_rel = np.mgrid[-290:291:4, 0:180:4]
    edge_curve = 607.0 - 0.0002 * (y_grid ** 2)
    up = np.column_stack(((edge_curve + x_rel).ravel(), y_grid.ravel(), np.full(y_grid.size, -144.0)))
    xyz = np.vstack((low, up))

    # 6 standing bottles (4 left, 2 right) under curved overhang, including tight pair #2/#3
    objs = [
        upright.Upright("lower", np.array([644.0, 268.0, -252.0]), -427.0, cap_clipped=True, neighbor_gap_mm=30.0),
        upright.Upright("lower", np.array([665.0, 185.0, -258.0]), -427.0, cap_clipped=True, neighbor_gap_mm=3.0),
        upright.Upright("lower", np.array([664.0, 124.0, -254.0]), -427.0, cap_clipped=True, neighbor_gap_mm=3.0),
        upright.Upright("lower", np.array([680.0, 48.0, -265.0]), -427.0, cap_clipped=True, neighbor_gap_mm=18.0),
        upright.Upright("lower", np.array([682.0, -37.0, -264.0]), -427.0, cap_clipped=True, neighbor_gap_mm=27.0),
        upright.Upright("lower", np.array([680.0, -145.0, -259.0]), -427.0, cap_clipped=True, neighbor_gap_mm=50.0),
    ]
    bench = upright.Bench(
        lower=-427.0,
        upper=-144.0,
        objects=objs,
        edge_poly=(-0.0002, 0.0, 607.0),
        lip_z=-170.0,
    )
    assert abs(bench.edge_at(0.0) - 607.0) < 0.1
    assert bench.edge_at(260.0) < bench.edge_at(0.0) - 10.0

    scene = SimpleNamespace(stamp=1, xyz=xyz, station=station, head_r=station.head_r, head_t=station.head_t)
    state = dict(
        connected=True,
        serial=TEST_ROBOT_SERIAL,
        motion={"busy": False},
        head=dict(pitch_deg=-50.0, yaw_deg=0.0),
        motion_readiness={"ready": True},
        robot_status=dict(collision_enable=True, collision_enable_valid=True),
        joints=dict(dq=[0.0] * 14, left_deg=DEFAULT_LEFT_ARM_DEG, right_deg=DEFAULT_RIGHT_ARM_DEG),
        grippers=dict(left=dict(opening_mm=0.0), right=dict(opening_mm=0.0)),
        eef=dict(
            left=dict(position_mm=[473.0, 378.0, -275.0], quaternion_xyzw=[-0.015, -0.565, -0.497, 0.659]),
            right=dict(position_mm=[473.0, -378.0, -275.0], quaternion_xyzw=[0.015, -0.565, 0.497, 0.659]),
        ),
    )
    # Plan all 6 bottles and verify dual-arm routing, adaptive jaw opening, and zero-crab-walk heading
    for idx, obj in enumerate(objs):
        p = upright.plan(scene, bench, obj, state)
        assert p.overhang is True and p.ik["ok"] is True
        expected_arm = "left" if idx < 4 else "right"
        assert p.arm == expected_arm
        if obj.neighbor_gap_mm is not None and obj.neighbor_gap_mm < 15.0:
            assert p.open_mm == 65.0
        elif obj.neighbor_gap_mm is not None and obj.neighbor_gap_mm < 25.0:
            assert p.open_mm == 70.0
        # Verify Tier-2 neck fallback activates on deep center reach, Tier-1 deep wrap on normal reach
        if idx in (3, 4):
            assert p.grip_height_mm == 150.0 and p.back_mm >= 34.0
        else:
            assert p.grip_height_mm == 122.0 and p.back_mm <= 31.0

    # Verify all 8 symmetric upper slots (4 left + 4 right) fill cleanly without fragmentation
    # regardless of pick order.
    up_bench = upright.Bench(
        lower=-427.0,
        upper=-144.0,
        objects=[],
        edge_poly=(-0.0002, 0.0, 607.0),
        lip_z=-170.0,
    )
    placed_upper = []
    for y_src in (100.0, -120.0, 250.0, -40.0, 25.0, -210.0, 180.0, -160.0):
        probe_obj = upright.Upright("lower", np.array([640.0, y_src, -250.0]), -427.0)
        up_bench.objects = list(placed_upper) + [probe_obj]
        target, _ = up_bench.landing(xyz, probe_obj)
        for prev in placed_upper:
            assert math.dist(target[:2], prev.top[:2]) >= 75.0
        placed_upper.append(upright.Upright("upper", np.array([target[0], target[1], 35.0]), -144.0))
    assert len(placed_upper) == 8

    # Verify symmetric RIGHT_PARK_DEG transition check
    assert park_transition(upright.PARK_DEG["right"], arm="right") is False
    assert park_transition(DEFAULT_RIGHT_ARM_DEG, arm="right") is None
