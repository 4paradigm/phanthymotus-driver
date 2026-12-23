"""PiPER native streams with simulated joint feedback and camera geometry."""

import json
import time
import xml.etree.ElementTree as ET
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np
import pytest
import yaml

from agilex.piper_dual.world import WorldCard, geo
from agilex.piper_dual.world.session import Session, observe
from agilex.piper_dual.world.streams import stationary
from common.vendor_runtime import DriverBundle

ROOT = Path(__file__).resolve().parents[1] / "agilex/piper_dual"
K = np.array([[530.0, 0, 320], [0, 530.0, 240], [0, 0, 1]])
WIDTH = 112.0
LEFT = geo.from_pose([-310, 0, 0, 0, 0, 45])
RIGHT = geo.from_pose([310, 0, 0, 0, 0, 132])
BOARD = geo.from_pose([-75, 185, 12, 180, 0, -10])
WRIST = geo.from_pose([35, 6, 42, 2, -8, 1])
FRONT = geo.from_pose([0, 170, 610, 180, 0, 0])


def config(tmp_path):
    cfg = yaml.safe_load((ROOT / "config.yaml").read_text())
    cfg["data_dir"] = str(tmp_path)
    return cfg


@pytest.mark.parametrize("filename", ["dual_world.json", "dual_cameras.json"])
@pytest.mark.parametrize("body", ['{"sources":', "{}", "null", "[]"])
def test_invalid_calibration_keeps_monitor_available(tmp_path, filename, body):
    path = tmp_path / filename
    path.write_text(body)
    card = WorldCard(config(tmp_path), "bench", None, {})
    info = card.dispatch("info", {})
    assert not info["calibrated"] and not info["saved_cameras"]
    assert filename in card.frame()[1]["提示"]
    assert path.read_text() == body


def test_broken_camera_cache_keeps_applied_world(bench):
    card, _, _, _ = bench
    card.lens_path.write_text(json.dumps({"sources": card.streams.topics, "cameras": {"left": {}}}))
    restored = WorldCard(config(card.path.parent), "bench", None, {})
    assert restored.profile == card.profile
    assert restored.lenses == card.profile
    assert "dual_cameras.json" in restored.notice


def project(matrix):
    return cv2.projectPoints(geo.points(WIDTH), cv2.Rodrigues(matrix[:3, :3])[0], matrix[:3, 3], K, None)[
        0
    ].reshape(-1, 2)


def poses(base):
    rng = np.random.default_rng(47)
    for q in rng.uniform([-1, 0.4, -1.8, -0.6, -0.6, -1], [1, 1.8, -0.1, 0.6, 0.6, 1], (13, 6)):
        fk = geo.chain(q)[-1]
        yield fk, np.linalg.inv(base @ fk @ WRIST) @ BOARD


def draft():
    session = Session(WIDTH)
    session.cameras = {
        s: {"K": K.tolist(), "D": [0.0] * 5, "rms_px": 0.0, "size": [640, 480]} for s in geo.VIEWS
    }
    session.anchor = project(np.linalg.inv(FRONT) @ BOARD)
    session.samples = {"left": list(poses(LEFT)), "right": list(poses(RIGHT))}
    return session


def test_solve_with_independent_validation():
    session = draft()
    session.samples["right"][-1][1][0, 3] += 12
    session.solve()
    result = session.candidate
    assert session.summary()["base_spacing_mm"] == pytest.approx(620)
    np.testing.assert_allclose(result["world_from_base"]["left"], LEFT, atol=1e-6)
    np.testing.assert_allclose(result["world_from_base"]["right"], RIGHT, atol=1e-6)
    np.testing.assert_allclose(result["world_from_front"], FRONT, atol=0.01)
    for side in geo.ARMS:
        np.testing.assert_allclose(result["link6_from_camera"][side], WRIST, atol=1e-6)
        assert len(result["holdout"][side]) == 3
        assert result["holdout"][side][0]["mm"] < 1e-6
    assert result["holdout"]["right"][-1]["mm"] == pytest.approx(12)


def test_need_diverse_poses():
    with pytest.raises(ValueError, match="姿态"):
        geo.hand_eye(list(poses(LEFT))[:4])
    with pytest.raises(ValueError, match="方向"):
        geo.hand_eye([next(poses(LEFT))] * 13)


def test_intrinsics_and_180_degree_board_orientation():
    rng = np.random.default_rng(13)
    images = [
        project(geo.from_pose(rng.uniform([-80, -60, 210, -25, -22, -15], [0, 0, 380, 20, 24, 15])))
        for _ in range(14)
    ]
    camera = geo.intrinsics(images, WIDTH, (640, 480))
    np.testing.assert_allclose(camera["K"], K, atol=0.02)
    with pytest.raises(ValueError):
        geo.intrinsics(images[:4], WIDTH, (640, 480))
    gray = board()
    p = geo.detect(gray)
    np.testing.assert_allclose(p[0], [59.5, 59.5], atol=1)
    np.testing.assert_allclose(
        geo.detect(gray[::-1, ::-1]), [gray.shape[1] - 1, gray.shape[0] - 1] - p, atol=1
    )


def board():
    pattern = np.indices((7, 10)).sum(axis=0) % 2
    return np.pad(np.kron(pattern, np.ones((30, 30))) * 255, 30, constant_values=255).astype(np.uint8)


def test_wrist_fallback_preserves_corner_order_and_rejects_partial_board():
    gray = board()
    with patch.object(cv2, "findChessboardCorners", wraps=cv2.findChessboardCorners) as classic:
        reference = geo.detect(gray)
        classic.assert_not_called()
    with patch.object(cv2, "findChessboardCornersSB", return_value=(False, None)):
        with patch.object(cv2, "cornerSubPix", wraps=cv2.cornerSubPix) as refine:
            np.testing.assert_allclose(geo.detect(gray), reference, atol=0.5)
            refine.assert_called_once()
        flipped = cv2.flip(gray, -1)
        np.testing.assert_allclose(geo.detect(flipped), np.array(gray.shape[::-1]) - 1 - reference, atol=0.5)
        assert geo.detect(gray[:, :200]) is None


def test_wrist_sampling_distinguishes_missed_board_timing_and_drift():
    session = Session(WIDTH)
    pixels = np.zeros((54, 2))
    for stamp, points, reason in (
        (1, None, "Right wrist could not detect"),
        (2, pixels, "two consecutive"),
        (2, pixels, "frames repeated"),
        (2.2, pixels + 2, "corner drift 2.83 px"),
    ):
        with pytest.raises(ValueError, match=reason):
            session._stable("right", (stamp, (640, 480), points))
    assert session._stable("right", (2.4, (640, 480), pixels + 2))[0] == 2.4


def test_automatic_lens_and_arm_sampling():
    session = Session(WIDTH)
    jpg = cv2.imencode(".jpg", board())[1].tobytes()

    def collect(t):
        return session.capture_lenses(observe({"left": (t, jpg)}, ["left"]))["left"]

    collect(10)
    collect(10)
    assert not session.images["left"]
    collect(10.4)
    collect(10.8)
    assert len(session.images["left"]) == 1
    session = Session(WIDTH, draft().cameras)
    history = [(t / 10, np.zeros(6)) for t in range(96, 102)]
    p = project(np.linalg.inv(FRONT) @ BOARD)
    session._arm("left", history, 10, 10, p, p)
    with pytest.raises(ValueError, match="Duplicate pose"):
        session._arm("left", history, 10, 10, p, p)
    with pytest.raises(ValueError, match="Board moved"):
        session._arm("right", history, 10, 10, p, p + 20)
    with pytest.raises(ValueError, match="timestamps differ"):
        session._arm("right", history, 10, 9, p, p)
    history[-1][1][3] = 0.07
    with pytest.raises(ValueError, match="not settled"):
        stationary(history, 10)
    with pytest.raises(ValueError, match="joint feedback"):
        stationary(history[:1], 10)


def test_public_contract_and_phone_qr(tmp_path):
    card = WorldCard(config(tmp_path), "bench", None, {})
    bundle = DriverBundle([card])
    spec, resource, pattern, transform = bundle.get_all_tools()
    assert resource["name"] == "model"
    assert pattern["name"] == "calibration_pattern"
    assert pattern["type"] == "resource"
    assert pattern["topic_out"] == [card.board_output]
    assert bundle.dispatch(pattern["name"], {}) == {"url": geo.BOARD_URL, "topic_out": [card.board_output]}
    assert card.streams.board_jpeg is None
    assert [out["format"] for out in spec["topic_out"]] == ["sensor/skeleton", "data/json"]
    assert "configSchema" not in spec
    assert "x-workbench" not in spec["inputSchema"]
    props = spec["inputSchema"]["properties"]
    assert spec["title"] == "Dual-Arm Joints"
    assert set(props) == {"action", "width_mm"}
    assert props["width_mm"]["default"] == 200 and "A4" in props["width_mm"]["description"]
    assert spec["inputSchema"]["x-action-params"]["auto_calibrate"]["params"] == ["width_mm"]
    options = [a["title"] for a in props["action"]["oneOf"] if a["const"] not in ("start", "stop", "info")]
    assert options == ["Auto Calibrate", "Get Calibration Board", "Stop Calibration"]
    assert transform["type"] == "resource" and transform["name"] == "piper_transform_pose"
    schema = spec["inputSchema"]
    assert schema["x-manual-execution"] and schema["x-is-dangerous"]
    assert schema["x-hooks"]["on_interrupt_all"]["action"] == "stop_calibration"
    assert set(props["action"]["enum"]) == set(schema["x-action-params"])
    with patch.object(card.streams, "subscribe", return_value=ExitStack()) as subscribe:
        bundle.start_all()
        assert bundle.dispatch(card.name, {"action": "start"})["state"] == "ready"
        subscribe.assert_called_once()
        assert bundle.dispatch(card.name, {"action": "stop"})["state"] == "idle"
    assert "move" not in spec["inputSchema"]["properties"]["action"]["enum"]


def test_calibration_board_stream_and_return_to_skeleton(tmp_path):
    card = WorldCard(config(tmp_path), "bench", None, {})
    bundle = DriverBundle([card])
    with pytest.raises(ValueError, match="Start"):
        card.dispatch("calibration_board", {})
    card.resources = ExitStack()
    detail = {"action": "info", "instance_id": "dual-card"}
    assert bundle.dispatch(card.name, detail)["topic_out"] == card.outputs
    for action in ("stop_calibration", "auto_calibrate"):
        result = bundle.dispatch(card.name, {"action": "calibration_board"})
        assert result["topic_out"] == [{"topic": "/bench/piper/world/board", "format": "image/jpeg"}]
        jpeg = np.frombuffer(card.streams.board_jpeg, np.uint8)
        image = cv2.imdecode(jpeg, cv2.IMREAD_GRAYSCALE)
        assert cv2.QRCodeDetector().detectAndDecode(image)[0] == geo.BOARD_URL
        assert bundle.dispatch(card.name, {"action": "info"})["topic_out"] == card.outputs
        assert bundle.dispatch(card.name, detail)["topic_out"] == [card.board_output, *card.outputs]
        bundle.dispatch(card.name, {"action": action, "width_mm": WIDTH})
        if action == "auto_calibrate":
            assert card.session.width == WIDTH
            assert bundle.dispatch(card.name, detail)["topic_out"][0] == card.board_output
            bundle.dispatch(card.name, {"action": "stop_calibration"})
        assert bundle.dispatch(card.name, detail)["topic_out"] == card.outputs
        assert card.streams.board_jpeg is None


def test_shared_urdf_and_numeric_monitor(tmp_path):
    card = WorldCard(config(tmp_path), "bench", None, {})
    bundle = DriverBundle([card])
    assert not bundle.dispatch("model", {})["calibrated"]
    session = draft()
    session.solve()
    card.profile = session.candidate
    model = bundle.dispatch("model", {"topic": card.outputs[0]["topic"]})
    root = ET.fromstring(model["urdf"])
    assert model["calibrated"]
    links = {link.get("name") for link in root.findall("link")}
    assert links - {c.get("link") for c in root.findall("joint/child")} == {"world"}
    assert not {p.get("link") for p in root.findall("joint/parent")} - links
    for side, x in [("left", -0.31), ("right", 0.31)]:
        xyz = root.find(f"joint[@name='{side}_mount']/origin").get("xyz")
        np.testing.assert_allclose(np.fromstring(xyz, sep=" "), [x, 0, 0], atol=1e-6)
        card.streams.receive(
            side,
            json.dumps(
                {
                    "timestamp_ms": 12000,
                    "position_unit": "rad",
                    "joints": [{"name": f"joint{i}", "q": 0.1 * i} for i in range(1, 7)],
                }
            ),
        )
    with patch("agilex.piper_dual.world.time.time", return_value=12.1):
        skeleton, values = card.frame()
        assert len(skeleton["joints"]) == 12
        assert {j["name"] for j in skeleton["joints"]} == {
            j.get("name") for j in root.findall("joint[@type='revolute']")
        }
        assert values["左 X (mm)"] != values["右 X (mm)"]
        assert values["左 J1 (°)"] == 5.73
    with patch("agilex.piper_dual.world.time.time", return_value=12.6):
        card.streams.receive(
            "right",
            json.dumps(
                {
                    "timestamp_ms": 12550,
                    "position_unit": "rad",
                    "joints": [{"name": f"joint{i}", "q": 0.1 * i} for i in range(1, 7)],
                }
            ),
        )
        skeleton, values = card.frame()
        assert skeleton is None and values["左 X (mm)"] is None and values["右 X (mm)"] is not None
    skeleton, values = card.frame()
    assert skeleton is None and values["左 X (mm)"] is None


def test_capture_continues_without_a_browser(tmp_path):
    card = WorldCard(config(tmp_path), "bench", None, {})
    card.resources = ExitStack()
    card.dispatch("auto_calibrate", {})
    jpg = cv2.imencode(".jpg", board())[1].tobytes()
    for t in [12, 12.4]:
        with patch("agilex.piper_dual.world.time.time", return_value=t):
            card.streams.images["front"] = (t, jpg)
            card.capture()
    assert "全局1/8" in card.frame()[1]["进度"]
    assert card.dispatch("info", {})["draft"]["images"] == {"front": 1, "left": 0, "right": 0}
    with pytest.raises(ValueError, match="already running"):
        card.dispatch("auto_calibrate", {})
    assert card.collecting == "lens"
    card.stop()
    assert card.collecting is None


def test_commit_reload_transform_and_expiry(tmp_path):
    cfg = config(tmp_path)
    card = WorldCard(cfg, "bench", None, {})
    card.resources = ExitStack()
    with pytest.raises(ValueError):
        Session(-1)
    with pytest.raises(ValueError):
        card.dispatch("piper_transform_pose", {"source": "left", "target": "right", "pose_mm_deg": [0] * 6})
    card.session = draft()
    card.session.solve()
    card.path.write_text(json.dumps(dict(card.session.candidate, sources=card.streams.topics)))
    restored = WorldCard(cfg, "bench", None, {})
    assert restored.dispatch("info", {})["calibrated"]
    converted = restored.dispatch(
        "piper_transform_pose", {"source": "world", "target": "left", "pose_mm_deg": [0] * 6}
    )
    np.testing.assert_allclose(geo.from_pose(converted["pose_mm_deg"]), np.linalg.inv(LEFT), atol=1e-6)
    restored.resources = ExitStack()

    assert restored.dispatch("info", {})["calibrated"]
    msg = {
        "position_unit": "rad",
        "timestamp_ms": 12000,
        "joints": [{"name": f"joint{i}", "q": 0.1 * i} for i in range(6, 0, -1)],
    }
    restored.streams.receive("left", json.dumps(msg))
    with patch("agilex.piper_dual.world.time.time", return_value=12.1):
        arm = restored.dispatch("info", {})["arms"]["left"]
        np.testing.assert_allclose(
            arm["link6_mm_deg"], geo.pose(LEFT @ geo.chain(np.arange(1, 7) * 0.1)[-1]), atol=1e-5
        )
    assert not restored.dispatch("info", {})["arms"]
    with pytest.raises(ValueError):
        restored.dispatch(
            "piper_transform_pose", {"source": "left_camera", "target": "right", "pose_mm_deg": [0] * 6}
        )
    cfg["sources"]["left"] = "/other"
    assert not WorldCard(cfg, "bench", None, {}).dispatch("info", {})["calibrated"]


def test_combined_capture_auto_fits_each_camera_and_shares_the_front(tmp_path):
    card = WorldCard(config(tmp_path), "bench", None, {})
    card.resources = ExitStack()
    card.dispatch("auto_calibrate", {})
    rng = np.random.default_rng(91)
    observations = {}

    def sample():
        with patch("agilex.piper_dual.world.observe", return_value=observations):
            card.capture()

    t = 100
    for i in range(14):
        projection = project(
            geo.from_pose(rng.uniform([-80, -60, 210, -25, -22, -15], [0, 0, 380, 20, 24, 15]))
        )
        for _ in range(2):
            t += 0.4
            observations = {v: (t, (640, 480), projection) for v in geo.VIEWS}
            if i == 0:
                observations["right"] = None
            sample()
        if i == 0:
            assert card.session.summary()["images"] == {"front": 1, "left": 1, "right": 0}
        if card.collecting is None:
            break
    assert set(card.lenses["cameras"]) == set(geo.VIEWS)
    assert card.collecting is None and card.session is None
    assert card.frame()[1]["状态"] == "Cameras ready"
    card.stop()


def test_reuse_mounts_and_independent_holdouts():
    session = Session(WIDTH, draft().cameras, {s: WRIST.tolist() for s in geo.ARMS})
    moved = RIGHT.copy()
    moved[0, 3] += 40
    session.anchor = project(np.linalg.inv(FRONT) @ BOARD)
    for side, base in zip(geo.ARMS, [LEFT, moved]):
        session.samples[side] = list(poses(base))[:6]
    last = session.samples["right"].pop()
    with pytest.raises(ValueError, match="6 个姿态"):
        session.solve()
    session.samples["right"].append(last)
    last[1][0, 3] += 12
    session.solve()
    assert session.candidate["base_spacing_mm"] == pytest.approx(660)
    assert session.candidate["holdout"]["right"][-1]["mm"] == pytest.approx(12)
    assert session.candidate["link6_from_camera"] == session.mounts
    with pytest.raises(ValueError, match="Right wrist resolution changed"):
        session._stable("right", (1, (1280, 720), board()))


def test_camera_progress_survives_restart_and_identifies_missing_tilt(tmp_path):
    cfg = config(tmp_path)
    card = WorldCard(cfg, "bench", None, {})
    card.resources = ExitStack()
    card.dispatch("auto_calibrate", {})
    pixels = project(np.linalg.inv(FRONT) @ BOARD)
    for v in geo.VIEWS:
        card.session.images[v] = [pixels + np.float32(i * 16) for i in range(1, 8)]
        card.session.previous[v] = (9.6, pixels)
    cameras = draft().cameras
    observations = {v: (10, (640, 480), pixels) for v in geo.VIEWS}
    with (
        patch("agilex.piper_dual.world.observe", return_value=observations),
        patch.object(
            geo, "intrinsics", side_effect=[cameras["front"], cameras["left"], ValueError("补角度")]
        ),
    ):
        card.capture()
    assert "右8张，补倾角" in card.frame()[1]["进度"]
    assert not card.path.exists()
    restored = WorldCard(cfg, "bench", None, {})
    restored.resources = ExitStack()
    restored.dispatch("auto_calibrate", {})
    state = restored.dispatch("info", {})
    assert set(state["saved_cameras"]) == {"front", "left"}
    with patch("agilex.piper_dual.world.observe", return_value={}) as observed:
        restored.capture()
        observed.assert_called_once_with({}, ["right"])
    assert restored.notice == "Check camera streams: right"
    cfg["sources"]["left"] = "/replacement"
    assert not WorldCard(cfg, "bench", None, {}).dispatch("info", {})["saved_cameras"]


@pytest.fixture
def bench(tmp_path, monkeypatch):
    """Station with projected camera corners and two independent Arm control tasks."""
    from agilex.piper_dual.world import automatic as auto

    card = WorldCard(config(tmp_path), "bench", None, {})
    card.resources = ExitStack()
    initial = draft()
    initial.solve()
    profile = dict(initial.candidate, width_mm=200.0, sources=card.streams.topics)
    angles = [
        [0, 70, -70, 0, 38, 0],
        [0, 70, -70, 0, 38, 7],
        [0, 70, -70, 8, 38, 7],
        [0, 75, -70, 8, 38, 0],
        [0, 75, -64, 0, 38, 0],
        [0, 68, -65, 0, 38, -7],
        [0, 68, -65, -12, 38, -7],
        [0, 69, -71, -5, 38, -12],
        [0, 70, -74, 5, 38, 6],
    ]
    u = geo.chain(np.deg2rad(angles[0]))[-1]
    bases = {"left": LEFT, "right": RIGHT}
    mounts = {
        s: np.linalg.inv(bases[s] @ u) @ BOARD @ geo.from_pose([80, 50, -520, 0, 0, 0]) for s in geo.ARMS
    }
    profile["link6_from_camera"] = {s: v.tolist() for s, v in mounts.items()}
    card.path.write_text(json.dumps(profile))
    card.lenses = card.profile = profile

    def pixels(m):
        return cv2.projectPoints(geo.points(200), cv2.Rodrigues(m[:3, :3])[0], m[:3, 3], K, None)[0].reshape(
            -1, 2
        )

    front = pixels(np.linalg.inv(FRONT) @ BOARD)
    station = {
        "sources": card.streams.topics,
        "accepted": True,
        "reuse_mounts": True,
        "front_corners_px": front[[0, 8, 53, 45]].tolist(),
        "arms": {s: {"serial": s, "joints_deg": angles[:6]} for s in geo.ARMS},
    }
    card.route_path.write_text(json.dumps(station))
    current = {s: angles[0] for s in geo.ARMS}
    calls = []

    def snapshot(now):
        return (
            {s: [(now - 0.1 * i, np.deg2rad(q)) for i in range(6, -1, -1)] for s, q in current.items()},
            {s: (now, b"") for s in geo.VIEWS},
        )

    def observe(images, views):
        results = {}
        for s in views:
            if s == "front":
                p = front
            else:
                fk = geo.chain(np.deg2rad(current[s]))[-1]
                p = pixels(np.linalg.inv(bases[s] @ fk @ mounts[s]) @ BOARD)
            results[s] = (images[s][0], (640, 480), p)
        return results

    class TestArm:
        opening = 0
        moving = False

        def __init__(self, side):
            self.side = side

        def snapshot(self):
            return {
                "connected": True,
                "fresh": True,
                "motion_enabled": True,
                "gripper": {"error_code": 0, "width_mm": self.opening},
                "enabled": [True] * 6,
                "control_mode": "CAN_CTRL(0x1)",
                "joints_deg": current[self.side],
                "busy": self.moving,
                "joint_limits_deg": [[-150, 150]] * 6,
                "faults": {
                    "arm_status": "NORMAL",
                    "error_code": 0,
                    "motor_faults": [],
                    "teach_status": "DISABLED",
                },
                "serial": self.side,
            }

        def verify_idle(self):
            assert not self.moving

        def interrupt(self):
            if self.moving:
                calls.append((self.side, "stop"))

        def move(self, q, watch):
            self.moving = True
            try:
                current[self.side] = q
                calls.append((self.side, q))
                card.cancel.wait(0.1)
                watch()
            finally:
                self.moving = False

    card.controllers = {s: TestArm(s) for s in geo.ARMS}
    tick = iter(range(100000))
    monkeypatch.setattr(auto, "time", SimpleNamespace(time=time.time, monotonic=lambda: next(tick) / 20))
    monkeypatch.setattr(auto, "observe", observe)
    monkeypatch.setattr(card.streams, "snapshot", snapshot)
    monkeypatch.setattr(card.cancel, "wait", lambda timeout: False)
    monkeypatch.setattr(card, "acp_complete", lambda *args: {"ok": True})
    return card, station, calls, angles


@pytest.mark.parametrize("reuse", [True, False])
def test_automatic_round_trip_and_reload(bench, reuse):
    card, station, calls, angles = bench
    if not reuse:
        card.profile = None
        for device in station["arms"].values():
            device["joints_deg"] = angles
        card.route_path.write_text(json.dumps(station))
    result = DriverBundle([card]).dispatch(card.name, {"action": "auto_calibrate"})
    assert result["state"] in {"completed", "running"}
    card.completions.wait()
    assert card.phase == "Calibration successful", card.notice
    route = angles[:6] if reuse else angles
    assert calls == [(s, row) for s in geo.ARMS for row in route[1:] + route[-2::-1]]
    restored = WorldCard(config(card.path.parent), "bench", None, {})
    assert restored.profile["base_spacing_mm"] == pytest.approx(620, abs=0.01)
    assert all(len(rows) == 3 for rows in restored.profile["holdout"].values())
    assert card.frame()[1]["状态"] == "Calibration successful"


@pytest.mark.parametrize("mode", ["setup", "preview"])
def test_camera_setup_and_preview_return_without_pending_action(bench, mode):
    card, _, calls, _ = bench
    if mode == "setup":
        card.lenses = {}
    else:
        card.route_path.unlink()
    result = DriverBundle([card]).dispatch(card.name, {"action": "auto_calibrate"})
    assert result["state"] == mode and "action_id" not in result
    assert not card.completions.snapshot() and not calls
    assert card.collecting == ("lens" if mode == "setup" else None)


def test_auto_refuses_uncommissioned_or_unready_station(bench):
    card, station, calls, _ = bench
    card.route_path.unlink()
    result = card.dispatch("auto_calibrate", {})
    assert result["state"] == "preview" and result["width_mm"] == 200
    assert card.frame()[1]["状态"] == "Preview only"
    assert card.detail_frame().startswith(b"\xff\xd8")
    assert "No motion" in card.frame()[1]["提示"]
    card.dispatch("stop_calibration", {})
    station["arms"]["right"]["serial"] = "other"
    card.route_path.write_text(json.dumps(station))
    with pytest.raises(RuntimeError, match="binding"):
        card.dispatch("auto_calibrate", {})
    assert not calls


def test_cancel_during_waypoint_stops_once_and_preserves_profile(bench, monkeypatch):
    card, _, calls, _ = bench
    old = card.path.read_bytes()

    def cancel(timeout):
        if calls:
            card.dispatch("stop_calibration", {})

    monkeypatch.setattr(card.cancel, "wait", cancel)
    with card.operation(card.name, "auto_calibrate"), pytest.raises(RuntimeError, match="cancelled"):
        card.dispatch_sync(
            "auto_calibrate", {"station": json.loads(card.route_path.read_text()), "width_mm": 200}
        )
    assert card.phase == "Calibration cancelled"
    assert len(calls) == 2 and calls[-1] == ("left", "stop")
    assert card.path.read_bytes() == old


def test_holdout_limits_and_failed_result_preserve_profile(bench):
    from agilex.piper_dual.world.automatic import validate

    card, station, _, _ = bench
    original = card.path.read_bytes()
    rows = {s: [{"mm": 30.0, "deg": 3.0} for i in range(3)] for s in geo.ARMS}
    validate({"holdout": rows})
    for key, value in [("mm", 30.1), ("deg", 3.1)]:
        rows["right"][2][key] = value
        with pytest.raises(ValueError, match="right validation"):
            validate({"holdout": rows})
        rows["right"][2][key] = 0
    rows["left"][0]["mm"] = 32
    with (
        patch.object(geo, "solve", return_value={"holdout": rows}),
        pytest.raises(ValueError, match="exceeds limits"),
    ):
        card.dispatch_sync("auto_calibrate", {"station": station, "width_mm": 200})
    assert card.path.read_bytes() == original
    assert card.phase == "Calibration failed"


@pytest.mark.parametrize(
    "problem",
    [
        "disabled",
        "outside_limits",
        "wrong_start",
        "open_gripper",
        "missing_board",
        "camera_stale",
        "shifted_board",
    ],
)
def test_failed_preflight_never_submits_a_target(bench, monkeypatch, problem):
    from agilex.piper_dual.world import automatic

    card, station, calls, _ = bench
    arm = card.controllers["left"]
    read = arm.snapshot

    def status():
        state = read()
        if problem == "disabled":
            state["motion_enabled"] = False
        if problem == "outside_limits":
            state["joint_limits_deg"][4][1] = 20
        if problem == "wrong_start":
            state["joints_deg"] = [0] * 6
        if problem == "open_gripper":
            state["gripper"]["width_mm"] = 40
        return state

    monkeypatch.setattr(arm, "snapshot", status)
    if problem == "camera_stale":
        monkeypatch.setattr(card.streams, "snapshot", lambda now: ({}, {}))
    if problem == "missing_board":
        monkeypatch.setattr(automatic, "observe", lambda *a: {"front": None})
    if problem == "shifted_board":
        station["front_corners_px"][0][0] += 50
        card.route_path.write_text(json.dumps(station))
    with pytest.raises(RuntimeError):
        card.dispatch_sync("auto_calibrate", {"station": station, "width_mm": 200})
    assert not calls


def test_last_wrist_pose_timeout_reports_intermittent_detections_and_keeps_profile(bench, monkeypatch):
    from agilex.piper_dual.world import automatic

    card, station, calls, _ = bench
    saved = card.path.read_bytes()
    observe = automatic.observe
    count = 0

    def intermittent(images, views):
        nonlocal count
        detections = observe(images, views)
        if len(calls) == 15 and "right" in views:
            count += 1
            if count % 2:
                detections["right"] = (*detections["right"][:2], None)
        return detections

    monkeypatch.setattr(automatic, "observe", intermittent)
    with pytest.raises(RuntimeError, match="Right arm, pose 6/6 timed out. Right wrist"):
        card.dispatch_sync("auto_calibrate", {"station": station, "width_mm": 200})
    assert count > 2 and len(calls) == 15
    assert f"Right wrist detected the board in {count // 2}/{count} checks" in card.frame()[1]["提示"]
    assert card.path.read_bytes() == saved


def test_unconfirmed_hold_stops_sequence_and_warns_operator(bench, monkeypatch):
    from agilex.piper_dual.hardware import StopUnconfirmed

    card, station, calls, _ = bench
    saved = card.path.read_bytes()

    def interrupted(target, watch):
        calls.append("interrupted")
        raise StopUnconfirmed("feedback lost")

    monkeypatch.setattr(card.controllers["left"], "move", interrupted)
    with pytest.raises(StopUnconfirmed):
        card.dispatch_sync("auto_calibrate", {"station": station, "width_mm": 200})
    assert calls == ["interrupted"]
    assert card.path.read_bytes() == saved
    assert card.phase == "Stop unconfirmed"


@pytest.mark.parametrize("arguments", [{}, {"width_mm": None}, {"width_mm": ""}])
def test_blank_width_uses_a4_and_camera_setup_can_be_stopped(bench, arguments):
    card, _, calls, _ = bench
    card.lenses = {}
    original = card.path.read_bytes()
    assert card.dispatch("auto_calibrate", arguments)["state"] == "setup"
    assert card.session.width == 200 and card.frame()[1]["棋盘 (mm)"] == 200
    result = card.dispatch("stop_calibration", {})
    assert result["calibration_status"] == "Camera setup stopped"
    assert not calls and card.session is None and card.collecting is None
    assert card.detail_frame() is None and card.path.read_bytes() == original


def test_wide_front_guide_preserves_aspect_ratio_and_margins():
    from agilex.piper_dual.world.guide import guide_frame

    image = np.full((360, 640, 3), 255, np.uint8)
    jpeg = cv2.imencode(".jpg", image)[1].tobytes()
    frame = guide_frame((0, jpeg), "Place the board", "", "", 200)
    gray = cv2.imdecode(np.frombuffer(frame, np.uint8), cv2.IMREAD_GRAYSCALE)[54:534]
    assert gray.shape == (480, 640)
    assert np.all(gray[60:420] > 245)
    assert np.all(gray[:60] < 40) and np.all(gray[420:] < 40)


@pytest.mark.parametrize("width", [0, -10, False, "200", float("nan"), float("inf")])
def test_invalid_width_never_arms(bench, width):
    card, _, calls, _ = bench
    with pytest.raises(ValueError):
        card.dispatch("auto_calibrate", {"width_mm": width})
    assert not calls and card.collecting is None


def test_preview_works_without_motion_or_saving(bench, monkeypatch):
    card, station, calls, _ = bench
    station["accepted"] = False
    card.route_path.write_text(json.dumps(station))
    saved = card.path.read_bytes()
    state = card.dispatch("auto_calibrate", {"width_mm": 137.5})
    assert state["state"] == "preview" and state["width_mm"] == 137.5
    assert card.dispatch("info", {"instance_id": "one"})["topic_out"][0] == card.board_output
    assert card.dispatch("info", {})["topic_out"] == card.outputs
    assert card.detail_frame().startswith(b"\xff\xd8")
    assert card.frame()[1]["棋盘 (mm)"] == 137.5
    assert "front" in card.frame()[1]["进度"]
    jpeg = cv2.imencode(".jpg", board())[1].tobytes()
    monkeypatch.setattr(
        card.streams, "snapshot", lambda t: ({"left": [], "right": []}, {v: (t, jpeg) for v in geo.VIEWS})
    )
    assert card.detail_frame()
    assert "visible in all three" in card.frame()[1]["进度"]
    card.dispatch("stop_calibration", {})
    assert card.detail_frame() is None and card.path.read_bytes() == saved and not calls


@pytest.mark.parametrize("cause", ["stop", "occlusion", "movement", "frozen", "permission"])
def test_countdown_interrupt_never_moves(bench, monkeypatch, cause):
    from agilex.piper_dual.world import automatic

    card, station, calls, _ = bench
    old = card.path.read_bytes()
    observe_original = automatic.observe
    arm = card.controllers["right"]
    original = arm.snapshot

    def detect(images, views):
        detected = observe_original(images, views)
        if card.phase == "Motion countdown":
            t, size, points = detected["right"]
            if cause == "occlusion":
                detected["right"] = None
            if cause == "movement":
                detected["right"] = t, size, points + 8
            if cause == "frozen":
                detected["right"] = t - 1, size, points
            if cause == "stop":
                card.dispatch("stop_calibration", {})
        return detected

    def read():
        response = original()
        if cause == "permission" and card.phase == "Motion countdown":
            response["motion_enabled"] = False
        return response

    monkeypatch.setattr(automatic, "observe", detect)
    monkeypatch.setattr(arm, "snapshot", read)
    with (
        card.operation(card.name, "auto_calibrate"),
        pytest.raises(RuntimeError, match="cancelled|permission"),
    ):
        card.dispatch_sync("auto_calibrate", {"station": station, "width_mm": 200})
    assert calls == [] and card.path.read_bytes() == old


def test_no_commands_until_board_visible_stable_and_five_seconds_elapsed(bench, monkeypatch):
    from agilex.piper_dual.world import automatic

    card, station, calls, _ = bench
    real = automatic.observe
    clock = 0.0
    phases = []

    def observe(images, views):
        result = real(images, views)
        if clock < 1:
            result["left"] = None
        return result

    def tick(delay):
        nonlocal clock
        phases.append((card.phase, card.progress, clock, len(calls)))
        clock += delay

    monkeypatch.setattr(automatic.time, "monotonic", lambda: clock)
    monkeypatch.setattr(automatic, "observe", observe)
    monkeypatch.setattr(card.cancel, "wait", tick)
    card.dispatch_sync("auto_calibrate", {"station": station, "width_mm": 200})
    steps = [(n, t, c) for name, n, t, c in phases if name == "Motion countdown"]
    assert [*dict.fromkeys(n for n, t, c in steps)] == ["5 s", "4 s", "3 s", "2 s", "1 s"]
    assert all(not c for _, _, c in steps)
    assert min(t for name, n, t, c in phases if c) - steps[0][1] >= 5
    assert steps[0][1] > 1


@pytest.fixture
def search_station(bench, monkeypatch):
    from agilex.piper_dual.world import automatic

    card, station, calls, angles = bench
    snap, detect = card.streams.snapshot, automatic.observe
    for side, device in station["arms"].items():
        device["find_board_deg"] = [angles[0], [*angles[0][:5], -1]]
        device["joints_deg"][0] = [*angles[0][:5], -2]
        device["empty_gripper_mm"] = 42
        card.controllers[side].opening = 42

    def snapshot(now):
        joints, images = snap(now)
        for s in geo.ARMS:
            gray = np.zeros((480, 640), np.uint8)
            pixels = detect(images, [s])[s][2]
            for x, y in np.rint(pixels).astype(int):
                cv2.rectangle(gray, (x - 3, y - 3), (x + 3, y + 3), 255, -1)
            images[s] = (now, cv2.imencode(".jpg", gray)[1].tobytes())
        return joints, images

    def partial(images, names):
        out = detect(images, names)
        for s in geo.ARMS:
            if s in out and sum(arm == s for arm, _ in calls) < 2:
                out[s] = (*out[s][:2], None)
        return out

    monkeypatch.setattr(card.streams, "snapshot", snapshot)
    monkeypatch.setattr(automatic, "observe", partial)
    return card, station, calls


def test_auto_finds_both_wrists_then_reuses_sampling_start(search_station):
    card, station, calls = search_station
    args = {"station": station, "width_mm": 200}
    with card.operation(card.name, "auto_calibrate"):
        result = card.dispatch_sync("auto_calibrate", args)
    assert result["state"] == "completed"
    assert [s for s, _ in calls] == ["right"] * 2 + ["left"] * 12 + ["right"] * 10
    assert calls[-1][1] == station["arms"]["right"]["joints_deg"][0]
    assert result["base_spacing_mm"] == pytest.approx(620, abs=0.01)
    with card.operation(card.name, "auto_calibrate"):
        card.dispatch_sync("auto_calibrate", args)
    assert [s for s, _ in calls[24:]] == ["left"] * 10 + ["right"] * 10


@pytest.mark.parametrize("problem", ["grip", "pose", "jump", "blank", "right_lost", "stop", "front_lost"])
def test_search_interlocks_keep_original_profile(search_station, monkeypatch, problem):
    from agilex.piper_dual.world import automatic

    card, station, calls = search_station
    original = card.path.read_bytes()
    if problem == "grip":
        station["arms"]["left"]["empty_gripper_mm"] = 40
    if problem == "pose":
        station["arms"]["left"]["find_board_deg"] = [[0, 70, -70, 0, 38, -1.8]]
    if problem == "jump":
        station["arms"]["right"]["find_board_deg"].pop()
    if problem == "blank":
        monkeypatch.setattr(automatic, "decode", lambda data: np.zeros((480, 640), np.uint8))
    observe_initial = automatic.observe

    def observe_changed(images, names):
        views = observe_initial(images, names)
        if problem == "right_lost" and card.phase == "Finding board: left wrist" and "right" in views:
            views["right"] = (*views["right"][:2], None)
        if problem == "front_lost" and card.phase == "Motion countdown":
            views["front"] = None
        return views

    def cancel(timeout):
        if problem == "stop" and calls:
            card.dispatch("stop_calibration", {})

    monkeypatch.setattr(automatic, "observe", observe_changed)
    monkeypatch.setattr(card.cancel, "wait", cancel)
    with card.operation(card.name, "auto_calibrate"), pytest.raises((ValueError, RuntimeError)):
        card.dispatch_sync("auto_calibrate", {"station": station, "width_mm": 200})
    if problem == "stop":
        assert len(calls) == 2 and calls[-1] == ("right", "stop")
    elif problem == "right_lost":
        assert [s for s, _ in calls] == ["right", "right"]
    else:
        assert calls == []
    assert card.path.read_bytes() == original


def test_paired_runtime_round_trip_uses_only_local_sdk_handles(bench, monkeypatch):
    from agilex.piper_dual import hardware
    from agilex.piper_dual.main import build_plugins
    from test_piper_unified import fast_execute
    from test_piper_intent import IntentDriver

    card, station, calls, angles = bench
    cfg = config(card.path.parent)
    monkeypatch.setattr(hardware, "adapter_serial", {"can_a": "left", "can_b": "right"}.get)
    monkeypatch.setattr(hardware, "execute_target", fast_execute)
    monkeypatch.setenv("PIPER_MOTION_ENABLED", "1")
    for side in geo.ARMS:
        cfg["arms"][side]["data_dir"] = str(card.path.parent / side)
    plugins = build_plugins(cfg, "bench", None)
    world = plugins[-1]
    world.resources = ExitStack()
    world.streams = card.streams
    monkeypatch.setattr(world.cancel, "wait", lambda duration: False)

    def connect(side):
        arm = world.controllers[side]
        arm.factory = IntentDriver
        sdk = arm.connected().arm
        sdk.raw = tuple(1000 * q for q in angles[0])
        sdk.width = 0
        record = sdk.JointCtrl

        def follow(*raw):
            record(*raw)
            card.controllers[side].move([q / 1000 for q in raw], lambda: None)

        sdk.JointCtrl = follow
        return sdk

    try:
        devices = [connect(side) for side in geo.ARMS]
        with world.operation(world.name, "auto_calibrate"):
            result = world.dispatch_sync("auto_calibrate", {"station": station, "width_mm": 200})
        assert result["state"] == "completed"
        assert [side for side, _ in calls] == ["left"] * 10 + ["right"] * 10
        assert all(sdk.raw == tuple(1000 * q for q in angles[0]) for sdk in devices)
    finally:
        DriverBundle(plugins).stop_all()
