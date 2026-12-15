"""PiPER native streams with simulated joint feedback and camera geometry."""

import json
import xml.etree.ElementTree as ET
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
import pytest
import yaml

from agilex.piper.dual.world import WorldCard, geo
from agilex.piper.dual.world.session import Session, observe
from agilex.piper.dual.world.streams import stationary
from common.vendor_runtime import DriverBundle

ROOT = Path(__file__).resolve().parents[1] / "agilex/piper"
K = np.array([[530.0, 0, 320], [0, 530.0, 240], [0, 0, 1]])
WIDTH = 112.0
LEFT = geo.from_pose([-310, 0, 0, 0, 0, 45])
RIGHT = geo.from_pose([310, 0, 0, 0, 0, 132])
BOARD = geo.from_pose([-75, 185, 12, 180, 0, -10])
WRIST = geo.from_pose([35, 6, 42, 2, -8, 1])
FRONT = geo.from_pose([0, 170, 610, 180, 0, 0])


def config(tmp_path):
    cfg = yaml.safe_load((ROOT / "dual/config.yaml").read_text())
    cfg["data_dir"] = str(tmp_path)
    return cfg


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
    session = draft()
    session.clear_poses()
    history = [(t / 10, np.zeros(6)) for t in range(96, 102)]
    p = project(np.linalg.inv(FRONT) @ BOARD)
    session._arm("left", history, 10, 10, p, p)
    with pytest.raises(ValueError, match="重复"):
        session._arm("left", history, 10, 10, p, p)
    with pytest.raises(ValueError, match="变化"):
        session._arm("right", history, 10, 10, p, p + 20)
    with pytest.raises(ValueError, match="同步"):
        session._arm("right", history, 10, 9, p, p)
    history[-1][1][3] = 0.07
    with pytest.raises(ValueError, match="停稳"):
        stationary(history, 10)
    with pytest.raises(ValueError, match="反馈"):
        stationary(history[:1], 10)


def test_public_contract_and_phone_qr(tmp_path):
    card = WorldCard(config(tmp_path), "bench", None)
    bundle = DriverBundle([card])
    spec, resource, pattern = bundle.get_all_tools()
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
    assert spec["title"] == "Dual-arm world calibration"
    assert {"const": "calibration_board", "title": "Calibration board"} in props["action"]["oneOf"]
    assert not {"view", "side"} & props.keys()
    assert [a["const"] for a in props["action"]["oneOf"] if a["const"] not in ("start", "stop", "info")] == [
        "calibration_board",
        "begin",
        "collect_arm",
        "solve",
        "apply",
        "read",
        "convert",
    ]
    for field in ("action", "source", "target"):
        options = props[field]["oneOf"]
        assert [o["const"] for o in options] == props[field]["enum"]
        assert all(o["title"].isascii() and o["title"][0].isupper() for o in options)
    assert set(props["action"]["enum"]) == set(spec["inputSchema"]["x-action-params"])
    with patch.object(card.streams, "subscribe", return_value=ExitStack()) as subscribe:
        bundle.start_all()
        assert bundle.dispatch(card.name, {"action": "start"})["state"] == "ready"
        subscribe.assert_called_once()
        assert bundle.dispatch(card.name, {"action": "stop"})["state"] == "idle"
    assert "move" not in spec["inputSchema"]["properties"]["action"]["enum"]


def test_calibration_board_stream_and_return_to_skeleton(tmp_path):
    card = WorldCard(config(tmp_path), "bench", None)
    bundle = DriverBundle([card])
    with pytest.raises(ValueError, match="Start"):
        card.dispatch("calibration_board", {})
    card.resources = ExitStack()
    detail = {"action": "info", "instance_id": "dual-card"}
    assert bundle.dispatch(card.name, detail)["topic_out"] == card.outputs
    for action in ("read", "begin", "stop"):
        result = bundle.dispatch(card.name, {"action": "calibration_board"})
        assert result["topic_out"] == [{"topic": "/bench/piper/world/board", "format": "image/jpeg"}]
        jpeg = np.frombuffer(card.streams.board_jpeg, np.uint8)
        image = cv2.imdecode(jpeg, cv2.IMREAD_GRAYSCALE)
        assert cv2.QRCodeDetector().detectAndDecode(image)[0] == geo.BOARD_URL
        assert bundle.dispatch(card.name, {"action": "info"})["topic_out"] == card.outputs
        assert bundle.dispatch(card.name, detail)["topic_out"] == [card.board_output, *card.outputs]
        bundle.dispatch(card.name, {"action": action, "width_mm": WIDTH})
        assert bundle.dispatch(card.name, detail)["topic_out"] == card.outputs
        assert card.streams.board_jpeg is None


def test_shared_urdf_and_numeric_monitor(tmp_path):
    card = WorldCard(config(tmp_path), "bench", None)
    bundle = DriverBundle([card])
    assert not bundle.dispatch("model", {})["calibrated"]
    card.session = draft()
    card.dispatch("solve", {})
    card.dispatch("apply", {})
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
    with patch("agilex.piper.dual.world.time.time", return_value=12.1):
        skeleton, values = card.frame()
        assert len(skeleton["joints"]) == 12
        assert {j["name"] for j in skeleton["joints"]} == {
            j.get("name") for j in root.findall("joint[@type='revolute']")
        }
        assert values["左 X (mm)"] != values["右 X (mm)"]
        assert values["左 J1 (°)"] == 5.73
    skeleton, values = card.frame()
    assert skeleton is None and values["左 X (mm)"] is None


def test_capture_continues_without_a_browser(tmp_path):
    card = WorldCard(config(tmp_path), "bench", None)
    card.resources = ExitStack()
    card.dispatch("begin", {"width_mm": WIDTH})
    jpg = cv2.imencode(".jpg", board())[1].tobytes()
    for t in [12, 12.4]:
        with patch("agilex.piper.dual.world.time.time", return_value=t):
            card.streams.images["front"] = (t, jpg)
            card.capture()
    assert "全局1/12" in card.frame()[1]["进度"]
    assert card.dispatch("read", {})["draft"]["images"] == {"front": 1, "left": 0, "right": 0}
    with pytest.raises(ValueError, match="左、右"):
        card.dispatch("collect_arm", {})
    assert card.collecting == "lens"
    card.stop()
    assert card.collecting is None


def test_commit_reload_transform_and_expiry(tmp_path):
    cfg = config(tmp_path)
    card = WorldCard(cfg, "bench", None)
    card.resources = ExitStack()
    with pytest.raises(ValueError):
        card.dispatch("begin", {"width_mm": -1})
    with pytest.raises(ValueError):
        card.dispatch("convert", {"source": "left", "target": "right", "pose_mm_deg": [0] * 6})
    card.session = draft()
    card.dispatch("solve", {})
    assert not card.path.exists()
    card.dispatch("apply", {})
    restored = WorldCard(cfg, "bench", None)
    assert restored.dispatch("info", {})["calibrated"]
    converted = restored.dispatch("convert", {"source": "world", "target": "left", "pose_mm_deg": [0] * 6})
    np.testing.assert_allclose(geo.from_pose(converted["pose_mm_deg"]), np.linalg.inv(LEFT), atol=1e-6)
    restored.resources = ExitStack()
    restored.dispatch("begin", {"width_mm": WIDTH})
    with pytest.raises(ValueError):
        restored.dispatch("apply", {})
    assert restored.dispatch("info", {})["calibrated"]
    msg = {
        "position_unit": "rad",
        "timestamp_ms": 12000,
        "joints": [{"name": f"joint{i}", "q": 0.1 * i} for i in range(6, 0, -1)],
    }
    restored.streams.receive("left", json.dumps(msg))
    with patch("agilex.piper.dual.world.time.time", return_value=12.1):
        arm = restored.dispatch("info", {})["arms"]["left"]
        np.testing.assert_allclose(
            arm["link6_mm_deg"], geo.pose(LEFT @ geo.chain(np.arange(1, 7) * 0.1)[-1]), atol=1e-5
        )
    assert not restored.dispatch("info", {})["arms"]
    with pytest.raises(ValueError):
        restored.dispatch("convert", {"source": "left_camera", "target": "right", "pose_mm_deg": [0] * 6})
    cfg["sources"]["left"] = "/other"
    assert not WorldCard(cfg, "bench", None).dispatch("info", {})["calibrated"]


def test_combined_capture_auto_fits_each_camera_and_shares_the_front(tmp_path):
    card = WorldCard(config(tmp_path), "bench", None)
    card.resources = ExitStack()
    card.dispatch("begin", {"width_mm": WIDTH})
    rng = np.random.default_rng(91)
    observations = {}

    def sample():
        with patch("agilex.piper.dual.world.observe", return_value=observations):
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
    assert set(card.session.cameras) == set(geo.VIEWS)
    assert card.collecting is None
    assert card.frame()[1]["进度"] == "三路内参完成"
    card.dispatch("collect_arm", {})
    pixels = project(np.linalg.inv(FRONT) @ BOARD)
    for t in [10, 10.4]:
        observations = {v: (t, (640, 480), pixels) for v in geo.VIEWS}
        q = [(t - 0.1 * i, np.zeros(6)) for i in range(5, -1, -1)]
        with patch.object(card.streams, "snapshot", return_value=({"left": q, "right": q}, {})):
            sample()
    assert card.session.summary()["poses"] == {"left": 1, "right": 1}
    with pytest.raises(ValueError, match="姿态"):
        card.dispatch("solve", {})
    assert card.collecting == "arm"
    assert "左1/13" in card.frame()[1]["进度"]
    card.stop()


def test_camera_fit_failure_keeps_other_cameras_and_arm_capture_is_independent():
    session = Session(WIDTH)
    pixels = project(np.linalg.inv(FRONT) @ BOARD)
    session.images = {v: [pixels + np.float32(30 * i) for i in range(1, 12)] for v in geo.VIEWS}
    session.previous = {v: (9.6, pixels) for v in geo.VIEWS}
    cameras = draft().cameras
    with patch.object(
        geo, "intrinsics", side_effect=[cameras["front"], ValueError("需要更多角度"), cameras["right"]]
    ):
        session.capture_lenses({v: (10, (640, 480), pixels) for v in geo.VIEWS})
    assert set(session.cameras) == {"front", "right"}
    session.cameras["left"] = cameras["left"]
    session.clear_poses()
    history = [(i / 10, np.zeros(6)) for i in range(95, 101)]
    for t in (9.6, 10):
        session.capture_arms(
            {"left": None, "right": (t, (640, 480), pixels), "front": (t, (640, 480), pixels)},
            {"left": [], "right": history},
        )
    assert session.summary()["poses"] == {"left": 0, "right": 1}
