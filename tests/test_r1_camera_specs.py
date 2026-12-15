"""Tests for unitree/r1/camera_specs.py and R1 offline calibration tool."""

from __future__ import annotations

import ast
import json
import math
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from common import camera_info as C  # noqa: E402
from unitree.r1 import camera_specs  # noqa: E402


def test_default_r1_specs_preserve_truthful_declarations(monkeypatch):
    monkeypatch.delenv("R1_CAMERA_CALIBRATION_PATH", raising=False)
    main_list = camera_specs.declare("camera_main", "/r1/camera/main", "image/jpeg")
    assert len(main_list) == 1
    main_info = C.parse(main_list[0])
    assert main_info.id == "unitree/r1/camera_main"
    assert (main_info.width, main_info.height) == (1280, 720)
    assert main_info.half_fov_rad == 0.888
    assert main_info.source == "measured"
    assert main_info.distortion_model == "unknown"
    assert main_info.K is None and main_info.D is None

    for name in ("camera_left", "camera_right", "camera_depth"):
        port = name.removeprefix("camera_")
        info = C.parse(camera_specs.declare(name, f"/r1/camera/{port}", "image/jpeg")[0])
        assert (info.width, info.height) == (544, 448)
        assert info.source == "unknown"
        assert info.half_fov_rad is None
        assert info.K is None and info.D is None

    assert camera_specs.declare("unknown_cam", "/r1/x", "image/jpeg") == []


def test_r1_calibration_override_supports_pinhole_plumb_bob_and_fisheye(tmp_path, monkeypatch):
    calib_file = tmp_path / "r1_calib.json"
    calib_file.write_text(json.dumps({
        "cameras": {
            "camera_left": {
                "width": 544,
                "height": 448,
                "distortion_model": "plumb_bob",
                "K": [300.0, 0.0, 272.0, 0.0, 305.0, 224.0, 0.0, 0.0, 1.0],
                "D": [0.0, 0.0, 0.0, 0.0, 0.0],
                "measured_on": "2026-12-15",
            },
            "camera_right": {
                "width": 544,
                "height": 448,
                "distortion_model": "plumb_bob",
                "K": [300.0, 0.0, 272.0, 0.0, 305.0, 224.0, 0.0, 0.0, 1.0],
                "D": [-0.15, 0.03, 0.0, 0.0, 0.0],
            },
            "camera_main": {
                "width": 1280,
                "height": 720,
                "distortion_model": "equidistant",
                "K": [520.0, 0.0, 640.0, 0.0, 520.0, 360.0, 0.0, 0.0, 1.0],
                "D": [0.01, -0.002, 0.0, 0.0],
                "source": "measured",
                "measured_on": "chessboard-test",
            },
        }
    }), encoding="utf-8")
    monkeypatch.setenv("R1_CAMERA_CALIBRATION_PATH", str(calib_file))

    left = C.parse(camera_specs.declare("camera_left", "/r1/camera/left", "image/jpeg")[0])
    assert left.distortion_model == "pinhole"
    assert left.source == "derived-from-K"
    assert left.vendor["native_distortion_model"] == "plumb_bob"
    assert left.measured_on == "2026-12-15"
    assert math.isclose(left.half_fov_rad, math.atan(272.0 / 300.0))
    assert math.isclose(left.half_fov_v_rad, math.atan(224.0 / 305.0))

    right = C.parse(camera_specs.declare("camera_right", "/r1/camera/right", "image/jpeg")[0])
    assert right.distortion_model == "unknown"
    assert right.vendor["native_distortion_model"] == "plumb_bob"
    assert list(right.D) == [-0.15, 0.03, 0.0, 0.0, 0.0]

    main = C.parse(camera_specs.declare("camera_main", "/r1/camera/main", "image/jpeg")[0])
    assert main.distortion_model == "equidistant"
    assert main.source == "measured"
    assert main.half_fov_rad is None
    assert main.half_fov_v_rad is None
    assert list(main.D) == [0.01, -0.002, 0.0, 0.0]


def test_r1_calibration_override_rejects_malformed_or_mismatched_entries(tmp_path, monkeypatch):
    bad_json = tmp_path / "broken.json"
    bad_json.write_text("{not valid json", encoding="utf-8")
    monkeypatch.setenv("R1_CAMERA_CALIBRATION_PATH", str(bad_json))
    assert C.parse(camera_specs.declare("camera_left", "/r1/camera/left", "image/jpeg")[0]).source == "unknown"

    mismatch = tmp_path / "bad_entries.json"
    mismatch.write_text(json.dumps({
        "camera_left": {
            "width": 640,
            "height": 480,
            "distortion_model": "pinhole",
            "K": [300.0, 0.0, 272.0, 0.0, 305.0, 224.0, 0.0, 0.0, 1.0],
        },
        "camera_right": {
            "width": 544,
            "height": 448,
            "distortion_model": "pinhole",
            "K": [float("nan"), 0.0, 272.0, 0.0, 305.0, 224.0, 0.0, 0.0, 1.0],
        },
    }, allow_nan=True), encoding="utf-8")
    monkeypatch.setenv("R1_CAMERA_CALIBRATION_PATH", str(mismatch))
    assert C.parse(camera_specs.declare("camera_left", "/r1/camera/left", "image/jpeg")[0]).K is None
    assert C.parse(camera_specs.declare("camera_right", "/r1/camera/right", "image/jpeg")[0]).K is None


def test_r1_calibrate_chessboard_script_parses():
    script = REPO_ROOT / "unitree" / "r1" / "tools" / "calibrate_chessboard.py"
    source = script.read_text(encoding="utf-8")
    tree = ast.parse(source, filename=str(script))
    fn_names = {node.name for node in tree.body if isinstance(node, ast.FunctionDef)}
    assert {"_collect_frames", "main"} <= fn_names
