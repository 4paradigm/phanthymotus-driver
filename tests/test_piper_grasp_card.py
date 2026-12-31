"""Exercise the live adapter with synthetic frames and only passive feedback."""

import json
import sys
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest

pytest.importorskip("cv2")

from agilex.piper.grasp_anything import card
from agilex.piper.grasp_anything.capture import aligned_pair
from agilex.piper.grasp_anything.kinematics import HOME, TCP
from agilex.piper.grasp_anything.samples import CASES, render
from common.vendor_runtime import DriverBundle


def setup_case(name="ball"):
    f = render(*CASES[name])
    cfg = {
        "enabled": True,
        "serial": "test",
        "rgb_instance": "a",
        "depth_instance": "b",
        "calibration_id": "bench",
        "base_from_camera": f["base_from_camera"].tolist(),
        "tcp_mm": TCP.tolist(),
        "opening_mm": [0, 70],
        "table_z_mm": 0,
        "obstacles_mm": f["obstacles_mm"].tolist(),
    }
    pair = {
        "rgb": f["rgb"],
        "depth_mm": f["depth_mm"],
        "K": f["K"],
        "stream": 1,
        "generation": (2, 3),
        "stamp_ns": 123,
        "frames": (1, 2),
        "skew_ms": 3,
    }
    state = {
        "connected": True,
        "busy": False,
        "fresh": True,
        "joints_deg": np.degrees(HOME).tolist(),
        "gripper": {"width_mm": 12},
        "joint_limits_deg": [[-180, 180]] * 6,
    }

    def read():
        state["feedback_time"] = state["gripper"]["feedback_time"] = time.time()
        return state

    def camera(serial, rgb, depth):
        assert (serial, rgb, depth) == ("test", "a", "b")
        return dict(received=time.monotonic(), **pair)

    plugin = card.GraspPreview(
        NS(config={}, read_monitor_snapshot=read), NS(aligned_snapshot=camera), cfg
    )
    return plugin, f, state, pair


@pytest.mark.parametrize("name", list(CASES))
def test_same_frame_via_driver(name):
    plugin, f, _state, _pair = setup_case(name)
    bundle = DriverBundle([plugin])

    def call(action, **args):
        return bundle.dispatch("grasp_anything", dict(action=action, **args))

    obs = call("observe")
    assert obs["state"] == "OBSERVED" and obs["image_jpeg_base64"]
    key = obs["observation_id"]
    result = call("preview", observation_id=key, target_id=2 if name == "cup_blocked" else 1)
    offline = card.preview(f, initial_width=12)
    assert result["state"] == offline["state"], result.get("reason")
    assert result["selected"] == offline["selected"]
    assert result["executable"] is result["executed"] is False
    if result["path"]:
        assert result["path"][0]["width_mm"] == 12
        np.testing.assert_allclose(
            [p["joints_rad"] for p in result["path"]],
            [p["joints_rad"] for p in offline["path"]],
            atol=1e-7,
        )
    assert call("preview", observation_id=key, target_id=1)["reason"] == "UNKNOWN_OBSERVATION"
    assert call("execute")["state"] == "REJECTED"
    json.dumps(result, allow_nan=False)


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("stream", "SOURCE_CHANGED"),
        ("generation", "SOURCE_CHANGED"),
        ("calibration", "SOURCE_CHANGED"),
        ("stale", "STALE_CAMERA"),
        ("moved", "START_CHANGED"),
        ("scene", "SCENE_CHANGED"),
        ("expired", "OBSERVATION_EXPIRED"),
        ("busy", "ARM_FEEDBACK_UNAVAILABLE"),
        ("missing", "MISSING_CONFIGURATION"),
        ("tool", "TOOL_MODEL_MISMATCH"),
        ("stamp", "DETECTION_FRAME_MISMATCH"),
        ("fault", "DEVICE_FAULT"),
    ],
)
def test_invalidated(fault, reason):
    p, f, state, pair = setup_case()
    key = p.dispatch("observe", {})["observation_id"]
    args = {"observation_id": key, "target_id": 1}
    if fault in ("generation", "stream"):
        pair[fault] = 42
    if fault == "calibration":
        p.cfg["calibration_id"] = "new"
    if fault == "stale":
        p.camera.aligned_snapshot = lambda *a: dict(pair, received=time.monotonic() - 1)
    if fault == "moved":
        state["joints_deg"][1] += 2
    if fault == "scene":
        f["depth_mm"][10, 10] -= 40
    if fault == "expired":
        p.snap["received"] -= 20
    if fault == "busy":
        state["busy"] = True
    if fault == "missing":
        del p.cfg["base_from_camera"]
    if fault == "tool":
        p.cfg["tcp_mm"] = [0, 0, 0]
    if fault == "stamp":
        args["image_stamp_ns"] = "122"
    if fault == "fault":
        state["gripper"]["error_code"] = 1
    result = p.dispatch("preview", args)
    assert result["state"] == "REJECTED" and reason in result["reason"]
    assert p.snap is None


def test_recheck_after_planning(monkeypatch):
    p, f, *_ = setup_case()
    obs = p.dispatch("observe", {})

    def changed(*args, **kwargs):
        f["depth_mm"][1, 2] -= 10
        return {"selected": None}

    monkeypatch.setattr(card, "preview", changed)
    result = p.dispatch("preview", {"observation_id": obs["observation_id"], "pixel": "[240,275]"})
    assert result["reason"] == "SCENE_CHANGED"


def test_external_box_and_ambiguous_selection():
    p, *_ = setup_case("ball_detour")
    for box, expected in [([0, 0, 640, 480], "REJECTED"), ([210, 250, 70, 60], "PREVIEW")]:
        obs = p.dispatch("observe", {})
        result = p.dispatch(
            "preview",
            {
                "observation_id": obs["observation_id"],
                "bbox_xywh": json.dumps(box),
                "image_stamp_ns": obs["image_stamp_ns"],
            },
        )
        assert result["state"] == expected


def test_native_pair_units_and_sync():
    rgb, depth = Mock(), Mock()
    rgb.get_frame_timestamp_domain.return_value = depth.get_frame_timestamp_domain.return_value = 1
    rgb.get_timestamp.return_value = 11
    depth.get_timestamp.return_value = 12
    rgb.get_data.return_value = np.array([[[0, 1, 2]]], np.uint8)
    depth.get_data.return_value = np.array([[4000]], np.uint16)
    rgb.profile.as_video_stream_profile().get_intrinsics.return_value = NS(
        fx=900, fy=900, ppx=0, ppy=0, coeffs=[0] * 5
    )
    fs = NS(get_color_frame=lambda: rgb, get_depth_frame=lambda: depth)
    align = NS(process=lambda frames: fs)
    pair = aligned_pair(fs, align, 0.00025, 1, 2, 3)
    assert pair["depth_mm"].item() == 1000
    assert pair["rgb"].tolist() == [[[2, 1, 0]]]
    depth.get_timestamp.return_value = 99
    with pytest.raises(ValueError, match="UNSYNCED"):
        aligned_pair(fs, align, 0.001, 1, 2, 3)


def test_replay_returned_plan(tmp_path, monkeypatch):
    from agilex.piper.grasp_anything.__main__ import main

    p, *_ = setup_case("cup_detour")
    key = p.dispatch("observe", {})["observation_id"]
    result = p.dispatch("preview", {"observation_id": key, "target_id": 1})
    path = tmp_path / "plan.json"
    path.write_text(json.dumps(result), encoding="utf-8")
    monkeypatch.setattr(sys, "argv", ["preview", "--plan", str(path), "--output", str(tmp_path)])
    main()
    html = (tmp_path / "index.html").read_text(encoding="utf-8")
    assert key in html and result["view"]["overlay"] in html
    assert result["view"]["points"] and result["path"]


def test_session_rejects_replaced_instance():
    pytest.importorskip("fcntl")
    from agilex.piper.ext_camera import SharedRealSenseSession, _Route

    session = SharedRealSenseSession("test", "123")
    now = time.monotonic()
    session._monitor = NS(is_alive=lambda: True)
    session._routes = {"a": _Route("rgb", now, 2, 1, now), "b": _Route("depth", now, 3, 1, now)}
    session._status = {
        "aligned": {"stamp_ns": 1},
        "routes": {"a": {"generation": 2}, "b": {"generation": 3}},
    }
    assert session.aligned_snapshot("a", "b")["generation"] == (2, 3)
    session._routes["a"].generation += 1
    with pytest.raises(ValueError, match="CAMERA_ROUTE_CHANGED"):
        session.aligned_snapshot("a", "b")


def test_deployment_limits_and_clear():
    plugin, _, state, _ = setup_case()
    plugin.cfg["opening_mm"] = [0, 50]
    obs = plugin.dispatch("observe", {})
    result = plugin.dispatch("preview", {"observation_id": obs["observation_id"], "target_id": 1})
    assert result["state"] == "NO_FEASIBLE_PATH"
    assert all(c["reason"] == "WIDTH_EXCEEDED" for c in result["candidates"])
    plugin.cfg["opening_mm"] = [0, 70]
    state["joint_limits_deg"][0] = [27, 29]
    obs = plugin.dispatch("observe", {})
    result = plugin.dispatch("preview", {"observation_id": obs["observation_id"], "target_id": 1})
    assert result["state"] == "NO_FEASIBLE_PATH"
    assert any(c["reason"] == "JOINT_LIMIT" for c in result["candidates"])
    plugin.dispatch("observe", {})
    assert plugin.dispatch("clear", {})["state"] == "CLEARED" and not plugin.snap


def test_opt_in_build():
    pytest.importorskip("fcntl")
    from agilex.piper.device import build_plugins

    p, *_ = setup_case()
    plugins = build_plugins({"grasp_anything": p.cfg}, "bench", None)
    try:
        assert plugins[-1].runtime is plugins[0] and plugins[-1].camera is plugins[-2]
        assert plugins[-2].preview_serial == "test"
        assert plugins[-1].dispatch("observe", {})["reason"] == "CAMERA_SOURCE_MISMATCH"
    finally:
        for plugin in reversed(plugins):
            plugin.stop()
