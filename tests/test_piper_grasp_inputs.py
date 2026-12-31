"""Canvas wiring for PiPER's own RGB and depth sensor outputs."""

import time
import zlib
from types import SimpleNamespace as NS

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from test_piper_grasp_card import setup_case

from agilex.piper.grasp_anything.inputs import register_depth, resolve_topics
from common.vendor_runtime import DriverBundle

RGB = "/bench/piper/camera/live"
DEPTH = "/bench/piper/camera/depth"


def live_card():
    p, f, _, _ = setup_case()
    p.cfg.update(
        rgb_instance=None,
        depth_instance=None,
        live_rgb_K=f["K"].tolist(),
        live_rgb_size=[640, 480],
        live_rgb_device="fixture",
        color_from_depth=np.eye(4).tolist(),
    )
    jpeg = cv2.imencode(".jpg", cv2.cvtColor(f["rgb"], cv2.COLOR_RGB2BGR))[1].tobytes()
    packed = zlib.compress(f["depth_mm"].astype("<u2").tobytes())
    meta = {"K": f["K"].flatten().tolist(), "D": [0.0] * 5}
    p.live = (
        NS(
            topic=RGB,
            settings={"device": "fixture"},
            preview_frames=lambda: (1, [(time.time(), 1, jpeg, None)]),
        ),
        NS(
            topic=DEPTH,
            settings={"serial": "test"},
            preview_frames=lambda: (2, [(time.time(), 3, packed, meta)]),
        ),
    )
    return p


def test_canvas_dispatch_live_depth():
    p = live_card()
    bundle = DriverBundle([p])

    def call(action, **args):
        return bundle.dispatch("grasp_anything", dict(action=action, **args))

    status = call("start", input_topics=[DEPTH, RGB])
    assert status["frames_ready"] and not status["missing_configuration"]
    assert [port["topic"] for port in p.get_tool()["topic_in"]] == [RGB, DEPTH]
    obs = call("observe")
    assert obs["state"] == "OBSERVED", obs
    result = call("preview", observation_id=obs["observation_id"], target_id=1)
    assert result["state"] == "PREVIEW" and result["scene"]["shape"] == "sphere"
    assert not result["executed"] and not result["executable"]
    assert call("stop")["state"] == "idle"
    assert call("observe")["reason"] == "CONNECT_RGB_AND_DEPTH"


@pytest.mark.parametrize(
    "topics", [[RGB], [RGB, RGB], [DEPTH, DEPTH], [], ["invalid", DEPTH], [RGB, DEPTH, DEPTH]]
)
def test_wrong_pair(topics):
    with pytest.raises(ValueError):
        resolve_topics({"input_topics": topics})


def test_live_rewire_invalidates_snapshot():
    p = live_card()
    args = {"input_topics": [RGB, DEPTH]}
    p.dispatch("start", args)
    key = p.dispatch("observe", {})["observation_id"]
    p.dispatch("start", args)
    assert (
        p.dispatch("preview", {"observation_id": key, "target_id": 1})["reason"] == "UNKNOWN_OBSERVATION"
    )
    p.live[0].preview_frames = lambda: (1, [(time.time() - 0.2, 1, b"", None)])
    assert p.dispatch("info", {})["reason"] == "NO_FRESH_SYNCED_PAIR"
    p.cfg.pop("color_from_depth")
    assert "color_from_depth" in p.dispatch("observe", {})["reason"]


def test_capture_restart_invalidates_preview_without_rewiring():
    p = live_card()
    p.dispatch("start", {"input_topics": [RGB, DEPTH]})
    key = p.dispatch("observe", {})["observation_id"]
    old = p.live[0].preview_frames
    p.live[0].preview_frames = lambda: (5, old()[1])
    result = p.dispatch("preview", {"observation_id": key, "target_id": 1})
    assert result["reason"] == "SOURCE_CHANGED"


@pytest.mark.parametrize("bad", ["size", "device", "serial", "zlib", "intrinsics"])
def test_live_source_validation(bad):
    p = live_card()
    p.dispatch("start", {"input_topics": [RGB, DEPTH]})
    if bad == "size":
        p.cfg["live_rgb_size"] = [320, 240]
    elif bad == "device":
        p.cfg["live_rgb_device"] = "different"
    elif bad == "serial":
        p.cfg["serial"] = "different"
    elif bad == "intrinsics":
        p.cfg["live_rgb_K"][0][0] = 0
    else:
        _, _, _, meta = p.live[1].preview_frames()[1][0]
        p.live[1].preview_frames = lambda: (1, [(time.time(), 1, zlib.compress(b"wrong"), meta)])
    assert p.dispatch("observe", {})["state"] == "REJECTED"
    assert not p.snap


def test_independent_profiles_are_not_pixel_aligned():
    depth = np.array([[300, 600, 0]], dtype=np.uint16)
    transform = np.eye(4)
    transform[0, 3] = 300
    result = register_depth(depth, np.eye(3), np.eye(3), transform, (1, 3))
    assert result.tolist() == [[0, 300, 600]]
    transform[0, 3] = 600
    assert register_depth(depth, np.eye(3), np.eye(3), transform, (1, 3)).tolist() == [[0, 0, 300]]
    transform[0, 0] = -1
    with pytest.raises(ValueError):
        register_depth(depth, np.eye(3), np.eye(3), transform, (1, 3))


def test_ext_wiring_resolves_instance_ids():
    pytest.importorskip("fcntl")
    from agilex.piper.ext_camera import PiperExtCameraPlugin

    p, *_ = setup_case()
    ext = PiperExtCameraPlugin(namespace="bench", enumerator=list)
    ext._active = {"left-rgb": "test", "right-depth": "test"}
    ext._instance_configs = {"left-rgb": {"channel": "rgb"}, "right-depth": {"channel": "depth"}}
    rgb = "/bench/ext_camera/left_rgb/rgb"
    depth = "/bench/ext_camera/right_depth/depth"
    p.camera = ext
    p.cfg["rgb_instance"] = p.cfg["depth_instance"] = None

    def snapshot(serial, color, depth):
        assert (serial, color, depth) == ("test", "left-rgb", "right-depth")
        return {"received": time.monotonic(), "skew_ms": 3}

    ext.aligned_snapshot = snapshot
    status = p.dispatch("start", {"input_topics": [depth, rgb]})
    assert status["frames_ready"] and not status["missing_configuration"]
    ext._active["right-depth"] = "other"
    assert p.dispatch("observe", {})["reason"] == "CAMERA_SOURCE_MISMATCH"
    assert p.dispatch("start", {"input_topics": [RGB, depth]})["state"] == "REJECTED"
    assert p.dispatch("observe", {})["reason"] == "CONNECT_RGB_AND_DEPTH"


def test_default_and_opt_out(tmp_path):
    pytest.importorskip("fcntl")
    from agilex.piper.device import build_plugins

    for config, enabled in [({}, True), ({"enabled": False}, False)]:
        plugins = build_plugins({"data_dir": str(tmp_path), "grasp_anything": config}, "bench", None)
        try:
            tools = {t["name"]: t for t in DriverBundle(plugins).get_all_tools()}
            assert ("grasp_anything" in tools) == enabled
            if enabled:
                ports = tools["grasp_anything"]["topic_in"]
                assert [p["format"] for p in ports] == ["image/jpeg", "image/depth-zlib"]
                assert [p.topic for p in plugins[-1].live] == [RGB, DEPTH]
                assert plugins[-1].dispatch("info", {})["state"] == "idle"
                for sensor in plugins[-1].live:
                    with pytest.raises(ValueError, match="CAMERA_NOT_RUNNING"):
                        sensor.preview_frames()
        finally:
            for plugin in reversed(plugins):
                plugin.stop()
