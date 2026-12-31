"""No device imports or site-specific calibration fixtures."""
import json
import time

import cv2
import numpy as np
import pytest

from agilex.piper.grasp_anything import handeye as he, wrist
from test_piper_grasp_card import setup_case


def profile():
    return dict(serial="S1", arm="right", can="can_a", calibration_id="bench",
                poses=16, rms_px=.25, max_mm=5., max_deg=1.,
                K=[[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]],
                D=[0.] * 5, link6_from_camera=np.eye(4).tolist())


def raw():
    params = [500., 500., 320., 200., 500., 500., 320., 240.]
    return dict(factory=params + np.eye(3).ravel().tolist() + [-30., 0., 0.] + [0.] * 10,
                bgr=np.zeros((480, 640, 3), np.uint8), native=np.full((400, 640), 500, np.uint16),
                received=time.monotonic(), skew_ms=3., stamp_ns=time.time_ns(), frames=(1, 2))


def test_calibrate_from_moving_link6_and_static_board():
    rng = np.random.default_rng(80)
    k = np.array(profile()["K"])
    obj = he.board_points(20.)
    home = np.array([10., 70., -60., 5., 42., 10.])
    x = he.transform(cv2.Rodrigues(np.array([.1, -.15, .2]))[0], [-45., 25., 37.])
    board = he.base_link6(home) @ x @ he.transform(np.eye(3), [-80., -50., 480.])
    samples = []
    for _ in range(20):
        q = home + rng.normal(0, 7, 6)
        view = np.linalg.inv(he.base_link6(q) @ x) @ board
        uv = cv2.projectPoints(obj, cv2.Rodrigues(view[:3, :3])[0], view[:3, 3], k, None)[0]
        samples.append(dict(q=q.tolist(), uv=uv.tolist(), arm="right", can="can_a", serial="S1"))
    fitted = he.solve(samples, 20.)
    assert len(fitted["held_out_mm"]) == 5
    np.testing.assert_allclose(he.validate(fitted, "right", "can_a", "S1"), x, atol=.02)
    with pytest.raises(ValueError, match="12_POSES"):
        he.solve(samples[:8], 20.)
    samples[0]["serial"] = "another"
    with pytest.raises(ValueError, match="MIXED"):
        he.solve(samples, 20.)
    with pytest.raises(ValueError, match="ROTATIONS"):
        he.fit([np.eye(4)] * 12, [np.eye(4)] * 12)


def test_native_depth_and_color_translation_in_mm():
    pair = raw()
    pair["native"].fill(0)
    pair["native"][200, 320] = 500
    aligned = wrist.align(pair, profile())
    assert aligned["depth_mm"][240, 290] == 500
    assert np.count_nonzero(aligned["depth_mm"]) == 1
    with pytest.raises(ValueError, match="SKEW"):
        wrist.align(dict(pair, skew_ms=70), profile())
    with pytest.raises(ValueError, match="DC1"):
        wrist.align(dict(pair, native=np.zeros((480, 640), np.uint16)), profile())


def test_feedback_bracket_and_identity():
    arm = dict(connected=True, fresh=True, joints_deg=[0.] * 6, feedback_time=time.time())
    it = iter([arm, dict(arm, joints_deg=[.2] * 6)])
    with pytest.raises(ValueError, match="HOLD_WRIST"):
        wrist.stationary_pair(lambda: next(it), raw)
    with pytest.raises(ValueError, match="FEEDBACK"):
        wrist.stationary_pair(lambda: dict(arm, feedback_time=0), raw)
    for identity in (("left", "can_b", "S1"), ("right", "can_b", "S1"), ("right", "can_a", "S2")):
        with pytest.raises(ValueError, match="IDENTITY"):
            he.validate(profile(), *identity)
    with pytest.raises(ValueError, match="RESIDUAL"):
        he.validate(dict(profile(), max_mm=13), "right", "can_a", "S1")


def test_wrist_card_real_wiring_and_uncalibrated_guard(tmp_path):
    plugin, _, state, _ = setup_case()
    plugin.runtime.data_dir = tmp_path
    plugin.arms.interfaces["right"] = plugin.arms.shared = "can_a"
    plugin.camera.resolve_preview_topics = lambda topics, allow_wrist: ("dabai://S1", "r", "d")
    plugin.camera.is_preview_topic = lambda *_: True
    pair = raw()

    def snapshot(*_):
        stamp = time.time_ns()
        return dict(pair, stamp_ns=stamp, frames=(stamp, stamp), received=time.monotonic())

    plugin.camera.aligned_snapshot = snapshot
    info = plugin.dispatch("start", {"input_topics": ["/r/rgb", "/d/depth"]})
    assert "EYE_IN_HAND" in info["reason"]
    (tmp_path / "wrist_right.json").write_text(json.dumps(profile()))
    assert plugin.dispatch("info", {})["frames_ready"]
    result = plugin.dispatch("wrist_pose", {"pixel": "[320,240]"})
    assert result["state"] == "WRIST_POSE" and not result["executable"]
    expected = he.base_link6(state["joints_deg"]) @ [0., 0., 500., 1.]
    np.testing.assert_allclose(result["base_xyz_mm"], expected[:3])
    pair["native"][200, 350] = 0
    assert "UNRELIABLE" in plugin.dispatch("wrist_pose", {"pixel": "[320,240]"})["reason"]
    assert plugin.dispatch("wrist_sample", {})["reason"] == "CHESSBOARD_NOT_VISIBLE"
