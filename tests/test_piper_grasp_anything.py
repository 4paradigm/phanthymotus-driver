"""Offline PiPER regressions. No ROS, physical camera or PiPER SDK."""

import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("cv2", reason="PiPER image dependencies required")

from agilex.piper.grasp_anything.candidates import propose
from agilex.piper.grasp_anything.collision import MARGIN, check_path
from agilex.piper.grasp_anything.kinematics import (
    HIGH,
    HOME,
    LOW,
    SPEED,
    TCP,
    batch_fk,
    fk,
    quaternion,
    tip,
)
from agilex.piper.grasp_anything.planner import preview
from agilex.piper.grasp_anything.samples import CASES, render
from agilex.piper.grasp_anything.scene import estimate


@pytest.fixture(scope="module")
def demos():
    return {name: preview(render(*args)) for name, args in CASES.items()}


def selected(result):
    assert result["state"] == "PREVIEW"
    return result["candidates"][result["selected"]]


@pytest.mark.parametrize(
    "name", ["cup", "cup_detour", "ball", "ball_moved", "ball_detour", "box", "box_rotated"]
)
def test_all_segments_and_forward_residuals(demos, name):
    result = demos[name]
    assert result["executable"] is result["executed"] is False
    winner = selected(result)
    assert winner["score"] == max(c["score"] for c in result["candidates"] if c["feasible"])
    assert winner["ik_path_found"] and result["ranked"][0] == winner["index"]
    scores = [result["candidates"][i]["score"] for i in result["ranked"]]
    assert scores == sorted(scores, reverse=True)
    assert list(winner["checks"]) == ["open", "transit", "approach", "close", "lift"]
    assert winner["closest"]["gap_mm"] > MARGIN
    assert abs(winner["closing_axis"] @ winner["approach"]) < 1e-7
    path = result["path"]
    assert list(dict.fromkeys(k["phase"] for k in path)) == list(winner["checks"])
    nearest = winner["closest"]
    i = next(i for i, k in enumerate(path) if k["t_s"] >= nearest["t_s"])
    assert i > 0 and path[i]["phase"] == nearest["phase"]
    q = np.array([k["joints_rad"] for k in path])
    dt = np.diff([k["t_s"] for k in path])
    assert (dt > 0).all()
    assert ((LOW <= q) & (q <= HIGH)).all()
    assert (abs(np.diff(q, axis=0)) <= SPEED * dt[:, None] + 1e-8).all()
    np.testing.assert_allclose(q[0], HOME)
    positions, rotations = batch_fk(q)
    np.testing.assert_allclose(
        positions[:, -1] + rotations[:, -1] @ TCP, [k["tcp_mm"] for k in path], atol=1e-7
    )
    for k in path:
        frames = fk(k["joints_rad"])
        np.testing.assert_allclose(tip(*frames), k["tcp_mm"], atol=1e-7)
        r = frames[1][-1]
        np.testing.assert_allclose(quaternion(r), k["quaternion_xyzw"], atol=1e-7)
        if k["phase"] in {"approach", "close", "lift"}:
            np.testing.assert_allclose(r[:, 1], winner["closing_axis"], atol=3e-5)
            np.testing.assert_allclose(r[:, 2], winner["approach"], atol=3e-5)
        assert 0 <= k["width_mm"] <= 70
    endpoints = {k["phase"]: k for k in path}
    assert endpoints["open"]["width_mm"] == winner["open_mm"]
    assert endpoints["lift"]["width_mm"] == winner["contact_mm"]
    for phase, goal in [
        ("transit", winner["pregrasp_mm"]),
        ("close", winner["tcp_mm"]),
        ("lift", winner["tcp_mm"] + [0, 0, result["lift_mm"]]),
    ]:
        np.testing.assert_allclose(endpoints[phase]["tcp_mm"], goal, atol=0.011)


def test_cup_replans_around_palm_obstacle(demos):
    nominal, changed = demos["cup"], demos["cup_detour"]
    first, second = selected(nominal), selected(changed)
    assert nominal["scene"]["shape"] == "cup"
    assert first["contact_mm"] == pytest.approx(54, abs=1)
    assert -0.5 < first["approach"][2] < 0
    assert first["approach"] @ second["approach"] < 0.95
    assert first["closing_axis"][2] == 0
    assert changed["candidates"][first["index"]]["pair"] == ["palm", "obstacle_0"]
    np.testing.assert_allclose(first["tcp_mm"], second["tcp_mm"])


def test_sphere_rotates_jaws_to_avoid_depth_obstacle(demos):
    for key in ("cup_detour", "ball_detour"):
        assert not render(*CASES[key])["obstacles_mm"].size
        assert demos[key]["scene"]["obstacles"].shape == (1, 6)
    first, second = selected(demos["ball"]), selected(demos["ball_detour"])
    np.testing.assert_allclose(first["tcp_mm"], second["tcp_mm"])
    np.testing.assert_allclose(first["approach"], second["approach"], atol=1e-6)
    assert abs(first["closing_axis"] @ second["closing_axis"]) < 0.8
    rejected = demos["ball_detour"]["candidates"][first["index"]]
    assert rejected["ik_path_found"] and not rejected["feasible"]
    assert rejected["pair"] == ["pad_L", "obstacle_0"]


def test_sphere_position_and_opening_are_observed(demos):
    a, b = [selected(demos[key]) for key in ("ball", "ball_moved")]
    np.testing.assert_allclose(a["approach"], [0, 0, -1], atol=1e-6)
    np.testing.assert_allclose(b["tcp_mm"] - a["tcp_mm"], [27, 115, 0], atol=0.2)
    small = selected(preview(render("sphere", [300, -5], [36])))
    assert small["contact_mm"] == pytest.approx(36, abs=0.5)
    assert a["open_mm"] - small["open_mm"] == pytest.approx(12, abs=0.5)


@pytest.mark.parametrize("angle", [0, 43, 113])
def test_box_closes_along_short_axis(angle):
    result = preview(render("box", (303, 22), (93, 39, 55), angle))
    grasp = selected(result)
    theta = np.radians(angle)
    assert abs(grasp["closing_axis"] @ [-np.sin(theta), np.cos(theta), 0]) > 0.999
    assert grasp["contact_mm"] == pytest.approx(39, abs=1.1)


@pytest.mark.parametrize("name", ["cup_overhead", "cup_blocked", "too_wide"])
def test_no_motion_for_rejected_candidates(demos, name):
    result = demos[name]
    assert result["state"] == "NO_FEASIBLE_PATH"
    assert not result["executable"] and not result["executed"]
    assert result["selected"] is None and result["path"] == result["ranked"] == []
    assert all(not c["feasible"] for c in result["candidates"])
    failure = result["candidates"][demos["cup"]["selected"] if name != "too_wide" else 0]
    if name == "cup_overhead":
        assert failure["phase"] == "lift"
        assert failure["pair"] == ["target", "obstacle_0"]
    elif name == "cup_blocked":
        assert "obstacle_0" in failure["pair"]
    else:
        assert failure["reason"] == "WIDTH_EXCEEDED"
        assert failure["ik_path_found"] is None


def test_mid_interval_collision_with_clear_endpoints():
    scene = estimate(render(*CASES["ball"]))
    grasp = next(propose(scene))
    a, b = np.r_[HOME, 20], np.r_[HOME, 20]
    a[0], b[0] = np.radians([-42, 42])
    point = tip(*fk((a + 0.313 * (b - a))[:6]))
    scene.obstacles = np.array([np.r_[point - 4, point + 4]])
    for endpoint in (a, b, (a + b) / 2):
        assert check_path(scene, grasp.rotation, np.array([endpoint, endpoint]), "transit")[0]
    ok, report = check_path(scene, grasp.rotation, np.array([a, b]), "transit")
    assert not ok and "obstacle_0" in report["pair"]


def test_height_obstacles_are_extracted_outside_selection():
    frame = render(*CASES["ball"])
    frame["depth_mm"][110:150, 123:164] -= 130
    scene = estimate(frame)
    assert scene.obstacles.shape == (1, 6)
    assert scene.obstacles[0, 2] == scene.table_z
    assert scene.obstacles[0, 5] >= 130


@pytest.mark.parametrize(
    "fault", ["mask", "intrinsics", "transform", "missing", "alignment", "ambiguous"]
)
def test_invalid_observation_is_rejected(fault):
    data = render(*CASES["cup"])
    if fault == "mask":
        data["mask"][:] = False
    elif fault == "intrinsics":
        data["K"][0, 0] = 0
    elif fault == "transform":
        data["base_from_camera"][0, 0] *= -1
    elif fault == "missing":
        data["depth_mm"][data["mask"]] = 0
    elif fault == "alignment":
        data["rgb"] = data["rgb"][:-1]
    else:
        data["mask"][100:130, 100:130] = True
    with pytest.raises(ValueError):
        preview(data)


def test_invalid_start_and_lift():
    data = render(*CASES["box"])
    for args in [{"home": HIGH + 0.001}, {"home": np.full(6, np.nan)}, {"lift_mm": 0}, {"lift_mm": 201}]:
        with pytest.raises(ValueError):
            preview(data, **args)


def test_cli_roundtrip_no_sdk_or_network(tmp_path):
    source = tmp_path / "input.npz"
    np.savez_compressed(source, **render(*CASES["box_rotated"]))
    program = """
import sys
def offline(event, args):
    if event == 'socket.connect' or (event == 'import' and args[0] in ('piper_sdk', 'can', 'rclpy')):
        raise AssertionError((event, args))
sys.addaudithook(offline)
from agilex.piper.grasp_anything.__main__ import main
main()
"""
    subprocess.run(
        [sys.executable, "-c", program, "--input", str(source), "--output", str(tmp_path)],
        cwd=Path(__file__).parents[1],
        check=True,
    )
    folder = tmp_path / "custom"
    plan = json.loads((folder / "plan.json").read_text(encoding="utf-8"))
    assert selected(plan)["contact_mm"] == pytest.approx(38, abs=1)
    assert (folder / "overlay.png").read_bytes().startswith(b"\x89PNG")
    with np.load(folder / "scene.npz", allow_pickle=False) as frame:
        again = preview(frame)
        assert plan["selected"] == again["selected"]
        np.testing.assert_allclose(plan["path"][-1]["tcp_mm"], again["path"][-1]["tcp_mm"])
    page = (tmp_path / "index.html").read_text(encoding="utf-8")
    assert "data:image/png;base64," in page and "/* DATA */" not in page
    assert "<script src=" not in page
