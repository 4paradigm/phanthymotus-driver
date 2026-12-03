"""Calibration, identity and gesture-admission checks without hardware."""
import importlib.util
import math
from pathlib import Path

import pytest
import yaml

DRIVER = Path(__file__).resolve().parents[1] / "linkerhand/l20"
spec = importlib.util.spec_from_file_location("l20_retarget", DRIVER / "retarget.py")
rt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rt)


def signature(opened=(), thumb=False):
    angles = {f: (0.1, 0.1, 0.1) if f in opened else (1, 1.5, 1)
              for f in rt.FINGERS[1:]}
    angles["thumb"] = (0.1, 0.1) if thumb else (0.9, 0.9)
    extension = {f: 0.98 if f in opened else 0.4 for f in rt.FINGERS[1:]}
    extension["thumb"] = 1 if thumb else 0.3
    return angles, extension, {f: 1.0 for f in rt.FINGERS[1:]}


@pytest.mark.parametrize("digit,opened,thumb", [
    ("0", (), False), ("1", ("index",), False),
    ("2", ("index", "middle"), False),
    ("3", ("index", "middle", "ring"), False),
    ("4", ("index", "middle", "ring", "pinky"), False),
    ("5", ("index", "middle", "ring", "pinky"), True),
    ("6", ("pinky",), True), ("8", ("index",), True),
])
def test_distinct_digit_signatures(digit, opened, thumb):
    assert rt.classify(*signature(opened, thumb)) == digit


def test_pinch_and_hook_are_not_inferred_from_finger_count():
    a, e, p = signature(("middle", "ring", "pinky"))
    p["index"] = .1
    assert rt.classify(a, e, p) == "ok_gesture"
    a, e, p = signature()
    p.update(index=.1, middle=.1)
    assert rt.classify(a, e, p) == "7"
    a, e, p = signature()
    a["index"] = (.2, 1.5, 1)
    assert rt.classify(a, e, p) == "9"
    e["index"] = .8
    a["index"] = (.6, .6, .5)
    assert rt.classify(a, e, p) is None


def test_default_calibrated_never_parses_unverified_right_urdf(monkeypatch):
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    paths = []
    original = rt.ET.parse
    def recording_parse(path):
        paths.append(str(path))
        return original(path)
    monkeypatch.setattr(rt.ET, "parse", recording_parse)
    rt.Retargeter(config)
    assert paths
    assert all("linkerhand_g20_right.urdf" not in path for path in paths)


def test_calibration_indices_and_inverse_respect_urdf():
    for side in ("left", "right"):
        c = rt.Calibration(side)
        assert c.joints["thumb_cmc_roll"]["motor_index"] == 5
        assert c.joints["thumb_cmc_yaw"]["motor_index"] == 10
        for name in c.joints:
            if name not in c.limits:
                continue
            lo, hi = c.limits[name]
            for desired in (-100, 0, .5, 100):
                value = c.inverse(name, desired)
                assert lo <= c.angle(name, value) <= hi


def test_independent_base_tip_mapping_and_stable_anchor(monkeypatch):
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    mapper = rt.Retargeter(config)
    open_pose = config["plugins"]["servo"]["right_open_pose"]
    a, e, p = signature(("middle", "ring", "pinky"))
    a["index"] = (.3, 1.2, .8)
    p["index"] = .1
    monkeypatch.setattr(rt, "features", lambda points: (a, e, p))
    monkeypatch.setattr(rt, "thumb_axes", lambda points: (.4, .2))
    state = {}
    first = mapper.map([], "right", state, 0, open_pose)
    assert state["mapping_mode"] == "projected_angles"
    assert first[1] != first[16]
    mapper.map([], "right", state, .1, open_pose)
    for n in range(2, 30):
        last = mapper.map([], "right", state, n * .1, open_pose)
    assert state["gesture"] == "ok_gesture"
    ok = config["plugins"]["hand_gesture"]["right_poses"]["ok_gesture"]
    assert all(abs(last[i] - ok[i]) <= 2 for i in (0, 1, 5, 6, 10, 15, 16))
    assert last[11:15] == [0]*4


def test_bad_landmarks_cannot_admit_a_gesture():
    with pytest.raises(ValueError):
        rt.features([[0, 0, 0]]*21)
    with pytest.raises(ValueError):
        rt.features([[math.nan, 0, 1]]*21)


def thumb_points():
    points = [[0., 0., 1.] for _ in range(21)]
    for i, xy in {0:(0,0), 5:(-40,60), 9:(0,80), 17:(40,60),
                  1:(-35,15), 2:(-65,35), 4:(-90,55)}.items():
        points[i][:2] = xy
    return points


def test_thumb_axes_track_continuously_and_ignore_image_rotation():
    points = full_hand_points()
    points[1][:2], points[2][:2], points[3][:2] = (-35, 15), (-50, 20), (-90, 35)
    points[4][:2] = (-100, 70)
    initial = rt.thumb_axes(points)
    changed = [list(p) for p in points]
    changed[2][:2] = (-40, 20)
    changed[3][:2] = (-60, 70)
    changed[4][:2] = (20, 60)
    updated = rt.thumb_axes(changed)
    assert updated[0] < initial[0]
    assert updated[1] > initial[1]
    for flip in (False, True):
        transformed = []
        for x, y, v in changed:
            if flip:
                x = -x
            angle = .8
            transformed.append([2*(x*math.cos(angle)-y*math.sin(angle))+300,
                                2*(x*math.sin(angle)+y*math.cos(angle))+200, v])
        assert rt.thumb_axes(transformed) == pytest.approx(updated, abs=1e-6)


def test_unclassified_motion_updates_both_thumb_motors(monkeypatch):
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    mapper = rt.Retargeter(config)
    monkeypatch.setattr(rt, "features", lambda p: signature())
    monkeypatch.setattr(rt, "classify", lambda *args: None)
    monkeypatch.setattr(rt, "thumb_axes",
                        lambda p: (.2, .2) if p[2][0] < -50 else (.75, .8))
    open_pose = config["plugins"]["servo"]["right_open_pose"]
    for side in ("right", "left"):
        state = {}
        points = thumb_points()
        first = mapper.map(points, side, state, 0, open_pose)
        points[2][:2] = (-40, 45)
        for n in range(1, 20):
            last = mapper.map(points, side, state, n*.1, open_pose)
        assert last[5] != first[5]
        assert last[10] != first[10]
        assert state["gesture"] is None
        assert state["mapping_mode"] == "projected_angles"


def full_hand_points():
    points = thumb_points()
    for base, x in ((5, -40), (9, 0), (13, 20), (17, 40)):
        for offset in range(4):
            points[base+offset] = [x, 60+offset*20, 1.0]
    points[3] = [-80, 45, 1.0]
    return points


def test_low_confidence_finger_does_not_block_other_fingers():
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    mapper = rt.Retargeter(config)
    points = full_hand_points()
    points[6][2] = points[7][2] = 0.1
    reference = [140]*20
    state = {}
    result = mapper.map(points, "right", state, 0, reference)
    assert result[1] == result[16] == 140
    assert result[2] != 140
    assert {1,16}.issubset(state["held_indices"])
    assert {2,3,4,17,18,19}.issubset(state["observed_indices"])
    assert state["gesture"] is None
    assert state["partial_observation"]


def test_missing_thumb_tip_falls_back_to_proximal_for_adduction():
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    points = full_hand_points()
    points[4][2] = 0.1
    state = {}
    result = rt.Retargeter(config).map(points, "right", state, 0, [140]*20)
    # The tip is invisible, so tip-bend (15) has no direct observation, but the
    # pinch direction still comes from the proximal phalanx and drives the
    # coupled MCP/IP. Adduction (5,10) must not freeze.
    assert {5, 10, 0, 1, 15}.issubset(state["observed_indices"])


def test_pinch_turns_roll_toward_maximum_not_yaw_to_zero():
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    mapper = rt.Retargeter(config)
    cal = mapper.calibrations["right"]
    opened = config["plugins"]["servo"]["right_open_pose"]
    points = full_hand_points()
    points[4][:2] = (0, 70)          # thumb tip over the finger bases
    state = {}
    result = mapper.map(points, "right", state, 0, opened)
    weight = state["thumb_axes"]["opposition"]
    assert weight > 0.2
    # Roll must move from its open command toward the calibrated maximum
    # (command 0) and yaw must stay high; the old code drove yaw to zero.
    assert result[5] < opened[5]
    assert result[10] > 180
    assert cal.angle("thumb_cmc_roll", result[5]) > cal.angle("thumb_cmc_roll", opened[5])


def test_thumb_frame_failure_does_not_block_fingers(monkeypatch):
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    def fail(points):
        raise ValueError("edge-on palm cannot resolve thumb axes")
    monkeypatch.setattr(rt, "thumb_axes", fail)
    state = {}
    result = rt.Retargeter(config).map(full_hand_points(), "right", state, 0, [140]*20)
    assert result[5] == result[10] == 140
    assert result[2] != 140
    assert "edge-on" in state["thumb_axes"]["held_reason"]


def test_entire_hand_lost_never_refreshes_mapping_or_creates_anchor():
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    state = {"last_time": 1, "gesture": None}
    with pytest.raises(ValueError, match="no reliable joint"):
        rt.Retargeter(config).map([[0,0,0]]*21, "right", state, 3, [140]*20)
    assert state == {"last_time": 1, "gesture": None}


def test_partial_mapping_is_invariant_to_in_plane_rotation_and_mirroring():
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    mapper = rt.Retargeter(config)
    points = full_hand_points()
    points[7][2] = .1
    original = mapper.map(points, "right", {}, 0, [140]*20)
    transformed = [[300-y, 200-x, v] for x,y,v in points]
    result = mapper.map(transformed, "right", {}, 0, [140]*20)
    assert result == original


def test_thumbs_up_is_fist_with_straight_thumb_even_if_foreshortened():
    a, e, p = signature()
    a["thumb"] = (0.15, 0.2)
    e["thumb"] = 0.3          # projected tip sits over the fist
    assert rt.classify(a, e, p) == "thumb_up_gesture"
    a["thumb"] = (0.9, 1.2)   # wrapped thumb: a plain fist
    assert rt.classify(a, e, p) == "0"
