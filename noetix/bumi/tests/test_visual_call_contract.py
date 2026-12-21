"""Synthetic publication/receipt clocks; no ROS, model, network or sleeps."""
import copy
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from visual_call_contract import CallTracker, configuration


class Clock:
    def __init__(self):
        self.t = 0.0

    def wall(self):
        return 1000 + self.t

    def mono(self):
        return self.t

    def advance(self, seconds=0.11):
        self.t += seconds


def person(gesture="hand waving", track=1, x=0.0):
    points = [[100, 100, 0.99] for _ in range(17)]
    for index, pos in {5: [100, 120], 6: [160, 120], 9: [90, 50],
                       10: [170, 180], 11: [110, 200], 12: [150, 200]}.items():
        points[index][:2] = pos
    result = {"id": track, "posture": "standing", "posture_confidence": 0.9,
              "position": [x, 0.0], "bbox": [60, 30, 220, 450], "keypoints": points}
    if gesture:
        result.update(activity=gesture, activity_score=0.9)
    return result


def pose(clock, people=None):
    people = [person()] if people is None else people
    return {"timestamp": clock.wall(), "count": len(people), "persons": people, "latency_ms": 20}


def feed(tracker, clock, people=None, edge=False, **changes):
    clock.advance()
    data = pose(clock, people)
    data.update(changes)
    result = tracker.pose(data, clock.wall(), clock.mono())
    if edge:
        for p in data["persons"]:
            other = tracker.gesture({"event": "gesture_start", "t": round(clock.wall(), 3),
                                     "gesture": p.get("activity"), "track": p["id"]}, clock.wall(), clock.mono())
            result = other or result
    return result


def arm(tracker, clock):
    for _ in range(7):
        feed(tracker, clock, [])
    assert tracker.armed


def waving(tracker, clock, people=None, frames=12):
    results = []
    for index in range(frames):
        result = feed(tracker, clock, people, edge=index == 1)
        if result:
            results.append(result)
    return results


def test_both_frame_count_and_duration_are_required():
    clock = Clock()
    tracker = CallTracker({"min_confirm_frames": 10, "min_confirm_s": 0.2})
    arm(tracker, clock)
    assert waving(tracker, clock, frames=9) == []
    result = feed(tracker, clock)
    assert result["track_id"] == 1
    tracker = CallTracker({"min_confirm_frames": 2, "min_confirm_s": 1.0})
    clock = Clock()
    arm(tracker, clock)
    assert waving(tracker, clock, frames=9) == []
    assert feed(tracker, clock) is None
    assert feed(tracker, clock)["gesture"] == "hand waving"


def test_one_frame_and_timer_never_trigger():
    tracker, clock = CallTracker(), Clock()
    arm(tracker, clock)
    assert feed(tracker, clock, edge=True) is None
    clock.advance(0.7)
    tracker.tick(clock.wall(), clock.mono())
    assert not tracker.busy
    clock.advance(0.1)
    assert tracker.tick(clock.wall(), clock.mono()) == "stale"
    assert not tracker.candidates


@pytest.mark.parametrize("gesture", [None, "raising hand", "point to something", "walking", "cheer up"])
def test_passer_and_static_arm_do_not_trigger(gesture):
    tracker, clock = CallTracker(), Clock()
    arm(tracker, clock)
    assert waving(tracker, clock, [person(gesture)], frames=30) == []
    assert not tracker.busy


def test_optional_static_raise_is_explicit():
    tracker, clock = CallTracker({"allow_static_raise": True}), Clock()
    arm(tracker, clock)
    assert len(waving(tracker, clock, [person("raising hand")])) == 1


@pytest.mark.parametrize("mutation,reason", [
    (lambda p: p.update(activity_score=0.1), "low_confidence"),
    (lambda p: p.pop("activity_score"), "low_confidence"),
    (lambda p: p.update(posture="sitting"), "invalid_pose"),
    (lambda p: p.pop("keypoints"), "missing_keypoints"),
    (lambda p: p["keypoints"][10].__setitem__(1, 40), "bilateral_raise"),
    (lambda p: p["keypoints"][5].__setitem__(2, 0), "missing_keypoints"),
    (lambda p: p.update(position=[float("nan"), 0]), "invalid_pose"),
])
def test_negative_evidence(mutation, reason):
    tracker, clock = CallTracker(), Clock()
    arm(tracker, clock)
    p = person()
    mutation(p)
    assert waving(tracker, clock, [p]) == []
    assert tracker.reason == reason


def test_no_combining_tracks_or_labels():
    tracker, clock = CallTracker({"allow_static_raise": True}), Clock()
    arm(tracker, clock)
    for i in range(30):
        p = person("hand waving" if i % 2 else "raising hand", track=i % 3)
        assert feed(tracker, clock, [p], edge=True) is None


def test_global_cooldown_and_observed_release():
    tracker, clock = CallTracker({"cooldown_s": 1}), Clock()
    arm(tracker, clock)
    assert len(waving(tracker, clock)) == 1
    tracker.finish("text_submitted")
    # New track and expired cooldown cannot bypass a held gesture.
    assert waving(tracker, clock, [person(track=2)], frames=35) == []
    arm(tracker, clock)
    assert len(waving(tracker, clock, [person(track=2)])) == 1


def test_multiple_callers_are_ambiguous():
    tracker, clock = CallTracker(), Clock()
    arm(tracker, clock)
    assert waving(tracker, clock, [person(track=1), person(track=2)], frames=12) == []
    assert tracker.reason == "ambiguous_callers"


def test_no_sparse_edge_no_trigger_and_reordered_edge_is_supported():
    tracker, clock = CallTracker(), Clock()
    arm(tracker, clock)
    for _ in range(12):
        assert feed(tracker, clock) is None
    clock.advance()
    edge = {"event": "gesture_start", "track": 1, "gesture": "hand waving", "t": round(clock.wall(), 3)}
    assert tracker.gesture(edge, clock.wall(), clock.mono()) is None
    assert tracker.pose(pose(clock), clock.wall(), clock.mono())["track_id"] == 1


@pytest.mark.parametrize("bad_stamp", [0, 999, 1005, float("nan"), True])
def test_publication_time_rejection_clears_confirmation(bad_stamp):
    tracker, clock = CallTracker(), Clock()
    arm(tracker, clock)
    waving(tracker, clock, frames=5)
    assert tracker.candidates
    feed(tracker, clock, timestamp=bad_stamp)
    assert not tracker.candidates and tracker.status == "stale"
    assert not tracker.busy


def test_receipt_gap_resets_and_cannot_resume_old_count():
    tracker, clock = CallTracker(), Clock()
    arm(tracker, clock)
    waving(tracker, clock, frames=5)
    clock.advance(0.9)
    tracker.tick(clock.wall(), clock.mono())
    assert tracker.status == "stale" and not tracker.candidates
    assert waving(tracker, clock, frames=20) == []
    arm(tracker, clock)
    assert len(waving(tracker, clock)) == 1


def test_duplicate_end_and_missing_person_do_not_preserve_candidate():
    tracker, clock = CallTracker(), Clock()
    arm(tracker, clock)
    waving(tracker, clock, frames=5)
    tracker.gesture({"event": "gesture_end", "track": 1, "gesture": "hand waving", "t": clock.wall(),
                     "reason": "track_lost"}, clock.wall(), clock.mono())
    assert not tracker.candidates
    feed(tracker, clock, edge=True)
    feed(tracker, clock, [])
    assert not tracker.candidates
    data = pose(clock)
    tracker.pose(data, clock.wall(), clock.mono())
    assert tracker.status == "stale"


def test_bbox_ratio_uses_configured_image_height_not_metres():
    tracker, clock = CallTracker({"bbox_height_ratio_min": 0.1, "bbox_height_ratio_max": 0.8}), Clock()
    arm(tracker, clock)
    assert waving(tracker, clock) == []  # 420/480 exceeds .8
    assert tracker.reason == "size_out_of_range"
    p = person()
    p["bbox"][3] = 350
    assert len(waving(tracker, clock, [p])) == 1


def test_moving_caller_never_accumulates_stationary_evidence():
    tracker, clock = CallTracker(), Clock()
    arm(tracker, clock)
    for i in range(30):
        assert feed(tracker, clock, [person(x=(-0.5 if i % 2 else 0.5))], edge=True) is None


def test_late_edge_from_ended_candidate_cannot_attach_to_new_hold():
    tracker, clock = CallTracker(), Clock()
    arm(tracker, clock)
    for _ in range(5):
        feed(tracker, clock)
    old_time = round(clock.wall(), 3)
    feed(tracker, clock, [])
    tracker.gesture({"event": "gesture_start", "track": 1, "gesture": "hand waving", "t": old_time},
                    clock.wall(), clock.mono())
    for _ in range(15):
        assert feed(tracker, clock) is None
    assert not tracker.busy


@pytest.mark.parametrize("bad", [
    {"min_confirm_frames": 1}, {"min_confirm_frames": True}, {"min_confirm_s": float("inf")},
    {"cooldown_s": -1}, {"allow_static_raise": "false"}, {"response_action": "nod"},
    {"response_text": " "}, {"bbox_height_ratio_min": 0.3}, {"unknown": 1},
    {"stale_timeout_s": 0.1, "max_frame_gap_s": 0.5},
])
def test_config_validation_is_atomic(bad):
    before = configuration()
    original = copy.deepcopy(before)
    with pytest.raises(ValueError):
        configuration(bad, before)
    assert before == original
