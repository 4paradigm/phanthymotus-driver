"""Simulated observations only. No driver or physical device required."""

from dataclasses import replace

import pytest

pytest.importorskip("cv2")
from agilex.piper.grasp_anything.feedback import assess
from agilex.piper.grasp_anything.planner import preview
from agilex.piper.grasp_anything.samples import CASES, render
from agilex.piper.grasp_anything.simulate import SCENARIOS, SimulatedFeedback

EXPECTED = {
    "normal": "HOLD_VERIFIED",
    "empty": "EMPTY_OR_UNDERSIZE",
    "jam": "EARLY_CONTACT",
    "weak": "CONTACT_UNCONFIRMED",
    "overload": "OVERLOAD",
    "unstable": "CONTACT_UNCONFIRMED",
    "stale": "INVALID_FEEDBACK",
    "fault": "FAULT",
    "cancel_approach": "CANCELLED",
    "cancel_lift": "CANCELLED",
    "moving_after_cancel": "CANCELLED",
    "disconnect": "DISCONNECTED",
    "stalled_lift": "TRACKING_ERROR",
    "no_follow": "OBJECT_NOT_FOLLOWING",
    "occluded": "FOLLOW_UNKNOWN",
    "frozen_tracker": "FOLLOW_UNKNOWN",
    "slip": "OBJECT_NOT_FOLLOWING",
    "drop": "GRIP_LOST",
    "unstable_hold": "HOLD_UNSTABLE",
}


@pytest.fixture(scope="module", params=["cup_detour", "ball_detour", "box_rotated"])
def plan(request):
    return preview(render(*CASES[request.param]), initial_width=12)


@pytest.mark.parametrize("scenario", SCENARIOS)
def test_evidence(plan, scenario):
    source = SimulatedFeedback(plan, scenario)
    result = assess(plan, source)
    assert result["simulated"] and not result["executed"] and not result["executable"]
    assert result["reason"] == EXPECTED[scenario]
    assert result["hold_verified"] == (scenario == "normal")
    assert result["contact_confirmed"] == (result["stage"] in ("lift", "hold"))
    assert result["lift_verified"] == (result["stage"] == "hold")
    assert result["holding_object_possible"] == (scenario != "cancel_approach")
    assert result["recovery_required"] == (scenario not in ("normal", "cancel_approach"))
    if scenario == "normal":
        assert result["stop_confirmed"] is None
        for stage, duration in [("close", 0.2), ("hold", 1)]:
            times = [s["t_s"] for s in result["trace"] if s["stage"] == stage]
            assert times[-1] - times[0] >= duration
    else:
        assert result["stop_confirmed"] == (
            scenario not in ("moving_after_cancel", "disconnect", "fault", "stale")
        )
    if not result["contact_confirmed"]:
        assert not any(s["stage"] in ("lift", "hold") for s in result["trace"])
    assert source.phase == result["stage"]


@pytest.mark.parametrize("name", ["cup_blocked", "cup_overhead", "too_wide"])
def test_no_reads_on_blocked_path(name):
    p = preview(render(*CASES[name]))
    result = assess(p, None)
    assert result["reason"] == "NO_PREVIEW" and result["trace"] == []


@pytest.mark.parametrize("bad", ["nan", "future", "repeat", "gap", "unstable_stop"])
def test_corrupt_or_incomplete_evidence(plan, bad):
    class Broken(SimulatedFeedback):
        def read(self, stage, goal):
            previous = self.last
            s = super().read(stage, goal)
            if stage != "hold":
                return s
            return {
                "nan": replace(s, effort=float("nan")),
                "future": replace(s, stamp=s.now + 0.2),
                "repeat": replace(s, stamp=previous.stamp),
                "gap": replace(s, stamp=s.now + 1, now=s.now + 1),
                "unstable_stop": replace(s, cancelled=True),
            }[bad]

        def after_stop(self):
            yield next(super().after_stop())

    result = assess(plan, Broken(plan, "normal"))
    assert result["reason"] == ("CANCELLED" if bad == "unstable_stop" else "INVALID_FEEDBACK")
    assert not result["hold_verified"] and not result["stop_confirmed"]
    assert result["recovery_required"]
