"""Run simulated PiPER feedback against the actual planner, without a driver."""

import argparse
import json
from dataclasses import replace
from pathlib import Path

import numpy as np

from .feedback import Sample, assess
from .planner import preview
from .samples import CASES, render

SCENARIOS = (
    "normal",
    "empty",
    "jam",
    "weak",
    "overload",
    "unstable",
    "stale",
    "fault",
    "cancel_approach",
    "cancel_lift",
    "moving_after_cancel",
    "disconnect",
    "stalled_lift",
    "no_follow",
    "occluded",
    "frozen_tracker",
    "slip",
    "drop",
    "unstable_hold",
)


class SimulatedFeedback:
    """Deterministic 20 Hz test clock, with deviations injected into observations."""

    def __init__(self, plan, scenario):
        if scenario not in SCENARIOS:
            raise ValueError("Unknown feedback scenario")
        self.scenario = scenario
        self.plan = plan
        self.tick = 0
        self.phase = None
        self.last = None

    def read(self, stage, goal):
        if self.phase != stage:
            self.phase = stage
            self.index = 0
        self.index += 1
        self.tick += 1
        t = self.tick / 20
        i = self.index
        scenario = self.scenario
        width = float(goal["width_mm"])
        effort = 0.03
        observed = (0.0, 0.0, 0.0)
        q = tuple(map(float, goal["joints_rad"]))
        cancelled = f"cancel_{stage}" == scenario
        fault = False
        stamp = t
        if stage == "close":
            width += max(0, 10 - 2 * i)
            if i >= 5:
                effort = 0.55 + 0.01 * (-1) ** i
            if scenario == "empty":
                width = max(0, width - 2 * i)
                effort = 0.02
            elif scenario == "jam":
                width += 6
                effort = 0.7
            elif scenario == "weak":
                effort = 0.04
            elif scenario == "overload":
                effort = 1.6
            elif scenario == "unstable":
                width += 0.6 * (-1) ** i
            elif scenario == "stale":
                stamp = t - 0.6
            elif scenario == "fault":
                fault = True
        elif stage in ("lift", "hold"):
            effort = 0.54
            # The simulated tracker follows nominal displacement independently
            # of measured joints and can lose the object while jaws stay closed.
            grasp = self.plan["candidates"][self.plan["selected"]]
            observed = tuple(map(float, np.subtract(goal["tcp_mm"], grasp["tcp_mm"])))
            if stage == "lift":
                if scenario == "disconnect":
                    self.last = None
                    return None
                if scenario == "moving_after_cancel":
                    cancelled = True
                if scenario == "stalled_lift":
                    q = self.last.joints
                if scenario == "no_follow":
                    observed = (0.0, 0.0, 0.0)
                if scenario == "occluded":
                    observed = None
            elif i >= 8:
                if scenario == "slip":
                    observed = (*observed[:2], observed[2] - 6)
                if scenario == "drop":
                    width -= 4
                    effort = 0.01
                if scenario == "unstable_hold":
                    effort = 0.8
        tracker_stamp = self.last.object_stamp if scenario == "frozen_tracker" and stage == "lift" else t
        self.last = Sample(t, stamp, q, width, effort, observed, tracker_stamp, cancelled, fault)
        return self.last

    def after_stop(self):
        if self.last is None or self.scenario == "stale":
            return
        for i in range(1, 7):
            q = list(self.last.joints)
            if self.scenario == "moving_after_cancel":
                q[0] += 0.02 * i
            t = self.last.now + i / 20
            yield replace(self.last, now=t, stamp=t, joints=tuple(q))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--case", choices=CASES)
    source.add_argument("--plan", type=Path, help="Trusted stage-two preview JSON")
    parser.add_argument("--scenario", choices=SCENARIOS)
    parser.add_argument("--output", type=Path, default=Path("grasp-feedback"))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cases = ["custom"] if args.plan else [args.case] if args.case else CASES
    rows = []
    plots = []
    for name in cases:
        plan = (
            json.loads(args.plan.read_text(encoding="utf-8"))
            if args.plan
            else preview(render(*CASES[name]))
        )
        scenarios = [args.scenario] if args.scenario else SCENARIOS if plan["path"] else ["normal"]
        for scenario in scenarios:
            result = assess(plan, SimulatedFeedback(plan, scenario))
            result.update(case=name, scenario=scenario)
            folder = args.output / name
            folder.mkdir(exist_ok=True)
            (folder / f"{scenario}.json").write_text(
                json.dumps(result, allow_nan=False), encoding="utf-8"
            )
            trace = result.pop("trace")
            result.pop("stop_trace")
            plots.append(
                [
                    [
                        round(s["t_s"], 3),
                        s["stage"],
                        round(s["width_mm"], 2),
                        round(s["effort_nm"], 3),
                        round(s["tcp_rise_mm"], 2),
                        None if s["object_delta_mm"] is None else round(s["object_delta_mm"][2], 2),
                    ]
                    for s in trace
                    if s["stage"] in ("close", "lift", "hold")
                ]
            )
            rows.append(result)
    (args.output / "summary.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")
    print(f"Simulations: {len(rows)}, verified holds: {sum(r['hold_verified'] for r in rows)}")
    page = Path(__file__).with_name("feedback.html").read_text(encoding="utf-8")
    data = json.dumps([rows, plots], allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    (args.output / "index.html").write_text(page.replace("/* DATA */", data), encoding="utf-8")
    print((args.output / "index.html").resolve())


if __name__ == "__main__":
    main()
