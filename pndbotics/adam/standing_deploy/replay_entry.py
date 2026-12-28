"""Offline replay of the retarget-entry settle flow against a real NUC journal log.

Uses only the logged lowstate / existing_cmd / power records; no ROS, DDS or
vendor imports are started and no motion command is sent.  The clock, sleep and
ROS graph are simulated from the log's own timestamps.

    python3 pndbotics/adam/standing_deploy/replay_entry.py \
        ~/Downloads/adam-ankle.jsonl.gz --samples 5

Reports: first candidate time, capture time, first published reference and its
continuity against the same-tick measured state.
"""
from __future__ import annotations

import argparse
import gzip
import json
from pathlib import Path
import sys
from unittest.mock import patch

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))

from standing_live import nuc  # noqa: E402
from standing_live.motion import profile  # noqa: E402
from standing_live.transition import Pair, Transition  # noqa: E402
from standing_live.transport import JOINTS  # noqa: E402

EVENTS = ("before_entry", "entry", "post")


def load(log_path):
    opener = gzip.open if str(log_path).endswith(".gz") else open
    rows = [json.loads(line) for line in opener(log_path, "rt")]
    start = [r for r in rows if r.get("event") == "controller_event"
             and r.get("marker") == "start"][0]
    anchors = [r for r in rows if r.get("event") == "entry_anchor"]
    notify = (anchors[0]["ns"] if anchors else start["ns"]) / 1e9
    frames = []
    for r in rows:
        if r.get("event") not in EVENTS:
            continue
        st, cm, pw = r["lowstate"], r["existing_cmd"], r["power"]
        wall = max(st["source_ns"], cm["source_ns"],
                   st.get("hand", {}).get("source_ns", 0),
                   cm.get("hand", {}).get("source_ns", 0))
        frames.append((st["received"], st, cm, pw, wall))
    frames.sort(key=lambda f: f[0])
    before = [r for r in rows if r.get("event") == "before_entry"]
    i = max(k for k, r in enumerate(before)
            if max(r["lowstate"]["received"], r["existing_cmd"]["received"])
            < start["journal_monotonic"])
    anchor = Pair(before[i]["lowstate"], before[i]["existing_cmd"])
    seq = [Pair(r["lowstate"], r["existing_cmd"]) for r in rows
           if r.get("event") in EVENTS
           and r["lowstate"]["received"] > anchor.state["received"]]
    return rows, start, notify, frames, anchor, seq


class Sim:
    """Sensor stream + inbox + clock driven by the logged frame times."""

    def __init__(self, frames, start, notify, samples):
        self.frames, self.start, self.notify = frames, start, notify
        self.samples = samples
        self.now = frames[0][0] - 0.001
        self.wall = 0
        self.i = 0
        self.status = {}
        self.events = []
        self.published = []
        self.seq = 0
        self.follow = False

    def read(self):
        while self.i < len(self.frames) and self.frames[self.i][0] < self.now - 1e-9:
            self.i += 1
        if self.i >= len(self.frames):
            raise AssertionError("log exhausted at %.3f" % self.now)
        _t, st, cm, pw, wall = self.frames[self.i]
        self.now = max(st["received"], cm["received"])
        self.wall = wall
        self.i += 1
        return st, cm, pw

    def current(self):
        if self.follow and len(self.published) >= self.samples:
            return {"op": "stop"}
        if self.follow:
            self.seq += 1
            return {"op": "follow", "grant": self.status.get("grant"),
                    "rate": [0.0, 0.0], "until": 0, "seq": self.seq,
                    "navi_seq": None, "counts": None}
        return {"op": "wait"}


class Session:
    def __init__(self, start, start_utc, notify):
        self.start_at = start
        self.start_utc_ns = start_utc
        self.notify = notify

    def status(self):
        return "start" if SIM.now >= self.notify else None

    def arm(self):
        pass


class Ros:
    peer = None
    discovery = None

    def observe(self):
        pass

    def graph(self):
        return {"writers": [], "subscribers": [], "robot_states": [], "samples": 0}

    def receiver(self, discovering=False):
        return b"one"

    def connect(self, session, observe_entry):
        observe_entry()

    def send(self, values):
        SIM.published.append((SIM.now, values))
        return int(SIM.wall), int(SIM.wall)


SIM = None


def _emit(event, **kw):
    t = SIM.now - SIM.start
    if event == "capture":
        SIM.events.append(("capture", t))
        SIM.follow = True
    elif event == "sample":
        SIM.events.append(("sample", t, dict(kw["reference"]), list(kw["lowstate"]["q"])))
    elif event == "baseline":
        SIM.events.append(("baseline", t))
    elif event in ("output_stopped", "result"):
        SIM.events.append((event, t, kw.get("detail") or kw.get("fault")))


def replay(log_path, samples):
    rows, ce, notify, frames, anchor, seq = load(log_path)
    start = ce["journal_monotonic"]
    # first candidate on the pure settle gate (same frames, same start/anchor)
    gate = Transition(anchor, start, JOINTS)
    candidate = None
    for p in seq:
        if gate.observe(p)["stage"] == "candidate":
            candidate = p.state["received"] - start
            break

    global SIM
    SIM = Sim(frames, start, notify, samples)
    config = profile("dual_small")
    patches = [
        patch.object(nuc, "emit", _emit),
        patch("time.monotonic", lambda: SIM.now),
        patch("time.time_ns", lambda: SIM.wall),
        patch("time.monotonic_ns", lambda: int(SIM.now * 1e9)),
        patch("time.sleep", lambda dt: setattr(SIM, "now", SIM.now + dt)),
    ]
    for p in patches:
        p.start()
    try:
        gate = nuc.ready_session(SIM, SIM, Ros(), Session(start, ce["utc_ns"], notify), config)
        SIM.follow = True
        try:
            nuc.track(SIM, SIM, Ros(), Session(start, ce["utc_ns"], notify), gate, config)
        except nuc.Stopped:
            pass
    finally:
        for p in reversed(patches):
            p.stop()

    sample = next(e for e in SIM.events if e[0] == "sample")
    _tag, t, ref, q = sample
    diffs = []
    for key, value in ref.items():
        idx = JOINTS.index(key.removeprefix("dof_pos/"))
        diffs.append(abs(value - q[idx]))
    non_neck = [(key, abs(value - q[JOINTS.index(key.removeprefix("dof_pos/"))]))
                for key, value in ref.items() if key not in nuc.NECK]
    return dict(
        log=str(log_path), anchor_tick=anchor.state["tick"],
        candidate_elapsed_s=round(candidate, 4) if candidate is not None else None,
        capture_elapsed_s=round(next(e[1] for e in SIM.events if e[0] == "capture"), 4),
        baseline_elapsed_s=round(next(e[1] for e in SIM.events if e[0] == "baseline"), 4),
        first_publish_elapsed_s=round(t, 4),
        first_reference_max_delta_deg=round(max(diffs) * 180 / 3.141592653589793, 6),
        first_reference_non_neck_max_delta_deg=round(
            max(v for _k, v in non_neck) * 180 / 3.141592653589793, 6),
        samples_published=len(SIM.published),
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("log", type=Path)
    parser.add_argument("--samples", type=int, default=5)
    args = parser.parse_args()
    print(json.dumps(replay(args.log, args.samples), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
