"""Offline only. Run with the Adam and driver roots on PYTHONPATH, no ROS node."""

import csv
import itertools
import json
import math
import statistics
import sys
from contextlib import ExitStack, redirect_stderr
from io import StringIO
from pathlib import Path
from unittest.mock import patch

from standing_live.link import ZERO, Inbox
from standing_live.motion import Neck, profile
from standing_live.transport import JOINTS, aligned
from test_standing_servo import StandingCardTests

TICK = 10_000_000


def write_csv(path, keys, rows):
    with path.open("w", newline="") as stream:
        out = csv.writer(stream)
        out.writerow(keys.split())
        out.writerows(rows)


def field_log(path, dest, today):
    samples = []
    before = None
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            if row["event"] == "before_entry":
                before = row["lowstate"]["q"]
            if row["event"] == "sample" and row["sent"]:
                samples.append(row)
    s = samples
    t0 = s[0]["publish_ns"][1]
    result = {
        "frames": len(s),
        "hz": (len(s) - 1) * 1e9 / (s[-1]["publish_ns"][1] - t0),
        "faults": sum(any(x["lowstate"]["state"]) for x in s),
    }
    fields = ["reference", "existing_cmd", "lowstate"]

    def deg(r, key, i):
        return math.degrees(r[key]["dof_pos/" + JOINTS[i]] if key == "reference" else r[key]["q"][i])

    for key in fields:
        q = [deg(x, key, 15) for x in s]
        if not today:
            b, h, e = [
                statistics.median(v for x, v in zip(s, q) if x["stage"] == stage)
                for stage in ("align", "peak", "home")
            ]
            x = next(x for x, v in zip(s, q) if v >= (b + h) / 2)
            if key == "reference":
                mid = x["publish_ns"][1]
            result[key] = {
                "amplitude": h - b,
                "residual": e - b,
                "t50_ms": 0 if key == "reference" else (x[key]["source_ns"] - mid) / 1e6,
            }

    def spans(key, indices):
        vals = [[deg(x, key, i) for x in s] for i in indices]
        return [max(v) - min(v) for v in vals]

    result["max_other_30"] = max(spans("lowstate", [i for i in range(31) if i != 15]))
    result["hand_commands"] = len({tuple(r["existing_cmd"]["hand"]["position"]) for r in s})
    result["pre_to_live_arm_max_deg"] = max(
        abs(math.degrees(before[i]) - deg(s[0], "lowstate", i)) for i in range(17, 31)
    )
    if today:
        result["nonzero_ticks"] = sum(any(x["rates"]) for x in s)
        for group, indexes in (
            ("legs", range(12)),
            ("waist", range(12, 15)),
            ("arms", range(17, 31)),
            ("yaw", [15]),
            ("pitch", [16]),
        ):
            result[group] = {k: max(spans(k, indexes)) for k in (fields[1:] if group == "legs" else fields)}
        result["transport_packets_seen"] = len({r["input_seq"] for r in s})
        for name in ("legacy", "dual_small", "dual"):
            neck = Neck([s[0]["lowstate"]["q"][i] for i in (16, 15)], config=profile(name))
            base = aligned(s[0]["lowstate"]["q"])
            for r in s:
                q = neck.step([r["lowstate"]["q"][i] for i in (16, 15)], r["rates"], 0.01)
                base.update(zip(("dof_pos/neckPitch", "dof_pos/neckYaw"), q))
                assert base == r["reference"]
    write_csv(
        dest / ("canvas.csv" if today else "yaw.csv"),
        "sec yaw_ref yaw_mpc yaw_enc pitch_ref pitch_mpc pitch_enc",
        [[(r["publish_ns"][1] - t0) / 1e9] + [deg(r, k, i) for i in (15, 16) for k in fields] for r in s],
    )
    return result


def load(path):
    events = []
    pending = None
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            if row["kind"] == "action":
                pending = row["action"]
            elif row["kind"] == "tx" and pending:
                if pending in ("pause", "resume"):
                    events.append((row["sent_utc_ns"], pending, None))
                pending = None
            elif row["kind"] == "navi":
                events.append((row["rx_utc_ns"], "navi", row))
    return sorted(events, key=lambda r: r[0])


def replay(events, name, dest):
    stamp = start = events[0][0] - 20 * TICK
    fixture = StandingCardTests()
    with ExitStack() as stack:
        for key, fn in (
            ("time", lambda: stamp / 1e9),
            ("monotonic", lambda: stamp / 1e9),
            ("time_ns", lambda: stamp),
            ("monotonic_ns", lambda: stamp),
        ):
            stack.enter_context(patch("time." + key, fn))
        fixture.setUp()
        stack.callback(fixture.doCleanups)
        stack.enter_context(redirect_stderr(StringIO()))
        c = fixture.card
        c.remote = {"phase": "ready", "grant": "offline"}
        c.dispatch("follow", {})
        c.remote = {"phase": "tracking"}
        neck = Neck(ZERO, config=profile(name))
        box = Inbox()
        i = 0
        rows = []
        for tick, now in enumerate(range(start, events[-1][0] + 90 * TICK, TICK)):
            while i < len(events) and events[i][0] <= now:
                stamp, kind, row = events[i]
                if kind == "navi":
                    old = c.counts["accepted"]
                    c.receive(c.session, json.dumps(row["data"]))
                    assert (c.counts["accepted"] > old) == row["accepted"], (row, c.reason)
                else:
                    c.dispatch(kind, {})
                i += 1
            stamp = now
            if tick % 2 == 0:
                packet = c._packet(c.session)
                box.accept(dict(packet, sent=now, until=packet["until_ns"]), now)
            msg = box.current()
            rates = msg["rate"] if now < msg["until"] else ZERO
            actual = rows[-17][1:3] if len(rows) >= 17 else ZERO
            q = neck.step(actual, rates, 0.01)
            rows.append(((now - start) / 1e9, *q, *rates))
        counts = c.counts.copy()
        c.dispatch("end_follow", {})
        assert c._packet(c.session)["op"] == "finish"
    write_csv(dest / (name + ".csv"), "sec pitch_rad yaw_rad wy wz", rows)
    steps = [math.degrees(abs(a[i] - b[i])) for i in (1, 2) for a, b in itertools.pairwise(rows)]
    assert max(steps) <= math.degrees(neck.config.speed) * 0.010001
    assert all(r[1:3] == rows[-1][1:3] for r in rows[-20:])
    return dict(
        **counts,
        ticks=len(rows),
        yaw=extent(rows, 2),
        pitch=extent(rows, 1),
        max_step=max(steps),
        max_lag_deg=max(math.degrees(abs(a[i] - b[i])) for i in (1, 2) for a, b in zip(rows, rows[17:])),
    )


def extent(rows, i):
    v = [math.degrees(r[i]) for r in rows]
    return min(v), max(v)


def closed_loop(dest):
    # Synthetic sensitivity case, not a fitted controller or a hardware test.
    # 100 ms transport+plant delay and 98 ms first-order lag -> step T50 ~168 ms.
    neck = Neck(ZERO, config=profile("dual"))
    actual = list(ZERO)
    active = [False, False]
    rows = []
    for tick in range(2700):
        t = tick * 0.01
        target = (
            (13.0, 21.0) if t < 6 else (-13.0, -18.0) if t < 12 else (10.0, 17.0) if t < 19 else (0.0, 0.0)
        )
        visible = not (13 <= t < 14.5)
        delayed = rows[-10][3:5] if len(rows) >= 10 else ZERO
        for i in (0, 1):
            delta = delayed[i] - actual[i]
            friction = math.radians((0.1, 0.47)[i])
            actual[i] += math.copysign(max(0.0, abs(delta) - friction) * (1 - math.exp(-0.01 / 0.098)), delta)
        if tick % 10 == 0:
            # 10 Hz synthetic image errors with 100 ms observation latency.
            seen = rows[-10][5:7] if len(rows) >= 10 else ZERO
            rates = []
            for i in (0, 1):
                err = math.radians(target[i]) - seen[i]
                active[i] = visible and abs(err) > (0.06 if active[i] else 0.12)
                rates.append(0.6 * err if active[i] else 0.0)
        q = neck.step(actual, rates, 0.01)
        rows.append((t, *target, *q, *actual, int(visible)))
    assert all(r[3:5] == rows[1300][3:5] for r in rows[1300:1450])
    assert all(r[3:5] == rows[-1][3:5] for r in rows[-100:])
    assert all(min(a) < -5 and max(a) > 5 for a in (extent(rows, 5), extent(rows, 6)))
    write_csv(
        dest / "simulation.csv",
        "sec pitch_goal yaw_goal pitch_ref yaw_ref pitch_enc yaw_enc visible",
        [(*r[:3], *map(math.degrees, r[3:7]), r[7]) for r in rows],
    )
    return {
        "pitch_deg": extent(rows, 5),
        "yaw_deg": extent(rows, 6),
        "end_error_deg": list(map(math.degrees, actual)),
        "max_lag_deg": max(math.degrees(abs(r[i] - r[i + 2])) for r in rows for i in (3, 4)),
        "lost_reference_drift": 0.0,
        "final_hold_s": 1.0,
    }


if __name__ == "__main__":
    success, preview, today, dest = map(Path, sys.argv[1:])
    dest.mkdir(exist_ok=True)
    events = load(preview)
    report = {
        "yaw": field_log(success, dest, False),
        "canvas": field_log(today, dest, True),
        "replay": {k: replay(events, k, dest) for k in ("legacy", "dual_small", "dual")},
        "simulated": closed_loop(dest),
    }
    print(json.dumps(report, indent=2))
