"""Read-only TRON2 delivery audit on exported episode archives (Python standard library only)."""
from __future__ import annotations

import argparse
import collections
import json
import math
import os
import pathlib
import shutil
import sqlite3
import struct
import tempfile
import zipfile


ROOT = pathlib.Path(os.environ.get("RUA_EXPORT_DIR", "data/exports"))
TASK = "将低台上的矿泉水瓶直立放到前方高台，放稳后松爪并撤离。"
DEFAULT_DEG = [-40, 60, -60, -60, 30, -30, -30, -40, -60, 60, -60, -30, -30, 30, 50, 0]


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def check_hold_and_retreat(state, poses, grip, opening, closing, release, arm: str = "left"):
    """Cross-check the commanded grasp with measured motion for either left or right arm."""
    g_idx = 7 if arm == "left" else 15
    sign = 1.0 if arm == "left" else -1.0
    widths = [row["values"][g_idx] * 85 for row in state]
    require(max(widths[opening:closing]) >= 58 and widths[-1] >= 79, "实测夹爪未充分打开")
    ease_start = next((i for i in range(closing, release + 1) if grip[i] > 0.05), release)
    lift = [i for i in range(closing, ease_start) if -0.23 < poses[i][arm]["pose"][2] < 0.12]
    require(
        len(lift) >= 3 and all(grip[i] == 0 and 5 <= widths[i] <= 73 for i in lift),
        "跨台抬升段缺少连续夹持证据",
    )
    distance = math.dist(poses[-1][arm]["pose"][:3], [0.47, 0.28 * sign, -0.175]) * 1000
    require(distance < 15, "空爪撤离未到位")
    return dict(
        hold_min_mm=round(min(widths[i] for i in lift), 2),
        hold_max_mm=round(max(widths[i] for i in lift), 2),
        retreat_error_mm=round(distance, 2),
    )


def _decode_cdr_json(data: bytes) -> dict:
    length = struct.unpack_from("<I", data, 4)[0]
    return json.loads(data[8 : 8 + length - 1])


def inspect(db, m):
    motion = m["motion"]
    topics = {n: tid for tid, n in db.execute("SELECT id, name FROM topics")}
    starts, ends, intervals, rates = [], [], {}, []
    headers, stamps = {}, {}
    for t in m["topics"]:
        name = t["topic"]
        tid = topics[name]
        # Only the encapsulation and header stamp are needed for images.
        rows = list(
            db.execute(
                "SELECT timestamp, substr(data, 1, 12) FROM messages WHERE topic_id=? ORDER BY timestamp",
                (tid,),
            )
        )
        ts = [r[0] for r in rows]
        stamps[name] = ts
        require(
            (ts[0], ts[-1], len(ts)) == (t["first_recv_ns"], t["last_recv_ns"], t["written"]),
            "数据库与逐路统计不符",
        )
        starts.append(motion["first_command_ns"] - ts[0])
        ends.append(ts[-1] - motion["settled_ns"])
        dt = [y - x for x, y in zip(ts, ts[1:])]
        require(min(dt) > 0, "接收时间重复")
        intervals[name] = max(dt)
        rates.append(len(ts) * 1e9 / m["duration_ns"])
        if "/camera" in name:
            headers[name] = [
                sec * 10**9 + ns for sec, ns in (struct.unpack_from("<II", r[1], 4) for r in rows)
            ]
    skew = []
    for rgb in [n for n in headers if not n.endswith("_depth")]:
        dep = rgb + "_depth"
        require(stamps[rgb] == stamps[dep], "配对的接收时刻不一致")
        diffs = [abs(a - b) for a, b in zip(headers[rgb], headers[dep])]
        require(
            sum(t > 40_000_000 for t in diffs) / len(diffs) < 0.02,
            f"{rgb} 与深度的原始时间戳偏差过大",
        )
        skew.extend(diffs)
    require(len(headers) == 6, "三视角 RGB 与深度不全")

    def docs(key):
        name = "/limx_tron2/action_states_rua/" + key
        tid = topics[name]
        rows = db.execute("SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp", (tid,))
        return stamps[name], [_decode_cdr_json(data) for (data,) in rows]

    times, state = docs("state/joints")
    flags = [(r["motion_active"], r["phase"]) for r in state]
    require(all(moving == (phase == "moving") for moving, phase in flags), "动作标签异常")
    for key in ("action/joints", "state/eef", "action/eef"):
        other, data = docs(key)
        require(
            times == other and flags == [(r["motion_active"], r["phase"]) for r in data],
            "控制四路时刻或动作标签不一致",
        )
        if key == "action/joints":
            action = data
        if key == "state/eef":
            poses = data
    arm = motion["arm"]
    require(arm in ("left", "right"), "未知的搬运机械臂")
    g_idx = 7 if arm == "left" else 15
    arm_slice = slice(0, 7) if arm == "left" else slice(8, 15)

    q = state[0]["values"]
    err = max(abs(math.degrees(x) - y) for x, y in zip(q[:7] + q[8:15] + q[16:], DEFAULT_DEG))
    require(err < 2 and max(q[7], q[15]) < 0.05, "首帧双臂、云台或夹爪未回默认")
    grip = [r["values"][g_idx] for r in action]
    opening = next(i for i, v in enumerate(grip) if v > 0.68)
    closing = next(i for i, v in enumerate(grip) if i > opening and v == 0)
    release = next(i for i, v in enumerate(grip) if i > closing and v > 0.85)
    require(opening < 8 and grip[-1] > 0.85 and all(g > 0.8 for g in grip[release:]), "夹爪动作顺序异常")
    measured = check_hold_and_retreat(state, poses, grip, opening, closing, release, arm=arm)
    require(
        poses[closing][arm]["pose"][2] < -0.24 and poses[release][arm]["pose"][2] > -0.04,
        "夹取或放置高度与上台不符",
    )
    require(
        any(s["values"][arm_slice] != a["values"][arm_slice] for s, a in zip(state, action) if s["motion_active"]),
        "运动指令全程等于实测值",
    )
    phases = collections.Counter(r["phase"] for r in state)
    require(phases["moving"] > 0 and dict(phases) == m["phase_counts"], "运动计数异常")
    placed = motion.get("placed")
    if placed is None:
        upper_after = [o for o in motion["after"] if o.get("level") == "upper"]
        placed = upper_after[0] if upper_after else None
    require(
        motion["direction"] == "upper"
        and motion["verification"] == "verified"
        and placed is not None
        and placed["level"] == "upper"
        and m["total_dropped"] == 0,
        "落位或录制质量异常",
    )
    require(max(starts + ends) <= 66_666_667 and min(starts + ends) > -100_000_000, "动作首尾缺帧")
    evidence = motion.get("telemetry", {})
    require(
        evidence.get("passed") is True
        and evidence["frames"] == len(times)
        and evidence["sources"].get("action_joints:/joint_command") == len(times)
        and evidence["moving_frames"] == phases["moving"],
        "缺少完整的实时关节目标",
    )
    require(min(rates) >= 14.5 and max(rates) <= 15.5, "平均频率偏离 15Hz")
    pick = motion["pick_tcp_mm"]
    if "source_xy_mm" in motion:
        source = [round(float(motion["source_xy_mm"][0]), 1), round(float(motion["source_xy_mm"][1]), 1)]
    else:
        sign = 1 if arm == "left" else -1
        source = [
            round(pick[0] + 21 * math.cos(math.radians(25)), 1),
            round(pick[1] - 21 * sign * math.sin(math.radians(25)), 1),
        ]
    return dict(
        arm=arm,
        seconds=round(m["duration_ns"] / 1e9, 4),
        max_home_error_deg=round(err, 3),
        min_hz=round(min(rates), 3),
        max_hz=round(max(rates), 3),
        max_interval_ms=round(max(intervals.values()) / 1e6, 3),
        min_start_lead_ms=round(min(starts) / 1e6, 3),
        min_end_tail_ms=round(min(ends) / 1e6, 3),
        max_source_skew_ms=round(max(skew) / 1e6, 3),
        moving=phases["moving"],
        pick_mm=motion["pick_tcp_mm"],
        after_mm=placed["top_mm"],
        telemetry=evidence["passed"],
        source_xy_mm=source,
        samples=len(times),
        grip_start_z_mm=round(poses[closing][arm]["pose"][2] * 1000, 2),
        release_z_mm=round(poses[release][arm]["pose"][2] * 1000, 2),
        interval_topic=max(intervals, key=intervals.get),
        **measured,
    )


def audit_directory(root: pathlib.Path, *, expected: int | None = None, from_number: int = 1):
    """Audit all indexed episodes in root and yield per-episode summary dicts."""
    root = pathlib.Path(root)
    index = json.loads((root / "index.json").read_text(encoding="utf-8"))
    rows = index["episodes"]
    require(
        len(rows) == index["count"] and len({r["conversation_id"] for r in rows}) == len(rows),
        "条数不一致或有重复会话",
    )
    require(expected is None or len(rows) == expected, "条数不符")
    previous = None
    results = []
    for n, row in enumerate(rows, 1):
        if n < from_number:
            continue
        path = root / row["filename"]
        require(
            path.parent == root and not path.is_symlink() and path.name.startswith("record-"),
            "索引中的路径异常",
        )
        with zipfile.ZipFile(path) as archive, tempfile.TemporaryDirectory() as tmp:
            m = json.loads(archive.read("manifest.json"))
            require(
                m["task"] == row["task"] == TASK
                and m["episode_id"] == row["episode_id"]
                and m["conversation_id"] == row["conversation_id"],
                "任务或会话不一致",
            )
            dbpath = pathlib.Path(tmp) / "bag_0.db3"
            with archive.open("bag_0.db3") as src, dbpath.open("wb") as dest:
                shutil.copyfileobj(src, dest, length=2**20)
            db = sqlite3.connect(dbpath.as_uri() + "?mode=ro&immutable=1", uri=True)
            try:
                result = inspect(db, m)
                if previous is not None:
                    distance = math.dist(previous, result["source_xy_mm"])
                    result["step_mm"] = round(distance, 2)
                    require(distance >= 15, f"第 {n} 条与上一条的低台起点距离不足 15 mm")
                previous = result["source_xy_mm"]
                results.append(dict(number=n, **result, filename=path.name))
            finally:
                db.close()
    return results


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=pathlib.Path, default=ROOT)
    p.add_argument("--expected", type=int)
    p.add_argument("--from-number", type=int, default=1)
    args = p.parse_args(argv)
    for row in audit_directory(args.root, expected=args.expected, from_number=args.from_number):
        print(json.dumps(row, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
