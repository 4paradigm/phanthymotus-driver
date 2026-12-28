"""Offline only. Run as python -m agibot.A3.tools.replay_obstacles DATA_DIR."""

import base64
import json
from pathlib import Path
import sys
import zlib

import numpy as np

from agibot.A3.obstacle_monitor import (
    CAMERAS,
    SHAPE,
    evaluate,
    load_model,
    observe,
    project,
    standing_frame,
)


def unpack(encoded, dtype="u1"):
    return np.frombuffer(zlib.decompress(base64.b64decode(encoded)), dtype)


def read_scan(path):
    scan = json.loads(path.read_text())
    frame = np.asarray(scan["floor"]), np.asarray(scan["origin"])
    sources = {}
    for key in CAMERAS:
        info, extrinsics, mount, raw, count, stable = scan[key]
        depth = unpack(raw, "<u2").reshape(90, 160)
        if count < 1:
            raise ValueError("missing_depth")
        pair = project(
            np.where(unpack(stable).reshape(depth.shape), depth, 0), info, extrinsics, np.asarray(mount)
        )
        sources[key] = standing_frame(pair, *frame)
    grid, count = scan["pc"]
    if count < 1:
        raise ValueError("missing_lidar")
    ends = np.argwhere(unpack(grid).reshape(120, 120, 52) >= count * 0.5)
    origin = np.asarray(scan["H"])[:3, 3]
    sources["lidar"] = (standing_frame((origin,), *frame)[0], (ends - [60, 60, 4] + 0.5) * 0.05)
    return sources


def replay(folder):
    model = load_model(0)
    scans = [read_scan(folder / f"scan{i}.json") for i in (1, 2, 3)]
    report = {"motion_allowed": False, "source": "standing_only"}
    for sensitivity in (False, True):
        frames = [observe(s, model, 0, sensitivity=sensitivity) for s in scans]
        # Two observations for free space, retain even one potential hazard.
        evidence = tuple(np.sum(part, axis=0) >= n for part, n in zip(zip(*frames), (2, 1, 2, 1)))
        report["sensitivity" if sensitivity else "conservative"] = {
            action: evaluate(action, {}, model, evidence)
            for action in ("scan", "check_ground", "check_lie_down")
        }
    empty = np.zeros(SHAPE, bool)
    report["check_stand_up"] = dict(
        evaluate("check_stand_up", {}, load_model(1), (empty, empty, empty[:, :, 0], empty[:, :, 0])),
        reason="no_supine_scan",
    )
    return report


if __name__ == "__main__":
    print(json.dumps(replay(Path(sys.argv[1])), ensure_ascii=False, indent=2))
