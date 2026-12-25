"""Built-in validator implementing every acceptance check for TRON2 VLA record archives."""

from __future__ import annotations

import bisect
import json
import math
from pathlib import Path
import shutil
import sqlite3
import tempfile
from typing import Any, Dict, List
import zipfile
import zlib

import numpy as np

from .cdr import CDRReader, decode_cdr_compressed_image
from .contract import (
    DEPTH_BYTES,
    EXPECTED_18D,
    GRIPPER_CONVENTION,
    MAX_SKEW_NS,
    MAX_SKEW_OUT_OF_TOL_RATIO,
    RECORD_TOPICS,
    SYNC_PAIRS,
    TOPIC_ACTION_JOINTS,
)


def validate_record_zip(zip_path: Path, *, source_db: Path | None = None) -> Dict[str, Any]:
    """Validate a TRON2 recorder ZIP archive against every acceptance criterion."""
    zip_path = Path(zip_path)
    errs: List[str] = []
    warnings: List[str] = []
    topic_reports: List[Dict[str, Any]] = []
    sync_reports: List[Dict[str, Any]] = []
    manifest: Dict[str, Any] = {}

    if not zip_path.is_file():
        return {
            "passed": False,
            "archive": zip_path.name,
            "errors": [f"归档文件不存在: {zip_path.name}"],
            "warnings": [],
            "manifest": {},
            "topics": [],
            "sync_pairs": [],
        }

    expected_topic_names = {t["topic"] for t in RECORD_TOPICS}

    with zipfile.ZipFile(zip_path) as zf:
        names = set(zf.namelist())
        for req in ("manifest.json", "metadata.yaml", "bag_0.db3"):
            if req not in names:
                errs.append(f"missing {req}")
        if errs:
            return {
                "passed": False,
                "archive": zip_path.name,
                "errors": errs,
                "warnings": warnings,
                "manifest": {},
                "topics": [],
                "sync_pairs": [],
            }

        manifest = json.loads(zf.read("manifest.json").decode("utf-8"))
        dur_ns = int(manifest.get("duration_ns") or 0)
        dur_s = dur_ns / 1e9
        if manifest.get("state") != "saved" or manifest.get("total_dropped", 0) != 0:
            errs.append("manifest state != saved or total_dropped != 0")
        if not str(manifest.get("task") or "").strip():
            errs.append("manifest task is empty")

        started = manifest.get("started_at_ns")
        ended = manifest.get("ended_at_ns")
        if (
            type(started) is not int
            or type(ended) is not int
            or not 0 < started < ended
            or ended - started != dur_ns
        ):
            errs.append("Invalid started_at_ns / ended_at_ns / duration_ns")

        by_name = {e["topic"]: e for e in manifest.get("topics", [])}
        telemetry = (manifest.get("motion") or {}).get("telemetry")
        if telemetry is not None:
            samples = by_name.get(TOPIC_ACTION_JOINTS, {}).get("written")
            moving = (manifest.get("phase_counts") or {}).get("moving")
            if (
                telemetry.get("passed") is not True
                or telemetry.get("frames") != samples
                or not moving
                or telemetry.get("moving_frames") != moving
            ):
                errs.append("Motion telemetry missing, stale or inconsistent")

        ts_by_topic: Dict[str, List[int]] = {}
        with tempfile.TemporaryDirectory() as tmp:
            # During save the immutable source is still available. For later
            # self-checks extract with bounded RAM and verify ZIP CRC.
            db = source_db or Path(tmp) / "bag_0.db3"
            if source_db is None:
                with zf.open("bag_0.db3") as src, db.open("wb") as dst:
                    shutil.copyfileobj(src, dst, length=2**20)
            if db.stat().st_size != zf.getinfo("bag_0.db3").file_size:
                errs.append("SQLite ZIP size mismatch")
            con = sqlite3.connect(f"file:{db}?mode=ro", uri=True)
            try:
                topics = {
                    tid: (name, rtype)
                    for tid, name, rtype in con.execute("SELECT id, name, type FROM topics")
                }
                present_names = {name for _, (name, _) in topics.items()}
                missing_topics = sorted(expected_topic_names - present_names)
                if missing_topics:
                    errs.append(f"missing required topics: {', '.join(missing_topics)}")

                for tid, (tname, rtype) in sorted(topics.items(), key=lambda kv: kv[1][0]):
                    rows = con.execute(
                        "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp ASC",
                        (tid,),
                    )
                    ts = [
                        r[0]
                        for r in con.execute(
                            "SELECT timestamp FROM messages WHERE topic_id=? ORDER BY timestamp ASC",
                            (tid,),
                        )
                    ]
                    if ts:
                        entry = by_name.get(tname) or {}
                        if (
                            entry.get("first_recv_ns"),
                            entry.get("last_recv_ns"),
                            entry.get("written"),
                        ) != (ts[0], ts[-1], len(ts)):
                            errs.append(f"{tname}: manifest timestamps/count disagree with database")
                        if (
                            isinstance(started, int)
                            and isinstance(ended, int)
                            and not started <= ts[0] <= ts[-1] <= ended
                        ):
                            errs.append(f"{tname}: samples outside recording window")
                    ts_by_topic[tname] = ts
                    hz = (len(ts) / dur_s) if dur_s > 0 else 0.0
                    item: Dict[str, Any] = {
                        "topic": tname,
                        "ros_type": rtype,
                        "frames": len(ts),
                        "first_recv_ns": ts[0] if ts else None,
                        "last_recv_ns": ts[-1] if ts else None,
                        "max_interval_ns": max((r - l for l, r in zip(ts, ts[1:])), default=0),
                        "hz": round(hz, 2),
                    }

                    if not ts:
                        errs.append(f"{tname}: 0 frames")
                    elif tname.endswith("_depth"):
                        bad_sz = 0
                        bad_valid = 0
                        for _, raw in rows:
                            _, _, _, fmt, payload = decode_cdr_compressed_image(raw)
                            try:
                                dec = zlib.decompress(payload)
                            except Exception:
                                bad_sz += 1
                                continue
                            if "compressedDepth zlib" not in fmt or len(dec) != DEPTH_BYTES:
                                bad_sz += 1
                                continue
                            arr = np.frombuffer(dec, dtype="<u2")
                            if not np.any((arr > 0) & (arr < 65535)):
                                bad_valid += 1
                        item["bad_size"] = bad_sz
                        item["all_invalid"] = bad_valid
                        if bad_sz or bad_valid:
                            errs.append(f"{tname}: bad_size={bad_sz}, all_invalid={bad_valid}")
                    elif tname.endswith("/state/joints") or tname.endswith("/action/joints"):
                        actives = set()
                        phases = set()
                        for idx, (_, raw) in enumerate(rows):
                            doc = json.loads(CDRReader(raw).text())
                            if doc.get("joint_names") != list(EXPECTED_18D) or doc.get("dof") != 18:
                                errs.append(f"{tname}: joint_names/dof mismatch")
                                break
                            if doc.get("gripper_convention") != GRIPPER_CONVENTION:
                                errs.append(f"{tname}: gripper_convention={doc.get('gripper_convention')!r}")
                                break
                            vals = doc.get("values", [])
                            if len(vals) != 18 or not all(
                                isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                                for v in vals
                            ):
                                errs.append(f"{tname}: invalid 18D values at frame {idx}")
                                break
                            actives.add(doc.get("motion_active"))
                            phases.add(doc.get("phase"))
                        item["motion_active_seen"] = sorted(actives, key=str)
                        item["phases_seen"] = sorted(phases, key=str)
                    elif tname.endswith("/state/eef") or tname.endswith("/action/eef"):
                        actives = set()
                        for idx, (_, raw) in enumerate(rows):
                            doc = json.loads(CDRReader(raw).text())
                            if doc.get("gripper_convention") != GRIPPER_CONVENTION:
                                errs.append(f"{tname}: gripper_convention={doc.get('gripper_convention')!r}")
                                break
                            bad_eef = False
                            for side in ("left", "right"):
                                side_d = doc.get(side) or {}
                                pose = side_d.get("pose") or []
                                grip = side_d.get("gripper")
                                if (
                                    len(pose) != 7
                                    or not all(
                                        isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                                        for v in pose
                                    )
                                    or not isinstance(grip, (int, float))
                                    or isinstance(grip, bool)
                                    or not math.isfinite(grip)
                                ):
                                    errs.append(f"{tname}: invalid {side} EEF values at frame {idx}")
                                    bad_eef = True
                                    break
                            if bad_eef:
                                break
                            actives.add(doc.get("motion_active"))
                        item["motion_active_seen"] = sorted(actives, key=str)
                    else:
                        bad_jpeg = 0
                        for _, raw in rows:
                            _, _, _, fmt, payload = decode_cdr_compressed_image(raw)
                            if (
                                "jpeg" not in fmt.lower()
                                or not payload.startswith(b"\xff\xd8")
                                or not payload.endswith(b"\xff\xd9")
                            ):
                                bad_jpeg += 1
                        item["bad_jpeg_sample"] = bad_jpeg
                        if bad_jpeg:
                            errs.append(f"{tname}: invalid JPEG framing")

                    topic_reports.append(item)
            finally:
                con.close()

        received = [stamps for stamps in ts_by_topic.values() if stamps]
        if sum(map(len, received)) != manifest.get("total_written"):
            errs.append("manifest total_written mismatch")
        if received:
            first = min(t[0] for t in received)
            last = max(t[-1] for t in received)
            metadata = zf.read("metadata.yaml").decode("utf-8").splitlines()
            if (
                f"    nanoseconds_since_epoch: {first}" not in metadata
                or f"    nanoseconds: {last - first}" not in metadata
                or f"  message_count: {sum(map(len, received))}" not in metadata
            ):
                errs.append("metadata.yaml timing/count mismatch")

        # Check same-view RGB <-> Depth skew (< 40 ms, < 2% out-of-tolerance)
        for rgb, dep in SYNC_PAIRS:
            rts, dts = ts_by_topic.get(rgb, []), ts_by_topic.get(dep, [])
            if not rts or not dts:
                errs.append(f"missing pair {rgb} <-> {dep}")
                sync_reports.append(
                    {
                        "rgb_topic": rgb,
                        "depth_topic": dep,
                        "passed": False,
                        "missing": True,
                    }
                )
                continue
            skews: List[int] = []
            for t in rts:
                i = bisect.bisect_left(dts, t)
                cand = [dts[j] for j in (i - 1, i) if 0 <= j < len(dts)]
                skews.append(min(abs(c - t) for c in cand))
            over = sum(1 for s in skews if s > MAX_SKEW_NS)
            ratio = over / len(skews)
            pair_ok = ratio < MAX_SKEW_OUT_OF_TOL_RATIO
            if not pair_ok:
                errs.append(f"sync {rgb}<->{dep}: {ratio * 100:.2f}% > 40ms")
            sync_reports.append(
                {
                    "rgb_topic": rgb,
                    "depth_topic": dep,
                    "rgb_frames": len(rts),
                    "depth_frames": len(dts),
                    "max_skew_ms": round(max(skews) / 1e6, 2),
                    "avg_skew_ms": round((sum(skews) / len(skews)) / 1e6, 2),
                    "over_40ms_count": over,
                    "over_40ms_pct": round(ratio * 100.0, 2),
                    "passed": pair_ok,
                }
            )

    return {
        "passed": len(errs) == 0,
        "archive": zip_path.name,
        "started_at_ns": started,
        "ended_at_ns": ended,
        "duration_s": round(int(manifest.get("duration_ns") or 0) / 1e9, 2),
        "task": manifest.get("task"),
        "state": manifest.get("state"),
        "total_written": manifest.get("total_written"),
        "total_dropped": manifest.get("total_dropped"),
        "errors": errs,
        "warnings": warnings,
        "topics": topic_reports,
        "sync_pairs": sync_reports,
    }
