"""Persistent, group-scoped SQLite storage for T800 taught points, sequences, and trajectories."""

from __future__ import annotations

import json
import math
import queue
import sqlite3
import threading
from contextlib import closing, contextmanager
from pathlib import Path

if __package__:
    from .teach_dynamics import group_dof, validate_side
else:
    from teach_dynamics import group_dof, validate_side


def label(value: object) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError("请输入名称")
    cleaned = value.strip()
    if len(cleaned) > 64:
        raise ValueError("名称长度不能超过 64 个字符")
    if not cleaned.isprintable():
        raise ValueError("名称不能包含不可见控制字符")
    return cleaned


def _validate_angles(angles: object, *, dof: int) -> list[float]:
    if not isinstance(angles, (list, tuple)) or len(angles) != dof:
        raise ValueError(f"关节角数组长度必须为 {dof}")
    out: list[float] = []
    for value in angles:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise TypeError("关节角必须是数字")
        num = float(value)
        if not math.isfinite(num):
            raise ValueError("关节角必须为有限实数")
        out.append(num)
    return out


class TeachStore:
    """SQLite store shared by T800 point2point_teach and trajectory_teach cards."""

    def __init__(self, path: str | Path):
        self.path = Path(path)

    def connect(self) -> sqlite3.Connection:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        db = sqlite3.connect(self.path, timeout=5.0)
        db.execute("PRAGMA foreign_keys = ON")
        db.execute("PRAGMA journal_mode = WAL")
        db.executescript(
            """
            CREATE TABLE IF NOT EXISTS points (
                side TEXT,
                name TEXT,
                angles TEXT NOT NULL,
                PRIMARY KEY(side, name)
            );
            CREATE TABLE IF NOT EXISTS steps (
                side TEXT,
                sequence TEXT,
                idx INTEGER,
                point TEXT NOT NULL,
                PRIMARY KEY(side, sequence, idx),
                FOREIGN KEY(side, point) REFERENCES points(side, name)
            );
            CREATE TABLE IF NOT EXISTS trajectories (
                side TEXT,
                name TEXT,
                samples TEXT NOT NULL,
                duration REAL NOT NULL,
                frames INTEGER NOT NULL,
                PRIMARY KEY(side, name)
            );
            CREATE TABLE IF NOT EXISTS interrupted_recordings (
                side TEXT,
                name TEXT,
                reason TEXT NOT NULL,
                PRIMARY KEY(side, name)
            );
            CREATE TABLE IF NOT EXISTS recording_frames (
                side TEXT,
                name TEXT,
                t REAL,
                angles TEXT NOT NULL,
                PRIMARY KEY(side, name, t),
                FOREIGN KEY(side, name) REFERENCES interrupted_recordings(side, name) ON DELETE CASCADE
            );
            """
        )
        return db

    def record(self, side: str, name: str, angles: list[float] | tuple[float, ...]) -> dict:
        side = validate_side(side)
        name = label(name)
        clean_angles = _validate_angles(angles, dof=group_dof(side))
        with closing(self.connect()) as db, db:
            try:
                db.execute(
                    "INSERT INTO points VALUES (?, ?, ?)",
                    (side, name, json.dumps(clean_angles, allow_nan=False)),
                )
            except sqlite3.IntegrityError as exc:
                raise ValueError("同侧已有同名点，请另取点名") from exc
        return {"side": side, "name": name, "joints_deg": clean_angles}

    def save_sequence(self, side: str, name: str, points: list[str] | tuple[str, ...]) -> dict:
        side = validate_side(side)
        name = label(name)
        clean_points = [label(item) for item in points]
        if not clean_points:
            raise ValueError("序列至少需要一个点")
        with closing(self.connect()) as db, db:
            db.execute("DELETE FROM steps WHERE side=? AND sequence=?", (side, name))
            for index, point in enumerate(clean_points):
                try:
                    db.execute(
                        "INSERT INTO steps VALUES (?, ?, ?, ?)",
                        (side, name, index, point),
                    )
                except sqlite3.IntegrityError as exc:
                    raise ValueError(f"{side} 部位没有点位 {point}") from exc
        return {"side": side, "sequence": name, "points": clean_points}

    def get(self, side: str, kind: str, name: str) -> list[dict]:
        side = validate_side(side)
        name = label(name)
        with closing(self.connect()) as db:
            if kind == "point":
                rows = db.execute(
                    "SELECT name, angles FROM points WHERE side=? AND name=?",
                    (side, name),
                ).fetchall()
            elif kind == "sequence":
                rows = db.execute(
                    """
                    SELECT p.name, p.angles
                    FROM steps s
                    JOIN points p ON s.side = p.side AND s.point = p.name
                    WHERE s.side=? AND s.sequence=?
                    ORDER BY s.idx
                    """,
                    (side, name),
                ).fetchall()
            else:
                raise ValueError("kind 必须是 point 或 sequence")
        if not rows:
            raise ValueError(f"未找到 {side} {kind} {name}")
        dof = group_dof(side)
        return [{"name": point, "joints_deg": _validate_angles(json.loads(angles), dof=dof)} for point, angles in rows]

    def list(self, side: str) -> dict:
        side = validate_side(side)
        with closing(self.connect()) as db:
            points = [
                row[0]
                for row in db.execute(
                    "SELECT name FROM points WHERE side=? ORDER BY name",
                    (side,),
                )
            ]
            sequences: dict[str, list[str]] = {}
            for seq, point in db.execute(
                "SELECT sequence, point FROM steps WHERE side=? ORDER BY sequence, idx",
                (side,),
            ):
                sequences.setdefault(seq, []).append(point)
        return {"side": side, "points": points, "sequences": sequences}

    def delete(self, side: str, kind: str, name: str) -> dict:
        side = validate_side(side)
        name = label(name)
        with closing(self.connect()) as db, db:
            if kind == "point":
                try:
                    count = db.execute(
                        "DELETE FROM points WHERE side=? AND name=?",
                        (side, name),
                    ).rowcount
                except sqlite3.IntegrityError as exc:
                    raise ValueError("点位仍被序列引用，请先编辑或删除序列") from exc
            elif kind == "sequence":
                count = db.execute(
                    "DELETE FROM steps WHERE side=? AND sequence=?",
                    (side, name),
                ).rowcount
            else:
                raise ValueError("kind 必须是 point 或 sequence")
        if not count:
            raise ValueError(f"未找到 {side} {kind} {name}")
        return {"side": side, "deleted": name, "kind": kind}

    @contextmanager
    def buffered_recording(self, side: str, name: str):
        side = validate_side(side)
        name = label(name)
        frames: queue.Queue[tuple[float, list[float]]] = queue.Queue(maxsize=1024)
        closing_writer = threading.Event()
        errors: list[Exception] = []
        end_reason: list[Exception] = []

        def writer() -> None:
            try:
                with self._recording_batches(side, name) as write:
                    while not closing_writer.is_set() or not frames.empty():
                        try:
                            batch = [frames.get(timeout=0.05)]
                        except queue.Empty:
                            continue
                        while len(batch) < 128:
                            try:
                                batch.append(frames.get_nowait())
                            except queue.Empty:
                                break
                        write(batch)
                    if end_reason:
                        raise end_reason[0]
            except (sqlite3.Error, OSError, RuntimeError, TypeError, ValueError) as exc:
                errors.append(exc)

        dof = group_dof(side)

        def append(t: float, angles: list[float] | tuple[float, ...]) -> None:
            if errors:
                raise RuntimeError(f"录制写盘失败：{errors[0]}")
            clean_angles = _validate_angles(angles, dof=dof)
            try:
                frames.put_nowait((float(t), clean_angles))
            except queue.Full:
                raise RuntimeError("录制写盘队列已满，已中止采集") from None

        worker = threading.Thread(target=writer, name="t800-recording-writer", daemon=True)
        worker.start()
        try:
            yield append
        except Exception as exc:
            end_reason.append(exc)
            raise
        finally:
            closing_writer.set()
            worker.join()
            if errors and (not end_reason or errors[0] is not end_reason[0]):
                raise RuntimeError(f"录制写盘失败：{errors[0]}") from errors[0]

    @contextmanager
    def _recording_batches(self, side: str, name: str):
        with closing(self.connect()) as db:
            first: float | None = None

            def append(batch: list[tuple[float, list[float]]]) -> None:
                nonlocal first
                origin = batch[0][0] if first is None else first
                with db:
                    if first is None:
                        db.execute("BEGIN IMMEDIATE")
                        if db.execute(
                            "SELECT 1 FROM trajectories WHERE side=? AND name=?",
                            (side, name),
                        ).fetchone():
                            raise ValueError("同侧已有同名轨迹，请另取名称")
                        if db.execute(
                            "SELECT 1 FROM interrupted_recordings WHERE side=? AND name=?",
                            (side, name),
                        ).fetchone():
                            raise ValueError("同侧已有同名未完成轨迹，请先删除或另取名称")
                        db.execute(
                            "INSERT INTO interrupted_recordings VALUES (?, ?, ?)",
                            (side, name, "录制未正常结束"),
                        )
                    db.executemany(
                        "INSERT INTO recording_frames VALUES (?, ?, ?, ?)",
                        (
                            (side, name, t - origin, json.dumps(q, allow_nan=False))
                            for t, q in batch
                        ),
                    )
                first = origin

            try:
                yield append
            except Exception as exc:
                if first is not None:
                    with db:
                        db.execute(
                            "UPDATE interrupted_recordings SET reason=? WHERE side=? AND name=?",
                            (str(exc) or type(exc).__name__, side, name),
                        )
                raise

    def mark_interrupted(self, side: str, name: str, reason: str) -> None:
        side = validate_side(side)
        name = label(name)
        with closing(self.connect()) as db, db:
            db.execute(
                "UPDATE interrupted_recordings SET reason=? WHERE side=? AND name=?",
                (str(reason), side, name),
            )

    def save_trajectory(
        self,
        side: str,
        name: str,
        samples: list[tuple[float, list[float]]],
        *,
        finish_recording: bool = False,
    ) -> None:
        side = validate_side(side)
        name = label(name)
        dof = group_dof(side)
        clean_samples = [(float(t), _validate_angles(q, dof=dof)) for t, q in samples]
        if len(clean_samples) < 2:
            raise ValueError("轨迹至少需要两帧")
        with closing(self.connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            if finish_recording:
                db.execute(
                    "DELETE FROM interrupted_recordings WHERE side=? AND name=?",
                    (side, name),
                )
            elif db.execute(
                "SELECT 1 FROM interrupted_recordings WHERE side=? AND name=?",
                (side, name),
            ).fetchone():
                raise ValueError("同侧已有同名轨迹，请另取名称")
            try:
                db.execute(
                    "INSERT INTO trajectories VALUES (?, ?, ?, ?, ?)",
                    (
                        side,
                        name,
                        json.dumps(clean_samples, allow_nan=False),
                        clean_samples[-1][0],
                        len(clean_samples),
                    ),
                )
            except sqlite3.IntegrityError as exc:
                raise ValueError("同侧已有同名轨迹，请另取名称") from exc

    def trajectory(self, side: str, name: str) -> list[tuple[float, list[float]]]:
        side = validate_side(side)
        name = label(name)
        with closing(self.connect()) as db:
            row = db.execute(
                "SELECT samples FROM trajectories WHERE side=? AND name=?",
                (side, name),
            ).fetchone()
            if row is None and db.execute(
                "SELECT 1 FROM interrupted_recordings WHERE side=? AND name=?",
                (side, name),
            ).fetchone():
                raise ValueError("轨迹录制不完整，已保留采样；请选择完整轨迹回放")
        if row is None:
            raise ValueError(f"未找到 {side} 轨迹 {name}")
        dof = group_dof(side)
        return [(float(t), _validate_angles(q, dof=dof)) for t, q in json.loads(row[0])]

    def partial_summary(self, side: str, name: str) -> dict | None:
        side = validate_side(side)
        name = label(name)
        with closing(self.connect()) as db:
            row = db.execute(
                "SELECT reason FROM interrupted_recordings WHERE side=? AND name=?",
                (side, name),
            ).fetchone()
            if row is None:
                return None
            count, duration = db.execute(
                "SELECT COUNT(*), COALESCE(MAX(t), 0.0) FROM recording_frames WHERE side=? AND name=?",
                (side, name),
            ).fetchone()
        return {
            "complete": False,
            "reason": row[0],
            "samples": count,
            "duration_s": round(float(duration), 3),
        }

    def has_trajectory_name(self, side: str, name: str) -> bool:
        side = validate_side(side)
        name = label(name)
        with closing(self.connect()) as db:
            return bool(
                db.execute(
                    """
                    SELECT 1 FROM trajectories WHERE side=? AND name=?
                    UNION ALL
                    SELECT 1 FROM interrupted_recordings WHERE side=? AND name=?
                    """,
                    (side, name, side, name),
                ).fetchone()
            )

    def trajectories(self, side: str) -> list[dict]:
        side = validate_side(side)
        with closing(self.connect()) as db:
            complete = [
                {
                    "name": name,
                    "complete": True,
                    "duration_s": round(float(duration), 3),
                    "samples": frames,
                }
                for name, duration, frames in db.execute(
                    "SELECT name, duration, frames FROM trajectories WHERE side=?",
                    (side,),
                )
            ]
            partial = [
                {
                    "name": name,
                    "complete": False,
                    "reason": reason,
                    "duration_s": round(float(duration), 3),
                    "samples": count,
                }
                for name, reason, count, duration in db.execute(
                    """
                    SELECT r.name, r.reason, COUNT(f.t), COALESCE(MAX(f.t), 0.0)
                    FROM interrupted_recordings r
                    LEFT JOIN recording_frames f ON r.side = f.side AND r.name = f.name
                    WHERE r.side=?
                    GROUP BY r.name, r.reason
                    """,
                    (side,),
                )
            ]
        return sorted([*complete, *partial], key=lambda item: item["name"])

    def delete_trajectory(self, side: str, name: str) -> None:
        side = validate_side(side)
        name = label(name)
        with closing(self.connect()) as db, db:
            deleted = db.execute(
                "DELETE FROM trajectories WHERE side=? AND name=?",
                (side, name),
            ).rowcount
            if not deleted:
                deleted = db.execute(
                    "DELETE FROM interrupted_recordings WHERE side=? AND name=?",
                    (side, name),
                ).rowcount
        if not deleted:
            raise ValueError(f"未找到 {side} 轨迹 {name}")
