"""Kuavo arm teaching assets. Times are relative seconds, angles are radians."""

from __future__ import annotations

import json
import math
import sqlite3
from contextlib import closing, contextmanager
from pathlib import Path


MAX_SECONDS = 300
RECORD_HZ = 50
MAX_FRAMES = MAX_SECONDS * RECORD_HZ + 1
MAX_POINTS = 100


def validate_name(name: str) -> str:
    if not isinstance(name, str) or not name.isprintable() or not 1 <= len(name.strip()) <= 64:
        raise ValueError("请输入 1～64 个可打印字符作为名称")
    return name.strip()


def _table(side, kind):
    if side not in ("left", "right", "arms"):
        raise ValueError("示教部位必须是 left、right 或 arms")
    if kind not in ("point", "sequence", "trajectory"):
        raise ValueError("无效的示教类型")
    return {"point": "points", "sequence": "steps", "trajectory": "trajectories"}[kind]


def _check_model(model):
    if not isinstance(model, str) or not model.strip():
        raise ValueError("缺少运行时模型标识")


def _angles(side, q):
    dof = 14 if side == "arms" else 7
    if not isinstance(q, (list, tuple)) or len(q) != dof:
        raise ValueError(f"关节角数组长度必须为 {dof}")
    if any(type(v) not in (float, int) or not -math.inf < v < math.inf for v in q):
        raise ValueError("关节角必须为有限实数")
    try:
        return [float(v) for v in q]
    except OverflowError as exc:
        raise ValueError("关节角数值过大") from exc


def _trajectory(side, frames):
    if not isinstance(frames, (list, tuple)) or not 2 <= len(frames) <= MAX_FRAMES:
        raise ValueError(f"轨迹必须包含 2～{MAX_FRAMES} 帧")
    result = []
    for frame in frames:
        if not isinstance(frame, (list, tuple)) or len(frame) != 2:
            raise ValueError("无效的轨迹帧")
        t, q = frame
        if (type(t) not in (float, int) or not 0 <= t <= MAX_SECONDS
                or (t <= result[-1][0] if result else t != 0)):
            raise ValueError(f"轨迹时间必须从零开始、严格递增并且不超过 {MAX_SECONDS} 秒")
        result.append((float(t), _angles(side, q)))
    return result


class TeachStore:
    """Each call owns one connection. A failed sequence edit preserves the previous order."""

    def __init__(self, path):
        self.path = Path(path)

    @contextmanager
    def _db(self):
        try:
            self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            with closing(sqlite3.connect(self.path)) as db, db:
                db.executescript("""
                    PRAGMA foreign_keys = ON;
                    CREATE TABLE IF NOT EXISTS points (
                        side TEXT, name TEXT, model TEXT NOT NULL, data TEXT NOT NULL,
                        PRIMARY KEY (side, name));
                    CREATE TABLE IF NOT EXISTS steps (
                        side TEXT, name TEXT, idx INTEGER, point TEXT NOT NULL,
                        PRIMARY KEY (side, name, idx),
                        FOREIGN KEY (side, point) REFERENCES points(side, name));
                    CREATE TABLE IF NOT EXISTS trajectories (
                        side TEXT, name TEXT, model TEXT NOT NULL, data TEXT NOT NULL,
                        PRIMARY KEY (side, name));
                """)
                yield db
        except (OSError, sqlite3.Error) as exc:
            raise ValueError(f"示教存储不可用（{type(exc).__name__}）") from exc

    def _insert(self, side, kind, name, model, data):
        table = _table(side, kind)
        name = validate_name(name)
        _check_model(model)
        payload = json.dumps(data, allow_nan=False, separators=(",", ":"))
        with self._db() as db:
            try:
                db.execute(f"INSERT INTO {table} VALUES (?, ?, ?, ?)", (side, name, model, payload))
            except sqlite3.IntegrityError as exc:
                raise ValueError("所选部位已有同名记录，请另取名称") from exc

    def save_point(self, side, name, model, q):
        self._insert(side, "point", name, model, _angles(side, q))

    def save_trajectory(self, side, name, model, frames):
        self._insert(side, "trajectory", name, model, _trajectory(side, frames))

    def save_sequence(self, side, name, model, point_names):
        _table(side, "sequence")
        name = validate_name(name)
        _check_model(model)
        if not isinstance(point_names, (list, tuple)) or not 1 <= len(point_names) <= MAX_POINTS:
            raise ValueError(f"序列需要 1～{MAX_POINTS} 个点名")
        with self._db() as db:
            db.execute("DELETE FROM steps WHERE side=? AND name=?", (side, name))
            for idx, point in enumerate(point_names):
                point = validate_name(point)
                inserted = db.execute("""
                    INSERT INTO steps SELECT side, ?, ?, name FROM points
                    WHERE side=? AND name=? AND model=?
                """, (name, idx, side, point, model))
                if not inserted.rowcount:
                    raise ValueError(f"点位不存在或与当前模型不匹配（{point}）")

    def load(self, side, kind, name, model) -> list[tuple[float, list[float]]]:
        table = _table(side, kind)
        name = validate_name(name)
        _check_model(model)
        query = """
            SELECT p.model, p.data FROM steps s
            LEFT JOIN points p ON s.side=p.side AND s.point=p.name
            WHERE s.side=? AND s.name=? ORDER BY s.idx
        """ if kind == "sequence" else f"SELECT model, data FROM {table} WHERE side=? AND name=?"
        with self._db() as db:
            rows = db.execute(query, (side, name)).fetchall()
        if not rows:
            raise ValueError("未找到指定的示教记录")
        if any(saved != model for saved, _ in rows):
            raise ValueError("示教记录与当前机器人模型不匹配")
        if kind == "trajectory":
            return _trajectory(side, json.loads(rows[0][1]))
        return [(0., _angles(side, json.loads(data))) for _, data in rows]

    def list(self, side, kind) -> list[str]:
        table = _table(side, kind)
        with self._db() as db:
            return [row[0] for row in db.execute(
                f"SELECT DISTINCT name FROM {table} WHERE side=? ORDER BY name", (side,))]

    def delete(self, side, kind, name):
        table = _table(side, kind)
        with self._db() as db:
            try:
                deleted = db.execute(f"DELETE FROM {table} WHERE side=? AND name=?",
                                     (side, validate_name(name)))
            except sqlite3.IntegrityError as exc:
                raise ValueError("该点位仍被序列引用，请先修改或删除序列") from exc
            if not deleted.rowcount:
                raise ValueError("未找到指定的示教记录")
