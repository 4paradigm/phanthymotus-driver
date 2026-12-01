"""Persistent, arm-scoped taught points and ordered point sequences."""

from contextlib import closing
import json
from pathlib import Path
import sqlite3


def label(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("请输入名称")
    return value.strip()


class TeachStore:
    def __init__(self, path):
        self.path = Path(path)

    def connect(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        db = sqlite3.connect(self.path)
        db.execute("PRAGMA foreign_keys = ON")
        db.executescript("""
            CREATE TABLE IF NOT EXISTS points (
                side TEXT, name TEXT, angles TEXT NOT NULL, PRIMARY KEY(side, name));
            CREATE TABLE IF NOT EXISTS steps (
                side TEXT, sequence TEXT, idx INTEGER, point TEXT NOT NULL,
                PRIMARY KEY(side, sequence, idx),
                FOREIGN KEY(side, point) REFERENCES points(side, name));
            CREATE TABLE IF NOT EXISTS trajectories (
                side TEXT, name TEXT, samples TEXT NOT NULL, duration REAL NOT NULL,
                frames INTEGER NOT NULL, PRIMARY KEY(side, name));
        """)
        return db

    def record(self, side, name, angles):
        with closing(self.connect()) as db, db:
            try:
                db.execute("INSERT INTO points VALUES (?, ?, ?)", (side, name, json.dumps(angles, allow_nan=False)))
            except sqlite3.IntegrityError as exc:
                raise ValueError("同侧已有同名点，请另取点名") from exc
        return {"side": side, "name": name, "joints_deg": angles}

    def save_sequence(self, side, name, points):
        if not points:
            raise ValueError("序列至少需要一个点")
        with closing(self.connect()) as db, db:
            db.execute("DELETE FROM steps WHERE side=? AND sequence=?", (side, name))
            for index, point in enumerate(points):
                try:
                    db.execute("INSERT INTO steps VALUES (?, ?, ?, ?)", (side, name, index, point))
                except sqlite3.IntegrityError as exc:
                    raise ValueError(f"{side} 手臂没有点位 {point}") from exc
        return {"side": side, "sequence": name, "points": points}

    def get(self, side, kind, name):
        with closing(self.connect()) as db:
            if kind == "point":
                rows = db.execute("SELECT name, angles FROM points WHERE side=? AND name=?", (side, name)).fetchall()
            elif kind == "sequence":
                rows = db.execute("""
                    SELECT p.name, p.angles FROM steps s JOIN points p
                    ON s.side=p.side AND s.point=p.name WHERE s.side=? AND s.sequence=? ORDER BY s.idx
                """, (side, name)).fetchall()
            else:
                raise ValueError("kind 必须是 point 或 sequence")
        if not rows:
            raise ValueError(f"未找到 {side} {kind} {name}")
        return [{"name": point, "joints_deg": json.loads(angles)} for point, angles in rows]

    def list(self, side):
        with closing(self.connect()) as db:
            points = [r[0] for r in db.execute("SELECT name FROM points WHERE side=? ORDER BY name", (side,))]
            sequences = {}
            for seq, point in db.execute("SELECT sequence, point FROM steps WHERE side=? ORDER BY sequence,idx", (side,)):
                sequences.setdefault(seq, []).append(point)
        return {"side": side, "points": points, "sequences": sequences}

    def delete(self, side, kind, name):
        with closing(self.connect()) as db, db:
            if kind == "point":
                try:
                    count = db.execute("DELETE FROM points WHERE side=? AND name=?", (side, name)).rowcount
                except sqlite3.IntegrityError as exc:
                    raise ValueError("点位仍被序列引用，请先编辑或删除序列") from exc
            elif kind == "sequence":
                count = db.execute("DELETE FROM steps WHERE side=? AND sequence=?", (side, name)).rowcount
            else:
                raise ValueError("kind 必须是 point 或 sequence")
        if not count:
            raise ValueError(f"未找到 {side} {kind} {name}")
        return {"side": side, "deleted": name, "kind": kind}

    def save_trajectory(self, side, name, samples):
        with closing(self.connect()) as db, db:
            try:
                db.execute("INSERT INTO trajectories VALUES (?, ?, ?, ?, ?)",
                           (side, name, json.dumps(samples, allow_nan=False), samples[-1][0], len(samples)))
            except sqlite3.IntegrityError as exc:
                raise ValueError("同侧已有同名轨迹，请另取名称") from exc

    def trajectory(self, side, name):
        with closing(self.connect()) as db:
            row = db.execute("SELECT samples FROM trajectories WHERE side=? AND name=?", (side, name)).fetchone()
        if row is None:
            raise ValueError(f"未找到 {side} 轨迹 {name}")
        return json.loads(row[0])

    def trajectories(self, side):
        with closing(self.connect()) as db:
            rows = db.execute("SELECT name, duration, frames FROM trajectories WHERE side=? ORDER BY name", (side,))
            return [{"name": n, "duration_s": t, "samples": count} for n, t, count in rows]

    def delete_trajectory(self, side, name):
        with closing(self.connect()) as db, db:
            if not db.execute("DELETE FROM trajectories WHERE side=? AND name=?", (side, name)).rowcount:
                raise ValueError(f"未找到 {side} 轨迹 {name}")
