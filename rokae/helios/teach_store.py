"""Persistent, arm-scoped taught points and ordered point sequences."""

from contextlib import closing, contextmanager
import json
from pathlib import Path
import queue
import sqlite3
import threading


def label(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("请输入名称")
    return value.strip()


class TeachEntryNotFound(ValueError):
    """A point or sequence is absent for the requested arm."""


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
            CREATE TABLE IF NOT EXISTS interrupted_recordings (
                side TEXT, name TEXT, reason TEXT NOT NULL, PRIMARY KEY(side, name));
            CREATE TABLE IF NOT EXISTS recording_frames (
                side TEXT, name TEXT, t REAL, angles TEXT NOT NULL, PRIMARY KEY(side, name, t),
                FOREIGN KEY(side, name) REFERENCES interrupted_recordings(side, name) ON DELETE CASCADE);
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
            return self.read_points(db, side, kind, name)

    @staticmethod
    def read_points(db, side, kind, name):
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
            raise TeachEntryNotFound(f"未找到 {side} {kind} {name}")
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

    @contextmanager
    def buffered_recording(self, side, name):
        frames = queue.Queue(maxsize=1024)
        closing_writer = threading.Event()
        errors = []
        end_reason = []

        def writer():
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
            except Exception as exc:
                errors.append(exc)

        def append(t, angles):
            if errors:
                raise RuntimeError(f"录制写盘失败：{errors[0]}")
            try:
                frames.put_nowait((t, angles))
            except queue.Full:
                raise RuntimeError("录制写盘队列已满，已中止采集") from None

        worker = threading.Thread(target=writer, name="helios-recording-writer")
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
    def _recording_batches(self, side, name):
        with closing(self.connect()) as db:
            first = None

            def append(batch):
                nonlocal first
                origin = batch[0][0] if first is None else first
                with db:
                    if first is None:
                        db.execute("BEGIN IMMEDIATE")
                        if db.execute("SELECT 1 FROM trajectories WHERE side=? AND name=?", (side, name)).fetchone():
                            raise ValueError("同侧已有同名轨迹")
                        db.execute("INSERT INTO interrupted_recordings VALUES (?,?,?)",
                                   (side, name, "录制未正常结束"))
                    db.executemany("INSERT INTO recording_frames VALUES (?,?,?,?)",
                                   ((side, name, t - origin, json.dumps(q, allow_nan=False)) for t, q in batch))
                first = origin

            try:
                yield append
            except Exception as exc:
                if first is not None:
                    with db:
                        db.execute("UPDATE interrupted_recordings SET reason=? WHERE side=? AND name=?",
                                   (str(exc) or type(exc).__name__, side, name))
                raise

    def save_trajectory(self, side, name, samples, *, finish_recording=False):
        with closing(self.connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            if finish_recording:
                db.execute("DELETE FROM interrupted_recordings WHERE side=? AND name=?", (side, name))
            elif db.execute("SELECT 1 FROM interrupted_recordings WHERE side=? AND name=?", (side, name)).fetchone():
                raise ValueError("同侧已有同名轨迹，请另取名称")
            try:
                db.execute("INSERT INTO trajectories VALUES (?, ?, ?, ?, ?)",
                           (side, name, json.dumps(samples, allow_nan=False), samples[-1][0], len(samples)))
            except sqlite3.IntegrityError as exc:
                raise ValueError("同侧已有同名轨迹，请另取名称") from exc

    def trajectory(self, side, name):
        with closing(self.connect()) as db:
            row = db.execute("SELECT samples FROM trajectories WHERE side=? AND name=?", (side, name)).fetchone()
            if row is None and db.execute("SELECT 1 FROM interrupted_recordings WHERE side=? AND name=?",
                                          (side, name)).fetchone():
                raise ValueError("轨迹录制不完整，已保留采样；请选择完整轨迹回放")
        if row is None:
            raise ValueError(f"未找到 {side} 轨迹 {name}")
        return json.loads(row[0])

    def partial_summary(self, side, name):
        with closing(self.connect()) as db:
            row = db.execute("""
                SELECT reason, COUNT(t), MAX(t) FROM interrupted_recordings JOIN recording_frames
                USING(side, name) WHERE side=? AND name=? GROUP BY side, name
            """, (side, name)).fetchone()
            if not row:
                return None
            def endpoint(order):
                return json.loads(db.execute("SELECT angles FROM recording_frames WHERE side=? AND name=? "
                                             f"ORDER BY t {order} LIMIT 1", (side, name)).fetchone()[0])
            return {"complete": False, "reason": row[0], "samples": row[1], "duration_s": row[2],
                    "start_deg": endpoint("ASC"), "end_deg": endpoint("DESC")}

    def mark_interrupted(self, side, name, reason):
        with closing(self.connect()) as db, db:
            db.execute("UPDATE interrupted_recordings SET reason=? WHERE side=? AND name=?", (reason, side, name))

    def trajectories(self, side):
        with closing(self.connect()) as db:
            rows = db.execute("""
                SELECT name, duration, frames, NULL FROM trajectories WHERE side=?
                UNION ALL
                SELECT r.name, MAX(f.t), COUNT(*), r.reason FROM interrupted_recordings r
                JOIN recording_frames f USING(side, name) WHERE r.side=? GROUP BY r.name ORDER BY name
            """, (side, side))
            return [{"name": n, "duration_s": t, "samples": count, "complete": reason is None,
                     **({"reason": reason} if reason else {})} for n, t, count, reason in rows]

    def delete_trajectory(self, side, name):
        with closing(self.connect()) as db, db:
            keys = (side, name)
            full = db.execute("DELETE FROM trajectories WHERE side=? AND name=?", keys).rowcount
            partial = db.execute("DELETE FROM interrupted_recordings WHERE side=? AND name=?", keys).rowcount
            if not full and not partial:
                raise ValueError(f"未找到 {side} 轨迹 {name}")
