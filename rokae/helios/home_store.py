"""Map-scoped charging-point storage for the Helios home card."""

from __future__ import annotations

import math
import sqlite3
import threading
import time
from pathlib import Path


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _text(value, name, maximum=64):
    if not isinstance(value, str):
        raise ValueError(f"{name} must be a string")
    value = value.strip()
    if not value or len(value) > maximum or not value.isprintable():
        raise ValueError(f"{name} must be a printable string of 1..{maximum} characters")
    return value


class DockStore:
    def __init__(self, path):
        self.path = Path(path)
        self._lock = threading.RLock()
        self._db = None

    def open(self):
        with self._lock:
            if self._db is not None:
                return
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self._db = sqlite3.connect(self.path, check_same_thread=False)
            self._db.row_factory = sqlite3.Row
            with self._db:
                self._db.execute(
                    "CREATE TABLE IF NOT EXISTS docks ("
                    "map TEXT NOT NULL, name TEXT NOT NULL, x REAL NOT NULL, "
                    "y REAL NOT NULL, theta REAL NOT NULL, created_at INTEGER NOT NULL, "
                    "PRIMARY KEY (map, name))"
                )
                self._db.execute(
                    "CREATE TABLE IF NOT EXISTS selected (map TEXT PRIMARY KEY, name TEXT NOT NULL)"
                )

    def close(self):
        with self._lock:
            if self._db is not None:
                self._db.close()
                self._db = None

    def _require(self):
        if self._db is None:
            raise RuntimeError("dock store is not open")

    def list(self, map_name):
        self._require()
        map_name = _text(map_name, "map_name", 200)
        with self._lock:
            rows = self._db.execute(
                "SELECT name, x, y, theta, created_at FROM docks WHERE map=? ORDER BY name",
                (map_name,),
            ).fetchall()
            selected = self._db.execute(
                "SELECT name FROM selected WHERE map=?", (map_name,)
            ).fetchone()
        selected_name = selected["name"] if selected else None
        return [
            {
                "name": row["name"],
                "x": row["x"],
                "y": row["y"],
                "theta": row["theta"],
                "created_at": row["created_at"],
                "selected": row["name"] == selected_name,
            }
            for row in rows
        ]

    def get(self, map_name, name=None):
        self._require()
        map_name = _text(map_name, "map_name", 200)
        if name is not None:
            name = _text(name, "name")
        with self._lock:
            selected = self._db.execute(
                "SELECT name FROM selected WHERE map=?", (map_name,)
            ).fetchone()
            selected_name = selected["name"] if selected else None
            if name is None:
                name = selected_name
            if name is None:
                return None
            row = self._db.execute(
                "SELECT name, x, y, theta, created_at FROM docks WHERE map=? AND name=?",
                (map_name, name),
            ).fetchone()
        if row is None:
            return None
        return {
            "name": row["name"],
            "x": row["x"],
            "y": row["y"],
            "theta": row["theta"],
            "created_at": row["created_at"],
            "selected": name == selected_name,
        }

    def selected_name(self, map_name):
        self._require()
        with self._lock:
            row = self._db.execute(
                "SELECT name FROM selected WHERE map=?", (map_name,)
            ).fetchone()
        return row["name"] if row else None

    def upsert(self, map_name, name, x, y, theta, *, select=True):
        self._require()
        map_name = _text(map_name, "map_name", 200)
        name = _text(name, "name")
        for value, key in ((x, "x"), (y, "y"), (theta, "theta")):
            if not _finite(value):
                raise ValueError(f"{key} must be finite")
        with self._lock, self._db:
            self._db.execute(
                "INSERT INTO docks (map, name, x, y, theta, created_at) VALUES (?,?,?,?,?,?) "
                "ON CONFLICT(map, name) DO UPDATE SET x=excluded.x, y=excluded.y, "
                "theta=excluded.theta, created_at=excluded.created_at",
                (map_name, name, float(x), float(y), float(theta), int(time.time())),
            )
            if select:
                self._db.execute(
                    "INSERT INTO selected (map, name) VALUES (?,?) "
                    "ON CONFLICT(map) DO UPDATE SET name=excluded.name",
                    (map_name, name),
                )
        return self.get(map_name, name)

    def select(self, map_name, name):
        self._require()
        map_name = _text(map_name, "map_name", 200)
        name = _text(name, "name")
        with self._lock:
            row = self._db.execute(
                "SELECT 1 FROM docks WHERE map=? AND name=?", (map_name, name)
            ).fetchone()
            if row is None:
                raise ValueError(f"unknown dock {name!r} on map {map_name!r}")
            with self._db:
                self._db.execute(
                    "INSERT INTO selected (map, name) VALUES (?,?) "
                    "ON CONFLICT(map) DO UPDATE SET name=excluded.name",
                    (map_name, name),
                )
        return self.get(map_name, name)

    def delete(self, map_name, name):
        self._require()
        map_name = _text(map_name, "map_name", 200)
        name = _text(name, "name")
        with self._lock, self._db:
            changed = self._db.execute(
                "DELETE FROM docks WHERE map=? AND name=?", (map_name, name)
            ).rowcount
            if changed:
                selected = self._db.execute(
                    "SELECT name FROM selected WHERE map=?", (map_name,)
                ).fetchone()
                if selected and selected["name"] == name:
                    self._db.execute("DELETE FROM selected WHERE map=?", (map_name,))
        return bool(changed)
