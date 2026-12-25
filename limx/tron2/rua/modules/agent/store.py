"""SQLite + JPEG observation storage for the RUA Agent module."""

from __future__ import annotations

import json
from pathlib import Path
import re
import shutil
import sqlite3
import threading
import time
from typing import Any, Dict, List, Optional, Tuple
import uuid

_SAFE_ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,80}$")
_SAFE_CAM_RE = re.compile(r"^[a-z0-9_]{1,32}$")


class AgentStore:
    """Thread-safe SQLite store for Agent conversations, messages, observations, and transfer guard."""

    def __init__(self, data_dir: str | Path) -> None:
        self.data_dir = Path(data_dir)
        self.obs_dir = self.data_dir / "observations"
        self.db_path = self.data_dir / "agent.db"
        self.data_dir.mkdir(parents=True, exist_ok=True)
        self.obs_dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        self._conn = sqlite3.connect(str(self.db_path), check_same_thread=False)
        self._conn.row_factory = sqlite3.Row
        self._init_schema()

    def _init_schema(self) -> None:
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("PRAGMA journal_mode=WAL;")
            cur.execute("PRAGMA foreign_keys=ON;")
            cur.executescript(
                """
                CREATE TABLE IF NOT EXISTS conversations (
                    id TEXT PRIMARY KEY,
                    title TEXT NOT NULL,
                    status TEXT NOT NULL DEFAULT 'idle',
                    system_prompt_override TEXT,
                    summary TEXT NOT NULL DEFAULT '',
                    summary_up_to_seq INTEGER NOT NULL DEFAULT 0,
                    last_input_tokens INTEGER NOT NULL DEFAULT 0,
                    total_input_tokens INTEGER NOT NULL DEFAULT 0,
                    total_output_tokens INTEGER NOT NULL DEFAULT 0,
                    total_cache_read_tokens INTEGER NOT NULL DEFAULT 0,
                    total_cache_creation_tokens INTEGER NOT NULL DEFAULT 0,
                    turn_count INTEGER NOT NULL DEFAULT 0,
                    tool_call_count INTEGER NOT NULL DEFAULT 0,
                    last_error TEXT,
                    created_at REAL NOT NULL,
                    updated_at REAL NOT NULL
                );

                CREATE TABLE IF NOT EXISTS messages (
                    id TEXT PRIMARY KEY,
                    conversation_id TEXT NOT NULL,
                    seq INTEGER NOT NULL,
                    role TEXT NOT NULL,
                    turn_index INTEGER NOT NULL DEFAULT 0,
                    blocks_json TEXT NOT NULL,
                    usage_json TEXT,
                    elapsed_s REAL,
                    created_at REAL NOT NULL,
                    FOREIGN KEY (conversation_id) REFERENCES conversations(id) ON DELETE CASCADE
                );

                CREATE INDEX IF NOT EXISTS idx_messages_conv_seq
                    ON messages(conversation_id, seq);

                CREATE TABLE IF NOT EXISTS transfer_guard (
                    singleton INTEGER PRIMARY KEY CHECK (singleton = 1),
                    arm TEXT NOT NULL
                );

                CREATE TABLE IF NOT EXISTS observations (
                    obs_id TEXT NOT NULL,
                    conversation_id TEXT NOT NULL,
                    camera TEXT NOT NULL,
                    width INTEGER,
                    height INTEGER,
                    bytes INTEGER,
                    created_at REAL NOT NULL,
                    PRIMARY KEY (obs_id, camera),
                    FOREIGN KEY (conversation_id) REFERENCES conversations(id) ON DELETE CASCADE
                );
                """
            )
            self._conn.commit()

    def close(self) -> None:
        with self._lock:
            self._conn.close()

    def transfer_guard(self) -> Optional[str]:
        """Return currently guarded arm ('left', 'right', 'both') or None."""
        # Robot state outlives a conversation and must survive deletion and restart.
        with self._lock:
            row = self._conn.execute("SELECT arm FROM transfer_guard WHERE singleton=1").fetchone()
            return row["arm"] if row else None

    def set_transfer_guard(self, arm: Optional[str]) -> None:
        with self._lock, self._conn:
            if arm is None:
                self._conn.execute("DELETE FROM transfer_guard")
            else:
                self._conn.execute("INSERT OR REPLACE INTO transfer_guard VALUES (1, ?)", (arm,))

    @staticmethod
    def _row_to_conv(row: sqlite3.Row) -> Dict[str, Any]:
        return {
            "id": row["id"],
            "title": row["title"],
            "status": row["status"],
            "system_prompt_override": row["system_prompt_override"],
            "summary": row["summary"] or "",
            "summary_up_to_seq": int(row["summary_up_to_seq"] or 0),
            "last_input_tokens": int(row["last_input_tokens"] or 0),
            "total_input_tokens": int(row["total_input_tokens"] or 0),
            "total_output_tokens": int(row["total_output_tokens"] or 0),
            "total_cache_read_tokens": int(row["total_cache_read_tokens"] or 0),
            "total_cache_creation_tokens": int(row["total_cache_creation_tokens"] or 0),
            "turn_count": int(row["turn_count"] or 0),
            "tool_call_count": int(row["tool_call_count"] or 0),
            "last_error": row["last_error"],
            "created_at": row["created_at"],
            "updated_at": row["updated_at"],
        }

    def create_conversation(
        self,
        title: Optional[str] = None,
        *,
        system_prompt_override: Optional[str] = None,
    ) -> Dict[str, Any]:
        conv_id = f"conv_{uuid.uuid4().hex[:12]}"
        now = time.time()
        clean_title = (title or "").strip() or "新对话"
        override = (
            system_prompt_override.strip()
            if isinstance(system_prompt_override, str) and system_prompt_override.strip()
            else None
        )
        with self._lock:
            self._conn.execute(
                """
                INSERT INTO conversations (
                    id, title, status, system_prompt_override, created_at, updated_at
                ) VALUES (?, ?, 'idle', ?, ?, ?)
                """,
                (conv_id, clean_title[:120], override, now, now),
            )
            self._conn.commit()
            row = self._conn.execute("SELECT * FROM conversations WHERE id = ?", (conv_id,)).fetchone()
            assert row is not None
            return self._row_to_conv(row)

    def list_conversations(self, limit: int = 100) -> List[Dict[str, Any]]:
        with self._lock:
            rows = self._conn.execute(
                "SELECT * FROM conversations ORDER BY updated_at DESC LIMIT ?",
                (max(1, min(limit, 200)),),
            ).fetchall()
            return [self._row_to_conv(r) for r in rows]

    def get_conversation(self, conv_id: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            row = self._conn.execute("SELECT * FROM conversations WHERE id = ?", (conv_id,)).fetchone()
            return self._row_to_conv(row) if row else None

    def update_conversation(self, conv_id: str, **fields: Any) -> Optional[Dict[str, Any]]:
        allowed = {
            "title",
            "status",
            "system_prompt_override",
            "summary",
            "summary_up_to_seq",
            "last_input_tokens",
            "total_input_tokens",
            "total_output_tokens",
            "total_cache_read_tokens",
            "total_cache_creation_tokens",
            "turn_count",
            "tool_call_count",
            "last_error",
        }
        updates = {k: v for k, v in fields.items() if k in allowed}
        updates["updated_at"] = time.time()
        cols = ", ".join(f"{k} = ?" for k in updates)
        vals = list(updates.values()) + [conv_id]
        with self._lock:
            self._conn.execute(f"UPDATE conversations SET {cols} WHERE id = ?", vals)
            self._conn.commit()
            return self.get_conversation(conv_id)

    def add_token_usage(
        self,
        conv_id: str,
        *,
        input_tokens: int = 0,
        output_tokens: int = 0,
        cache_read_tokens: int = 0,
        cache_creation_tokens: int = 0,
    ) -> Optional[Dict[str, Any]]:
        effective_input = int(input_tokens) + int(cache_read_tokens) + int(cache_creation_tokens)
        now = time.time()
        with self._lock:
            self._conn.execute(
                """
                UPDATE conversations
                SET last_input_tokens = ?,
                    total_input_tokens = total_input_tokens + ?,
                    total_output_tokens = total_output_tokens + ?,
                    total_cache_read_tokens = total_cache_read_tokens + ?,
                    total_cache_creation_tokens = total_cache_creation_tokens + ?,
                    updated_at = ?
                WHERE id = ?
                """,
                (
                    effective_input,
                    int(input_tokens),
                    int(output_tokens),
                    int(cache_read_tokens),
                    int(cache_creation_tokens),
                    now,
                    conv_id,
                ),
            )
            self._conn.commit()
            return self.get_conversation(conv_id)

    def increment_counters(self, conv_id: str, *, turns: int = 0, tool_calls: int = 0) -> None:
        now = time.time()
        with self._lock:
            self._conn.execute(
                """
                UPDATE conversations
                SET turn_count = turn_count + ?,
                    tool_call_count = tool_call_count + ?,
                    updated_at = ?
                WHERE id = ?
                """,
                (int(turns), int(tool_calls), now, conv_id),
            )
            self._conn.commit()

    def delete_conversation(self, conv_id: str) -> bool:
        with self._lock:
            obs_rows = self._conn.execute(
                "SELECT DISTINCT obs_id FROM observations WHERE conversation_id = ?",
                (conv_id,),
            ).fetchall()
            cur = self._conn.execute("DELETE FROM conversations WHERE id = ?", (conv_id,))
            self._conn.commit()
            deleted = cur.rowcount > 0
        if deleted:
            for row in obs_rows:
                obs_id = row["obs_id"]
                if _SAFE_ID_RE.fullmatch(obs_id):
                    shutil.rmtree(self.obs_dir / obs_id, ignore_errors=True)
        return deleted

    def reset_stale_running_conversations(self) -> int:
        now = time.time()
        with self._lock:
            rows = self._conn.execute(
                "SELECT id FROM conversations WHERE status IN ('running', 'stopping', 'waiting_confirm')"
            ).fetchall()
            for row in rows:
                self._conn.execute(
                    "UPDATE conversations SET status = 'idle', last_error = ?, updated_at = ? WHERE id = ?",
                    ("服务重启，已自动结束上一次未完成任务（未重放任何机械臂动作）", now, row["id"]),
                )
            self._conn.commit()
            return len(rows)

    # ── Messages ──────────────────────────────────────────────────────────────

    @staticmethod
    def _row_to_msg(row: sqlite3.Row) -> Dict[str, Any]:
        return {
            "id": row["id"],
            "conversation_id": row["conversation_id"],
            "seq": int(row["seq"]),
            "role": row["role"],
            "turn_index": int(row["turn_index"]),
            "blocks": json.loads(row["blocks_json"]),
            "usage": json.loads(row["usage_json"]) if row["usage_json"] else None,
            "elapsed_s": row["elapsed_s"],
            "created_at": row["created_at"],
        }

    def append_message(
        self,
        conv_id: str,
        role: str,
        blocks: List[Dict[str, Any]],
        *,
        turn_index: int = 0,
        usage: Optional[Dict[str, Any]] = None,
        elapsed_s: Optional[float] = None,
    ) -> Dict[str, Any]:
        msg_id = f"msg_{uuid.uuid4().hex[:12]}"
        now = time.time()
        with self._lock:
            row = self._conn.execute(
                "SELECT COALESCE(MAX(seq), 0) AS max_seq FROM messages WHERE conversation_id = ?",
                (conv_id,),
            ).fetchone()
            next_seq = int(row["max_seq"]) + 1 if row else 1
            self._conn.execute(
                """
                INSERT INTO messages (
                    id, conversation_id, seq, role, turn_index, blocks_json, usage_json, elapsed_s, created_at
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    msg_id,
                    conv_id,
                    next_seq,
                    role,
                    int(turn_index),
                    json.dumps(blocks, ensure_ascii=False),
                    json.dumps(usage, ensure_ascii=False) if usage else None,
                    elapsed_s,
                    now,
                ),
            )
            self._conn.execute(
                "UPDATE conversations SET updated_at = ? WHERE id = ?",
                (now, conv_id),
            )
            self._conn.commit()
            saved = self._conn.execute("SELECT * FROM messages WHERE id = ?", (msg_id,)).fetchone()
            assert saved is not None
            return self._row_to_msg(saved)

    def list_messages(self, conv_id: str, *, after_seq: int = 0) -> List[Dict[str, Any]]:
        with self._lock:
            rows = self._conn.execute(
                "SELECT * FROM messages WHERE conversation_id = ? AND seq > ? ORDER BY seq ASC",
                (conv_id, int(after_seq)),
            ).fetchall()
            return [self._row_to_msg(r) for r in rows]

    def compaction_anchors(
        self, conv_id: str, turn_index: int, through_seq: int
    ) -> Tuple[Optional[Dict[str, Any]], Optional[Dict[str, Any]]]:
        """Recover the instruction and last verified action in the cut turn, even after repeated compaction."""
        query = (
            "SELECT * FROM messages WHERE conversation_id = ? AND turn_index = ? "
            "AND role = 'user' AND seq <= ? ORDER BY seq"
        )
        args = (conv_id, turn_index, through_seq)
        with self._lock:
            first = self._conn.execute(query + " LIMIT 1", args).fetchone()
            instruction = self._row_to_msg(first) if first else None
            for row in self._conn.execute(query + " DESC", args):
                msg = self._row_to_msg(row)
                if msg["blocks"] and msg["blocks"][0].get("verification"):
                    return instruction, msg
            return instruction, None

    # ── Observation JPEGs ─────────────────────────────────────────────────────

    def save_observation_image(
        self,
        conv_id: str,
        obs_id: str,
        camera: str,
        jpeg_bytes: bytes,
        *,
        width: Optional[int] = None,
        height: Optional[int] = None,
    ) -> Dict[str, Any]:
        if not _SAFE_ID_RE.fullmatch(obs_id) or not _SAFE_CAM_RE.fullmatch(camera):
            raise ValueError("Invalid observation id or camera name")
        folder = self.obs_dir / obs_id
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f"{camera}.jpg"
        path.write_bytes(jpeg_bytes)
        now = time.time()
        with self._lock:
            self._conn.execute(
                """
                INSERT OR REPLACE INTO observations (obs_id, conversation_id, camera, width, height, bytes, created_at)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                """,
                (obs_id, conv_id, camera, width, height, len(jpeg_bytes), now),
            )
            self._conn.commit()
        return {
            "type": "image_ref",
            "obs_id": obs_id,
            "camera": camera,
            "media_type": "image/jpeg",
            "width": width,
            "height": height,
            "bytes": len(jpeg_bytes),
            "url": f"/api/agent/observations/{obs_id}/{camera}.jpg",
        }

    def load_observation_bytes(self, obs_id: str, camera: str) -> Optional[bytes]:
        if not _SAFE_ID_RE.fullmatch(obs_id) or not _SAFE_CAM_RE.fullmatch(camera):
            return None
        path = self.obs_dir / obs_id / f"{camera}.jpg"
        if not path.is_file():
            return None
        try:
            return path.read_bytes()
        except OSError:
            return None
