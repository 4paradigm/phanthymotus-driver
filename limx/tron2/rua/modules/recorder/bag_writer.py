"""Zero-drop rosbag2 SQLite3 + manifest.json + metadata.yaml atomic ZIP writer."""

from __future__ import annotations

from datetime import datetime, timezone
import json
import logging
import os
from pathlib import Path
import queue
import shutil
import sqlite3
import threading
import time
from typing import Any, Dict, List, Optional, Tuple
import zipfile

from .cdr import decode_cdr_string
from .contract import (
    DEFAULT_OFFERED_QOS_YAML,
    RECORD_TOPICS,
    TOPIC_STATE_JOINTS,
    build_camera_info_entry,
)

LOG = logging.getLogger("rua.recorder.bag_writer")


def _format_rosbag2_metadata_yaml(
    *,
    starting_time_ns: int,
    duration_ns: int,
    total_messages: int,
    topic_counts: List[Tuple[str, str, int]],
) -> str:
    """Emit exact ROS 2 Humble rosbag2 version 5 metadata.yaml."""
    qos_escaped = json.dumps(DEFAULT_OFFERED_QOS_YAML)
    lines = [
        "rosbag2_bagfile_information:",
        "  version: 5",
        "  storage_identifier: sqlite3",
        "  duration:",
        f"    nanoseconds: {int(duration_ns)}",
        "  starting_time:",
        f"    nanoseconds_since_epoch: {int(starting_time_ns)}",
        f"  message_count: {int(total_messages)}",
        "  topics_with_message_count:",
    ]
    for name, ros_type, count in topic_counts:
        lines.extend(
            [
                "    - topic_metadata:",
                f"        name: {name}",
                f"        type: {ros_type}",
                "        serialization_format: cdr",
                f"        offered_qos_profiles: {qos_escaped}",
                f"      message_count: {int(count)}",
            ]
        )
    lines.extend(
        [
            '  compression_format: ""',
            '  compression_mode: ""',
            "  relative_file_paths:",
            "    - bag_0.db3",
            "  files:",
            "    - path: bag_0.db3",
            "      starting_time:",
            f"        nanoseconds_since_epoch: {int(starting_time_ns)}",
            "      duration:",
            f"        nanoseconds: {int(duration_ns)}",
            f"      message_count: {int(total_messages)}",
            "",
        ]
    )
    return "\n".join(lines)


class EpisodeBagWriter:
    """Thread-safe, bounded-queue, zero-drop rosbag2 SQLite3 episode writer."""

    def __init__(
        self,
        *,
        work_dir: Path,
        output_dir: Path,
        task: str,
        episode_id: Optional[str] = None,
        conversation_id: Optional[str] = None,
        bridge_cameras_meta: Optional[Dict[str, Any]] = None,
        max_queue_size: int = 8192,
    ) -> None:
        self.work_dir = Path(work_dir)
        self.output_dir = Path(output_dir)
        self.task = str(task).strip()
        self.episode_id = episode_id or datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.conversation_id = conversation_id
        self.bridge_cameras_meta = dict(bridge_cameras_meta or {})

        self.work_dir.mkdir(parents=True, exist_ok=True)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.db_path = self.work_dir / "bag_0.db3"

        self.started_at_ns = time.time_ns()
        self.ended_at_ns: Optional[int] = None

        self._queue: queue.Queue = queue.Queue(maxsize=max_queue_size)
        self._stats_lock = threading.Lock()
        self._topic_ids: Dict[str, int] = {}
        self._topic_stats: Dict[str, Dict[str, Any]] = {}
        for idx, spec in enumerate(RECORD_TOPICS, start=1):
            tname = spec["topic"]
            self._topic_ids[tname] = idx
            self._topic_stats[tname] = {
                "topic": tname,
                "label": spec["label"],
                "ros_type": spec["ros_type"],
                "format": spec["format"],
                "category": spec["category"],
                "camera": spec["camera"],
                "received": 0,
                "written": 0,
                "dropped": 0,
                "first_recv_ns": None,
                "last_recv_ns": None,
            }

        self._total_written = 0
        self._total_dropped = 0
        self._first_msg_ns: Optional[int] = None
        self._last_msg_ns: Optional[int] = None
        self._closed = False
        self._writer_error: Optional[str] = None

        self._ready_evt = threading.Event()
        self._thread = threading.Thread(target=self._writer_loop, name=f"bag_writer_{self.episode_id}", daemon=True)
        self._thread.start()
        if not self._ready_evt.wait(timeout=5.0):
            self._stop_writer_thread()
            raise RuntimeError("录包写入器初始化超时")
        if self._writer_error:
            raise RuntimeError(f"Failed to initialize rosbag2 sqlite3 writer: {self._writer_error}")

    def update_bridge_cameras_meta(self, cameras_meta: Optional[Dict[str, Any]]) -> None:
        if isinstance(cameras_meta, dict) and cameras_meta:
            with self._stats_lock:
                self.bridge_cameras_meta = dict(cameras_meta)

    def write(self, topic: str, timestamp_ns: int, cdr_bytes: bytes) -> bool:
        """Enqueue a CDR-serialized message for non-blocking SQLite insertion."""
        if self._closed:
            return False
        tid = self._topic_ids.get(topic)
        if tid is None:
            return False
        ts = int(timestamp_ns)
        with self._stats_lock:
            st = self._topic_stats[topic]
            st["received"] += 1
            if st["first_recv_ns"] is None:
                st["first_recv_ns"] = ts
            st["last_recv_ns"] = ts
        try:
            self._queue.put_nowait((topic, tid, ts, cdr_bytes))
            return True
        except queue.Full:
            with self._stats_lock:
                self._topic_stats[topic]["dropped"] += 1
                self._total_dropped += 1
            return False

    def snapshot_progress(self) -> Dict[str, Any]:
        now_ns = self.ended_at_ns or time.time_ns()
        dur_s = max(0.0, (now_ns - self.started_at_ns) / 1e9)
        with self._stats_lock:
            topics_out = []
            for spec in RECORD_TOPICS:
                st = self._topic_stats[spec["topic"]]
                hz = round(st["received"] / dur_s, 1) if dur_s > 0.2 else 0.0
                topics_out.append(
                    {
                        "topic": st["topic"],
                        "label": st["label"],
                        "category": st["category"],
                        "received": st["received"],
                        "written": st["written"],
                        "dropped": st["dropped"],
                        "hz": hz,
                    }
                )
            return {
                "episode_id": self.episode_id,
                "task": self.task,
                "conversation_id": self.conversation_id,
                "started_at_ns": self.started_at_ns,
                "duration_s": round(dur_s, 2),
                "total_written": self._total_written,
                "total_dropped": self._total_dropped,
                "queue_depth": self._queue.qsize(),
                "writer_error": self._writer_error,
                "topics": topics_out,
            }

    def _writer_loop(self) -> None:
        con: Optional[sqlite3.Connection] = None
        try:
            con = sqlite3.connect(str(self.db_path), isolation_level=None)
            # Return pages of removed frames to the filesystem on commit.
            # No full VACUUM pass or duplicate episode is required.
            con.execute("PRAGMA auto_vacuum=FULL;")
            con.execute("PRAGMA journal_mode=OFF;")
            con.execute("PRAGMA synchronous=OFF;")
            con.execute("PRAGMA temp_store=MEMORY;")
            con.execute("CREATE TABLE schema(schema_version INTEGER PRIMARY KEY, ros_distro TEXT NOT NULL)")
            con.execute("INSERT INTO schema(schema_version, ros_distro) VALUES (3, 'humble')")
            con.execute(
                "CREATE TABLE metadata(id INTEGER PRIMARY KEY, metadata_version INTEGER NOT NULL, metadata TEXT NOT NULL)"
            )
            con.execute(
                "CREATE TABLE topics("
                "id INTEGER PRIMARY KEY, "
                "name TEXT NOT NULL, "
                "type TEXT NOT NULL, "
                "serialization_format TEXT NOT NULL, "
                "offered_qos_profiles TEXT NOT NULL)"
            )
            con.execute(
                "CREATE TABLE messages("
                "id INTEGER PRIMARY KEY, "
                "topic_id INTEGER NOT NULL, "
                "timestamp INTEGER NOT NULL, "
                "data BLOB NOT NULL)"
            )
            con.execute("CREATE INDEX timestamp_idx ON messages (timestamp ASC)")
            con.execute("CREATE INDEX topic_ts_idx ON messages (topic_id,timestamp)")
            for spec in RECORD_TOPICS:
                tname = spec["topic"]
                con.execute(
                    "INSERT INTO topics(id, name, type, serialization_format, offered_qos_profiles) VALUES (?, ?, ?, ?, ?)",
                    (self._topic_ids[tname], tname, spec["ros_type"], "cdr", DEFAULT_OFFERED_QOS_YAML),
                )
            con.execute("BEGIN")
            self._ready_evt.set()

            pending_rows: List[Tuple[int, int, bytes]] = []
            pending_topics: List[str] = []
            last_commit = time.monotonic()

            def _flush() -> None:
                nonlocal last_commit
                if not pending_rows:
                    return
                assert con is not None
                con.executemany(
                    "INSERT INTO messages(topic_id, timestamp, data) VALUES (?, ?, ?)",
                    pending_rows,
                )
                con.execute("COMMIT")
                con.execute("BEGIN")
                with self._stats_lock:
                    for tname in pending_topics:
                        self._topic_stats[tname]["written"] += 1
                    self._total_written += len(pending_rows)
                    for _, ts, _ in pending_rows:
                        if self._first_msg_ns is None or ts < self._first_msg_ns:
                            self._first_msg_ns = ts
                        if self._last_msg_ns is None or ts > self._last_msg_ns:
                            self._last_msg_ns = ts
                pending_rows.clear()
                pending_topics.clear()
                last_commit = time.monotonic()

            while True:
                try:
                    item = self._queue.get(timeout=0.25)
                except queue.Empty:
                    if pending_rows and (time.monotonic() - last_commit) >= 0.4:
                        _flush()
                    continue
                if item is None:
                    _flush()
                    break
                topic, tid, ts, cdr_bytes = item
                pending_rows.append((tid, ts, cdr_bytes))
                pending_topics.append(topic)
                if len(pending_rows) >= 40 or (time.monotonic() - last_commit) >= 0.5:
                    _flush()

            con.execute("COMMIT")
        except Exception as exc:
            self._writer_error = f"{type(exc).__name__}: {exc}"
            LOG.exception("Bag writer failed: %s", exc)
            self._ready_evt.set()
        finally:
            if con is not None:
                try:
                    con.close()
                except Exception:
                    pass

    def _stop_writer_thread(self) -> None:
        if not self._closed:
            self._closed = True
            self.ended_at_ns = time.time_ns()
            # A failed writer (e.g. a full disk) cannot drain its queue.
            if self._thread.is_alive():
                self._queue.put(None, timeout=5.0)
        if self._thread.is_alive():
            self._thread.join(timeout=15.0)
        if self._thread.is_alive():
            raise RuntimeError("录包写入器未停稳")

    def _finish_stats(self, start_ns: Optional[int], end_ns: Optional[int]) -> Dict[str, int]:
        """Trim by reception timestamp, retaining original CDR, sequence and sensor timestamps."""
        if start_ns is not None or end_ns is not None:
            if not (type(start_ns) is int and type(end_ns) is int and 0 < start_ns < end_ns):
                raise ValueError("Invalid motion window")
            self.started_at_ns, self.ended_at_ns = start_ns, end_ns
        con = sqlite3.connect(self.db_path)
        try:
            if start_ns is not None:
                con.execute("PRAGMA journal_mode=OFF")
                con.execute("PRAGMA synchronous=OFF")
                con.execute("PRAGMA secure_delete=ON")
                with con:
                    con.execute("DELETE FROM messages WHERE timestamp < ?", (start_ns,))
                    con.execute("DELETE FROM messages WHERE timestamp > ?", (end_ns,))
            counts = {
                tid: (n, first, last)
                for tid, n, first, last in con.execute(
                    "SELECT topic_id, COUNT(*), MIN(timestamp), MAX(timestamp) FROM messages GROUP BY topic_id"
                )
            }
            with self._stats_lock:
                for topic, tid in self._topic_ids.items():
                    n, first, last = counts.get(tid, (0, None, None))
                    st = self._topic_stats[topic]
                    st.update(received=n + st["dropped"], written=n, first_recv_ns=first, last_recv_ns=last)
                self._total_written = sum(n for n, _, _ in counts.values())
                self._first_msg_ns = min((first for _, first, _ in counts.values()), default=None)
                self._last_msg_ns = max((last for _, _, last in counts.values()), default=None)
            phases = {"moving": 0, "settling": 0, "idle": 0}
            for (raw,) in con.execute(
                "SELECT data FROM messages WHERE topic_id=?",
                (self._topic_ids[TOPIC_STATE_JOINTS],),
            ):
                phase = json.loads(decode_cdr_string(raw)).get("phase")
                if phase in phases:
                    phases[phase] += 1
            return phases
        finally:
            con.close()

    def save(
        self,
        *,
        start_ns: Optional[int] = None,
        end_ns: Optional[int] = None,
        motion: Optional[dict] = None,
        keep_db: bool = False,
    ) -> Tuple[Path, Dict[str, Any]]:
        """Flush SQLite, emit metadata.yaml & manifest.json, and atomically create record-*.zip."""
        self._stop_writer_thread()
        if self._writer_error:
            raise RuntimeError(f"录包写入器异常: {self._writer_error}")

        phases = self._finish_stats(start_ns, end_ns)
        ended_ns = self.ended_at_ns or time.time_ns()
        duration_ns = max(1, ended_ns - self.started_at_ns)
        bag_start_ns = self._first_msg_ns if self._first_msg_ns is not None else self.started_at_ns
        bag_dur_ns = (
            max(0, self._last_msg_ns - self._first_msg_ns)
            if (self._first_msg_ns is not None and self._last_msg_ns is not None)
            else 0
        )

        with self._stats_lock:
            cam_meta_map = dict(self.bridge_cameras_meta)
            manifest_topics: List[Dict[str, Any]] = []
            yaml_topic_counts: List[Tuple[str, str, int]] = []
            for spec in RECORD_TOPICS:
                st = self._topic_stats[spec["topic"]]
                entry: Dict[str, Any] = {
                    "topic": st["topic"],
                    "ros_type": st["ros_type"],
                    "subscription_status": "subscribed",
                    "received": st["received"],
                    "written": st["written"],
                    "dropped": st["dropped"],
                    "first_recv_ns": st["first_recv_ns"],
                    "last_recv_ns": st["last_recv_ns"],
                }
                if spec["camera"] is not None:
                    entry["camera_info"] = build_camera_info_entry(spec, cam_meta_map.get(spec["camera"]))
                manifest_topics.append(entry)
                yaml_topic_counts.append((st["topic"], st["ros_type"], st["written"]))
            total_written = self._total_written
            total_dropped = self._total_dropped

        manifest: Dict[str, Any] = {
            "schema_version": 1,
            "episode_id": self.episode_id,
            "task": self.task,
            "state": "saved",
            "storage_format": "rosbag2-sqlite3",
            "serialization_format": "cdr",
            "timestamp_clock": "recorder_receive_unix_ns",
            "started_at_ns": self.started_at_ns,
            "ended_at_ns": ended_ns,
            "duration_ns": duration_ns,
            "total_written": total_written,
            "total_dropped": total_dropped,
            "source_system": "standalone-rua",
            "phase_counts": phases,
            "trimmed": start_ns is not None,
            **({"motion": motion} if motion else {}),
            "conversation_id": self.conversation_id,
            "topics": manifest_topics,
        }

        metadata_yaml = _format_rosbag2_metadata_yaml(
            starting_time_ns=bag_start_ns,
            duration_ns=bag_dur_ns,
            total_messages=total_written,
            topic_counts=yaml_topic_counts,
        )

        manifest_path = self.work_dir / "manifest.json"
        metadata_path = self.work_dir / "metadata.yaml"
        manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        metadata_path.write_text(metadata_yaml, encoding="utf-8")

        base_name = f"record-{self.episode_id}"
        zip_path = self.output_dir / f"{base_name}.zip"
        suffix = 1
        while zip_path.exists():
            zip_path = self.output_dir / f"{base_name}-{suffix}.zip"
            suffix += 1

        tmp_zip = self.output_dir / f".{zip_path.name}.tmp.{os.getpid()}"
        try:
            with zipfile.ZipFile(tmp_zip, mode="w", allowZip64=True) as zf:
                zf.write(manifest_path, arcname="manifest.json", compress_type=zipfile.ZIP_DEFLATED)
                zf.write(metadata_path, arcname="metadata.yaml", compress_type=zipfile.ZIP_DEFLATED)
                # bag_0.db3 already holds compressed JPEG + zlib depth payloads; ZIP_STORED is fast & lossless.
                zf.write(self.db_path, arcname="bag_0.db3", compress_type=zipfile.ZIP_STORED)
            os.replace(tmp_zip, zip_path)
        finally:
            tmp_zip.unlink(missing_ok=True)
            if not keep_db:
                shutil.rmtree(self.work_dir, ignore_errors=True)

        return zip_path, manifest

    def discard(self) -> None:
        self._stop_writer_thread()
        shutil.rmtree(self.work_dir, ignore_errors=True)
