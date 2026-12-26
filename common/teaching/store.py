"""Controller-independent trajectory persistence and recorder lifecycle.

Each named trajectory is stored in a SHA-256-prefixed directory under the store
root so any printable name is filesystem-safe and directory creation acts as an
atomic uniqueness check. Drivers subclass `BaseTrajectoryStore` and
`BaseTrajectoryRecorder` to supply controller-specific manifest metadata,
joint validation, and sampling loops.
"""

from __future__ import annotations

from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import threading
import time
import unicodedata


SAMPLE_MS = 50
MAX_POINTS = 10000
MAX_BYTES = 32 * 1024 * 1024


def atomic_json(path: Path, value: dict) -> None:
    """Write JSON atomically via a per-thread temp file + fsync + replace."""
    temporary = path.with_name(f"{path.name}.{threading.get_ident()}.tmp")
    try:
        with temporary.open("w", encoding="utf-8") as handle:
            json.dump(value, handle, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
    except BaseException:
        try:
            temporary.unlink(missing_ok=True)
        except OSError:
            pass
        raise


class BaseTrajectoryStore:
    """One directory per trajectory name with atomic manifests and checksum checks."""

    SAMPLE_MS = SAMPLE_MS
    MAX_POINTS = MAX_POINTS
    MAX_BYTES = MAX_BYTES
    SUMMARY_KEYS: tuple[str, ...] = (
        "name",
        "state",
        "end_reason",
        "recorded_at",
        "sample_ms",
        "duration_s",
        "point_count",
        "reason",
        "note",
    )
    EXTRA_DISCARD_FILES: tuple[str, ...] = ()

    def __init__(self, directory: str | Path):
        self.root = Path(directory).expanduser().resolve()
        self._lock = threading.RLock()
        # Lazy directory creation: simply discovering cards has no disk effects.
        self._recovered = False

    @staticmethod
    def normalize(name: str) -> str:
        if not isinstance(name, str):
            raise ValueError("name must contain 1..80 printable characters")
        normalized = unicodedata.normalize("NFC", name).strip()
        if not normalized or len(normalized) > 80 or any(ord(ch) < 32 or ord(ch) == 127 for ch in normalized):
            raise ValueError("name must contain 1..80 printable characters")
        return normalized

    def _directory(self, name: str) -> Path:
        digest = hashlib.sha256(self.normalize(name).encode("utf-8")).hexdigest()[:32]
        path = self.root / digest
        if path.is_symlink():
            raise ValueError("trajectory directory may not be a symlink")
        return path

    def exists(self, name: str) -> bool:
        return self._directory(name).exists()

    def check_new(self, name: str) -> str:
        normalized = self.normalize(name)
        if self.exists(normalized):
            raise ValueError(f"trajectory name already exists: {normalized}")
        return normalized

    def _read(self, path: Path) -> dict:
        if path.is_symlink() or path.stat().st_size > self.MAX_BYTES:
            raise ValueError("invalid or oversized trajectory file")
        return json.loads(path.read_text(encoding="utf-8"))

    def recover(self) -> None:
        with self._lock:
            if self._recovered:
                return
            self.root.mkdir(parents=True, exist_ok=True)
            for path in self.root.glob("*/manifest.json"):
                if path.parent.is_symlink() or path.is_symlink():
                    continue
                try:
                    record = self._read(path)
                    if record.get("state") == "recording":
                        record.update(state="incomplete", reason="driver restarted during recording")
                        atomic_json(path, record)
                except (ValueError, OSError):
                    continue
            self._recovered = True

    def _create_record(self, name: str, extra: dict | None = None) -> dict:
        normalized = self.normalize(name)
        self.recover()
        with self._lock:
            directory = self._directory(normalized)
            try:
                directory.mkdir()
            except FileExistsError:
                raise ValueError(f"trajectory name already exists: {normalized}") from None
            now = datetime.now().astimezone()
            record = {
                "name": normalized,
                "state": "recording",
                "recorded_at": now.isoformat(timespec="seconds"),
                "created_at_ms": int(now.timestamp() * 1000),
                "sample_ms": self.SAMPLE_MS,
                "point_count": 0,
                "duration_s": 0.0,
            }
            if extra:
                record.update(extra)
            atomic_json(directory / "manifest.json", record)
            return record

    def load(self, name: str) -> dict:
        self.recover()
        directory = self._directory(name)
        manifest = directory / "manifest.json"
        if not manifest.is_file():
            raise FileNotFoundError(f"trajectory not found: {self.normalize(name)}")
        with self._lock:
            return self._read(manifest)

    def save(self, record: dict) -> None:
        with self._lock:
            atomic_json(self._directory(record["name"]) / "manifest.json", record)

    def _load_verified_samples(self, name: str) -> tuple[dict, dict]:
        record = self.load(name)
        if record.get("state") != "recorded":
            raise RuntimeError(f"trajectory is not complete: {record.get('reason', record.get('state'))}")
        path = self._directory(name) / "samples.json"
        if not path.is_file():
            raise FileNotFoundError(f"trajectory samples missing: {record['name']}")
        data = self._read(path)
        if hashlib.sha256(path.read_bytes()).hexdigest() != record.get("samples_sha256"):
            raise RuntimeError("recorded trajectory checksum mismatch")
        points = data.get("points")
        if not isinstance(points, list) or not 2 <= len(points) <= self.MAX_POINTS:
            raise ValueError(f"trajectory requires 2..{self.MAX_POINTS} points")
        for index, point in enumerate(points):
            if point.get("time_ms") != index * self.SAMPLE_MS:
                raise ValueError("trajectory sampling times are not uniformly spaced")
        return record, data

    def list_trajectories(self) -> list[dict]:
        self.recover()
        entries: list[tuple[dict, dict]] = []
        with self._lock:
            for path in sorted(self.root.glob("*/manifest.json")):
                try:
                    record = self._read(path)
                    # Directories from versions that used generated ids are not addressable by name.
                    if path.parent != self._directory(record["name"]):
                        continue
                    entries.append((record, self.summary(record)))
                except (KeyError, ValueError, OSError):
                    continue
        entries.sort(
            key=lambda pair: (pair[0].get("recorded_at", ""), pair[0].get("created_at_ms", 0)),
            reverse=True,
        )
        return [summary for _, summary in entries]

    @classmethod
    def summary(cls, record: dict) -> dict:
        return {key: record[key] for key in cls.SUMMARY_KEYS if key in record and record[key] is not None}

    def delete(self, name: str) -> dict:
        record = self.load(name)
        if record.get("state") == "recording":
            raise RuntimeError("stop recording before deleting it")
        self.discard(record["name"])
        return {"name": record["name"], "state": "deleted"}

    def discard(self, name: str) -> None:
        """Remove a trajectory directory (also a recording that never captured a point)."""
        with self._lock:
            directory = self._directory(name)
            if not directory.exists():
                return
            files = ("raw.jsonl", "samples.json", "manifest.json", *self.EXTRA_DISCARD_FILES)
            targets = [directory / filename for filename in files]
            for filename in files:
                targets.extend(directory.glob(f"{filename}.*.tmp"))
            if any(target.is_symlink() for target in targets):
                raise ValueError("trajectory files may not be symlinks")
            for target in targets:
                target.unlink(missing_ok=True)
            directory.rmdir()


class BaseTrajectoryRecorder:
    """Shared thread/stop/seal/persistence lifecycle for drag-teaching recorders."""

    def __init__(
        self,
        store: BaseTrajectoryStore,
        record: dict,
        on_finished,
        *,
        thread_name: str,
        max_duration_s: float,
        clock=time.monotonic,
    ):
        self.store = store
        self.record = record
        self.on_finished = on_finished
        self.max_duration_s = float(max_duration_s)
        self._clock = clock

        self.stop_event = threading.Event()
        self.finished = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True, name=thread_name)
        self.reason: str | None = None
        self._reason_lock = threading.Lock()
        self._sealed = False
        self.limit_reached = False
        self._points: list[dict] = []

    def start(self) -> None:
        self.thread.start()

    def stop(self, reason: str | None = None) -> bool:
        """`reason=None` is a normal `stop_trajectory`; any reason marks the take incomplete.

        An interruption is irrevocable: a later normal stop never clears it. Returns
        False once the outcome is sealed (the interruption arrived too late to apply).
        """
        with self._reason_lock:
            if reason and self.reason is None and not self._sealed:
                self.reason = reason
            accepted = not self._sealed
        self.stop_event.set()
        return accepted

    def _seal(self, reason: str | None) -> str | None:
        """Final, synchronized check: merge any interruption received while exiting drag."""
        with self._reason_lock:
            self._sealed = True
            if self.reason and (reason is None or self.reason not in reason):
                return f"{reason}; {self.reason}" if reason else self.reason
            return reason

    def _persist_recording(
        self,
        directory: Path,
        payload: dict,
        *,
        reason: str | None,
        end_reason: str,
        extra_record: dict | None = None,
    ) -> None:
        """Atomically persist `samples.json` and manifest metadata, then mark finished."""
        sample_ms = self.store.SAMPLE_MS
        try:
            samples_path = directory / "samples.json"
            atomic_json(samples_path, payload)
            self.record.update(
                state="incomplete" if reason else "recorded",
                reason=reason,
                end_reason=end_reason,
                point_count=len(self._points),
                duration_s=round((len(self._points) - 1) * sample_ms / 1000.0, 3) if len(self._points) >= 2 else 0.0,
                samples_sha256=hashlib.sha256(samples_path.read_bytes()).hexdigest(),
                **(extra_record or {}),
            )
            self.store.save(self.record)
        except Exception as exc:
            self.record.update(
                state="incomplete",
                end_reason="interrupted",
                reason=f"recording persistence failed: {exc}",
            )
        finally:
            self.finished.set()
