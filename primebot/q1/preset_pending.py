"""Preserve one unresolved Q1 motion across restarts of the Driver container."""
import json
import os
import tempfile
from pathlib import Path


class PendingMotionStore:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.path = self.directory / "pending-motion.json"

    def _validate(self, record):
        if (not isinstance(record, dict)
                or not isinstance(record.get("action"), str) or not record["action"].strip()
                or not isinstance(record.get("request_id"), str) or not record["request_id"].strip()
                or record.get("action_id") != record["request_id"]
                or type(record.get("request_finished")) is not bool
                or type(record.get("execution_confirmed")) is not bool
                or record.get("state") not in ("request_processing", "accepted", "unknown", "error",
                                               "idle", "cancelled", "rejected")):
            raise ValueError(f"Invalid pending motion record in {self.path}")

    def load(self):
        try:
            with self.path.open(encoding="utf-8") as stream:
                record = json.load(stream)
        except FileNotFoundError:
            return None
        except ValueError as exc:
            raise ValueError(f"Unreadable pending motion record in {self.path}") from exc
        self._validate(record)
        if not record["request_finished"]:
            # The old worker may already have sent a command before it exited.
            record.update(state="unknown", accepted=None, request_finished=True,
                          execution_confirmed=False, message="驱动重启，先前 SDK 请求的结果未知，需现场确认。")
        return record

    @staticmethod
    def _sync_directory(directory):
        if os.name == "posix":
            fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)

    def save(self, record):
        self._validate(record)
        if not self.directory.exists():
            self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
            self._sync_directory(self.directory.parent)
        # mkstemp creates a private file in the same directory as the destination.
        fd, name = tempfile.mkstemp(dir=self.directory, prefix=".pending-motion-")
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                json.dump(record, stream, ensure_ascii=False, allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(name, self.path)
            self._sync_directory(self.directory)
        finally:
            Path(name).unlink(missing_ok=True)

    def clear(self):
        try:
            self.path.unlink()
        except FileNotFoundError:
            return
        self._sync_directory(self.directory)
