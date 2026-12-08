"""Temporary camera preview pause shared by the A3 driver and its Jazzy relay."""

import os
import tempfile
import threading
import time
from pathlib import Path


LEASE_NS = 45_000_000_000
RENEW_NS = 1_000_000_000
ACK_TIMEOUT_NS = 3_000_000_000


def _pause_files(control_file):
    control = Path(control_file)
    return (control.with_name(control.name + ".teach-pause"),
            control.with_name(control.name + ".teach-pause-ack"))


def _read_text(path):
    try:
        return path.read_text(encoding="utf-8").strip()
    except (OSError, UnicodeError):
        return ""


def _write_text(path, value):
    handle = tempfile.NamedTemporaryFile(dir=path.parent, mode="w", encoding="utf-8", delete=False)
    temporary = Path(handle.name)
    try:
        with handle:
            handle.write(value)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


class RecordingPreviewPause:
    def __init__(self, control_file, token):
        self.request, self.ack = _pause_files(control_file)
        self.token = token
        self.renew_at = 0
        self.stop_renewing = threading.Event()
        self.worker = None
        self.renew_error = None

    def acquire(self, cancel):
        if cancel.is_set():
            return False
        self.renew()
        deadline = time.monotonic_ns() + ACK_TIMEOUT_NS
        while not cancel.wait(0.025):
            if _read_text(self.ack) == self.token:
                self.worker = threading.Thread(target=self._keep_alive, args=(cancel,), daemon=True)
                self.worker.start()
                return True
            if time.monotonic_ns() >= deadline:
                raise RuntimeError("camera relay did not confirm preview pause")
            self.renew()
        return False

    def _keep_alive(self, cancel):
        # Lease file I/O must stay outside the 100 Hz joint-command loop.
        try:
            while not self.stop_renewing.wait(RENEW_NS / 1e9):
                self.renew()
        except OSError as exc:
            self.renew_error = exc
            cancel.set()

    def renew(self):
        now = time.monotonic_ns()
        if now >= self.renew_at:
            _write_text(self.request, f"{self.token} {now + LEASE_NS}\n")
            self.renew_at = now + RENEW_NS

    def release(self):
        self.stop_renewing.set()
        if self.worker is not None and self.worker.ident is not None:
            self.worker.join()
        owner = _read_text(self.request).split(maxsplit=1)
        if owner and owner[0] == self.token:
            self.request.unlink(missing_ok=True)
        if self.renew_error is not None:
            raise self.renew_error


class PreviewPauseRelay:
    def __init__(self, control_file):
        self.request, self.ack = _pause_files(control_file)
        self.acknowledged = None

    def active_token(self):
        try:
            token, expiry = _read_text(self.request).split()
            remaining = int(expiry) - time.monotonic_ns()
        except ValueError:
            return None
        return token if 0 < remaining <= LEASE_NS else None

    def acknowledge(self, token, previews_in_flight):
        if (previews_in_flight == 0 and token is not None
                and token != self.acknowledged and self.active_token() == token):
            try:
                _write_text(self.ack, token + "\n")
            except OSError:
                return
            self.acknowledged = token
