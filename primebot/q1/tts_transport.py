"""Bounded, isolated SDK calls; never retry an uncertain physical request."""
from __future__ import annotations

import json
import subprocess
import sys
import threading
from pathlib import Path

RESULT_PREFIX = "Q1_TTS_RESULT:"


def failure(code, message, action, **extra):
    return {"ret": 1, "error": code, "message": message,
            "execution_uncertain": action in ("speak", "set_volume"), **extra}


class TtsTransport:
    def __init__(self, robot_domain, *, timeout=20, command=None):
        self.command = command if command is not None else [
            sys.executable, str(Path(__file__).with_name("tts_worker.py")), str(robot_domain),
        ]
        self.timeout = timeout
        self._calls = threading.Lock()
        self._state = threading.Lock()
        self._process = None
        self._closed = False
        self._generation = 0

    @property
    def closed(self):
        with self._state:
            return self._closed

    def resume(self):
        with self._state:
            self._closed = False

    @staticmethod
    def _end(process):
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=0.3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=1)

    def close(self):
        with self._state:
            self._closed = True
            self._generation += 1
            process = self._process
        if process is not None:
            self._end(process)

    def call(self, action, arguments):
        if not self._calls.acquire(blocking=False):
            return failure("busy", "Another native speech/volume request is in progress", action,
                           execution_uncertain=False)
        process = None
        try:
            with self._state:
                if self._closed:
                    return failure("stopped", "Start this card before calling it", action,
                                   execution_uncertain=False)
                generation = self._generation
                process = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                           stderr=subprocess.PIPE, text=True, encoding="utf-8", errors="replace")
                self._process = process
            try:
                stdout, _stderr = process.communicate(
                    json.dumps({"action": action, "arguments": arguments}, ensure_ascii=False),
                    timeout=self.timeout,
                )
            except subprocess.TimeoutExpired:
                self._end(process)
                process.communicate()
                return failure("worker_timeout", "SDK worker timed out; request will not be retried", action)
            with self._state:
                if generation != self._generation:
                    return failure("interrupted", "Client stopped; vendor execution may already have begun", action)
            for line in reversed(stdout.splitlines()):
                if line.startswith(RESULT_PREFIX):
                    result = json.loads(line[len(RESULT_PREFIX):])
                    if isinstance(result, dict) and type(result.get("ret")) is int:
                        return result
                    break
            return failure("worker_failed", "SDK worker returned no valid result", action,
                           worker_exit_code=process.returncode)
        except (OSError, ValueError) as exc:
            return failure("transport_error", str(exc), action,
                           execution_uncertain=process is not None and action in ("speak", "set_volume"))
        finally:
            if process is not None:
                self._end(process)
                for stream in (process.stdin, process.stdout, process.stderr):
                    if stream is not None:
                        stream.close()
            with self._state:
                if self._process is process:
                    self._process = None
            self._calls.release()
