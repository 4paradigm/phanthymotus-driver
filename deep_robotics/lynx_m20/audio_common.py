"""M20 optional local ALSA backend; never selects an unverified device."""
import re
import subprocess
import threading
from uuid import uuid4

from common.snapshot_archive import CompletionGate, acp_notify

FORMAT = "audio/pcm-16k"
MESSAGE_TYPE = "audio_msgs/msg/AudioChunk"
FRAME_BYTES = 640  # 20 ms, mono, signed 16-bit little endian, 16 kHz
CAPTURE_BYTES = 2 * FRAME_BYTES  # Core ASR needs at least 512 samples per chunk.
EOF = bytes.fromhex("0100ffff0100ffff")

def command(program, device):
    if program not in ("arecord", "aplay"):
        raise ValueError("unsupported audio program")
    if not isinstance(device, str) or not re.fullmatch(r"[A-Za-z0-9_:=,.-]{1,128}", device):
        raise ValueError("explicit ALSA device required")
    return [program, "-q", "-D", device, "-t", "raw", "-f", "S16_LE", "-r", "16000", "-c", "1"]

def close_process(process):
    if process is None: return
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=1)
    for stream in (process.stdin, process.stdout):
        if stream is not None: stream.close()


SYNC_WAIT = 1.5


class AudioActions:
    """Keep fast transitions synchronous. Hand slow device operations to Core ACP."""

    def __init__(self, name):
        self._name = name
        self.lock = threading.RLock()
        self._start_intent_lock = threading.Lock()
        self._start_cancel = threading.Event()
        self._pending = set()
        self._gate = CompletionGate()

    def response_sent(self, action_id):
        self._gate.release(action_id)

    def dispatch(self, action, args):
        with self._start_intent_lock:
            if action in ("info", self._name):
                if self._pending:
                    return {"state": "stopping" if "stop" in self._pending else "starting"}
                return self._info()
            if action not in ("start", "stop"):
                return None
            if "stop" in self._pending or action in self._pending:
                return {"state": "error", "error": "audio transition in progress"}
            self._start_cancel.set()
            if action == "start":
                self._start_cancel = threading.Event()
            cancel = self._start_cancel
            self._pending.add(action)

        done = threading.Event()
        action_id = f"{self._name}_{action}_{uuid4().hex}"
        result = {}
        deferred = False

        def run():
            try:
                with self.lock:
                    if action == "stop":
                        result.update(self.stop(cancel_pending=False))
                    elif cancel.is_set():
                        result.update(self._info())
                    else:
                        result.update(self._start_action(args, cancel))
            except Exception as exc:
                result.update(state="error", error=type(exc).__name__)
            with self._start_intent_lock:
                self._pending.remove(action)
                done.set()
            if deferred:
                self._gate.wait(action_id, 5)
                status = "error" if result.get("state") == "error" else "completed"
                if action == "start" and cancel.is_set() and status == "completed":
                    status = "cancelled"
                acp_notify(action_id, status, result, self._name, retries=2, verify_hostname=True)

        try:
            threading.Thread(target=run, name=action_id, daemon=True).start()
        except RuntimeError:
            with self._start_intent_lock:
                self._pending.remove(action)
            return {"state": "error", "error": "audio action worker unavailable"}
        done.wait(SYNC_WAIT)
        with self._start_intent_lock:
            if done.is_set():
                return result
            self._gate.open(action_id)
            deferred = True
            return {"state": "starting" if action == "start" else "stopping", "action_id": action_id}
