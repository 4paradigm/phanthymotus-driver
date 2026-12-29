"""M20 Pro audio format and Card action completion."""

import os
import threading
from uuid import uuid4

from common.snapshot_archive import CompletionGate, acp_notify

FORMAT = "audio/pcm-16k"
MESSAGE_TYPE = "audio_msgs/msg/AudioChunk"
FRAME_BYTES = 640  # 20 ms, mono, signed 16-bit little endian, 16 kHz
SYNC_WAIT = 1.5


def _flag(name, configured):
    # Match the other optional Pro payloads. Only literal true grants access.
    value = os.environ.get(name)
    return configured is True if value is None else value.strip().lower() == "true"


def card_config(config, name):
    section = config.get(name, {})
    if isinstance(section, dict) and _flag(f"M20_{name.upper()}_ENABLED", section.get("enabled")):
        return {**section, "enabled": True}
    return None


def device_config(config):
    audio = config.get("audio")
    if not isinstance(audio, dict) or audio.get("backend") != "hikvision":
        return None
    settings = audio.get("hikvision")
    if not isinstance(settings, dict):
        return None
    result = dict(settings)
    result["exclusive"] = _flag("M20_AUDIO_EXCLUSIVE", settings.get("exclusive"))
    for key in ("host", "tls_server_name"):
        value = os.environ.get(f"M20_AUDIO_{key.upper()}")
        if value is not None:
            result[key] = value.strip()
    return result


class AudioActionId(str):
    __slots__ = ()
    response_mark = "m20_audio_action"


class AudioActions:
    """Keep fast transitions synchronous. Hand slow device operations to Core ACP."""

    def __init__(self, cfg, audio):
        self.audio = audio
        self.cfg = cfg
        self.error = None
        self.config_error = None if audio is not None else "invalid audio.hikvision configuration"
        self.lock = threading.RLock()
        self._start_intent_lock = threading.Lock()
        self._start_cancel = threading.Event()
        self._pending = set()
        self._gate = CompletionGate()

    def start(self):
        # Bundle startup must not open a microphone or playback session.
        pass

    def response_sent(self, action_id):
        if isinstance(action_id, AudioActionId):
            self._gate.release(action_id)

    def dispatch(self, action, args):
        if self.config_error:
            return {"state": "error", "error": self.config_error}
        with self._start_intent_lock:
            if action in ("info", self.PREFIX):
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
        action_id = AudioActionId(f"{self.PREFIX}_{action}_{uuid4().hex}")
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
                cancelled = action == "start" and cancel.is_set()
                self._pending.remove(action)
                done.set()
            if deferred:
                self._gate.wait(action_id, 5)
                status = "error" if result.get("state") == "error" else "completed"
                if cancelled and status == "completed":
                    status = "cancelled"
                acp_notify(action_id, status, result, self.PREFIX, retries=2, verify_hostname=True)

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
