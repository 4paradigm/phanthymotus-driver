"""Q1 volume control for vendor DDS and board-local Pulse output."""

import re
import os
import time
from subprocess import CalledProcessError, TimeoutExpired, run
from threading import Lock


def failure(code, message, uncertain=False, **extra):
    return {"ret": 1, "error": code, "message": message, "execution_uncertain": uncertain, **extra}


def volume_payload(action, args):
    """Shared argument contract for Q1 speaker and native speech volume."""
    if not isinstance(args, dict):
        raise ValueError("arguments must be an object")
    if action == "get_volume":
        return {}
    volume = args.get("volume")
    if type(volume) is not int or not 0 <= volume <= 100:
        raise ValueError("volume must be an integer between 0 and 100")
    return {"volume": volume}


class SpeakerError(Exception):
    pass


# Volume actions are synchronous. Keep both vendor and pactl calls under Core's
# short synchronous action budget rather than requiring x-completion.
VOLUME_REQUEST_TIMEOUT_S = 2.5


class RobotVolume:
    def __init__(self, link, timeout, *, pulse_sink="", pulse_server=""):
        self.link, self.timeout = link, timeout
        self.pulse_sink = pulse_sink
        self.pulse_server = pulse_server
        self.lock = Lock()

    def call(self, action, args, *, cancelled=None):
        payload = volume_payload(action, args)
        if not self.lock.acquire(blocking=False):
            return failure("busy", "A volume request is already in progress")
        try:
            if self.pulse_sink:
                return {"ret": 0, "volume": self._call_pulse(payload.get("volume"))}
            # Reuse the vendor worker's TTS clients independently of the TTS card's lifecycle.
            options = {"cancelled": cancelled} if cancelled is not None else {}
            reply = self.link.request("tts", (action, payload), self.timeout, **options)
            if "ret" not in reply:
                state = reply.get("state", "invalid_response")
                return failure(state, reply.get("message") or "Q1 volume service returned no result", state == "unknown")
            if reply["ret"] != 0:
                return reply
            volume = reply.get("volume")
            if type(volume) is not int or not 0 <= volume <= 100:
                return failure("invalid_response", "Q1 volume service returned an invalid volume", action == "set_volume")
            return reply
        except (SpeakerError, OSError, RuntimeError, ValueError) as exc:
            return failure("volume_error", str(exc), action == "set_volume")
        finally:
            self.lock.release()

    def _call_pulse(self, level):
        env = {**os.environ, "PULSE_SERVER": self.pulse_server} if self.pulse_server else None

        deadline = time.monotonic() + self.timeout

        def pactl(*arguments):
            try:
                return run(["pactl", *arguments], capture_output=True, encoding="utf-8",
                           timeout=max(0, deadline - time.monotonic()), check=True, env=env).stdout
            except TimeoutExpired as exc:
                raise SpeakerError("Q1 local volume request timed out. Read the current volume and retry") from exc
            except CalledProcessError as exc:
                raise SpeakerError(f"Q1 local volume request failed: {exc.stderr.strip()[-240:]}") from exc

        if level is not None:
            pactl("set-sink-volume", self.pulse_sink, f"{level}%")
        try:
            # Ubuntu 22.04 ships pactl 15.x, before --format=json. Parse the
            # stable get-sink-volume text format instead of depending on JSON.
            output = pactl("get-sink-volume", self.pulse_sink)
            matches = [(int(raw), int(percent)) for raw, percent in
                       re.findall(r":\s*(\d+)\s*/\s*(\d+)%", output)]
            values = [raw for raw, _ in matches]
            levels = [percent for _, percent in matches]
            if not matches:
                raise SpeakerError(f"Q1 could not read the speaker volume from sink {self.pulse_sink}")
            if level is not None and (max(values) > 65536 or any(v != level for v in levels)):
                raise SpeakerError(f"Q1 volume readback did not match the requested {level}. Channel values: {levels}")
            return min(100, max(levels))
        except (KeyError, ValueError, StopIteration, TypeError) as exc:
            raise SpeakerError(f"Q1 could not read the speaker volume from sink {self.pulse_sink}") from exc
