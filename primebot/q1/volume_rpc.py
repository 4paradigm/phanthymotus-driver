"""Q1 volume control for vendor DDS and board-local Pulse output."""

import json
from subprocess import CalledProcessError, TimeoutExpired, run
from threading import Lock


class SpeakerError(Exception):
    pass


class RobotVolume:
    def __init__(self, link, timeout, *, pulse_sink=""):
        self.link, self.timeout = link, timeout
        self.pulse_sink = pulse_sink
        self.lock = Lock()

    def call(self, level):
        if not self.lock.acquire(blocking=False):
            raise SpeakerError("音量接口正在处理上一次请求")
        try:
            if self.pulse_sink:
                return self._call_pulse(level)
            # Reuse the vendor worker's TTS clients independently of the TTS card's lifecycle.
            request = ("get_volume", {}) if level is None else ("set_volume", {"volume": level})
            reply = self.link.request("tts", request, self.timeout)
            volume = reply.get("volume")
            if reply.get("ret") != 0 or type(volume) is not int or not 0 <= volume <= 100:
                raise SpeakerError(reply.get("message") or "Q1 音量服务返回了无效音量")
            return volume
        finally:
            self.lock.release()

    def _call_pulse(self, level):
        def pactl(*arguments):
            try:
                return run(["pactl", *arguments], capture_output=True, encoding="utf-8",
                           timeout=self.timeout, check=True).stdout
            except TimeoutExpired as exc:
                raise SpeakerError("Q1 本机音量接口超时，请先读取当前音量") from exc
            except CalledProcessError as exc:
                raise SpeakerError(f"Q1 本机音量接口失败：{exc.stderr.strip()[-240:]}") from exc

        if level is not None:
            pactl("set-sink-volume", self.pulse_sink, f"{level}%")
        try:
            sinks = json.loads(pactl("--format=json", "list", "sinks"))
            sink = next(item for item in sinks if item["name"] == self.pulse_sink)
            # pactl sets every channel. A matching maximum alone can hide a quieter channel.
            values = [channel["value"] for channel in sink["volume"].values()]
            if not values or any(type(v) is not int or not 0 <= v <= 65536 for v in values):
                raise SpeakerError("Q1 本机音量超出 0 到 100 的范围")
            levels = [round(100 * v / 65536) for v in values]  # PulseAudio PA_VOLUME_NORM.
            if level is not None and any(v != level for v in levels):
                raise SpeakerError(f"Q1 本机音量回读不符，设置 {level}，各声道返回 {levels}")
            return max(levels)
        except (KeyError, ValueError, StopIteration, TypeError) as exc:
            raise SpeakerError(f"Q1 无法读取扬声器音量：{self.pulse_sink}") from exc
