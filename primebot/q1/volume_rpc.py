"""Q1 volume control for vendor DDS and board-local Pulse output."""

import json
import time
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
            reply = self.link.request("volume", level, self.timeout)
            volume = reply.get("volume")
            if type(volume) is not int or not 0 <= volume <= 100:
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
            peak = max(channel["value"] for channel in sink["volume"].values())
            return round(100 * peak / 65536)  # PulseAudio PA_VOLUME_NORM.
        except (KeyError, ValueError, StopIteration, TypeError) as exc:
            raise SpeakerError(f"Q1 无法读取扬声器音量：{self.pulse_sink}") from exc


class VolumeTransport:
    """Use the vendor worker's existing node and spin loop. Never block motion RPCs."""

    def __init__(self, node, send):
        from aimdk_msgs.srv import GetVolume, SetVolume

        self.node, self.send = node, send
        self.clients = {
            write: (srv, node.create_client(srv, f"/aimdk_5Fmsgs/srv/{srv.__name__}"))
            for write, srv in ((False, GetVolume), (True, SetVolume))
        }
        self.pending = None

    def handle(self, rid, level, deadline):
        srv, client = self.clients[level is not None]
        try:
            if self.pending is not None:
                raise SpeakerError("上一次音量请求尚未完成")
            if not client.service_is_ready():
                raise SpeakerError(f"未发现 Q1 {srv.__name__} 服务")
            request = srv.Request()
            request.request.header.stamp = self.node.get_clock().now().to_msg()
            if level is not None:
                request.audio_volume = level
            if time.monotonic() >= deadline:
                raise SpeakerError("音量请求已过期，本次未发送")
            self.pending = rid, client, client.call_async(request), deadline
        except Exception as exc:
            self.send(("reply", rid, {"message": str(exc)}))

    def tick(self):
        if self.pending is None:
            return
        rid, client, future, deadline = self.pending
        try:
            if time.monotonic() >= deadline:
                if not future.done():
                    future.cancel()
                    client.remove_pending_request(future)
                raise SpeakerError("音量服务响应超时，结果未知，请先读取当前音量")
            if not future.done():
                return
            from aimdk_msgs.msg import CommonState

            response = future.result()
            common = response.response
            if common.header.code or common.status.value != CommonState.SUCCESS:
                raise SpeakerError(f"Q1 音量服务未确认请求：{common.message or common.header.code}")
            reply = {"volume": response.audio_volume}
        except Exception as exc:
            reply = {"message": str(exc)}
        self.pending = None
        self.send(("reply", rid, reply))
