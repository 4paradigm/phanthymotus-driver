"""Assemble complete laser clouds from the chassis web UI's binary stream."""

import asyncio
import os
import struct
import time
from dataclasses import dataclass
from urllib.parse import urlsplit

from google.protobuf.message import DecodeError

from .chassis_cloud_pb2 import UiDatagram
from .feedback import StreamFeedbackClient


SOURCES = {-4: "left_front", -8: "right_rear"}
XYZ = struct.Struct("<fff")
MAX_POINTS = 150_000
STALE_S = 2
# The UI treats timeStamp as Unix milliseconds; the ROS Time seconds field is int32.
MIN_STAMP_MS = 1_000_000_000_000
MAX_STAMP_MS = (1 << 31) * 1000 - 1


@dataclass(frozen=True)
class Cloud:
    stamp_ns: int
    count: int
    xyz: bytes
    received_s: float


@dataclass
class PendingCloud:
    stamp_ms: int
    last_packet_s: float
    # None discards a partial or oversized frame through its next timestamp boundary.
    xyz: bytearray | None


class WebLidarClient(StreamFeedbackClient):
    def __init__(self, config):
        url = (os.getenv("HELIOS_LIDAR_WEB_URL") or config.get("lidar_web_url")
               or os.getenv("HELIOS_BATTERY_STATE_URL") or config.get("battery_state_url")
               or "ws://192.168.0.100/ws/AGVInfo")
        super().__init__(url, parser=self._consume, data_key="datagram", binary=True,
                         max_msg_size=8 * 1024 * 1024,
                         stale_timeout_s=config.get("lidar_web_idle_timeout_s", 10),
                         connect_timeout_s=config.get("connect_timeout_s", 3),
                         reconnect_delay_s=config.get("reconnect_delay_s", 1))
        self._pending = {}
        self._latest = {}
        self._packets = 0
        self._last_location = None
        self._invalid_stamps = 0
        self._auto_enable = os.getenv("HELIOS_LIDAR_AUTO_ENABLE", "1") == "1"
        self._enable_state = "waiting_for_chassis" if self._auto_enable else "disabled"

    async def _subscribe_forever(self):
        if not self._auto_enable:
            await super()._subscribe_forever()
            return
        self._enable_state = "waiting_for_chassis"
        startup = asyncio.create_task(self._enable_at_start())
        try:
            await super()._subscribe_forever()
        finally:
            startup.cancel()
            await asyncio.gather(startup, return_exceptions=True)

    async def _enable_at_start(self):
        import aiohttp

        parts = urlsplit(self.url)
        endpoint = parts._replace(scheme="https" if parts.scheme == "wss" else "http",
                                  path="/tool/rob/setStates", query="", fragment="").geturl()
        delay = 3
        async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=5), trust_env=False) as session:
            while not self._stop.is_set():
                await asyncio.sleep(delay)
                if self.snapshot():
                    self._enable_state = "already_streaming"
                    return
                with self._lock:
                    connected = self._connected
                if not connected:
                    continue
                try:
                    async with session.post(endpoint, json={"show_pcloud": "1"},
                                            allow_redirects=False) as response:
                        response.raise_for_status()
                        result = await response.json(content_type=None)
                        if not isinstance(result, dict) or result.get("code") != 200:
                            raise ValueError("point cloud output request was not accepted")
                except (aiohttp.ClientError, asyncio.TimeoutError, ValueError):
                    self._enable_state = "retrying"
                    delay = min(30, 2 * delay)
                    continue
                self._enable_state = "enabled"
                return

    def _on_connect(self):
        self._pending.clear()
        with self._lock:
            self._latest.clear()
            self._packets = self._invalid_stamps = 0
            self._last_location = None

    def _consume(self, raw):
        frame = UiDatagram()
        try:
            frame.ParseFromString(raw)
        except DecodeError as exc:
            raise ValueError("invalid chassis Protobuf datagram") from exc

        # Chassis telemetry still proves the connection is live with pcloud turned off.
        if not frame.HasField("pcloud"):
            return True
        packet = frame.pcloud
        source, stamp = packet.location, packet.timeStamp
        valid_time = MIN_STAMP_MS <= stamp <= MAX_STAMP_MS
        with self._lock:
            self._packets += 1
            self._last_location = source
            if not valid_time:
                self._invalid_stamps += 1
        if source not in SOURCES or not valid_time:
            return True

        now = time.monotonic()
        pending = self._pending.get(source)
        if pending is None or now - pending.last_packet_s > STALE_S:
            # The connection or the resumed stream may begin in the middle of a frame.
            self._pending[source] = PendingCloud(stamp, now, None)
            return True
        if stamp < pending.stamp_ms:
            return True
        if stamp > pending.stamp_ms:
            if pending.xyz:
                complete = Cloud(pending.stamp_ms * 1_000_000, len(pending.xyz) // XYZ.size,
                                 bytes(pending.xyz), pending.last_packet_s)
                with self._lock:
                    self._latest[source] = complete
            pending = self._pending[source] = PendingCloud(stamp, now, bytearray())
        pending.last_packet_s = now
        if pending.xyz is None:
            return True
        n = len(packet.point)
        if len(pending.xyz) // XYZ.size + n > MAX_POINTS:
            pending.xyz = None
            return True
        # The chassis UI divides each signed millimetre coordinate by 1000 for rendering.
        data = bytearray(n * XYZ.size)
        for i, point in enumerate(packet.point):
            XYZ.pack_into(data, i * XYZ.size, point.x / 1000, point.y / 1000, point.z / 1000)
        pending.xyz.extend(data)
        return True

    def snapshot(self):
        with self._lock:
            if not self._connected or not self._running or self._stop.is_set():
                return {}
            now = time.monotonic()
            return {source: cloud for source, cloud in self._latest.items()
                    if now - cloud.received_s <= STALE_S}

    def transport_status(self):
        status = super().snapshot()
        with self._lock:
            return {"connected": status["connected"], "state": status["state"],
                    "error": status["error"], "datagrams_received": status["frames_received"],
                    "pcloud_packets": self._packets, "last_location": self._last_location,
                    "invalid_timestamps": self._invalid_stamps,
                    "auto_enable_at_start": self._auto_enable, "startup_output": self._enable_state}
