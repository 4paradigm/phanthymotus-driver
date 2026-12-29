"""Typed runtime configuration loaded from environment variables."""

from __future__ import annotations

from dataclasses import dataclass
import os
from urllib.parse import urlparse


def _env_first(*names: str, default: str = "") -> str:
    for name in names:
        val = os.environ.get(name)
        if val is not None and val.strip() != "":
            return val.strip()
    return default


@dataclass(frozen=True)
class AppConfig:
    host: str = "0.0.0.0"
    port: int = 15795
    robot_ws_url: str = "ws://10.192.1.2:5000"
    robot_serial: str = ""
    head_http_port: int = 8888
    camera_http_port: int = 59001
    camera_quality: int = 80
    poll_interval_s: float = 0.25
    pose_poll_interval_s: float = 0.50
    response_timeout_s: float = 5.0
    stale_after_s: float = 5.0
    mock_robot: bool = False
    tron4_bridge_host: str = "10.192.1.4"
    tron4_bridge_port: int = 19400
    tron4_bridge_enabled: bool = True

    @property
    def robot_host(self) -> str:
        parsed = urlparse(self.robot_ws_url)
        host = parsed.hostname or "10.192.1.2"
        return f"[{host}]" if ":" in host else host

    @property
    def head_info_url(self) -> str:
        return f"http://{self.robot_host}:{self.head_http_port}/get_robot_info"

    def camera_stream_url(self, topic: str) -> str:
        return (
            f"http://{self.robot_host}:{self.camera_http_port}"
            f"/stream?topic={topic}&quality={self.camera_quality}&rotate=0"
        )

    def camera_snapshot_url(self, topic: str) -> str:
        return (
            f"http://{self.robot_host}:{self.camera_http_port}"
            f"/snapshot?topic={topic}&quality={self.camera_quality}"
        )

    @classmethod
    def from_env(cls) -> AppConfig:
        return cls(
            host=_env_first("TRON2_RUA_HOST", "RUA_HOST", default="0.0.0.0"),
            port=int(_env_first("TRON2_RUA_PORT", "RUA_PORT", default="15795")),
            robot_ws_url=_env_first(
                "TRON2_RUA_ROBOT_URL",
                "TRON2_WS_URL",
                "TRON2_ROBOT_URL",
                default="ws://10.192.1.2:5000",
            ),
            robot_serial=_env_first("TRON2_RUA_ROBOT_SERIAL", "TRON2_SERIAL", default=""),
            head_http_port=int(_env_first("TRON2_HEAD_HTTP_PORT", default="8888")),
            camera_http_port=int(_env_first("TRON2_CAMERA_HTTP_PORT", default="59001")),
            camera_quality=int(_env_first("TRON2_CAMERA_QUALITY", default="80")),
            poll_interval_s=float(_env_first("TRON2_POLL_INTERVAL_S", default="0.25")),
            pose_poll_interval_s=float(_env_first("TRON2_POSE_POLL_INTERVAL_S", default="0.50")),
            response_timeout_s=float(_env_first("TRON2_RESPONSE_TIMEOUT_S", default="5.0")),
            stale_after_s=float(_env_first("TRON2_STALE_AFTER_S", default="5.0")),
            mock_robot=os.environ.get("RUA_MOCK_ROBOT", "0") == "1",
            tron4_bridge_host=_env_first("TRON2_RUA_RGBD_HOST", "TRON4_BRIDGE_HOST", default="10.192.1.4"),
            tron4_bridge_port=int(_env_first("TRON2_RUA_RGBD_PORT", "TRON4_BRIDGE_PORT", default="19400")),
            tron4_bridge_enabled=_env_first("TRON2_RUA_RGBD_ENABLED", "TRON4_BRIDGE_ENABLED", default="1") != "0",
        )
