"""Plugin assembly for the NVIDIA Jetson Orin companion peripheral driver."""

from __future__ import annotations

from typing import Any

from nvidia.jetson_orin.ext_audio import ExtMicPlugin, ExtSpeakerPlugin
from nvidia.jetson_orin.ext_camera import ExtCameraPlugin
from nvidia.jetson_orin.pulse_audio import AudioCoordinator


def build_plugins(
    config: dict[str, Any],
    namespace: str,
    ros2: Any,
    *,
    audio_coordinator: AudioCoordinator | None = None,
    camera_enumerator: Any | None = None,
    refresh_event: Any | None = None,
) -> list[Any]:
    """Build enabled Jetson Orin peripheral plugins: ``ext_camera``, ``ext_mic``, ``ext_speaker``."""
    plugins_cfg = config.get("plugins") or {}
    ros_cfg = config.get("ros") or {}
    core_domain = ros_cfg.get("core_domain_id")
    domain_id = int(core_domain if core_domain is not None else ros_cfg.get("robot_domain_id", 42))
    coordinator = audio_coordinator or AudioCoordinator(
        config.get("audio") or {},
        refresh_event=refresh_event,
    )

    plugins: list[Any] = []
    if (plugins_cfg.get("ext_camera") or {}).get("enabled", True):
        plugins.append(
            ExtCameraPlugin(
                config.get("camera") or {},
                namespace,
                domain_id=domain_id,
                enumerator=camera_enumerator,
                refresh_event=refresh_event,
            )
        )
    if (plugins_cfg.get("ext_mic") or {}).get("enabled", True):
        plugins.append(
            ExtMicPlugin(
                config.get("audio") or {},
                namespace,
                ros2,
                coordinator,
            )
        )
    if (plugins_cfg.get("ext_speaker") or {}).get("enabled", True):
        plugins.append(
            ExtSpeakerPlugin(
                config.get("audio") or {},
                namespace,
                ros2,
                coordinator,
            )
        )
    return plugins
