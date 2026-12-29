#!/usr/bin/env python3
"""X-humanoid Omni driver bundle entry point.

Omni's own ROS 2 stack runs on the host in domain 0; Agent Core is domain 42.
Dual-domain ROS, the MCP server and registration come from
`common/vendor_runtime.py`; this file only decides which plugins exist.
"""
from __future__ import annotations

try:
    from common import vendor_runtime  # image: /work/common on PYTHONPATH=/work
except ImportError:  # running from a checkout: repo root is two levels up
    import pathlib
    import sys

    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2]))
    from common import vendor_runtime

DRIVER_ID = "omni-driver"
SERVER_NAME = "x-humanoid-omni-bundle"
# The MCP endpoint drives the robot and has no authentication: loopback only.
LISTEN_HOST = "127.0.0.1"


def build_plugins(cfg: dict, namespace: str, ros2, *, hub=None, motion_backend=None) -> list:
    """Bundle members in start order; DriverBundle stops them in reverse, so
    `loco` (last) stops first and the telemetry hub (first) stops last."""
    from host_services import HostServiceSupervisor
    from loco import LocoPlugin, OmniMotionBackend
    from omni_state import LidarPlugin, LocoStatePlugin, OmniTelemetryHub, StatePlugin

    plugins_cfg = cfg.get("plugins", {})
    state_cfg = plugins_cfg.get("state", {})
    loco_state_cfg = plugins_cfg.get("loco_state", {})
    loco_cfg = plugins_cfg.get("loco", {})
    lidar_cfg = plugins_cfg.get("lidar", {})
    camera_cfg = plugins_cfg.get("camera", {})

    hub = hub or OmniTelemetryHub(
        ros2,
        status_topic=str(loco_state_cfg.get("status_topic", "/hric/motion/status")),
        tilt_warn_deg=float(state_cfg.get("tilt_warn_deg", 20.0)),
        fallen_deg=float(state_cfg.get("fallen_deg", 45.0)),
    )
    plugins: list = [hub]
    if state_cfg.get("enabled", True):
        plugins.append(StatePlugin(state_cfg, namespace, ros2, hub))
    if loco_state_cfg.get("enabled", True):
        plugins.append(LocoStatePlugin(loco_state_cfg, namespace, ros2, hub))
    if lidar_cfg.get("enabled", True):
        plugins.append(LidarPlugin(lidar_cfg, namespace, ros2))
    if camera_cfg.get("enabled", False):
        from camera import CameraPlugin
        plugins.append(CameraPlugin(camera_cfg, namespace, ros2))
    preview_cfg = plugins_cfg.get("loco_servo", {})
    if not isinstance(preview_cfg, dict):
        print("[omni] plugins.loco_servo 需要配置映射，预览已禁用", flush=True)
    elif type(preview_cfg.get("enabled", True)) is not bool:
        print("[omni] plugins.loco_servo.enabled 仅接受布尔值 true 或 false，预览已禁用", flush=True)
    elif preview_cfg.get("enabled", True) is True:
        from omni_preview import build_preview
        plugins.append(build_preview(ros2, hub, preview_cfg, loco_state_cfg))
    plugins.append(HostServiceSupervisor(cfg.get("host_services"), hub))
    if loco_cfg.get("enabled", True):
        backend = motion_backend or OmniMotionBackend(
            ros2,
            cmd_vel_topic=str(loco_cfg.get("cmd_vel_topic", "/hric/robot/cmd_vel")),
            set_mode_service=str(loco_cfg.get("set_mode_service", "/hric/motion/set_motion_mode")),
            sbus_topic=str(loco_cfg.get("sbus_topic", "/sbus_data/event")),
            service_timeout_s=float(loco_cfg.get("service_call_timeout_s", 3.0)),
        )
        plugins.append(LocoPlugin(loco_cfg, namespace, hub, backend))
    return plugins


def main() -> None:
    vendor_runtime.run_driver(
        __file__, DRIVER_ID, SERVER_NAME, build_plugins,
        listen_host=LISTEN_HOST, block_browser=True,
    )


if __name__ == "__main__":
    main()
