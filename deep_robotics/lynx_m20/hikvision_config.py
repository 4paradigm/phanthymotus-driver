"""Lightweight deployment configuration for the optional HIKMICRO card."""

import os


ENV_FLAGS = {
    "enabled": "M20_INSPECTION_CAMERA_ENABLED",
    "allow_insecure_rtsp": "M20_HIKVISION_ALLOW_INSECURE_RTSP",
}
ENV_TLS_SERVER_NAME = "M20_HIKVISION_TLS_SERVER_NAME"


def camera_config(config: dict) -> dict:
    """Overlay camera deployment switches without importing video dependencies."""
    section = config.get("inspection_camera")
    if section is not None and not isinstance(section, dict):
        raise ValueError("invalid inspection_camera section")
    cfg = dict(section or {})
    for key, name in ENV_FLAGS.items():
        if (value := os.environ.get(name)) is not None:
            cfg[key] = value.strip().lower() == "true"
    if name := os.environ.get(ENV_TLS_SERVER_NAME, "").strip():
        cfg["tls_server_name"] = name
    return cfg
