"""Lightweight deployment configuration for the optional HIKMICRO card.

The literal-true rule deliberately matches gas_sensor.env_flag locally.
Either optional payload must still work if the other module is absent or broken.
"""

import os


ENV_FLAGS = {
    "enabled": "M20_INSPECTION_CAMERA_ENABLED",
    "allow_insecure_rtsp": "M20_HIKVISION_ALLOW_INSECURE_RTSP",
}


def camera_config(config: dict) -> dict:
    """Overlay camera deployment switches without importing video dependencies."""
    section = config.get("inspection_camera")
    if section is not None and not isinstance(section, dict):
        raise ValueError("invalid inspection_camera section")
    cfg = dict(section or {})
    # Keep plaintext approval independent of other optional payload imports.
    # An absent override preserves the image setting. Any typo must deny access.
    for key, name in ENV_FLAGS.items():
        if (value := os.environ.get(name)) is not None:
            cfg[key] = value.strip().lower() == "true"
    return cfg
