"""Pro visible-light camera with deployment switches from the standard env_file."""
import os

from hikvision_camera import Camera

# Only these keys come from /opt/phanthy-motus/.env. Everything else keeps the
# image config.yaml defaults, so image upgrades are never masked by a full YAML.
ENV_FLAGS = {"enabled": "M20_INSPECTION_CAMERA_ENABLED",
             "allow_insecure_rtsp": "M20_HIKVISION_ALLOW_INSECURE_RTSP"}
ENV_TLS_SERVER_NAME = "M20_HIKVISION_TLS_SERVER_NAME"


def camera_config(config):
    """Overlay the deployment switches; any flag value other than "true" fails closed."""
    cfg = dict(config.get("inspection_camera") or {})
    for key, name in ENV_FLAGS.items():
        if (value := os.environ.get(name)) is not None:
            cfg[key] = value.strip().lower() == "true"
    if (name := os.environ.get(ENV_TLS_SERVER_NAME, "").strip()):
        cfg["tls_server_name"] = name
    return cfg


def build(nodes, namespace, cfg):
    return Camera(nodes, namespace, "inspection_camera", cfg)
