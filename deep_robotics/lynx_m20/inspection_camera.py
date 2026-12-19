"""Pro visible-light camera with deployment switches from the standard env_file."""
from hikvision_camera import Camera, camera_config as overlay


def camera_config(config):
    return overlay(config, "inspection_camera", "M20_INSPECTION_CAMERA_ENABLED")


def build(nodes, namespace, cfg):
    return Camera(nodes, namespace, "inspection_camera", cfg)
