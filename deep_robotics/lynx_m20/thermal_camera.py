"""Pro thermal camera (RTSP 202) on the shared HIKMICRO video backend."""
from hikvision_camera import Camera, camera_config as overlay


def camera_config(config):
    return overlay(config, "thermal_camera", "M20_THERMAL_CAMERA_ENABLED")


def build(nodes, namespace, cfg):
    return Camera(nodes, namespace, "thermal_camera", cfg)
