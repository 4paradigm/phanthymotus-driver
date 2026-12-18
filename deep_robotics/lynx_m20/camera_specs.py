"""Published JPEG geometry for both Lynx M20 cameras, independent of ROS."""

from common.camera_info import build

WIDTH, HEIGHT = 480, 360


def declare(name: str, topic: str, fmt: str) -> list[dict]:
    camera_id = f"deep_robotics/lynx_m20/{name}"
    return [build(topic=topic, id=camera_id, format=fmt, width=WIDTH, height=HEIGHT,
                  half_fov_rad=None, source="unknown", pipeline=[camera_id])]
