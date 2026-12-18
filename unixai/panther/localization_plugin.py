"""Read-only object localization MCP plugin for Panther."""

from __future__ import annotations

import threading

from object_localization import pixel_to_3d


class LocalizationPlugin:

    def __init__(self, reader_factory):
        self.name = "object_localization"
        self._reader_factory = reader_factory
        self._reader = None
        self._lock = threading.RLock()

    def get_tool(self):
        return {
            "name": self.name,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Estimate a 3D surface point from a "
                "rectified depth image. Read-only; "
                "does not move the robot."
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": [
                            "start",
                            "info",
                            "locate",
                            "stop",
                        ],
                    },
                    "u": {
                        "type": "integer",
                        "minimum": 0,
                        "maximum": 639,
                        "description": "Horizontal pixel coordinate",
                    },
                    "v": {
                        "type": "integer",
                        "minimum": 0,
                        "maximum": 479,
                        "description": "Vertical pixel coordinate",
                    },
                    "radius": {
                        "type": "integer",
                        "minimum": 0,
                        "maximum": 10,
                        "default": 2,
                        "description": "Depth sampling radius",
                    },
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-action-params": {
                    "start": {
                        "params": [],
                        "description": "Start depth subscriptions",
                    },
                    "info": {
                        "params": [],
                        "description": "Check subscription state",
                    },
                    "locate": {
                        "params": ["u", "v", "radius"],
                        "description": "Localize a pixel in 3D",
                    },
                    "stop": {
                        "params": [],
                        "description": "Release subscriptions",
                    },
                },
            },
        }
    def start(self):
        # Do not subscribe during container startup.
        return None

    def stop(self):
        with self._lock:
            if self._reader is not None:
                self._reader.close()
                self._reader = None

    def dispatch(self, action, args):
        with self._lock:

            if action == "start":
                if self._reader is None:
                    self._reader = self._reader_factory()

                return {
                    "state": "subscribed",
                    "message": (
                        "Depth reader started. "
                        "Start camera_depth and wait for frames."
                    ),
                }

            if action == "stop":
                self.stop()
                return {"state": "idle"}

            if action == "info":
                return {
                    "state": (
                        "subscribed"
                        if self._reader is not None
                        else "idle"
                    ),
                    "motion_enabled": False,
                }

            if action == "locate":

                if self._reader is None:
                    raise RuntimeError(
                        "Start object_localization first"
                    )

                if "u" not in args or "v" not in args:
                    raise ValueError("u and v are required")

                u = args["u"]
                v = args["v"]
                radius = args.get("radius", 2)

                if any(
                    type(value) is not int
                    for value in (u, v, radius)
                ):
                    raise ValueError(
                        "u, v and radius must be integers"
                    )

                snapshot = self._reader.get_snapshot()

                result = pixel_to_3d(
                    u=u,
                    v=v,
                    depth_mm=snapshot["depth_mm"],
                    K=snapshot["K"],
                    radius=radius,
                )

                return {
                    "state": "completed",
                    **result,
                    "frame_id": snapshot["frame_id"],
                    "stamp_ns": snapshot["stamp_ns"],
                    "age_ms": snapshot["age_ms"],
                }

            raise ValueError(
                f"Unsupported action: {action}"
            )
def build_localization_plugin(device, camera_config):
    """Build a lazy localization plugin using the existing ROS node."""

    def create_reader():
        from rclpy.qos import (
            QoSProfile,
            ReliabilityPolicy,
            HistoryPolicy,
        )
        from depth_reader import DepthReader

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        return DepthReader(
            node=device._node,
            sensor_qos=sensor_qos,
            config=camera_config,
        )

    return LocalizationPlugin(create_reader)