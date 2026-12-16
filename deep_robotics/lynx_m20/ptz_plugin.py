"""Hikvision ISAPI PTZ rotation control actuator card for Lynx M20 Pro."""

from __future__ import annotations

import math
import threading
from typing import Any

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.ptz_control import (
    HikvisionPtzControlClient,
    PtzControlConfig,
    ptz_control_config_schema,
)

DIRECTION_AXES = {
    "left": (-1, 0, 0),
    "right": (1, 0, 0),
    "up": (0, 1, 0),
    "down": (0, -1, 0),
    "zoom_in": (0, 0, 1),
    "zoom_out": (0, 0, -1),
}

DIRECTION_LABELS = [
    ("left", "左转"),
    ("right", "右转"),
    ("up", "上仰"),
    ("down", "下俯"),
    ("zoom_in", "放大"),
    ("zoom_out", "缩小"),
]

SPEED_PRESETS = {
    "slow": 25,
    "medium": 50,
    "fast": 75,
}

SPEED_LABELS = [
    ("slow", "慢速 (25)"),
    ("medium", "中速 (50)"),
    ("fast", "快速 (75)"),
]

DURATION_CHOICES = [
    ("0.3", "0.3 秒"),
    ("0.5", "0.5 秒"),
    ("1.0", "1.0 秒"),
    ("2.0", "2.0 秒"),
]

MIN_DURATION_S = 0.1
MAX_DURATION_S = 5.0


def _parse_duration(raw: object) -> float:
    if isinstance(raw, bool) or raw is None:
        raise ValueError(f"duration_s must be between {MIN_DURATION_S} and {MAX_DURATION_S} seconds")
    if isinstance(raw, str):
        stripped = raw.strip()
        if not stripped:
            raise ValueError(f"duration_s must be between {MIN_DURATION_S} and {MAX_DURATION_S} seconds")
        try:
            value = float(stripped)
        except ValueError as exc:
            raise ValueError(f"duration_s must be between {MIN_DURATION_S} and {MAX_DURATION_S} seconds") from exc
    elif isinstance(raw, (int, float)):
        value = float(raw)
    else:
        raise ValueError(f"duration_s must be between {MIN_DURATION_S} and {MAX_DURATION_S} seconds")
    if not math.isfinite(value) or not MIN_DURATION_S <= value <= MAX_DURATION_S:
        raise ValueError(f"duration_s must be between {MIN_DURATION_S} and {MAX_DURATION_S} seconds")
    return value


def _parse_finite_range(raw: object, name: str, low: float, high: float) -> float:
    if isinstance(raw, bool) or raw is None:
        raise ValueError(f"{name} must be a finite number in [{low}, {high}]")
    if isinstance(raw, str):
        stripped = raw.strip()
        if not stripped:
            raise ValueError(f"{name} must be a finite number in [{low}, {high}]")
        try:
            value = float(stripped)
        except ValueError as exc:
            raise ValueError(f"{name} must be a finite number in [{low}, {high}]") from exc
    elif isinstance(raw, (int, float)):
        value = float(raw)
    else:
        raise ValueError(f"{name} must be a finite number in [{low}, {high}]")
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name} must be a finite number in [{low}, {high}]")
    return value


class M20PtzPlugin:
    """Actuator card for bounded Hikvision ISAPI gimbal rotation and absolute positioning."""

    PREFIX = "ptz"

    def __init__(
        self,
        nodes,
        config: dict[str, Any],
        *,
        client: HikvisionPtzControlClient | None = None,
    ):
        section = dict(config.get("ptz") or {})
        self._client = client or HikvisionPtzControlClient(PtzControlConfig.from_config(section))
        self._state_lock = threading.Lock()
        self._moving = False
        self._stop_unconfirmed = False
        self._cancel_event = threading.Event()

    def get_tool(self) -> dict[str, Any]:
        definition = tool(
            self.PREFIX,
            "actuator",
            "山猫 M20 Pro 海康云台旋转控制：限时方向旋转/变倍、绝对角度定位与立即停止，不自动重试写指令",
            action_schema(
                {
                    "rotate": (["direction", "speed", "duration_s"], "按方向和速度限时旋转或变倍，到期自动停止"),
                    "stop_ptz": ([], "立即停止云台转动并解除停稳未确认锁"),
                    "move_to": (["pan_deg", "tilt_deg", "zoom"], "转到目标绝对水平角、俯仰角和变倍"),
                },
                {
                    "direction": {
                        "type": "string",
                        "enum": [code for code, _ in DIRECTION_LABELS],
                        "default": "left",
                        "oneOf": [{"const": code, "title": label} for code, label in DIRECTION_LABELS],
                        "description": "云台旋转或变倍方向",
                    },
                    "speed": {
                        "type": "string",
                        "enum": [code for code, _ in SPEED_LABELS],
                        "default": "medium",
                        "oneOf": [{"const": code, "title": label} for code, label in SPEED_LABELS],
                        "description": "云台速度档位",
                    },
                    "duration_s": {
                        "type": "string",
                        "enum": [code for code, _ in DURATION_CHOICES],
                        "default": "0.5",
                        "oneOf": [{"const": code, "title": label} for code, label in DURATION_CHOICES],
                        "description": "单次限时转动时长（0.1–5.0 秒，到期自动发停止）",
                    },
                    "pan_deg": {
                        "type": "number",
                        "minimum": 0,
                        "maximum": 360,
                        "description": "目标水平角（0–360°）",
                    },
                    "tilt_deg": {
                        "type": "number",
                        "minimum": -90,
                        "maximum": 90,
                        "description": "目标俯仰角（-90–90°）",
                    },
                    "zoom": {
                        "type": "number",
                        "minimum": 1,
                        "maximum": 40,
                        "default": 1,
                        "description": "目标光学变倍（1–40x，默认 1）",
                    },
                },
            ),
        )
        definition["configSchema"] = ptz_control_config_schema()
        return definition

    def start(self) -> None:
        pass

    def stop(self) -> None:
        self._cancel_active_motion()

    def _cancel_active_motion(self) -> dict[str, Any] | None:
        with self._state_lock:
            was_moving = self._moving
            self._cancel_event.set()
        if was_moving and self._client.get_config().credentials_configured:
            reply = self._client.send_stop()
            with self._state_lock:
                self._stop_unconfirmed = reply.get("state") != "acknowledged"
            return reply
        return None

    def dispatch(self, action: str, args: dict[str, Any]) -> dict[str, Any]:
        if action == "config":
            clean = {k: v for k, v in args.items() if not k.startswith("_")}
            summary = self._client.update_config(clean)
            return {"state": "ready", "config": summary}
        if action == "start":
            return {"state": "ready"}
        if action == "info":
            with self._state_lock:
                moving = self._moving
                locked = self._stop_unconfirmed
            return {
                "state": "ready",
                "moving": moving,
                "stop_unconfirmed_lock": locked,
                "config": self._client.config_summary(),
            }
        if action == "stop":
            self._cancel_active_motion()
            return {"state": "idle"}
        if action == "stop_ptz":
            return self._handle_stop_ptz()
        if action == "rotate":
            return self._handle_rotate(args)
        if action == "move_to":
            return self._handle_move_to(args)
        raise ValueError(f"Unsupported ptz action: {action}")

    def _handle_stop_ptz(self) -> dict[str, Any]:
        with self._state_lock:
            self._cancel_event.set()
        reply = self._client.send_stop()
        acknowledged = reply.get("state") == "acknowledged"
        with self._state_lock:
            if acknowledged:
                self._stop_unconfirmed = False
            elif reply.get("state") != "unconfigured":
                self._stop_unconfirmed = True
        return {
            **reply,
            "stop_confirmed": acknowledged,
            "physical_stop_confirmed": False,
        }

    def _handle_rotate(self, args: dict[str, Any]) -> dict[str, Any]:
        direction = args.get("direction")
        if not isinstance(direction, str) or direction not in DIRECTION_AXES:
            raise ValueError(f"direction must be one of: {', '.join(DIRECTION_AXES)}")
        speed_name = args.get("speed", "medium")
        if not isinstance(speed_name, str) or speed_name not in SPEED_PRESETS:
            raise ValueError(f"speed must be one of: {', '.join(SPEED_PRESETS)}")
        duration_s = _parse_duration(args.get("duration_s", "0.5"))
        speed = SPEED_PRESETS[speed_name]
        axis_pan, axis_tilt, axis_zoom = DIRECTION_AXES[direction]
        pan, tilt, zoom = axis_pan * speed, axis_tilt * speed, axis_zoom * speed

        with self._state_lock:
            if self._stop_unconfirmed:
                return {
                    "state": "locked",
                    "reason": "stop_unconfirmed",
                    "physical_stop_confirmed": False,
                }
            if self._moving:
                return {"state": "busy", "reason": "motion_in_progress"}
            self._moving = True
            cancel_event = threading.Event()
            self._cancel_event = cancel_event

        start_reply: dict[str, Any] = {}
        stop_reply: dict[str, Any] | None = None
        cancelled = False
        try:
            start_reply = self._client.send_continuous(pan, tilt, zoom)
            if start_reply.get("state") != "acknowledged":
                return {
                    **start_reply,
                    "direction": direction,
                    "speed": speed_name,
                    "duration_s": duration_s,
                    "stop_confirmed": False,
                    "physical_stop_confirmed": False,
                }
            cancelled = cancel_event.wait(duration_s)
        finally:
            if start_reply.get("state") == "acknowledged":
                stop_reply = self._client.send_stop()
                stop_ok = stop_reply.get("state") == "acknowledged"
                with self._state_lock:
                    self._moving = False
                    if not stop_ok:
                        self._stop_unconfirmed = True
            else:
                with self._state_lock:
                    self._moving = False

        stop_ok = bool(stop_reply and stop_reply.get("state") == "acknowledged")
        return {
            "state": "acknowledged" if stop_ok else "unconfirmed",
            **({"reason": "stop_unconfirmed"} if not stop_ok else {}),
            "direction": direction,
            "speed": speed_name,
            "speed_value": speed,
            "duration_s": duration_s,
            "cancelled": cancelled,
            "start_reply": start_reply,
            "stop_reply": stop_reply,
            "stop_confirmed": stop_ok,
            "physical_stop_confirmed": False,
        }

    def _handle_move_to(self, args: dict[str, Any]) -> dict[str, Any]:
        pan_deg = _parse_finite_range(args.get("pan_deg"), "pan_deg", 0.0, 360.0)
        tilt_deg = _parse_finite_range(args.get("tilt_deg"), "tilt_deg", -90.0, 90.0)
        zoom_raw_arg = args.get("zoom", 1.0)
        zoom = _parse_finite_range(1.0 if zoom_raw_arg == "" else zoom_raw_arg, "zoom", 1.0, 40.0)
        with self._state_lock:
            if self._stop_unconfirmed:
                return {
                    "state": "locked",
                    "reason": "stop_unconfirmed",
                    "physical_arrival_confirmed": False,
                }
            if self._moving:
                return {"state": "busy", "reason": "motion_in_progress"}
        azimuth_raw = round(pan_deg * 10)
        elevation_raw = round(tilt_deg * 10)
        zoom_raw = round(zoom * 10)
        reply = self._client.send_absolute(azimuth_raw, elevation_raw, zoom_raw)
        return {
            **reply,
            "requested_pan_deg": pan_deg,
            "requested_tilt_deg": tilt_deg,
            "requested_zoom": zoom,
            "azimuth_raw": azimuth_raw,
            "elevation_raw": elevation_raw,
            "zoom_raw": zoom_raw,
            "physical_arrival_confirmed": False,
        }
