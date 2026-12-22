"""Power-board semantic status light actuator for X-humanoid Omni.

Publishes `xhumanoid_msgs/msg/PowerCtrl` on `/power/ctrl` (domain 0) using the
official POWER_LIGHT_* constants verified on Omni's power_board_node.
"""
from __future__ import annotations

import math
import threading
from typing import Any


class LightPlugin:
    PREFIX = "light"

    # Verified from xhumanoid_msgs/msg/PowerCtrl.msg on omni-87
    _COMMANDS: dict[str, int] = {
        "standby":  5,   # POWER_LIGHT_SERVICE_FINISH
        "wakeup":   11,  # POWER_LIGHT_VOICE_WAKEUP
        "speaking": 12,  # POWER_LIGHT_VOICE_RESPONSE
        "running":  14,  # POWER_LIGHT_RUNNING_START
        "warning":  17,  # POWER_LIGHT_WARN_OCCUR
        "error":    9,   # POWER_LIGHT_FAULT_OCCUR
        "clear":    13,  # POWER_LIGHT_VOICE_EXIT
    }

    _EXIT_COMMANDS: dict[str, int] = {
        "wakeup":   13,  # POWER_LIGHT_VOICE_EXIT
        "speaking": 13,  # POWER_LIGHT_VOICE_EXIT
        "running":  15,  # POWER_LIGHT_RUNNING_FINISH
        "warning":  18,  # POWER_LIGHT_WARN_CLEAR
        "error":    10,  # POWER_LIGHT_FAULT_CLEAR
    }

    def __init__(self, plugin_config: dict, namespace: str, ros2: Any = None, *, publisher: Any = None):
        self._cfg = dict(plugin_config or {})
        self._namespace = namespace
        self._ros2 = ros2
        self._topic = str(self._cfg.get("topic", "/power/ctrl"))
        self._default_duration = float(self._cfg.get("default_duration_s", 5.0))

        self._node = None
        self._pub = publisher
        self._lock = threading.Lock()
        self._timer: threading.Timer | None = None
        self._timer_gen = 0
        self._active_action: str | None = None
        self._active: bool = True

    def get_tool(self) -> dict:
        return {
            "name": "light",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "Omni 电源板系统状态灯效（/power/ctrl）。"
                "duration 未填写默认持续 5 秒，-1 表示常亮。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": list(self._COMMANDS),
                        "description": "Semantic light effect",
                    },
                    "duration": {
                        "type": "number",
                        "default": self._default_duration,
                        "description": "Duration in seconds (default 5; -1 = stay on until changed)",
                    },
                },
                "required": ["action"],
                "x-resource": "led",
                "x-action-params": {
                    name: {"params": ["duration"], "description": f"Set Omni status light to {name}"}
                    for name in self._COMMANDS
                },
                "x-hooks": {
                    "on_kws_wakeup": {"action": "wakeup",   "params": {"duration": 3}},
                    "on_hearing":    {"action": "wakeup",   "params": {"duration": -1}},
                    "on_thinking":   {"action": "running",  "params": {"duration": -1}},
                    "on_speaking":   {"action": "speaking", "params": {"duration": -1}},
                    "on_idle":       {"action": "standby",  "params": {"duration": -1}},
                    "on_error":      {"action": "error",    "params": {"duration": 5}},
                },
            },
        }

    def start(self) -> None:
        self._active = True
        if self._pub is not None or self._ros2 is None:
            return
        try:
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
            from xhumanoid_msgs.msg import PowerCtrl

            qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._node = Node("omni_light_pub", context=self._ros2.ctx_robot)
            self._ros2.executor_robot.add_node(self._node)
            self._pub = self._node.create_publisher(PowerCtrl, self._topic, qos)
        except Exception as exc:
            print(f"[light] WARNING: failed to create publisher on {self._topic}: {exc}", flush=True)

    def _cancel_timer_locked(self) -> None:
        self._timer_gen += 1
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None

    def stop(self) -> None:
        with self._lock:
            self._active = False
            self._cancel_timer_locked()
            self._active_action = None
        if self._node is not None and self._ros2 is not None:
            try:
                self._ros2.executor_robot.remove_node(self._node)
            except Exception:
                pass
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
            self._pub = None

    def _emit_cmd(self, cmd_code: int) -> None:
        if self._pub is None:
            raise RuntimeError(f"light publisher not ready on {self._topic}")
        if callable(self._pub):
            self._pub(int(cmd_code))
            return
        from xhumanoid_msgs.msg import PowerCtrl
        msg = PowerCtrl()
        msg.power_light_cmd = int(cmd_code)
        self._pub.publish(msg)

    def _clear_active_locked(self) -> None:
        if self._active_action is None:
            return
        exit_cmd = self._EXIT_COMMANDS.get(self._active_action)
        if exit_cmd is not None:
            self._emit_cmd(exit_cmd)
        self._active_action = None

    def _on_timer(self, gen: int) -> None:
        with self._lock:
            if gen != self._timer_gen:
                return
            self._timer = None
            try:
                self._clear_active_locked()
            except Exception:
                pass

    def dispatch(self, action: str, args: dict) -> dict | None:
        if action == "start":
            self.start()
            return {"state": "ready"}
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        if action == "info":
            with self._lock:
                ready = self._active and self._pub is not None
                return {
                    "state": "ready" if ready else "idle",
                    "topic": self._topic,
                    "active_action": self._active_action,
                    "available": ready,
                }
        if action not in self._COMMANDS:
            return {"error": f"Unknown light action: {action!r}. Available: {', '.join(self._COMMANDS)}"}

        if self._pub is None and self._ros2 is not None:
            self.start()
        self._active = True

        raw_dur = args.get("duration", self._default_duration)
        try:
            duration = float(raw_dur) if raw_dur is not None else self._default_duration
        except (TypeError, ValueError):
            return {"error": f"Invalid duration: {raw_dur!r}"}
        if not math.isfinite(duration):
            return {"error": "duration must be finite"}

        cmd_code = self._COMMANDS[action]
        with self._lock:
            self._cancel_timer_locked()
            try:
                if self._active_action and self._active_action != action:
                    self._clear_active_locked()
                self._emit_cmd(cmd_code)
                self._active_action = None if action in ("standby", "clear") else action
            except Exception as exc:
                return {"error": str(exc)}

            if duration > 0 and action in self._EXIT_COMMANDS:
                gen = self._timer_gen
                self._timer = threading.Timer(duration, self._on_timer, args=(gen,))
                self._timer.daemon = True
                self._timer.start()

        return {"state": "ready", "action": action, "cmd": cmd_code, "duration": duration}
