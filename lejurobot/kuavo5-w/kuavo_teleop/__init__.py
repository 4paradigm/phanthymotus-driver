"""Independent Kuavo teleop card: input and kinematic preview milestone."""
from __future__ import annotations

import logging
import threading

from common.teleop_contract import COMMAND_FORMAT, FEEDBACK_FORMAT, STATE_TOPIC
from .session import PreviewSession, validate_topic


class KuavoTeleopPlugin:
    PREFIX = "teleop_control"

    def __init__(self, plugin_cfg, namespace, ros2, *, session=None, bus_factory=None):
        if plugin_cfg.get("mode", "preview") != "preview":
            raise ValueError("teleop_live_not_implemented_use_preview")
        self.session = session or PreviewSession()
        self.ros2 = ros2
        self._bus_factory = bus_factory
        self._bus = None
        self._lock = threading.RLock()
        self._generation = 0

    def get_tool(self):
        return {"name": self.PREFIX, "type": "actuator", "multiInstance": False,
                "description": "乐聚Kuavo 5-W双臂与头部遥操预览。连接PICO teleop_device；启动后松开双握把，长按X+A一秒建立模型基准，松键后双握预览，松握暂停，长按Y+B清除基准。本版只计算模型，不驱动机器人；模型姿态不是实测反馈。",
                "inputSchema": {"type": "object", "required": ["action"],
                                "properties": {"action": {"type": "string", "enum": ["info", "start", "stop"]},
                                               "input_topic": {"type": "string"}},
                                "x-resource": ["arm_l", "arm_r", "head"],
                                "x-hooks": {"on_interrupt_motion": {"action": "stop"},
                                            "on_interrupt_all": {"action": "stop"}},
                                "x-action-params": {"info": {"params": []},
                                                    "start": {"params": ["input_topic"]}, "stop": {"params": []}}},
                "topic_in": [{"port_id": "command", "format": COMMAND_FORMAT}],
                "topic_out": [{"port_id": "state", "topic": STATE_TOPIC, "format": FEEDBACK_FORMAT}]}

    def start(self):
        """Bundle lazy-start is inert; Canvas must supply a connected input."""

    def stop(self):
        with self._lock:
            self._generation += 1
            self.session.stop()
            bus = self._bus
        if bus is not None:
            bus.close()
            with self._lock:
                if self._bus is bus:
                    self._bus = None

    def _cancel_start(self, bus):
        with self._lock:
            if self._bus is bus:
                self._generation += 1
                self.session.stop()
        try:
            bus.close()
        finally:
            with self._lock:
                if self._bus is bus:
                    self._bus = None

    def dispatch(self, action, args):
        try:
            if action == "info":
                result = self.session.info()
                with self._lock:
                    bus = self._bus
                result["transport"] = bus.status() if bus is not None else {"state": "stopped"}
                return result
            if action == "stop":
                self.stop()
                return self.dispatch("info", {})
            if action != "start":
                return None
            topic = validate_topic(args.get("input_topic"))
            instance_id = args.get("instance_id", "teleop_control")
            with self._lock:
                if self._bus is not None:
                    if self.session.running and (topic, instance_id) == (self.session.input_topic, self.session.instance_id):
                        return self.dispatch("info", {})
                    raise ValueError("stop_before_rebinding_teleop")
                if self.ros2 is None and self._bus_factory is None:
                    raise ValueError("ros2_required_for_device_input_use_offline_demo")
                if self._bus_factory is None:
                    from .transport import PreviewBus
                    factory = PreviewBus
                else:
                    factory = self._bus_factory
                run_id = self.session.start(topic, instance_id)
                self._generation += 1
                generation = self._generation
                try:
                    bus = factory(self.ros2, self.session, run_id)
                except Exception:
                    self.session.stop()
                    raise
                self._bus = bus
            # Do not hold the lifecycle lock while waiting for ROS startup: stop
            # can cancel this generation and the session fences late callbacks.
            try:
                bus.start()
            except Exception:
                self._cancel_start(bus)
                raise
            with self._lock:
                if generation != self._generation:
                    raise ValueError("teleop_start_cancelled")
            return self.dispatch("info", {})
        except (ValueError, RuntimeError) as exc:
            return {"state": "error", "error": str(exc), "mode": "preview", "actuation_enabled": False}
        except Exception as exc:
            # A transport or ROS entity failure must surface as a card error with a
            # reason, not as an opaque 500 from the MCP server.
            logging.getLogger(__name__).exception("teleop_control dispatch failed")
            return {"state": "error", "error": f"{type(exc).__name__}: {exc}",
                    "mode": "preview", "actuation_enabled": False}
