#!/usr/bin/env python3
"""山猫 M20 流速度控制插件。

把 motus.control/1 twist 指令流映射到原生 Cmd=21 归一化轴；复用共享
ControlSink 做契约/时效/仲裁/加速度/硬限位检查，dry_run 默认开启。
硬件相关的事（订阅 ROS2、下发 UDP）留在这里，纯函数在 loco_servo_spec.py。
"""

from __future__ import annotations

import json
import threading

from common.control import ControlSink, parse_descriptor

import loco_servo_spec as spec


class M20LocoServoPlugin:
    PREFIX = "loco_servo"

    def __init__(self, nodes, ros2=None, subscription_factory=None):
        self.nodes = nodes
        self.ros2 = ros2
        # 可注入的订阅工厂：生产用真 ROS2 Node，单测注入替身绕开 rclpy。
        self._subscription_factory = subscription_factory or self._open_subscription
        self._lock = threading.RLock()
        self._descriptor_raw = spec.build_descriptor()
        self._descriptor = parse_descriptor(self._descriptor_raw)
        self._sink = None
        self._running = False
        self._paused = False
        self._dry_run = True
        self._topic = ""
        self._subscription = None
        self._node = None
        self._applied = 0
        self._refused = 0
        self._last = None

    def get_tool(self):
        return {
            "name": self.PREFIX,
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "山猫 M20 连续底盘速度输入：订阅 motus.control/1 twist（6 维，"
                "前 20 Hz）驱动归一化轴 Cmd=21；普通走动请用 motion 卡。"
                "dry_run 默认开启，切实时需 confirm=true；静默 0.5 秒自动停。"
            ),
            "inputSchema": spec.input_schema(),
            "topic_in": [{"format": "control/velocity",
                          "desc": "motus.control/1 twist，6 维 [vx,vy,vz,wx,wy,wz]"}],
        }

    def start(self):
        # 生命周期标记：actuator 的 start 由 dispatch("start", args) 承担的
        # 是"带 input_topic 的显式启动"，无参 start 只返回 ready。
        return {"state": "ready"}

    def stop(self):
        return self.dispatch("stop", {})

    def _open_subscription(self, topic, callback):
        from rclpy.node import Node
        from std_msgs.msg import String
        node = Node(f"m20_loco_servo_{abs(hash(topic)) % 100000}")
        subscription = node.create_subscription(String, topic, callback, 1)
        self.ros2.executor_core.add_node(node)
        return node, subscription

    # ── 仲裁 ────────────────────────────────────────────────────────────────
    def _motion_in_flight(self) -> bool:
        """motion / navigation 卡是否正在占用底盘。"""
        command = getattr(self.nodes, "_motion_command", None)
        return command is not None

    def pause_for_explicit_command(self, reason: str = "") -> bool:
        """给 motion/navigation 卡调用：显式指令优先，先停流再执行。"""
        with self._lock:
            if not self._running or self._paused:
                return False
            self._paused = True
            self._hold()
            return True

    # ── dispatch ────────────────────────────────────────────────────────────
    def dispatch(self, action, args):
        if action == "start": return self._start(args)
        if action == "stop": return self._stop()
        if action == "pause": return self._halt(True)
        if action == "resume": return self._halt(False)
        if action == "info": return self._info()
        if action == "config": return self._config(args)
        return None

    def _info(self):
        with self._lock:
            return {
                "state": "paused" if self._paused else "running" if self._running else "idle",
                "input": self._topic,
                "dry_run": self._dry_run,
                "applied": self._applied,
                "refused": self._refused,
                "control_interface": self._descriptor_raw,
            }

    def _config(self, args):
        with self._lock:
            new_dry_run, error = spec.resolve_dry_run(args, self._dry_run)
            if error:
                return {"ok": False, "code": error,
                        "message": {"CONFIRM_REQUIRED": "启用实时底盘控制需要 confirm=true",
                                    "INVALID_ARGUMENT": "dry_run 必须是布尔值"}.get(error, error)}
            if new_dry_run is True and self._dry_run is False and self._running:
                self._hold()
            self._dry_run = new_dry_run
            return {"ok": True, "dry_run": self._dry_run}

    def _start(self, args):
        try:
            topic = spec.validate_input_topic(args.get("input_topic"))
        except ValueError as exc:
            return {"state": "error", "code": "INVALID_ARGUMENT", "message": str(exc)}
        dry_run, error = spec.resolve_dry_run(args, self._dry_run)
        if error:
            return {"state": "error", "code": error,
                    "message": "启用实时底盘控制需要 confirm=true" if error == "CONFIRM_REQUIRED"
                               else "dry_run 必须是布尔值"}
        with self._lock:
            if self._running:
                return {"state": "error", "message": "loco_servo 已在运行"}
            if self._motion_in_flight():
                return {"state": "error", "message": "motion/navigation 正在控制底盘，请先停止"}
            if self.nodes.core is None:
                return {"state": "error", "message": "没有 core ROS2 节点，无法订阅 control/velocity"}
            self._sink = ControlSink(
                self._descriptor,
                self._apply,
                on_watchdog=self._hold,
                on_abort=self._hold,
                escalate_after=2,
            )
            try:
                node, subscription = self._subscription_factory(topic, self._on_message)
                self._node, self._subscription = node, subscription
            except Exception as exc:
                self._sink = None
                return {"state": "error", "message": f"订阅 control/velocity 失败: {exc}"}
            self._dry_run = dry_run
            self._topic, self._running, self._paused = topic, True, False
        return {"state": "ready", "input": topic, "dry_run": dry_run,
                "control_interface": self._descriptor_raw}

    def _stop(self):
        with self._lock:
            if self._running:
                self._hold()
            self._running = self._paused = False
            node, self._node = self._node, None
            self._subscription = None
            self._sink = None
            self._topic = ""
        if node is not None and self.ros2 is not None:
            try:
                self.ros2.executor_core.remove_node(node)
                node.destroy_node()
            except Exception:
                pass
        return {"state": "idle"}

    def _halt(self, paused):
        with self._lock:
            if not self._running:
                return {"state": "idle"}
            self._paused = bool(paused)
            if paused:
                self._hold()
        return {"state": "paused" if paused else "running", "input": self._topic}

    # ── 指令流 ──────────────────────────────────────────────────────────────
    def _on_message(self, message):
        with self._lock:
            if not (self._running and not self._paused and self._sink):
                return
            try:
                payload = json.loads(message.data)
                self._last = self._sink.submit(payload)
                if self._last.applied:
                    self._applied += 1
                else:
                    self._refused += 1
            except (ValueError, TypeError):
                self._refused += 1
            self._sink.tick()

    def _apply(self, values, _gripper=None):
        """Hive：把通过检查的六维值映射为原生 Cmd=21 并下发。"""
        if self._dry_run:
            return
        payload = spec.native_axis_payload(values)
        try:
            result = self.nodes.native.send_velocity(spec.NATIVE_AXIS_COMMAND, payload)
            if isinstance(result, dict) and result.get("ErrorCode", 0) not in (0, "0"):
                raise RuntimeError(f"native axis command rejected: {result.get('ErrorCode')}")
        except Exception:
            self._refused += 1
            self._hold()

    def _hold(self, *_args):
        """静默/暂停：重复发零帧，交给现有流控保证看门狗内落底。"""
        if self._dry_run:
            return
        try:
            self.nodes.stop_velocity(reason="loco_servo_silence")
        except Exception:
            pass
