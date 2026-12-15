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

    def __init__(self, nodes, ros2=None, subscription_factory=None, timer_factory=None):
        self.nodes = nodes
        self.ros2 = ros2
        # 可注入的订阅/定时器工厂：生产用真 ROS2 Node，单测注入替身绕开 rclpy。
        self._subscription_factory = subscription_factory or self._open_subscription
        self._timer_factory = timer_factory or self._open_timer
        self._lock = threading.RLock()
        self._descriptor_raw = spec.build_descriptor()
        self._descriptor = parse_descriptor(self._descriptor_raw)
        self._sink = None
        self._running = False
        self._paused = False
        self._dry_run = True
        self._topic = ""
        self._subscription = None
        self._timer = None
        self._node = None
        self._applied = 0
        self._refused = 0
        self._last = None
        # 流当前是否真的在驱底盘：只在 False→True 的那一次发事件，不是每帧都发。
        self._stream_live = False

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

    def _open_timer(self, period_seconds, callback):
        """看门狗自己的时钟：静默靠「没有新报文」判定，只能由定时器发现。"""
        return self.nodes.core.create_timer(period_seconds, callback)

    def _tick(self):
        with self._lock:
            if not (self._running and not self._paused) or self._sink is None:
                return
            sink = self._sink
        sink.tick()

    # ── 仲裁 ────────────────────────────────────────────────────────────────
    def _chassis_lock(self):
        """底盘仲裁锁，与 motion / navigation 共用一把。

        拿锁顺序固定 ``chassis_lock -> self._lock``：显式指令路径也是先抢底盘锁再
        调 ``pause_for_explicit_command``（里面取插件锁），顺序一致才不会绕成环。
        测试替身没有这把锁时退化成插件自己的锁（RLock，可重入）。
        """
        lock = getattr(self.nodes, "chassis_lock", None)
        return lock if lock is not None else self._lock

    def _motion_in_flight(self):
        """motion / navigation 卡是否正在占用底盘；返回占用者名字或 None。"""
        command = getattr(self.nodes, "_motion_command", None)
        if command is not None and command.get("owner") != "loco_servo":
            return "motion"
        navigation_active = getattr(self.nodes, "navigation_active", None)
        if callable(navigation_active) and navigation_active():
            return "navigation"
        return None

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
        if action == "info": return self._info(args)
        if action == "config": return self._config(args)
        return None

    def _info(self, args=None):
        with self._lock:
            topic = (args or {}).get("input_topic") or self._topic
            return {
                "state": "paused" if self._paused else "running" if self._running else "idle",
                "input": self._topic,
                # 画布用 info() 接输入话题，只给私有字段名 `input` 它认不出来。
                "topic_in": [{"topic": topic, "format": "control/velocity"}] if topic else [],
                "dry_run": self._dry_run,
                "applied": self._applied,
                "refused": self._refused,
                "watchdog_ms": spec.WATCHDOG_MS,
                "watchdog_timer": self._timer is not None,
                "arbitration": self._motion_in_flight(),
                "motion_state": self._motion_state_name(),
                "control_interface": self._descriptor_raw,
            }

    def _motion_state(self):
        summary = getattr(self.nodes, "motion_summary", None)
        if not callable(summary):
            return None
        try:
            return summary().get("state")
        except Exception:
            return None

    def _motion_state_name(self):
        return spec.motion_state_name(self._motion_state())

    def _live_gate_error(self):
        """实时控制前的硬件闸门；dry_run 不走这里（空跑不驱动底盘）。"""
        native = getattr(self.nodes, "native", None)
        enabled = bool(getattr(native, "enabled", True))
        return spec.live_gate_error(self._motion_state(), native_enabled=enabled)

    @staticmethod
    def _gate_message(code):
        return {
            "NATIVE_DISABLED": "basic_server 原生通道未启用（basic_server.enabled=false），无法下发底盘速度",
            "MOTION_STATE_UNKNOWN": "读不到 /MOTION_INFO 的运动状态，拒绝开启实时控制；请先确认机器人已站起",
            "MOTION_NOT_PERMITTED": "机器人当前不在允许运动的姿态（需要 stand 或 rl_control），请先 motion stand",
        }.get(code, code)

    def _config(self, args):
        with self._lock:
            new_dry_run, error = spec.resolve_dry_run(args, self._dry_run)
            if error:
                return {"ok": False, "code": error,
                        "message": {"CONFIRM_REQUIRED": "启用实时底盘控制需要 confirm=true",
                                    "INVALID_ARGUMENT": "dry_run 必须是布尔值"}.get(error, error)}
            if new_dry_run is True and self._dry_run is False and self._running:
                self._hold()
            if new_dry_run is False and self._dry_run is True:
                # 运行中从空跑切实时同样要过闸门：confirm 只是调用方的声明，不是机器人
                # 的姿态。这里拒绝时保持 dry_run，卡不会在持有人不知情时变成能动的。
                gate = self._live_gate_error()
                if gate:
                    return {"ok": False, "code": gate, "message": self._gate_message(gate),
                            "dry_run": self._dry_run}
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
        if dry_run is False:
            # confirm=true 只是调用方的自我声明。真要驱动底盘，先看机器人自己的状态：
            # 趴着、急停、原生通道没开时开 Cmd=21，等于让策略在不可运动的底盘上写速度。
            gate = self._live_gate_error()
            if gate:
                return {"state": "error", "code": gate, "message": self._gate_message(gate)}
        with self._chassis_lock():
            with self._lock:
                if self._running:
                    return {"state": "error", "message": "loco_servo 已在运行"}
                holder = self._motion_in_flight()
                if holder == "motion":
                    return {"state": "error", "message": "motion 正在控制底盘，请先停止"}
                if holder == "navigation":
                    return {"state": "error",
                            "message": "navigation 仍在占用底盘（导航租约未过期），请先 navigation cancel"}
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
                try:
                    # 没有定时器，静默看门狗永远不会触发——宁可拒绝启动，也不上线一个
                    # 「报文一停就继续走」的底盘速度卡。
                    self._timer = self._timer_factory(spec.WATCHDOG_MS / 2000.0, self._tick)
                except Exception as exc:
                    self._teardown_locked()
                    return {"state": "error", "message": f"创建看门狗定时器失败: {exc}"}
                self._dry_run = dry_run
                self._topic, self._running, self._paused = topic, True, False
        return {"state": "ready", "input": topic, "dry_run": dry_run,
                "control_interface": self._descriptor_raw}

    def _teardown_locked(self):
        """拆掉订阅与定时器（调用方持有 self._lock）。"""
        node, self._node = self._node, None
        timer, self._timer = self._timer, None
        self._subscription = None
        self._sink = None
        self._topic = ""
        core = getattr(self.nodes, "core", None)
        if timer is not None and core is not None:
            try:
                core.destroy_timer(timer)
            except Exception:
                pass
        if node is not None and self.ros2 is not None:
            try:
                self.ros2.executor_core.remove_node(node)
                node.destroy_node()
            except Exception:
                pass

    def _stop(self):
        with self._lock:
            if self._running:
                self._hold()
            self._running = self._paused = False
            self._teardown_locked()
        return {"state": "idle"}

    def _halt(self, paused):
        if paused:
            with self._lock:
                if not self._running:
                    return {"state": "idle"}
                self._paused = True
                self._hold()
            return {"state": "paused", "input": self._topic}
        # 恢复也必须过仲裁：暂停期间 motion / navigation 可能已经把底盘拿走了，
        # 这时候把 _paused 放下，下一帧就会用 servo 流顶掉人家正在执行的指令。
        with self._chassis_lock():
            with self._lock:
                if not self._running:
                    return {"state": "idle"}
                holder = self._motion_in_flight()
                if holder == "motion":
                    return {"state": "error", "code": "CHASSIS_BUSY",
                            "message": "motion 正在控制底盘，无法恢复 loco_servo；请先 motion stopmotion"}
                if holder == "navigation":
                    return {"state": "error", "code": "CHASSIS_BUSY",
                            "message": "navigation 仍在占用底盘（导航租约未过期），无法恢复 loco_servo；请先 navigation cancel"}
                self._paused = False
        return {"state": "running", "input": self._topic}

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
        """把通过检查的六维值交给原生 Cmd=21 流（不是裸帧，见 open_servo_stream）。"""
        if self._dry_run:
            return
        # 姿态闸门必须每帧都过一遍，不能只在 start 时过：start 时站着不代表现在还站着。
        # 机器人中途 lie / 急停 / 原生通道被关掉时，策略仍在按 20 Hz 发新指令，
        # 这里若不拦，已经在跑的流会继续给不可运动的底盘写速度。
        gate = self._live_gate_error()
        if gate:
            self._refused += 1
            self._hold()
            self._publish_event("loco_servo_gate_refused", code=gate, input=self._topic)
            return
        payload = spec.native_axis_payload(values)
        try:
            self.nodes.open_servo_stream(spec.NATIVE_AXIS_COMMAND, payload)
        except Exception:
            self._refused += 1
            self._hold()
            return
        if not self._stream_live:
            # 暂停/看门狗停流之后的第一帧要报一声：底盘重新开始动了，这是状态转移，
            # 不是每条指令都值得报的噪声。
            self._stream_live = True
            self._publish_event("loco_servo_motion_resumed",
                                input=self._topic, dry_run=self._dry_run)

    def _publish_event(self, event, **data):
        publish = getattr(self.nodes, "publish_motion_event", None)
        if not callable(publish):
            return
        try:
            publish(event, **data)
        except Exception:
            pass

    def _hold(self, *_args):
        """静默/暂停/中止：停掉 servo 流，由 20 Hz 流发三帧 Cmd=21 零帧落底。"""
        self._stream_live = False
        if self._dry_run:
            return
        try:
            self.nodes.close_servo_stream(reason="loco_servo_silence")
        except Exception:
            pass
