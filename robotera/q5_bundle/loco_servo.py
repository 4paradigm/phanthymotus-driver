"""Q5 differential base servo. One Navi subscription, one shared base publisher."""
from __future__ import annotations

import copy
import json
import math
import os
import re
import threading
import time

from common.control import ControlSink, Verdict, parse_descriptor
from base_drive import TOPIC as OUTPUT
from control_contract import DEFAULT_SERVO_SOURCE
import servo_guard as guard
from servo_input import Input

CARD = "loco_servo"
ZERO = (0.,) * 6
RATE_HZ = 10  # Q5 publisher and Navi must agree.
DEFAULT_TOPIC = "/actucore/navi/cmd"
SOURCE_ERROR = "部署配置 expected_source 须为单一底盘来源，不能使用头部输出"


def _topic(args):
    topics = args.get("input_topics", [])
    if not isinstance(topics, list) or ("input_topics" in args and len(topics) != 1):
        raise ValueError("只接一路 control/velocity")
    name = args.get("input_topic", topics[0] if topics else "")
    if (topics and name != topics[0]) or not isinstance(name, str) or not re.fullmatch(
            r"(/[A-Za-z_][A-Za-z0-9_]*)+", name):
        raise ValueError("须接一路有效且唯一的绝对 ROS 话题")
    if "head_cmd" in name.lower().split("/"):
        raise ValueError("底盘不能连接头部话题 head_cmd")
    return name


def _declaration_error(msg, descriptor):
    # Navi may emit a head twist on its primary source. A legal yaw value
    # alone cannot distinguish that stream from a chassis turn. Old senders
    # can omit the optional declarations, but every supplied one must agree.
    expected = {"format": "control/velocity", "resource": "base", "source": msg["source"],
                "frame": descriptor.frame, "frame_id": descriptor.frame, "mode": descriptor.mode}

    def check(block):
        if not isinstance(block, dict):
            return "底盘速度声明须为对象"
        for key, value in expected.items():
            if key in block and block[key] != value:
                return f"底盘速度 {key} 不符"
        if "x-resource" in block and block["x-resource"] not in ("base", ["base"]):
            return "底盘速度 x-resource 不符"
        header = block.get("header", {})
        if not isinstance(header, dict) or header.get("frame_id", descriptor.frame) != descriptor.frame:
            return "底盘速度 header.frame_id 不符"
        if "gripper" in block:
            return "底盘不接受 gripper"
        if "units" in block:
            units = block["units"]
            if not isinstance(units, dict) or not units or not units.items() <= descriptor.units.items():
                return "底盘速度 units 不符"
        return ""

    echo = msg.get("control_interface", {})
    if not isinstance(echo, dict):
        return "速度帧 control_interface 须为接口描述对象或省略，协议名请填在 schema"
    for block in (msg, echo):
        error = check(block)
        if error:
            return error
        if ("joint_names" in block and block["joint_names"] != list(descriptor.joint_names)
                or "unit" in block):
            return "底盘速度轴顺序或单位不符"
        if "groups" not in block:
            continue
        groups = block["groups"]
        if not isinstance(groups, list) or not 0 < len(groups) <= descriptor.dof:
            return "底盘速度 groups 无效"
        for group in groups:
            error = check(group)
            if error:
                return error
            if "unit" in group or "offset" in group or "count" in group:
                offset, count = group.get("offset"), group.get("count")
                if (type(offset) is not int or type(count) is not int or offset < 0
                        or count <= 0 or offset + count > descriptor.dof):
                    return "底盘速度分组范围无效"
                if "unit" in group and not any(
                        g.offset <= offset and offset + count <= g.offset + g.count
                        and group["unit"] == g.unit for g in descriptor.groups):
                    return "底盘速度分组 unit 与轴不符"
    if (echo.get("control_interface", msg["schema"]) != msg["schema"]
            or echo.get("schema", msg["schema"]) != msg["schema"]
            or echo.get("dof", descriptor.dof) != descriptor.dof):
        return "底盘控制接口声明不符"
    return ""


def _error(reason):
    return {"ok": False, "state": "error", "message": reason}


def _ms():
    return time.monotonic_ns() // 1_000_000


def _wall():
    return time.time_ns() // 1_000_000


class Plugin:
    OPTIONAL_SIBLINGS = ("base_drive", "odom", "teleop_state")

    def __init__(self, config, namespace, executor, client):
        self.client = client
        source = config.get("expected_source", DEFAULT_SERVO_SOURCE)
        self.expected_source = (source if isinstance(source, str)
                                and re.fullmatch(r"[A-Za-z][A-Za-z0-9_-]*", source)
                                and source.lower().rsplit("_", 1)[-1] != "head" else None)
        self.allow_live = config.get("allow_live") is True and config.get("enabled") is True
        self.calibration = config.get("calibration", {})
        self._tool_lock = threading.Lock()
        self._set_modes(True, False)
        self.config_error = ""
        self.state = "idle"
        self.topic = ""
        self.receiver = self.sink = None
        self._opening = None
        self.moving = False
        self.motion_deadline_ms = None
        self.fault = ""
        self.reason = ""
        self.braked_ms = None
        self.stop_pending = False
        self.feedback = {}
        self.last = None
        self.written = self.simulated = self.refused = self.dropped = 0
        self.bind(None, None, None)

    def bind(self, base, odom, teleop):
        self.base, self.odom, self.teleop = base, odom, teleop
        self.lock = base.motion_lock if base else threading.RLock()
        self.vx, self.wz = .50, math.radians(45)
        blockers = []
        if self.expected_source is None:
            blockers.append(SOURCE_ERROR)
        if not self.allow_live:
            blockers.append("部署配置仅允许空跑")
        if base:
            vx, wz, frame, rate = base.servo_limits()
            if not all(guard.finite(x) and x > 0 for x in (vx, wz)) or frame or rate != RATE_HZ:
                blockers.append("base_drive 必须有有效限速、空 frame_id 和 10 Hz")
            else:
                self.vx, self.wz = min(self.vx, vx), min(self.wz, wz)
        if not (base and odom and teleop):
            blockers.append("实发需要 base_drive、odom 和 teleop_state")
        if os.environ.get("ROS_DOMAIN_ID") != "211":
            blockers.append("底盘反馈和发布须同在 Q5 域 211")
        if getattr(self.client, "robot_status_has_info", None) is False:
            blockers.append("当前 rclpy 未提供 /xbot_state 的 DDS 源时间，仅允许空跑")
        self.calibration_error = guard.calibration_problem(self.calibration, self.vx, self.wz)
        self.watchdog_ms = (guard.WATCHDOG_CAP_MS if self.calibration_error
                            else self.calibration["watchdog_ms"])
        self.max_obs_age_ms = (guard.AGE_CAP_MS if self.calibration_error
                               else self.calibration["max_obs_age_ms"])
        if self.calibration_error:
            blockers.append(self.calibration_error)
        self.blocker = "。".join(blockers)

    def interface(self):
        c = self.calibration
        # With no verified steps, use a one-second software ramp only for
        # offline dry runs. No measured dead band is implied.
        dv, dw = ((self.vx / RATE_HZ, self.wz / RATE_HZ) if self.calibration_error
                  else (c["step_vx_mps"], c["step_wz_radps"]))
        # Pinned limits disable an axis in both ControlSink and Navi.
        # The shared descriptor requires strictly positive step sizes even
        # for pinned axes (as for vy, vz, wx and wy).
        upper = [0. if self.rotate else self.vx, 0., 0., 0., 0., self.wz]
        interface = {
            "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
            "frame": "base_link", "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
            "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
            "limits": {"lower": [-x for x in upper], "upper": upper,
                       "max_delta_per_step": [dv, dv, dv, dw, dw, dw], "zero_immediate": True},
            "groups": [
                {"name": "base_linear", "offset": 0, "count": 3, "resource": "base", "unit": "m/s"},
                {"name": "base_angular", "offset": 3, "count": 3, "resource": "base", "unit": "rad/s"},
            ],
            "rate": {"max_hz": RATE_HZ, "expected_hz": RATE_HZ, "watchdog_ms": self.watchdog_ms,
                     "max_obs_age_ms": self.max_obs_age_ms, "max_command_ttl_ms": self.watchdog_ms},
            "force_torque": None, "dry_run": self.dry, "rotate_only": self.rotate,
        }
        if not self.calibration_error:
            interface["footprint"] = {"shape": "box", "source": "estimate",
                                      "half_width": c["half_width_m"], "half_length": c["half_length_m"],
                                      "turn_radius_m": math.hypot(c["half_width_m"], c["half_length_m"])}
        return interface

    def _set_modes(self, dry, rotate=None):
        # Binding finishes before registration. These are the only two
        # advertised settings that can change afterwards.
        with self._tool_lock:
            self.dry = dry
            if rotate is not None:
                self.rotate = rotate

    def get_tool(self):
        # Bundle discovery and dispatch must not wait for motion I/O. This
        # lock covers only local values, never DDS or the base motion lock.
        with self._tool_lock:
            return {
                "name": CARD, "type": "actuator", "multiInstance": False,
                "description": "Q5 底盘速度伺服，接一路 Navi。只支持前后 m/s 和偏航 rad/s，默认空跑。",
                "topic_in": [{"format": "control/velocity",
                              "desc": f"Navi 差速底盘速度，默认输出 {DEFAULT_TOPIC}，请按画布实际接线"}],
                "control_interface": self.interface(),
                "inputSchema": {"type": "object", "required": ["action"],
                    "properties": {"action": {"type": "string",
                                              "enum": ["start", "pause", "resume", "stop", "info", "config"]},
                                   "input_topic": {"type": "string"},
                                   "input_topics": {"type": "array", "items": {"type": "string"},
                                                    "minItems": 1, "maxItems": 1},
                                   "dry_run": {"type": "boolean"}, "rotate_only": {"type": "boolean"}},
                    # This limits model tools only. Raw MCP access still needs
                    # deployment authorization, calibration and live interlocks.
                    "x-action-params": {"pause": {"params": [], "description": "暂停并请求底盘停车"},
                                        "info": {"params": [], "description": "查看伺服及反馈状态"}},
                    "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                                "on_interrupt_all": {"action": "pause"}},
                    "x-resource": "base", "x-is-dangerous": True},
                "configSchema": {"type": "object", "additionalProperties": False, "properties": {
                    "dry_run": {"type": "boolean", "default": self.dry,
                                "description": "空跑。关闭需先停止并完成部署标定和授权"},
                    "rotate_only": {"type": "boolean", "default": self.rotate,
                                    "description": "仅转向，禁止前后速度。停止后修改"}}},
            }

    def start(self):
        # Bundle boot advertises the card. Only the wired start opens DDS.
        return {"state": "ready"}

    def request_pause(self):
        """Bound base owner API for manual interruption."""
        with self.base.interrupt_motion() if self.base else self.lock:
            return self._close(False)

    def stop(self):
        """Shared shutdown path for the bundle, the base and explicit stop."""
        with self.base.interrupt_motion() if self.base else self.lock:
            return self._close(True)

    def dispatch(self, action, args):
        # Core can attach transport metadata. It grants no control permissions.
        if "_trace_id" in args:
            args = {key: value for key, value in args.items() if key != "_trace_id"}
        if action in ("start", "resume"):
            return self._start_input(action, args)
        if action == "pause":
            return self.request_pause()
        if action == "stop":
            return self.stop()
        with self.lock:
            if action == "info":
                # Core checks the actual binding here, not the tool's default.
                return {"state": self.state, "input": self.topic, "control_interface": self.interface(),
                        "expected_source": self.expected_source,
                        "topic_in": ([{"topic": self.topic, "format": "control/velocity"}]
                                     if self.topic else []),
                        "reason": self.reason, "live_blocker": self.blocker, "fault": self.fault,
                        "config_error": self.config_error,
                        "calibration_error": self.calibration_error, "dry_run": self.dry,
                        "last": copy.deepcopy(self.last), "last_feedback": copy.deepcopy(self.feedback),
                        "simulated": self.simulated, "refused": self.refused, "dropped": self.dropped,
                        "published": self.written,
                        "stats": self.sink.stats() if self.sink else {},
                        "awaiting_stop_feedback": self.braked_ms is not None,
                        "stop_pending": self.stop_pending}
            if self.fault:
                return _error(self.fault)
            if action == "config":
                if self._opening is not None:
                    return _error("请先停止正在建立的伺服订阅")
                config = args.get("config", args)
                if (("config" in args and len(args) != 1) or not isinstance(config, dict)
                        or set(config) - {"dry_run", "rotate_only"}
                        or any(type(value) is not bool for value in config.values())):
                    return self._invalid_config("只允许设置布尔值 dry_run 和 rotate_only")
                dry, rotate = config.get("dry_run", self.dry), config.get("rotate_only", self.rotate)
                if not dry and self.blocker:
                    return self._invalid_config(self.blocker)
                if (self.dry, self.rotate) != (dry, rotate) and self.state != "idle":
                    if not dry or rotate != self.rotate:
                        return _error("请先停止伺服再修改配置")
                    result = self._close(True)
                    if result.get("state") != "idle":
                        return result
                self._set_modes(dry, rotate)
                self.config_error = ""
                return {"ok": True, "state": self.state, "dry_run": dry, "rotate_only": rotate,
                        "control_interface": self.interface()}
            return _error("未知的伺服动作")

    def _invalid_config(self, reason):
        # Core can still send start after receiving an ordinary ok=false.
        # Never reuse earlier live settings after a rejected config.
        if self.state == "idle":
            self.config_error = reason
            self._set_modes(True)
        return _error(reason)

    def _check(self):
        if self.blocker:
            return self.blocker
        if not self.base.servo_available():
            return "底盘发布进程不可用"
        if not self.client.servo_controller(OUTPUT, self.calibration["controller_node"]):
            return "底盘控制器订阅未确认或发布者冲突"
        now = _wall()
        problem, self.feedback = guard.check(
            self.client, self.odom, self.teleop, self.calibration, self.vx, self.wz, self.moving, now)
        if not problem and self.braked_ms is not None:
            if self.feedback["age_ms"] >= now - self.braked_ms:
                return "尚无停车后的停稳反馈"
            self.braked_ms = None
        return problem

    def _start_input(self, action, args):
        with self.lock:
            if self.expected_source is None:
                return _error(SOURCE_ERROR)
            if self.fault or self._opening is not None:
                return _error(self.fault or "已有伺服订阅正在建立")
            if self.stop_pending:
                return _error("停止尚未完成，请先 stop 确认停稳")
            if action == "start":
                if self.config_error:
                    return _error(self.config_error)
                try:
                    if set(args) - {"input_topics", "input_topic", "instance_id"}:
                        raise ValueError("start 只接受话题接线，参数请在停止后通过 config 设置")
                    topic = _topic(args)
                except ValueError as exc:
                    if self.state == "idle":
                        self._set_modes(True)
                    return _error(str(exc))
                if self.state != "idle":
                    if topic != self.topic:
                        return _error("先停止当前话题")
                    if self.state == "paused":
                        return _error("伺服已暂停，请明确恢复或停止")
                    return self._started()
            else:
                if self.state != "paused":
                    return _error("只有暂停状态可恢复")
                if set(args) - {"instance_id"}:
                    return _error("resume 不接受修改接线或配置")
                topic = self.topic
            if self.base and self.base.busy():
                if action == "start":
                    self._set_modes(True)
                return _error("base_drive 正在执行，请先显式取消并确认停稳")
            if not self.dry:
                if self.blocker:
                    return _error(self.blocker)
                if self.braked_ms is not None and (action != "resume" or self.base.servo_owner is not self):
                    return _error("请先 stop 确认停稳")
            token = self._opening = object()

        # Handshake and failed-start cleanup may block. Keep the base lock
        # free and recheck cancellation and ownership after the handshake.
        channel = None
        try:
            channel = Input(topic)
            with self.lock:
                if self._opening is not token:
                    return _error("伺服启动已取消")
                result = self._open(topic, channel)
                if result["state"] == "ready":
                    channel = None  # the reader now owns cleanup
                    if action == "resume":
                        result["state"] = self.state
                return result
        except Exception as exc:
            return _error(f"无法建立伺服订阅，{exc}")
        finally:
            with self.lock:
                if self._opening is token:
                    self._opening = None
                    if self.state == "idle":
                        self._set_modes(True)
            if channel is not None:
                channel.close()

    def _open(self, topic, channel):
        if self.base and self.base.busy():
            return _error("base_drive 正在执行，请先显式取消并确认停稳")
        if not self.dry:
            # A pause during motion retains ownership while awaiting a
            # post-brake sample. Recheck *all* gates after the handshake
            # before reusing it. Never release and reacquire in between.
            retained = self.state == "paused" and self.base.servo_owner is self
            if self.braked_ms is not None and not retained:
                return _error("停车后底盘控制权已变化，请先 stop 确认停稳")
            problem = self._check()
            if problem:
                return _error(problem)
            if not retained and not self.base.claim_servo(self):
                return _error("无法取得底盘控制权")
        try:
            if self.state == "paused" and self.sink is not None:
                # A pause retires the receiver, not the source's sequence.
                self.sink.rearm(min_stamp_ms=_wall() + 1)
            else:
                self.last_accepted = None
                self.sink = ControlSink(parse_descriptor(self.interface()), lambda *_: None,
                                        clock=_ms, wall_clock=_wall, min_stamp_ms=_wall() + 1,
                                        hold_on_command_expiry=True, max_ttl_ms=self.watchdog_ms,
                                        require_observation=True, require_live_lease=True,
                                        reject_raw_bounds=True, future_tolerance_ms=0)
            self.period_ms = 1000 / self.sink.descriptor.max_hz
            self.sink.rebase(ZERO)
            self.last_step = None
            self.last_velocity = (0., 0.)
            self.receiver = channel
            self.state, self.topic, self.reason = "running", topic, ""
            threading.Thread(target=self._read, args=(channel,), name="q5_navi", daemon=True).start()
        except Exception:
            if self.base and self.base.servo_owner is self:
                self.base.release_servo(self)
            self.state, self.receiver = "idle", None
            raise
        return self._started()

    def _started(self):
        # Actuator startup acknowledges readiness. info.state continues to
        # report the actual receiver lifecycle (idle, running or paused).
        return {"state": "ready", "stream_state": self.state, "input": self.topic, "dry_run": self.dry,
                "control_interface": self.interface()}

    def _read(self, channel):
        try:
            while True:
                raw = channel.read()
                with self.lock:
                    if channel is not self.receiver:
                        return
                    self._tick()
                    if raw is not None and channel is self.receiver:
                        self._accept(json.loads(raw))
                    if channel is not self.receiver:
                        return
        except Exception as exc:
            with self.lock:
                if channel is self.receiver:
                    self._reject(f"接收异常，{exc}", pause=True)
        finally:
            # The detached reader exits on its next packet/20 ms timeout.
            # Only this thread waits for its child, always outside motion_lock.
            channel.close()

    def _brake(self):
        if self.sink:
            self.sink.rebase(ZERO)
        self.last_step = None
        self.last_velocity = (0., 0.)
        if not self.moving:
            return
        try:
            sent = self.base.write_servo(self, 0., 0., None)
        except Exception:
            sent = False
        if sent:
            self.braked_ms = _wall()
            self.written += 1
            self.moving = False
            self.motion_deadline_ms = None
            self.last["stop_write"] = "published"
        else:
            self.fault = "停车写入未确认，底盘已锁止，须现场检查"
            self.last.update(stop_write="failed", verdict="stop_failed")

    def _close(self, stop, *, brake=True):
        # A failed stop may still be awaiting the same brake feedback as
        # pause. It must finish as a stop and revoke the live session.
        self.stop_pending = self.stop_pending or stop
        if self._opening is not None and self.state == "idle":
            self._set_modes(True)
        self._opening = self.receiver = None
        if brake:
            self._brake()
        if self.state != "idle":
            self.state = "paused"
        if self.fault:
            return _error(self.fault)
        if self.base and self.base.servo_owner is self:
            if self.braked_ms is not None:
                try:
                    problem = self._check()
                except Exception as exc:
                    problem = str(exc)
                if problem:
                    return _error(f"已请求零速，尚未确认释放底盘，{problem}")
            self.base.release_servo(self)
        if self.stop_pending:
            self.state, self.topic = "idle", ""
            self._set_modes(True)
            self.stop_pending = False
            self.config_error = ""
            self.sink = None
        return {"ok": True, "state": self.state}

    def _reject(self, reason, pause=False):
        self.refused += 1
        self.reason = reason
        if self.last and self.last["verdict"] == "pending":
            self.last["verdict"] = "rejected"
        if pause or self.moving:
            self._close(False)
        else:
            self._brake()

    def _drop(self, reason):
        self.refused += 1
        self.dropped += 1
        self.reason = reason
        self.last["verdict"] = "dropped"

    def _tick(self):
        if not self.moving and self.last_step is None:
            # No output is pending after a confirmed zero or a pause. A
            # rearmed sink keeps its old counters until a new frame arrives.
            return
        if self.sink.tick() is not None:
            self._reject("输入断流或超过有效期")
        elif self.moving:
            if self.base.interrupt_pending():
                return self._brake()
            problem = self._check()
            if problem:
                self._reject(problem)

    def _interrupted(self):
        if not self.base.interrupt_pending():
            return False
        # Keep ownership for the waiting stop/pause handler. This thread
        # can brake a previous frame now, without a second concurrent writer.
        self._drop("底盘收到取消或停止请求，本帧未下发")
        self._brake()
        return True

    def _accept(self, msg):
        if self.state != "running" or self.fault:
            return
        self.last = {"seq": None, "verdict": "pending"}
        # submit() replaces the sink deadline. The previous output must still
        # be live both now and after the (potentially delayed) feedback checks.
        previous = self.motion_deadline_ms
        if previous is not None and _ms() >= previous:
            return self._reject("上一帧已过期，先停车", pause=True)
        if not isinstance(msg, dict) or not self.expected_source or msg.get("source") != self.expected_source:
            return self._reject("指令来源与部署配置 expected_source 不符")
        if type(msg.get("seq")) is int and msg["seq"] >= 0:
            self.last["seq"] = msg["seq"]
        # Legacy previews can include legal translation alongside yaw.
        # Only project a finite, in-envelope vx. Invalid values must still
        # reach raw-bound validation. Retain the original for replay checks.
        packet = msg
        values = msg.get("values")
        if (self.rotate and isinstance(values, (list, tuple)) and len(values) == 6
                and guard.finite(values[0]) and abs(values[0]) <= self.vx):
            packet = dict(msg, values=[0., *values[1:]])
        # Preflight never consumes a sequence or advances the ramp. The sink
        # can report expiry before checking seq, so still reject malformed or
        # negative sequence numbers even for an expired packet.
        failure = self.sink.validate(packet, record_rejection=True)
        if failure and failure.verdict != Verdict.DROPPED:
            return self._not_applied(msg, failure)
        if self.last["seq"] is None:
            return self._reject("序号必须为非负整数")
        error = _declaration_error(msg, self.sink.descriptor)
        if error:
            return self._reject(error)
        if msg["obs_stamp_ms"] > msg["stamp_ms"]:
            return self._reject("观测时间晚于指令时间")
        if failure:
            return self._not_applied(msg, failure)
        # Reject bad data even in a burst. Dropping *after* submit would
        # consume a sequence, advance the ramp and renew the previous lease.
        now = _ms()
        if self.last_step is not None and now < self.last_step + self.period_ms * .75:
            request = (packet["values"][0], packet["values"][5])
            if any(request):
                if not any(old and not new for old, new in zip(self.last_velocity, request)):
                    return self._drop("速度帧过密，未续期")
                # A cancelled axis must reach zero immediately. An early
                # cancellation cannot authorize motion on the other axis.
                packet = dict(msg, values=list(ZERO))
                self.last["early_stop"] = True
        result = self.sink.submit(packet)
        self.last["sink_verdict"] = result.verdict.value
        if not result.applied:
            return self._not_applied(msg, result)
        self.last_accepted = msg
        vx, wz = result.values[0], result.values[5]
        self.last.update(vx_mps=vx, wz_radps=wz)
        self.reason = ""
        if not vx and not wz:
            self._brake()
            if self.fault:
                # This frame already attempted a stop. Do not enqueue another
                # independent request on top of the publisher's zero repeats.
                self._close(False, brake=False)
            else:
                self.last["verdict"] = ("simulated" if self.dry else
                                        self.last.get("stop_write", "already_idle"))
            return
        # At most one quarter-period early, keeping a 10 Hz average even
        # under sustained bursts. Dropped frames never advance this clock.
        self.last_step = now if self.last_step is None else max(now, self.last_step + self.period_ms)
        self.last_velocity = (vx, wz)
        if self.dry:
            self.simulated += 1
            self.last["verdict"] = "simulated"
            return
        if self._interrupted():
            return
        problem = self._check()
        # A stop can arrive during a slow graph query. Preserve its owner
        # even if this first packet also expired while the caller waited.
        if self._interrupted():
            return
        if previous is not None and _ms() >= previous:
            return self._reject("核对反馈期间上一帧已过期，先停车", pause=True)
        if problem or _ms() >= result.expires_at_ms:
            return self._reject(problem or "下发前已过期", pause=True)
        self.moving = True  # uncertain writes require a brake too
        try:
            sent = self.base.write_servo(self, vx, wz, result.expires_at_ms / 1000)
        except Exception:
            sent = False
        if not sent:
            self.last.update(motion_write="failed", verdict="write_failed")
            self.fault = "非零写入未确认，底盘已锁止，须现场检查"
            self._close(False)
            return
        self.written += 1
        self.motion_deadline_ms = result.expires_at_ms
        self.last.update(motion_write="published", verdict="published")

    def _not_applied(self, msg, result):
        self.last["sink_verdict"] = result.verdict.value
        if result.verdict == Verdict.DROPPED:
            # Ordinary redelivery or expired observation. Reuse of a live
            # sequence with changed contents is a conflicting command.
            if (not self.last_accepted or msg["seq"] != self.last_accepted["seq"]
                    or msg == self.last_accepted):
                return self._drop(result.reason)
        self._reject(result.reason)


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)
