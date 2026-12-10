"""Motus 画布与 A3 双臂实时控制会话之间的接口。"""

from __future__ import annotations

import json
import logging
import time
from pathlib import Path
from threading import Event, Lock, Thread

from common.teleop_contract import COMMAND_FORMAT, COMMAND_TOPIC, MAX_WIRE_BYTES, validate_input
from common.vendor_runtime import action_schema, tool
from teleop_motion import INPUT_AGE_NS


LOGGER = logging.getLogger(__name__)
BOOT_ID_PATH = Path("/proc/sys/kernel/random/boot_id")
STATUS_INTERVAL_S = 0.05


class _InputSession:
    """绑定单个 PICO 来源，排除旧序号和旧跟踪空间。"""

    def __init__(self, clock_id):
        self.clock_id = clock_id
        self.source = None
        self.epoch = None
        self.sequence = -1
        self.received_at = None

    def admit(self, packet, now_ns):
        frame = validate_input(packet, clock_id=self.clock_id, now_ns=now_ns,
                               max_age_ns=INPUT_AGE_NS)
        source = frame["instance_id"], frame["device_id"]
        epoch = frame["connection_epoch"], frame["space_epoch"]
        sequence = frame["sequence"]
        received_at = frame["received_monotonic_ns"]
        if self.source is not None and source != self.source:
            raise ValueError("input_source_changed")
        if self.epoch is not None:
            if epoch[0] < self.epoch[0] or epoch[1] < self.epoch[1]:
                raise ValueError("input_epoch_outdated")
            if (epoch == self.epoch and sequence <= self.sequence) or received_at < self.received_at:
                raise ValueError("input_out_of_order")
        self.source, self.epoch, self.sequence, self.received_at = source, epoch, sequence, received_at
        return frame


class TeleopControlPlugin:
    def __init__(self, core, msg_type, namespace, *, motion_factory,
                 clock_ns=time.monotonic_ns, clock_id=None):
        self._core = core
        self._msg_type = msg_type
        self._clock_ns = clock_ns
        self._clock_id = clock_id
        self._motion_factory = motion_factory
        self._topic = f"/{namespace}/teleop_control/state"
        self._lifecycle_lock = Lock()
        self._state_lock = Lock()
        self._closed = Event()
        self._session = None
        self._motion = None
        self._publisher = None
        self._subscription = None
        self._thread = None
        self._input_error = None

    def get_tool(self):
        schema = action_schema({
            "start": (["input_topic"], "启动 PICO 遥操会话"),
            "stop": ([], "停止并释放双臂控制"),
            "info": ([], "查看当前遥操状态"),
        }, {"input_topic": {"type": "string"}})
        schema["x-resource"] = ["arm_l", "arm_r"]
        return tool(
            "teleop_control", "actuator",
            "A3 Ultra 双臂实时遥操。松开双握把，长按 X+A 确认，松键后双握接通。"
            "松开任一握把、输入失效或运控异常时停止下发。Y+B 结束本轮。",
            schema,
            topic_in=[{"port_id": "command", "format": COMMAND_FORMAT}],
            topic_out=[{"port_id": "state", "format": "data/json", "topic": self._topic}],
        )

    def start(self):
        """Driver 启动时仅注册卡片，等待画布启动控制会话。"""

    def stop(self):
        with self._lifecycle_lock:
            with self._state_lock:
                if self._session is None:
                    return
                self._session = None
                self._closed.set()
                motion, self._motion = self._motion, None
            if motion is not None:
                motion.stop()
            self._thread.join()
            self._thread = None
            subscription, self._subscription = self._subscription, None
            self._core.destroy_subscription(subscription)
            try:
                self._publish(self._status())
            except (RuntimeError, ValueError):
                LOGGER.exception("遥操已停止，但无法发布停止状态")

    def dispatch(self, action, args):
        if action == "start":
            try:
                self._start_session(args.get("input_topic"))
            except (OSError, RuntimeError, ValueError) as exc:
                return {"state": "error", "error": str(exc)}
        elif action == "stop":
            self.stop()
        elif action != "info":
            return None
        status = self._status()
        if action == "start" and status["state"] == "running":
            status["state"] = "ready"
        return {**status, "topic_out": self.get_tool()["topic_out"]}

    def _start_session(self, input_topic):
        if input_topic != COMMAND_TOPIC:
            raise ValueError(f"请连接 teleop_device 的 {COMMAND_TOPIC}")
        with self._lifecycle_lock:
            if self._session is not None:
                return
            clock_id = self._clock_id or BOOT_ID_PATH.read_text().strip()
            if not clock_id:
                raise RuntimeError("无法读取上位机时钟标识")
            session = _InputSession(clock_id)
            if self._publisher is None:
                self._publisher = self._core.create_publisher(self._msg_type, self._topic, 1)
            motion = self._motion_factory()
            subscription = self._core.create_subscription(
                self._msg_type, input_topic, lambda msg: self._receive(session, msg.data), 16,
            )
            try:
                motion.start()
                with self._state_lock:
                    self._closed.clear()
                    self._session, self._motion = session, motion
                    self._subscription = subscription
                    self._input_error = None
                self._thread = Thread(target=self._run, name="a3-teleop-status", daemon=True)
                self._thread.start()
            except (OSError, RuntimeError, ValueError):
                with self._state_lock:
                    self._session = self._motion = self._subscription = self._thread = None
                motion.stop()
                self._core.destroy_subscription(subscription)
                raise

    def _receive(self, session, data):
        with self._state_lock:
            if self._session is not session or self._motion is None:
                return
            try:
                if len(data.encode("utf-8")) > MAX_WIRE_BYTES:
                    raise ValueError("message_too_large")
                packet = json.loads(data)
                frame = session.admit(packet, self._clock_ns())
            except (ValueError, OverflowError, RecursionError) as exc:
                self._input_error = str(exc) if type(exc) is ValueError else "invalid_input"
                self._motion.invalidate_input()
                return
            self._input_error = None
            self._motion.observe(frame)

    def _status(self):
        with self._state_lock:
            if self._session is None:
                return {"state": "idle", "reason": "stopped", "motion": {"active": False}}
            if self._motion is None:
                return {"state": "error", "reason": "status_publish_failed", "motion": {"active": False}}
            received_at = self._session.received_at
            motion = self._motion.status()
            if self._input_error is not None:
                reason = self._input_error
            elif received_at is None:
                reason = "waiting_input"
            elif self._clock_ns() - received_at >= INPUT_AGE_NS:
                reason = "input_timeout"
            else:
                reason = motion["reason"]
            return {"state": "running", "reason": reason, "motion": motion}

    def _publish(self, state):
        message = self._msg_type()
        message.data = json.dumps(state, allow_nan=False)
        self._publisher.publish(message)

    def _run(self):
        while not self._closed.wait(STATUS_INTERVAL_S):
            try:
                self._publish(self._status())
            except (RuntimeError, ValueError):
                LOGGER.exception("遥操状态发布失败，停止控制")
                with self._state_lock:
                    motion, self._motion = self._motion, None
                if motion is not None:
                    motion.stop()
                return
