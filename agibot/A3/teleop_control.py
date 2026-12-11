"""Motus 画布与 A3 双臂实时控制会话之间的接口。"""

from __future__ import annotations

import json
import logging
import time
from pathlib import Path
from threading import Event, Lock, Thread
from uuid import uuid4

from common.snapshot_archive import CompletionGate, acp_notify
from common.teleop_contract import COMMAND_FORMAT, COMMAND_TOPIC, MAX_WIRE_BYTES, validate_input
from common.vendor_runtime import action_schema, tool
from teleop_motion import INPUT_AGE_NS


LOGGER = logging.getLogger(__name__)
BOOT_ID_PATH = Path("/proc/sys/kernel/random/boot_id")
STATUS_INTERVAL_S = 0.05
REPLAY_TIMEOUT_S = 90.0
REPLAY_COMPLETION_TIMEOUT_S = 105


class _AdmittedReplay(str):
    __slots__ = ()
    response_mark = "a3_replay_admitted"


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
            # 新连接可以从较小的跟踪空间编号重新开始。
            if epoch < self.epoch:
                raise ValueError("input_epoch_outdated")
            if (epoch == self.epoch and sequence <= self.sequence) or received_at < self.received_at:
                raise ValueError("input_out_of_order")
        self.source, self.epoch, self.sequence, self.received_at = source, epoch, sequence, received_at
        return frame


class TeleopControlPlugin:
    PREFIX = "teleop_control"

    def __init__(self, core, msg_type, namespace, *, motion_factory, trajectory_store,
                 clock_ns=time.monotonic_ns, clock_id=None, notify=acp_notify):
        self._core = core
        self._msg_type = msg_type
        self._clock_ns = clock_ns
        self._clock_id = clock_id
        self._motion_factory = motion_factory
        self._trajectory_store = trajectory_store
        self._topic = f"/{namespace}/{self.PREFIX}/state"
        self._lifecycle_lock = Lock()
        self._state_lock = Lock()
        self._record_lock = Lock()
        self._closed = Event()
        self._session = None
        self._motion = None
        self._publisher = None
        self._subscription = None
        self._thread = None
        self._input_error = None
        self._motion_fault = None
        self._generation = 0
        self._pending_recordings = []
        self._last_recording = None
        self._last_action = None
        self._completion_gate = CompletionGate()
        self._notify = notify

    def get_tool(self):
        schema = action_schema({
            "start": (["input_topic"], "启动 PICO 遥操会话"),
            "stop": ([], "停止遥操或轨迹复现并释放双臂控制"),
            "info": ([], "查看遥操、录制与复现状态"),
            "record_start": ([], "开始录制当前遥操会话成功下发的双臂轨迹"),
            "record_stop": ([], "结束录制并保存轨迹"),
            "recordings": ([], "列出已保存的轨迹文件"),
            "inspect": (["filename"], "查看轨迹的时长和起始关节角"),
            "play": (["filename"], "执行选定轨迹的双臂复现"),
        }, {"input_topic": {"type": "string"},
            "filename": {"type": "string", "description": "录制列表返回的文件名"}})
        for action in ("inspect", "play"):
            schema["x-action-params"][action]["required"] = ["filename"]
        schema["x-resource"] = ["arm_l", "arm_r"]
        schema["x-completion"] = {"actions": ["play"], "timeout": REPLAY_COMPLETION_TIMEOUT_S}
        return tool(
            self.PREFIX, "actuator",
            "A3 Ultra 双臂实时遥操。松开双握把，长按 X+A 确认，松键后双握接通。"
            "松开任一握把、输入失效或运控异常时停止下发。Y+B 结束本轮。"
            "可录制成功下发的双臂轨迹，停止实时遥操后复现。",
            schema,
            topic_in=[{"port_id": "command", "format": COMMAND_FORMAT}],
            topic_out=[{"port_id": "state", "format": "data/json", "topic": self._topic}],
        )

    def start(self):
        """Driver 启动时仅注册卡片，等待画布启动控制会话。"""

    def stop(self):
        with self._lifecycle_lock:
            self._generation += 1
            motion = self._shutdown_locked()
        # 已停止下发，释放生命周期锁后才获取录制锁并写盘。
        return self._save_recording(motion)

    def _shutdown_locked(self):
        with self._state_lock:
            motion, self._motion = self._motion, None
            self._motion_fault = self._session = None
            self._closed.set()
        if motion is not None:
            motion.stop()
        if self._thread is not None:
            self._thread.join()
            self._thread = None
            subscription, self._subscription = self._subscription, None
            if subscription is not None:
                self._core.destroy_subscription(subscription)
            try:
                self._publish(self._status())
            except (RuntimeError, ValueError):
                LOGGER.exception("遥操已停止，但无法发布停止状态")
        return motion

    def _save_recording(self, motion):
        with self._record_lock:
            capture = motion.take_recording() if motion is not None else None
            if capture is not None:
                if len(capture.frames) < 2:
                    self._last_recording = {**capture.status(), "complete": False,
                                            "reason": "recording_too_short"}
                else:
                    self._pending_recordings.append(capture)
            while self._pending_recordings:
                capture = self._pending_recordings[0]
                try:
                    self._last_recording = self._trajectory_store.save(capture)
                except ValueError as error:
                    self._pending_recordings.pop(0)
                    self._last_recording = {**capture.status(), "complete": False, "reason": str(error)}
                    raise
                self._pending_recordings.pop(0)
            return self._last_recording

    def _record_start(self):
        with self._record_lock, self._lifecycle_lock, self._state_lock:
            if self._pending_recordings:
                raise ValueError("save_previous_recording_first")
            if self._session is None or self._motion is None or self._motion_fault:
                raise ValueError("start_teleop_before_recording")
            return {"recording": self._motion.record_start()}

    def dispatch(self, action, args):
        try:
            if action == "start":
                self._start_session(args.get("input_topic"))
            elif action == "stop":
                recording = self.stop()
                return {**self._status(), "last_recording": recording,
                        "topic_out": self.get_tool()["topic_out"]}
            elif action == "record_start":
                return self._record_start()
            elif action == "record_stop":
                with self._state_lock:
                    motion = self._motion
                return self._save_recording(motion) or {"complete": False, "reason": "no_recording"}
            elif action == "recordings":
                return {"recordings": self._trajectory_store.names()}
            elif action == "inspect":
                filename = args.get("filename")
                return self._trajectory_store.inspect(filename)
            elif action == "play":
                return self._play(args.get("filename"))
            elif action != "info":
                return None
        except (OSError, RuntimeError, ValueError) as exc:
            return {"state": "error", "error": str(exc)}
        status = self._status()
        if action == "start" and status["state"] == "running":
            status["state"] = "ready"
        if action == "info":
            status["last_recording"] = self._last_recording
            with self._state_lock:
                status["last_action"] = self._last_action
        return {**status, "topic_out": self.get_tool()["topic_out"]}

    def _check_replay_idle(self):
        with self._state_lock:
            if self._session is not None:
                raise ValueError("stop_teleop_before_replay")
            if self._motion is not None and self._motion.status().get("replay", {}).get("active"):
                raise ValueError("replay_active")

    def _play(self, filename):
        with self._lifecycle_lock:
            self._check_replay_idle()
            generation = self._generation
        frames = self._trajectory_store.load(filename)
        motion = self._motion_factory()
        motion.prepare_replay(filename, frames)
        with self._lifecycle_lock:
            if generation != self._generation:
                raise ValueError("motion_changed_during_load")
            self._shutdown_locked()
            self._ensure_publisher()
            self._open_locked(motion)
            action_id = f"a3_replay_{uuid4().hex}"
            self._completion_gate.open(action_id)
            with self._state_lock:
                self._last_action = {"action_id": action_id, "status": "running", "filename": filename}
            try:
                Thread(target=self._finish_replay, args=(action_id, motion, filename),
                       name="a3-replay-completion", daemon=True).start()
            except RuntimeError:
                self._completion_gate.close(action_id)
                self._shutdown_locked()
                with self._state_lock:
                    self._last_action = None
                raise
        return {"state": "running", "status": "running", "action_id": _AdmittedReplay(action_id)}

    def response_sent(self, action_id):
        if isinstance(action_id, _AdmittedReplay):
            self._completion_gate.release(str(action_id))

    def _finish_replay(self, action_id, motion, filename):
        if not motion.wait_replay(REPLAY_TIMEOUT_S):
            motion.stop(reason="replay_timeout")
        snapshot = motion.status()
        reason = snapshot["reason"]
        status = {"replay_completed": "completed", "stopped": "cancelled"}.get(reason, "error")
        result = {"filename": filename, "frames": snapshot["replay"]["frame"], "reason": reason}
        with self._state_lock:
            if self._last_action is not None and self._last_action["action_id"] == action_id:
                self._last_action = {"action_id": action_id, "status": status, "result": result}
        if not self._completion_gate.wait(action_id, 2.0):
            LOGGER.warning("轨迹复现响应未确认，继续上报终态：%s", action_id)
        self._notify(action_id, status, result, self.PREFIX, retries=2)

    def _start_session(self, input_topic):
        if input_topic != COMMAND_TOPIC:
            raise ValueError(f"请连接 teleop_device 的 {COMMAND_TOPIC}")
        with self._lifecycle_lock:
            if self._session is not None:
                return
            self._check_replay_idle()
            self._shutdown_locked()
            clock_id = self._clock_id or BOOT_ID_PATH.read_text().strip()
            if not clock_id:
                raise RuntimeError("无法读取上位机时钟标识")
            session = _InputSession(clock_id)
            self._ensure_publisher()
            motion = self._motion_factory()
            subscription = self._core.create_subscription(
                self._msg_type, input_topic, lambda msg: self._receive(session, msg.data), 16,
            )
            self._open_locked(motion, session, subscription)

    def _ensure_publisher(self):
        if self._publisher is None:
            self._publisher = self._core.create_publisher(self._msg_type, self._topic, 1)

    def _open_locked(self, motion, session=None, subscription=None):
        try:
            motion.start()
            with self._state_lock:
                self._closed.clear()
                self._session, self._motion = session, motion
                self._subscription = subscription
                self._motion_fault = self._input_error = None
            self._thread = Thread(target=self._run, name="a3-teleop-status", daemon=True)
            self._thread.start()
            self._generation += 1
        except (OSError, RuntimeError, ValueError):
            with self._state_lock:
                self._session = self._motion = self._subscription = self._thread = None
            motion.stop()
            if subscription is not None:
                self._core.destroy_subscription(subscription)
            raise

    def _receive(self, session, data):
        with self._state_lock:
            if self._session is not session or self._motion is None or self._motion_fault:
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
            if self._motion_fault:
                return {"state": "error", "reason": self._motion_fault, "motion": {"active": False}}
            if self._motion is None:
                return {"state": "idle", "reason": "stopped", "motion": {"active": False}}
            motion = self._motion.status()
            if self._session is None:
                state = "running" if motion["replay"]["active"] else "idle"
                return {"state": state, "reason": motion["reason"], "motion": motion}
            received_at = self._session.received_at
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
                    motion = self._motion
                    if motion is not None:
                        self._motion_fault = "status_publish_failed"
                if motion is not None:
                    motion.stop(reason="status_publish_failed")
                return
