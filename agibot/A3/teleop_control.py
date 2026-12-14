"""Motus 画布与 A3 双臂实时控制会话之间的接口。"""

from __future__ import annotations

from html import escape
import json
import logging
import time
from collections import deque
from contextlib import contextmanager
from pathlib import Path
from threading import Event, Lock, Thread
from uuid import uuid4

from common.snapshot_archive import CompletionGate, acp_notify
from common.teleop_contract import (
    COMMAND_FORMAT, COMMAND_TOPIC, FEEDBACK_FORMAT, FEEDBACK_SCHEMA, MAX_WIRE_BYTES, STATE_TOPIC, validate_input,
)
from teleop_motion import INPUT_AGE_NS
from teleop_trajectory import beyond_limit


LOGGER = logging.getLogger(__name__)
BOOT_ID_PATH = Path("/proc/sys/kernel/random/boot_id")
STATUS_INTERVAL_S = 0.05
REPLAY_TIMEOUT_S = 90.0
REPLAY_COMPLETION_TIMEOUT_S = 105
PICO_READY_REASONS = {
    "waiting_baseline_confirmation": "waiting_baseline_confirmation",
    "operator_finished": "waiting_baseline_confirmation",
    "release_confirmation_buttons": "release_buttons_then_regrip",
    "grip_to_start": "regrip_required",
}
ESTOP_REASONS = {"stale": "estop_feedback_stale", "active": "emergency_stop_active"}


def target_limit_hint(limit):
    side = "左" if limit["side"] == "left" else "右"
    if "joint" in limit:
        detail = (f'{side}臂 {limit["joint"]} 目标偏移 {limit["excursion_rad"]:.3f} rad'
                  f'（上限 {limit["max_excursion_rad"]:.2f} rad）')
    else:
        values = []
        if beyond_limit(limit["translation_m"], limit["max_translation_m"]):
            values.append(f'腕部目标平移 {100 * limit["translation_m"]:.1f} cm'
                          f'（上限 {100 * limit["max_translation_m"]:.0f} cm）')
        if beyond_limit(limit["rotation_rad"], limit["max_rotation_rad"]):
            values.append(f'手柄转角 {limit["rotation_rad"]:.3f} rad'
                          f'（上限 {limit["max_rotation_rad"]:.2f} rad）')
        detail = f"{side}侧" + "、".join(values)
    return f"{detail}。保持双握，将{side}手柄移回接通时的位姿附近即可继续。"


class _AdmittedReplay(str):
    __slots__ = ()
    response_mark = "a3_replay_admitted"


class _InputSession:
    """绑定单个 PICO 来源，排除旧序号和旧跟踪空间。"""

    def __init__(self, clock_id):
        self.clock_id = clock_id
        self.opened_at = None
        self.source = None
        self.epoch = None
        self.sequence = -1
        self.received_at = None
        self.sampled_at = None
        self.tracked = False
        self.delivery_ms = None
        self.gap_ms = None
        self.sample_gap_ms = None
        self.delay_change_ms = None
        self.peak_delay_increase_ms = 0.
        self.skipped_sequences = 0
        self._rate_window = deque(maxlen=33)
        self.last_timeout = None

    def admit(self, frame, now_ns):
        source = frame["instance_id"], frame["device_id"]
        epoch = frame["connection_epoch"], frame["space_epoch"]
        sequence = frame["sequence"]
        received_at = frame["received_monotonic_ns"]
        sampled_at = frame["source_monotonic_ns"]
        # 校验和等待状态锁的耗时也计入年龄，使用 PICO Driver 的原始接收时刻。
        if not 0 <= now_ns - received_at <= INPUT_AGE_NS:
            raise ValueError("input_stale")
        if self.source is not None and source != self.source:
            raise ValueError("input_source_changed")
        if self.epoch is not None:
            # 新连接可以从较小的跟踪空间编号重新开始。
            if epoch < self.epoch:
                raise ValueError("input_epoch_outdated")
            if (epoch == self.epoch and (sequence <= self.sequence or sampled_at <= self.sampled_at)
                    or received_at < self.received_at):
                raise ValueError("input_out_of_order")
        self.delivery_ms = round((now_ns - received_at) / 1e6, 3)
        self.gap_ms = self.sample_gap_ms = self.delay_change_ms = None
        if self.received_at is not None and epoch == self.epoch:
            # 两端的单调时钟起点不同。只比较各自的帧间隔，不能由此推算单向时延。
            gap = received_at - self.received_at
            sample_gap = sampled_at - self.sampled_at
            self.gap_ms = round(gap / 1e6, 3)
            self.sample_gap_ms = round(sample_gap / 1e6, 3)
            self.delay_change_ms = round((gap - sample_gap) / 1e6, 3)
            self.peak_delay_increase_ms = max(self.peak_delay_increase_ms, self.delay_change_ms)
            # 设备端也会合并待发姿态，跳号不能直接解释成网络丢包。
            self.skipped_sequences += sequence - self.sequence - 1
            if now_ns - self.received_at > INPUT_AGE_NS:
                self._rate_window.clear()
                self.last_timeout = {"previous_sequence": self.sequence, "sequence": sequence,
                                     "gap_ms": self.gap_ms, "delivery_ms": self.delivery_ms,
                                     "sample_gap_ms": self.sample_gap_ms, "delay_change_ms": self.delay_change_ms}
        else:
            self._rate_window.clear()
            self.peak_delay_increase_ms = 0.
            self.skipped_sequences = 0
            self.last_timeout = None
        self._rate_window.append((sequence, sampled_at, received_at))
        self.sampled_at = sampled_at
        self.source, self.epoch, self.sequence, self.received_at = source, epoch, sequence, received_at
        self.tracked = all(frame[key]["tracked"] for key in ("head_reference", "left", "right"))

    def timing(self, now_ns):
        intervals = len(self._rate_window) - 1
        source_hz = accepted_hz = None
        if intervals > 0 and 0 <= now_ns - self.received_at <= INPUT_AGE_NS:
            sequence, sampled, received = self._rate_window[0]
            # 源帧率按序号增量估算，卡片接收率按实际接纳帧数计算，避免将跳号误诊为降频。
            source_hz = round((self.sequence - sequence) * 1e9 / (self.sampled_at - sampled), 2)
            if self.received_at > received:
                accepted_hz = round(intervals * 1e9 / (self.received_at - received), 2)
        return {
            "max_age_ms": INPUT_AGE_NS // 1_000_000,
            "source_hz": source_hz, "accepted_hz": accepted_hz,
            "sequence": self.sequence if self.received_at is not None else None,
            "age_ms": round((now_ns - self.received_at) / 1e6, 3) if self.received_at is not None else None,
            "delivery_ms": self.delivery_ms, "gap_ms": self.gap_ms, "tracked": self.tracked,
            "sample_gap_ms": self.sample_gap_ms, "delay_change_ms": self.delay_change_ms,
            "peak_delay_increase_ms": self.peak_delay_increase_ms, "skipped_sequences": self.skipped_sequences,
            "last_timeout": self.last_timeout.copy() if self.last_timeout is not None else None,
        }


class TeleopControlPlugin:
    PREFIX = "teleop_control"

    def __init__(self, core, msg_type, namespace, *, motion_factory, trajectory_store,
                 clock_ns=time.monotonic_ns, clock_id=None, notify=acp_notify, estop_status=None, policy=None):
        self._core = core
        self._msg_type = msg_type
        self._clock_ns = clock_ns
        self._clock_id = clock_id
        self._motion_factory = motion_factory
        self._trajectory_store = trajectory_store
        self._estop_status = estop_status
        self._policy = policy
        self._opening = None
        self._topic = f"/{namespace}/{self.PREFIX}/state"
        self._control_instance_id = f"{namespace}_{self.PREFIX}"
        self._feedback_epoch = uuid4().hex
        self._feedback_sequence = 0
        self._lifecycle_lock = Lock()
        self._state_lock = Lock()
        self._record_lock = Lock()
        self._closed = Event()
        self._session = None
        self._motion = None
        self._publisher = None
        self._feedback_publisher = None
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
        # 画布按声明顺序生成下拉项，齿轮页的固定说明不进入动作表单。
        actions = {
            "info": [], "config": [], "start": ["input_topic"], "stop": [],
            "record_start": [], "record_stop": [], "recordings": [],
            "inspect": ["filename"], "start_difference": ["filename"],
            "play": ["filename"], "action_status": ["action_id"],
        }
        command = {"port_id": "command", "format": COMMAND_FORMAT}
        if self._session is not None:
            command["topic"] = COMMAND_TOPIC
        return {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": (
                "A3 Ultra 双臂遥操。安装 PICO Driver，在画布添加 teleop_device 并连接本卡，"
                "在设备卡齿轮页查看 App 下载和配对入口。启动项目后，双方双臂自然下垂，"
                "松开双握把，长按 X+A 一秒确认基准，松键后双握接通。松开任一握把暂停，"
                "重新双握继续。松开双握把后按 Y+B 结束本轮，重新用 X+A 确认。"
                "录制结束后用 record_stop 保存，stop 停止遥操。inspect 查看轨迹，"
                "start_difference 查看起点差值。play 只需文件名，会实际移动双臂并回放，"
                "请先确认运动空间无人、无障碍。用 action_status 查询回放进度。"
            ),
            "configSchema": {"type": "object", "additionalProperties": False, "properties": {
                "usage_guide": {"type": "string", "title": "使用说明（固定，无需配置）",
                                "enum": ["无需配置"], "default": "无需配置", "scope": "instance"},
            }},
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": list(actions)},
                    "input_topic": {"type": "string"}, "filename": {"type": "string"},
                    "action_id": {"type": "string"},
                },
                "x-completion": {"actions": ["play"], "timeout": REPLAY_COMPLETION_TIMEOUT_S},
                "x-resource": ["arm_l", "arm_r"],
                "x-action-params": {key: {"params": params} for key, params in actions.items()},
            },
            "topic_in": [command],
            "topic_out": [{"port_id": "state", "format": FEEDBACK_FORMAT, "topic": STATE_TOPIC}],
        }

    def start(self):
        """Driver 启动时仅注册卡片，等待画布启动控制会话。"""

    def _restore_policy(self):
        if self._policy is not None:
            try:
                self._policy.release()
            except RuntimeError as error:
                LOGGER.exception("humanoid_policy 恢复未确认，停止项目后可重试 stop")
                return str(error)
        return None

    @contextmanager
    def _handoff(self, generation):
        # 停用服务时不持有生命周期锁，stop 仍可取消正在准备的回放。
        with self._lifecycle_lock:
            if generation != self._generation:
                raise ValueError("motion_changed_during_load")
            if self._opening:
                raise ValueError("teleop_start_in_progress")
            reuse = self._session is not None
            if not reuse:
                self._shutdown_locked()
            self._opening = finished = Event()
        try:
            if not reuse and self._policy is not None:
                self._policy.acquire(cancelled=lambda: generation != self._generation)
            yield
        finally:
            with self._lifecycle_lock:
                self._opening = None
                # 启动失败、准备期间被 stop 取消时归还。待确认会话仍在则保留原交接。
                try:
                    if self._motion is None:
                        self._restore_policy()
                finally:
                    finished.set()

    def stop(self, *, generation=None, recording_name=None, wait_opening=True):
        restore_error = None
        pending = None
        with self._lifecycle_lock:
            changed = generation is not None and self._generation != generation
            if recording_name is not None and not changed and self._motion is not None:
                # 示教卡与画布共享同一会话，画布可能已另开一段录制。
                current = self._motion.status().get("recording")
                changed = current is None or current["filename"] != recording_name
            if changed:
                if recording_name is None:
                    raise ValueError("teaching_session_changed")
                motion = None
            else:
                self._generation += 1
                motion = self._shutdown_locked()
                pending = self._opening
                if pending is None:
                    restore_error = self._restore_policy()
        # 驱动退出时要等启动线程归还服务。画布 stop 只需立即使在途的启动失效。
        if wait_opening and pending is not None:
            pending.wait()
        # 已停止下发，释放生命周期锁后才获取录制锁并写盘。
        saved = self._save_recording(motion, recording_name=recording_name)
        if restore_error:
            raise RuntimeError(restore_error)
        return saved

    def _shutdown_locked(self, *, for_replay=False):
        with self._state_lock:
            # 加载文件期间可能刚好确认基准或开始录制。与输入回调互斥地关闭空闲订阅。
            if for_replay and self._session is not None:
                self._check_replay_idle_locked(allow_waiting=True)
            motion, self._motion = self._motion, None
            session = self._session
            self._motion_fault = self._session = None
            self._closed.set()
        if motion is not None:
            motion.stop()
        if self._thread is not None:
            self._thread.join()
            self._thread = None
            subscription, self._subscription = self._subscription, None
            if subscription is not None:
                try:
                    self._core.destroy_subscription(subscription)
                except Exception:
                    # 旧回调会按会话身份被丢弃，清理失败不能跳过录制保存。
                    LOGGER.exception("遥操停止后未能清理输入订阅")
            try:
                self._publish(self._status())
                if session is not None and session.source is not None:
                    self._publish_pico(self._pico_feedback(session, {"state": "idle", "reason": "stopped",
                                                                  "motion": {"active": False}}))
            except Exception:
                LOGGER.exception("遥操已停止，但无法发布停止状态")
        return motion

    def _save_recording(self, motion, *, recording_name=None):
        with self._record_lock:
            capture = motion.take_recording() if motion is not None else None
            if capture is None and not self._pending_recordings and recording_name is None:
                return None
            if capture is not None:
                if len(capture.frames) < 2:
                    self._last_recording = {**capture.status(), "complete": False,
                                            "reason": "recording_too_short"}
                else:
                    self._pending_recordings.append(capture)
            if recording_name is not None:
                if (self._last_recording or {}).get("filename") == recording_name:
                    return self._last_recording
                if not any(item.filename == recording_name for item in self._pending_recordings):
                    raise ValueError("teaching_recording_changed")
            while self._pending_recordings:
                capture = self._pending_recordings[0]
                try:
                    self._last_recording = self._trajectory_store.save(capture)
                except ValueError as error:
                    self._pending_recordings.pop(0)
                    self._last_recording = {**capture.status(), "complete": False, "reason": str(error)}
                    raise
                self._pending_recordings.pop(0)
                if capture.filename == recording_name:
                    break
            return self._last_recording

    def _record_start(self, generation=None):
        with self._record_lock, self._lifecycle_lock, self._state_lock:
            if generation is not None and self._generation != generation:
                raise ValueError("teaching_session_changed")
            if self._pending_recordings:
                raise ValueError("save_previous_recording_first")
            if self._session is None or self._motion is None or self._motion_fault:
                raise ValueError("start_teleop_before_recording")
            if self._estop_status is not None:
                reason = ESTOP_REASONS.get(self._estop_status()["state"])
                if reason:
                    raise ValueError(reason)
            return {"recording": self._motion.record_start()}

    def dispatch(self, action, args):
        try:
            if action in ("info", "config"):
                return self._info()
            if action == "start":
                if not args.get("input_topic"):
                    return {**self._info(), "state": "error", "code": "input_topic_required",
                            "reason": "input_topic_required", "error": "没有有效输入 topic，请连接 teleop_device → teleop_control"}
                self._start_session(args.get("input_topic"))
                status = self._info()
                if status["state"] == "running":
                    status["state"] = "ready"
                return status
            elif action == "stop":
                recording = self.stop(wait_opening=False)
                return {**self._info(), "last_recording": recording}
            elif action == "record_start":
                recording = self._record_start()["recording"]
                return {**recording, "recording": recording}
            elif action == "record_stop":
                with self._state_lock:
                    motion = self._motion
                return self._save_recording(motion) or {"complete": False, "reason": "no_recording"}
            elif action == "recordings":
                return {"recordings": self._trajectory_store.names()}
            elif action == "inspect":
                return self._trajectory_store.inspect(args.get("filename"))
            elif action == "start_difference":
                frames = self._trajectory_store.load(args.get("filename"))
                return self._motion_factory().start_difference(frames)
            elif action == "play":
                if args.get("execute") is False:
                    raise ValueError("use_inspect_before_replay")
                return self._play(args.get("filename"))
            elif action == "action_status":
                with self._state_lock:
                    if not self._last_action or self._last_action["action_id"] != args.get("action_id"):
                        raise ValueError("unknown_action_id")
                    return self._action_locked()
            return None
        except (OSError, RuntimeError, ValueError) as exc:
            return {"state": "error", "code": str(exc), "error": str(exc)}

    def _action_locked(self):
        if not self._last_action:
            return None
        action = self._last_action.copy()
        if action["status"] == "running" and action["generation"] == self._generation and self._motion is not None:
            action["phase"] = self._motion.status()["reason"]
        return action

    def _input_status_locked(self):
        session = self._session
        if session is None:
            return {"state": "waiting_binding", "hint": "连接 teleop_device 并启动项目", "age_ms": None}
        if session.received_at is None:
            return {"state": "waiting_input", "hint": "已绑定，等待 teleop_device 新输入", "age_ms": None}
        age = self._clock_ns() - session.received_at
        fresh = not self._input_error and 0 <= age <= INPUT_AGE_NS
        return {"state": "fresh" if fresh else "input_stale",
                "hint": "" if fresh else "请检查 PICO 输入", "age_ms": round(age / 1e6, 3)}

    def _info(self):
        with self._state_lock:
            status = self._status_locked()
            motion = status["motion"]
            card = self.get_tool()
            binding = ({"command_topic": COMMAND_TOPIC, "feedback_topic": STATE_TOPIC}
                       if self._session is not None else None)
            input_status = self._input_status_locked()
            return {**status, "mode": "live", "effective_config": {"usage_guide": "无需配置"},
                    "binding": binding, "topic_in": card["topic_in"], "topic_out": card["topic_out"],
                    "diagnostic_topic": self._topic, "input_status": input_status,
                    "input_fresh": input_status["state"] == "fresh",
                    "humanoid_policy": self._policy.status() if self._policy is not None else None,
                    "recording": motion.get("recording"), "last_recording": self._last_recording,
                    "replay_active": motion.get("replay", {}).get("active", False),
                    "last_action": self._action_locked()}

    def _check_replay_idle_locked(self, *, allow_waiting=False):
        if self._motion is None:
            return
        motion = self._motion.status()
        if self._session is not None:
            # 与 G1 一样，画布自动启动后仅在等第一次确认时，可以直接用文件名回放。
            if (not allow_waiting or self._motion_fault or self._input_error or motion["active"]
                    or motion.get("recording") or motion["reason"] != "waiting_baseline_confirmation"):
                raise ValueError("stop_teleop_before_replay")
        elif motion.get("replay", {}).get("active"):
            raise ValueError("replay_active")

    def _play(self, filename, *, generation=None, checksum=None):
        with self._lifecycle_lock, self._state_lock:
            self._check_replay_idle_locked(allow_waiting=generation is None)
            if generation is not None and self._generation != generation:
                raise ValueError("motion_changed_since_preview")
            generation = self._generation
        if checksum is None:
            frames = self._trajectory_store.load(filename)
        else:
            frames, actual_checksum, _ = self._trajectory_store.read(filename)
            if actual_checksum != checksum:
                raise ValueError("recording_changed_since_preview")
        motion = self._motion_factory()
        with self._handoff(generation):
            self._prepare_replay(motion, filename, frames, generation)
            return self._begin_replay(motion, filename, generation)

    def _prepare_replay(self, motion, filename, frames, generation):
        # 服务进程退出与 DDS 移除其发布者并不同步，等待期间不发指令。
        deadline = time.monotonic() + 3
        while True:
            if generation != self._generation:
                raise ValueError("motion_changed_during_load")
            try:
                return motion.prepare_replay(filename, frames)
            except ValueError as error:
                if (str(error) != "arm_command_channel_not_exclusive" or self._policy is None
                        or not self._policy.status()["restore_pending"] or time.monotonic() >= deadline):
                    raise
                time.sleep(0.1)

    def _begin_replay(self, motion, filename, generation):
        with self._lifecycle_lock:
            if generation != self._generation:
                raise ValueError("motion_changed_during_load")
            self._shutdown_locked(for_replay=True)
            self._ensure_publisher()
            self._open_locked(motion)
            action_id = f"a3_replay_{uuid4().hex}"
            self._completion_gate.open(action_id)
            with self._state_lock:
                self._last_action = {"action_id": action_id, "status": "running", "filename": filename,
                                     "generation": self._generation}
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
        with self._lifecycle_lock:
            if (self._motion is motion and self._last_action and self._last_action["action_id"] == action_id
                    and self._last_action.get("generation") == self._generation):
                restore_error = self._restore_policy()
                if restore_error:
                    status = "error"
                    result["restore_error"] = restore_error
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
            with self._state_lock:
                self._check_replay_idle_locked()
            generation = self._generation
        clock_id = self._clock_id or BOOT_ID_PATH.read_text().strip()
        if not clock_id:
            raise RuntimeError("无法读取上位机时钟标识")
        motion = self._motion_factory()
        with self._handoff(generation), self._lifecycle_lock:
            if generation != self._generation:
                raise ValueError("motion_changed_during_load")
            session = _InputSession(clock_id)
            self._ensure_publisher()
            if self._feedback_publisher is None:
                self._feedback_publisher = self._core.create_publisher(self._msg_type, STATE_TOPIC, 1)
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
                if session is not None:
                    session.opened_at = self._clock_ns()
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
        # 解析和完整性校验不占用状态锁。提交时重新确认会话，以免旧订阅回调覆盖新会话。
        try:
            if len(data.encode("utf-8")) > MAX_WIRE_BYTES:
                raise ValueError("message_too_large")
            frame = validate_input(json.loads(data), clock_id=session.clock_id, now_ns=self._clock_ns(),
                                   max_age_ns=INPUT_AGE_NS)
            error = None
        except (ValueError, OverflowError, RecursionError) as exc:
            error = str(exc) if type(exc) is ValueError else "invalid_input"
        with self._state_lock:
            if self._session is not session or self._motion is None or self._motion_fault:
                return
            if error is None:
                # 创建订阅后还要启动 IK 进程。期间排队的帧不能绑定本轮设备或累计确认时间。
                if frame["received_monotonic_ns"] < session.opened_at:
                    return
                try:
                    session.admit(frame, self._clock_ns())
                except ValueError as exc:
                    error = str(exc)
            self._input_error = error
            if error is not None:
                self._motion.invalidate_input()
                return
            self._motion.observe(frame)

    def _status(self):
        with self._state_lock:
            return self._status_locked()

    def _status_locked(self):
        feedback = {"estop_feedback": self._estop_status()} if self._estop_status is not None else {}
        if self._motion_fault:
            return {"state": "error", "reason": self._motion_fault, "motion": {"active": False}, **feedback}
        if self._motion is None:
            return {"state": "idle", "reason": "stopped", "motion": {"active": False}, **feedback}
        motion = self._motion.status()
        if self._session is None:
            state = "running" if motion["replay"]["active"] else "idle"
            return {"state": state, "reason": motion["reason"], "motion": motion, **feedback}
        received_at = self._session.received_at
        now = self._clock_ns()
        if self._input_error is not None:
            reason = self._input_error
        elif received_at is None:
            reason = "waiting_input"
        elif not 0 <= now - received_at <= INPUT_AGE_NS:
            reason = "input_timeout"
        else:
            # 输入有效时先展示互锁，防止头显在通道尚不可用时提示 X+A 或握把接通。
            reason = motion.get("robot_interlock") or motion["reason"]
        return {"state": "running", "reason": reason, "motion": motion, "input": self._session.timing(now),
                **feedback}

    def preview_replay(self, filename, frames):
        with self._lifecycle_lock, self._state_lock:
            self._check_replay_idle_locked()
        motion = self._motion_factory()
        if self._policy is not None:
            # 录制结束后服务已经交还。试运行预览只看姿态，执行时再交接并完整检查。
            return motion.check_replay_pose(frames)
        return motion.prepare_replay(filename, frames)

    def teaching_status(self):
        # 同一次快照读取接通状态和跟踪状态，避免断流前后的两帧被拼成可录制状态。
        with self._lifecycle_lock, self._state_lock:
            status = self._status_locked()
            session = self._session
            input_fresh = (session is not None and session.tracked and self._input_error is None
                           and 0 <= self._clock_ns() - session.received_at <= INPUT_AGE_NS)
            return status, self._generation, session is not None, input_fresh, self._last_action

    def _publish(self, state):
        message = self._msg_type()
        message.data = json.dumps(state, allow_nan=False)
        self._publisher.publish(message)

    def _pico_feedback(self, session, status):
        """画布和头显共用实时反馈，A3 原始诊断仍由独立话题发布。"""
        now = self._clock_ns()
        available = (status["state"] != "idle" and session.tracked and self._input_error is None
                     and 0 <= now - session.received_at <= INPUT_AGE_NS)
        reason = status["reason"]
        active = status["motion"]["active"]
        estop = status.get("estop_feedback", {}).get("state")
        if status["state"] == "error" or estop in ("stale", "active"):
            state = "fault"
            reason = ESTOP_REASONS.get(estop, reason)
        elif status["motion"].get("robot_interlock"):
            state, reason = "hold", status["motion"]["robot_interlock"]
        elif not available:
            state = "hold"
        elif active:
            state = "active"
        elif reason in PICO_READY_REASONS:
            state, reason = "ready", PICO_READY_REASONS[reason]
        else:
            state = "hold"
        input_status = self._input_status_locked()
        text = (f"遥操：{state} | 输入：{input_status['state']} | 输入帧：{session.sequence} | "
                f"输出：{active} | 原因：{reason or '无'}")
        if state == "active" and status["motion"].get("limit"):
            text += " | " + target_limit_hint(status["motion"]["limit"])
        self._feedback_sequence += 1
        return {"schema": FEEDBACK_SCHEMA, "instance_id": session.source[0],
                "text": escape(text), "input_status": input_status,
                "control_instance_id": self._control_instance_id, "server_epoch": self._feedback_epoch,
                "clock_id": session.clock_id, "sequence": self._feedback_sequence,
                "emitted_monotonic_ns": now, "source_sequence": session.sequence,
                "connection_epoch": session.epoch[0], "space_epoch": session.epoch[1],
                "mapping_epoch": self._generation, "mode": "live", "available": available,
                "state": state, "reason": reason, "capabilities": [],
                "execution": {"state": "active" if active else "idle", "output_active": active},
                "receipts": []}

    def _publish_pico(self, feedback):
        message = self._msg_type()
        message.data = json.dumps(feedback, allow_nan=False)
        self._feedback_publisher.publish(message)

    def _run(self):
        while not self._closed.wait(STATUS_INTERVAL_S):
            try:
                with self._state_lock:
                    status, session = self._status_locked(), self._session
                    feedback = self._pico_feedback(session, status) if session is not None and session.source else None
                self._publish(status)
                if feedback is not None:
                    self._publish_pico(feedback)
            except Exception:
                LOGGER.exception("遥操状态发布失败，停止控制")
                with self._state_lock:
                    motion, session = self._motion, self._session
                    if motion is not None:
                        self._motion_fault = "status_publish_failed"
                if motion is not None:
                    motion.stop(reason="status_publish_failed")
                    # 回放由完成线程交还。实时会话的关闭路径会先 join 本线程。
                    if session is not None:
                        self._restore_policy()
                return
