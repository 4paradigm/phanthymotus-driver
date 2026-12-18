"""A3 PICO dual-arm teleop. Live control requires explicit deployment opt-in.

An unconfigured card falls back to read-only preview. Registering the card
does not start a session or issue commands.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import secrets
import threading
import time
from .teleop_motion_player import EXTERNAL_QUIET_NS, MDU_ENV, mdu_address, require_closed_listener
from .teleop_output import ESTOP_AGE_NS, arm_output_lock_path
from .teleop_trace import TimingTrace
from .teleop_trajectory import Capture, DEFAULT_RECORDING_DIR, trajectory_store

from common.teleop_contract import FEEDBACK_SCHEMA, MAX_INPUT_AGE_NS, MAX_WIRE_BYTES


REPLAY_PREFLIGHT_AGE_NS = 200_000_000  # 回放前核对起点沿用原时限，与实时跟踪分开。


def deployment_mode(configured=None):
    """Only an exact live opt-in can enable the hardware path."""
    return "live" if os.environ.get("A3_TELEOP_MODE", configured) == "live" else "preview"


class TeleopPreviewCard:
    def __init__(self, *, pipeline_factory=None, bridge_factory=None, bus_factory=None,
                 motion_player_probe=None, default_mode=None,
                 clock=time.monotonic_ns, background=True, lock_path=None, recordings_dir=None,
                 lock_fd=None):
        self.clock = clock
        boot_id = Path("/proc/sys/kernel/random/boot_id")
        self.clock_id = boot_id.read_text().strip() if boot_id.exists() else "mac-offline"
        self.pipeline_factory, self.bridge_factory = pipeline_factory, bridge_factory
        self.bus_factory = bus_factory
        self.motion_player_probe = motion_player_probe
        resolved_default = deployment_mode() if default_mode is None else default_mode
        if resolved_default not in ("preview", "live"):
            raise ValueError("unsupported_teleop_mode")
        self.default_mode = resolved_default
        self.lock_path = arm_output_lock_path(lock_path)
        self.lock_fd = lock_fd
        self.background = background
        self.lock = threading.RLock()
        self.management = threading.Lock()
        self.save_lock = threading.Lock()
        self.cancel = threading.Event()
        self.thread = self.pipeline = self.bridge = self.executor = None
        self.mode = self.default_mode
        self.control_cache = None
        self.last_external_command_ns = None
        self.live_started_ns = None
        self.running = False
        self.error = None
        self.input_topic = None
        self.instance_id = "teleop_control"
        self.epoch = secrets.token_hex(16)
        self.feedback_sequence = 0
        self.last_result = self.first_rejection = None
        self.last_accepted_result = self.last_installed_result = None
        self.trace = TimingTrace(clock=clock)
        self._previous_step_ns = None
        self.preparing = False
        self.store = trajectory_store(recordings_dir or os.environ.get("A3_RECORDING_DIR", DEFAULT_RECORDING_DIR))
        self.last_recording = None
        self._fault_receipt = (None, None)
        self.replay = None
        self.replay_epoch = None
        self.output_released = False

    def get_tool(self):
        from .teleop_replay import COMPLETION_TIMEOUT, MAX_SPEED_SCALE, MIN_SPEED_SCALE
        actions = {
            "info": [], "config": [], "start": ["input_topic"], "stop": [],
            "record_start": [], "record_stop": [], "recordings": [], "inspect": ["filename"],
            "start_difference": ["filename"], "play": ["filename", "speed_scale", "execute"],
            "action_status": ["action_id"],
        }
        action_params = {action: {"params": params} for action, params in actions.items()}
        action_params["play"].update(
            required=["filename", "execute"],
            description="用 inspect 预览轨迹、start_difference 检查起点。仅在用户明确确认本次回放后传 execute=true。")
        return {
            "name": "teleop_control", "type": "actuator", "multiInstance": False,
            "description": (
                "A3 Ultra 双臂遥操。添加 teleop_device 并连接本卡，在设备卡齿轮页查看 App 下载和配对入口。"
                "启动项目后双方双臂下垂，松开双握把并长按 X+A 一秒确认基准，"
                "松键后双握接通。松开任一握把暂停，双松再双握继续。"
                "用 a3_teaching 工作台示教，或用 record_start 和 record_stop 录制双臂。"
                "松握或重新长按 X+A 可暂停并续录同一段，单段 10 分钟，暂停不计时。长按 Y+B 一秒结束本轮。"
                "实机启动遥操时自动关闭 motion_player，停止项目并交还双臂控制权后自动开启。"
                "play 会先低速移到起点，再按设定倍速回放。填写文件名，按需调整倍速，"
                "确认两段路径均畅通后设置 execute=true。回放后重新用 X+A 标定。"),
            "configSchema": {"type": "object", "additionalProperties": False, "properties": {
                "usage_guide": {"type": "string", "title": "使用说明（固定，无需配置）",
                                "enum": ["无需配置"], "default": "无需配置", "scope": "instance"}}},
            "inputSchema": {"type": "object", "required": ["action"], "properties": {
                "action": {"type": "string", "enum": list(actions)}, "input_topic": {"type": "string"},
                "filename": {"type": "string", "description": "填写完整的 .json 录制文件名，可从 Teaching 试运行或保存页复制。"},
                "speed_scale": {"type": "number", "title": "回放倍速", "default": 1.,
                                "minimum": MIN_SPEED_SCALE, "maximum": MAX_SPEED_SCALE,
                                "description": "本次回放倍速，0.5 到 2 倍，默认 1 倍。实际倍速受轨迹限速约束。"},
                "execute": {"type": "boolean", "title": "确认执行", "default": False,
                            "description": "每次确认移至起点和回放的全程无人、无障碍后填 true。执行后请清空。"},
                "action_id": {"type": "string"}},
                "x-completion": {"actions": ["play"], "timeout": COMPLETION_TIMEOUT},
                "x-resource": ["arm_l", "arm_r"],
                "x-action-params": action_params},
            "topic_in": [{"port_id": "command", "format": "data/teleop-cmd",
                          **({"topic": self.input_topic} if getattr(self, "input_topic", None) else {})}],
            "topic_out": [{"port_id": "state", "topic": "/teleop/state", "format": "data/teleop-state"}],
        }

    def start(self):
        # Bundle boot must not start acquisition, child processes or simulation.
        return self.info()

    @staticmethod
    def _close_resources(executor, bridge, pipeline):
        errors = []
        for resource in (executor, bridge, pipeline):
            if resource is not None:
                try:
                    resource.close()
                except Exception as exc:
                    errors.append(str(exc))
        if errors:
            raise RuntimeError("preview_cleanup_unconfirmed: " + "; ".join(errors))

    def dispatch(self, action, args):
        try:
            if action in ("info", "config"):
                return self.info()
            if action == "action_status":
                with self.lock:
                    if not self.replay:
                        return {"active": False, "reason": "no_replay"}
                    return {**self.replay.status(), "released": self.replay.bus.owner is None}
            # Only TeleopProcessCard.teaching can request finish. Keep it off the canvas schema.
            if action in ("record_start", "record_stop", "finish", "recordings", "inspect", "start_difference", "play"):
                return self._trajectory(action, args)
            if action == "start":
                return self.start_preview(args)
            if action == "stop":
                self.stop()
                return {**self.info(), "released": self.output_released}
            raise ValueError("unsupported_preview_action")
        except Exception as exc:
            with self.lock:
                active = bool(self.mode == "live" and self.executor and self.executor.bus.transmitted)
                result = {"state": "error", "error": str(exc), "output_active": active}
                if str(exc) == "start_teleop_before_recording_or_replay" and self.error:
                    result["last_fault"] = self.error
                if action == "stop":
                    # Saving a pending clip may fail after the arm bus was released.
                    result["released"] = self.output_released
                return result

    def _finish_recording(self, executor):
        # A bridge failure may coincide with a record_stop RPC. Neither path
        # should perform a second save or clear a still-pending disk write.
        with self.save_lock:
            return self._save_recording(executor)

    def _save_recording(self, executor):
        with executor.lock:
            capture = executor.capture
            if capture is None:
                return self.last_recording or {"complete": False, "reason": "no_recording"}
            capture.finish("recording_stopped")
        # 磁盘写入不持有调度锁。失败时保留录制，允许再次保存。
        result = (self.store.save(capture) if len(capture.frames) >= 2 else
                  {**capture.status(), "complete": False, "reason": "recording_too_short"})
        with executor.lock:
            executor.capture = None
        self.last_recording = result
        return result

    def _trajectory(self, action, args):
        from .teleop_replay import Replay, REPLAY_START_TOLERANCE, validate_speed_scale
        filename = args.get("filename")
        if action == "recordings":
            return {"recordings": self.store.names()}
        if action == "inspect":
            return self.store.inspect(filename)
        if action == "play":
            if args.get("execute") is not True:
                raise ValueError("user_confirmation_required")
            speed = validate_speed_scale(args.get("speed_scale", 1.))
        frames = None
        if action in ("start_difference", "play"):
            frames, checksum, _ = self.store.read(filename)
            if "expected_checksum" in args and args["expected_checksum"] != checksum:
                raise ValueError("recording_changed_record_again")
        with self.management:
            # Validate long recordings without blocking the feedback/input loop.
            # Replay acquires the bus only on the first admitted tick.
            replay = None
            if action == "play" and self.mode == "live" and self.executor is not None:
                replay = Replay(filename, frames, self.executor.bus, self.clock, speed_scale=speed)
            with self.lock:
                if not self.running or self.preparing:
                    raise ValueError("start_teleop_before_recording_or_replay")
                if self.replay and self.replay.active:
                    raise ValueError("replay_active")
                if frames:
                    feedback = self.pipeline._fresh_feedback(max_age_ns=REPLAY_PREFLIGHT_AGE_NS)
                    delta = [q - start for q, start in zip(feedback.joints, frames[0][1])]
                    if action == "start_difference":
                        return {"ready": max(map(abs, delta)) <= REPLAY_START_TOLERANCE,
                                "can_trial": True, "mode": "move_to_start",
                                "joint_delta_rad": delta, "target_q": frames[0][1],
                                "current_q": feedback.joints}
                if self.mode != "live":
                    raise ValueError("live_mode_required")
                executor = self.executor
                if action == "finish":
                    self._end_demonstration(executor, filename, args.get("expected_mapping"))
                elif "expected_mapping" in args and self.pipeline.session.mapping_epoch != args["expected_mapping"]:
                    raise ValueError("teaching_session_changed")
                if action == "record_start":
                    with executor.lock:
                        if "expected_mapping" in args:
                            if executor.capture is not None:
                                raise ValueError("recording_already_active")
                            if not self.pipeline.session.mapped or not self._input_fresh():
                                raise ValueError("live_mapped_teleop_required")
                        if executor.capture is None:
                            executor.capture = Capture(teaching_mapping=args.get("expected_mapping"))
                        elif executor.capture.reason is not None:
                            raise ValueError("save_previous_recording_first")
                        return {"recording": executor.capture.status()}
                if action == "play":
                    if executor.capture is not None or executor.lease is not None or self.pipeline.session.engaged:
                        raise ValueError("stop_following_and_recording_before_replay")
                    if (executor.bus.fault is not None or executor.bus.owner is not None
                            or replay is None or executor.bus is not replay.bus):
                        raise ValueError("arm_output_unavailable")
                    # 回放不继承手柄输入和未完成的 IK。结束后重新确认基准。
                    self.pipeline.session.stop()
                    self.replay_epoch = feedback.epoch
                    self.replay = replay
                    return {"state": "running", "replay": replay.status(), "speed": replay.speed_info()}
            return self._finish_recording(executor)

    def _end_demonstration(self, executor, filename, mapping):
        session = self.pipeline.session
        with executor.lock:
            capture = executor.capture
            if capture is None or capture.filename != filename:
                raise ValueError("teaching_recording_changed")
            if capture.teaching_mapping is not None:
                # X+A changes the live reference, not the identity of this
                # recording. Match the mapping accepted when recording began.
                if mapping != capture.teaching_mapping:
                    raise ValueError("teaching_session_changed")
                if capture.last_mapping != session.mapping_epoch:
                    # An already closed clip cannot stop a later mapping.
                    return
            elif mapping is not None and mapping != session.mapping_epoch:
                raise ValueError("teaching_session_changed")
        session.stop()
        executor.pause("teaching_finished")
        if executor.bus.owner is not None:
            raise ValueError("arm_stop_unconfirmed")
        session.start()

    def _live_observation(self):
        # Scheduler, input loop and status reads share this evidence. Keep the
        # timestamp check and publication atomic without taking the card lock.
        cache = self.control_cache
        with cache.lock:
            now = self.clock()
            quiet_since = (self.last_external_command_ns
                           if self.last_external_command_ns is not None
                           else self.live_started_ns)
            quiet = bool(quiet_since is not None and now - quiet_since >= EXTERNAL_QUIET_NS)
            return cache.observation(external_writer_absent=quiet)

    def _resume_worker(self):
        # A repeat start is idempotent unless the numerical child retired.
        with self.lock:
            if self.replay and self.replay.active:
                raise ValueError("replay_active")
            pipeline = self.pipeline
            if pipeline.worker is None or pipeline.worker.available:
                return self.info()
            self.preparing = True
            pipeline.session.pause("worker_preparing")
            self.executor.pause("worker_preparing")
        try:
            pipeline.prepare_worker()
        finally:
            with self.lock:
                self.preparing = False
                if self.mode == "live":
                    self.live_started_ns = self.clock()
        return self.info()

    def start_preview(self, args):
        if "mode" in args or "motion_player_stopped" in args:
            raise ValueError("teleop_mode_is_driver_configured")
        mode = self.default_mode
        if args.get("input_topic") != "/teleop/command":
            raise ValueError("connect_teleop_device_command_required")
        with self.management:
            if self.running:
                return self._resume_worker()
            self.cancel.clear()
            if self.pipeline is not None:
                raise ValueError("previous_preview_cleanup_pending")
            pipeline = bridge = executor = None
            control_cache = None
            try:
                from .teleop_pipeline import OfflinePipeline
                from .teleop_executor import OfflineBus, OfflineExecutor, ReferenceExecutor
                from .teleop_bridge import MODE_AGE_NS, PreviewBridge
                from .teleop_output import ControlStateCache, RobotReferenceBus
                if mode == "live":
                    # A failed bridge cannot be rebuilt on a repeat start
                    # using only a closed TCP listener. Require a new handoff.
                    host = mdu_address(os.environ.get(MDU_ENV))
                    if args.get("_stop_ack_mdu") != host:
                        raise ValueError("motion_player_handoff_required")
                    probe = self.motion_player_probe or require_closed_listener
                    if probe(host) is not True:
                        raise ValueError("motion_player_status_unverifiable")
                pipeline = (self.pipeline_factory or OfflinePipeline)(clock_id=self.clock_id, clock=self.clock)
                pipeline.live_following = (mode == "live")
                self.trace = TimingTrace(clock=self.clock)
                pipeline.trace = self.trace
                self._previous_step_ns = None
                if mode == "preview":
                    # Preview has no hardware output: late frames are measured,
                    # not used to pause the operator.
                    executor = OfflineExecutor(OfflineBus(), clock=self.clock, gap_policy="record", trace=self.trace)
                    bridge = (self.bridge_factory or PreviewBridge)()
                else:
                    bridge = (self.bridge_factory or PreviewBridge)(live=True)
                    control_cache = ControlStateCache(
                        clock_id=self.clock_id, clock=self.clock,
                        mode_age_ns=MODE_AGE_NS, estop_age_ns=ESTOP_AGE_NS)
                    self.control_cache = control_cache
                    self.last_external_command_ns = None
                    self.live_started_ns = self.clock()
                    def verified_a3_cut_stop():
                        # Require healthy bridge, explicit round-trip stop ack with settled measured
                        # joint velocities (<0.05 rad/s), and no competing external arm writer.
                        try:
                            bridge.check()
                            if not hasattr(bridge, "stop_arm_output"):
                                return {"confirmed": False, "reason": "bridge_stop_ack_unsupported"}
                            ack = bridge.stop_arm_output()
                        except Exception as exc:
                            return {"confirmed": False, "reason": "bridge_stop_unconfirmed: " + str(exc)}
                        if not isinstance(ack, dict) or ack.get("confirmed") is not True:
                            return {"confirmed": False,
                                    "reason": (ack or {}).get("reason", "arm_stop_ack_unconfirmed"),
                                    "ack": ack}
                        if (self.last_external_command_ns is not None
                                and self.clock() - self.last_external_command_ns < EXTERNAL_QUIET_NS):
                            return {"confirmed": False, "reason": "external_arm_command_active_during_stop"}
                        return {"confirmed": True, "strategy": "a3_t3d0_cut_velocity_verified",
                                "write_error": ack.get("write_error"),
                                "max_joint_velocity_rad_s": ack.get("max_joint_velocity_rad_s"),
                                "peak_reference_rad_s": ack.get("peak_reference_rad_s"),
                                "peak_feedback_rad_s": ack.get("peak_feedback_rad_s")}
                    bus_args = dict(observe=self._live_observation, stop_strategy=verified_a3_cut_stop,
                                    clock_id=self.clock_id, lock_path=self.lock_path)
                    if self.bus_factory is not None:
                        bus = self.bus_factory(bridge=bridge, **bus_args)
                    else:
                        bus = RobotReferenceBus(
                            publish=bridge.send_arm_reference, clock=self.clock,
                            forward_deadline=isinstance(bridge, PreviewBridge),
                            begin_output=getattr(bridge, "begin_arm_output", None), lock_fd=self.lock_fd,
                            max_observation_age_ns=MODE_AGE_NS, **bus_args)
                    executor = ReferenceExecutor(bus, clock=self.clock, gap_policy="halt", trace=self.trace)
                if self.cancel.is_set():
                    raise ValueError("preview_start_cancelled")
                pipeline.start()
                with self.lock:
                    self.pipeline, self.bridge, self.executor = pipeline, bridge, executor
                    self.mode = mode
                    self.input_topic = args["input_topic"]
                    self.control_cache = control_cache
                    self.instance_id = args.get("instance_id") or "teleop_control"
                    self.running, self.error = True, None
                    self._fault_receipt = (None, None)
                    self.output_released = False
                    self.replay = None
                    self.last_result = self.first_rejection = None
                    self.last_accepted_result = self.last_installed_result = None
                    if self.background:
                        executor.start_scheduler()
                        self.thread = threading.Thread(target=self._run, name="a3-pico-"+mode, daemon=True)
                        self.thread.start()
                return self.info()
            except BaseException:
                self.control_cache = None
                self._close_resources(executor, bridge, pipeline)
                raise

    @staticmethod
    def _unique(pairs):
        result = dict(pairs)
        if len(result) != len(pairs):
            raise ValueError("duplicate_input_field")
        return result

    def receive_json(self, raw):
        with self.lock:
            if not self.running or (self.replay and self.replay.active):
                return
            try:
                if not isinstance(raw, str) or len(raw.encode()) > MAX_WIRE_BYTES:
                    raise ValueError("invalid_input_size")
                value = json.loads(raw, object_pairs_hook=self._unique)
                session = self.pipeline.session
                previous_epoch, previous_generation = session.mapping_epoch, session.generation
                self.pipeline.receive(value)
                if isinstance(value.get("received_monotonic_ns"), int):
                    self.trace.observe("source_to_session", self.clock()-value["received_monotonic_ns"])
                if session.generation != previous_generation:
                    self.trace.event("session_transition", generation=session.generation,
                                     reason=session.reason, sequence=value.get("sequence"))
                if session.mapping_epoch != previous_epoch:
                    self.first_rejection = None
                    with self.executor.lock:
                        capture = self.executor.capture
                        if capture is not None and capture.reason is None:
                            capture.last_mapping = session.mapping_epoch
                # Every edge is processed before simulated output can resume.
                if not session.engaged:
                    self._pause_operator()
            except Exception:
                self._pause_tracking("invalid_input")
                raise

    def _pause_tracking(self, reason):
        self.pipeline.session.pause(reason)
        self.executor.pause(reason)

    def _pause_operator(self):
        reason = self.pipeline.session.reason
        if reason in ("operator_pause", "regrip_required", "release_buttons_then_regrip",
                      "input_stale", "tracking_lost"):
            reason = "operator_not_engaged"
        self.executor.pause(reason)

    def _robot_feedback(self, value):
        from .teleop_kinematics import JOINT_NAMES, WAIST_NAMES
        groups = value["groups"]
        def ordered(group, names):
            if len(group["name"]) != len(group["position"]) or len(set(group["name"])) != len(group["name"]):
                raise ValueError("invalid_joint_feedback")
            mapping = dict(zip(group["name"], group["position"]))
            return [mapping[name] for name in names]
        arm, waist = groups["arm"], groups["waist"]
        lag = value.get("rate_wait_ns")
        if self.executor and not self.executor.bus.offline and type(lag) is int and lag >= 0:
            self.executor.bus.rate_wait_ns = lag
        # The oldest component limits the combined snapshot age.
        stamp = min(arm["received_ns"], waist["received_ns"])
        self.pipeline.update_feedback(ordered(arm, JOINT_NAMES),
            dict(zip(WAIST_NAMES, ordered(waist, WAIST_NAMES))), received_ns=stamp,
            sequence=value["sequence"], epoch=value["epoch"], clock_id=self.clock_id)

    def step(self):
        start, cpu_start = self.clock(), time.thread_time_ns()
        try:
            return self._step(start)
        finally:
            self.trace.observe("card_step_wall", self.clock()-start)
            self.trace.observe("card_step_cpu", time.thread_time_ns()-cpu_start)

    def _trace_rejected_command(self, timing):
        from .teleop_kinematics import ARM_REFERENCE_LIMIT_RAD_S, START_SPEED_RAD_S, TRACKING_SPEED_RAD_S
        stage = timing.get("stage") if isinstance(timing, dict) else None
        if stage not in ("after_decode", "before_publish", "deadline_conflict", "early_wake"):
            return
        keys = ("submitted_ns", "deadline_ns", "requested_deadline_ns", "read_ns", "decoded_ns", "checked_ns",
                "previous_publish_ns", "previous_return_ns", "earliest_ns", "previous_wait_ns")
        fields = {k: timing[k] for k in keys if type(timing.get(k)) is int}
        if self.replay:
            requested = fields.get("requested_deadline_ns", fields.get("deadline_ns"))
            fields.update(self.replay.command_timing(fields.get("submitted_ns"), requested))
            if "requested_deadline_ns" in fields:
                fields["deadline_source"] = "publish_gap"
        if stage in ("deadline_conflict", "early_wake"):
            limit = timing.get("rate_limit_rad_s")
            if limit in (START_SPEED_RAD_S, TRACKING_SPEED_RAD_S, ARM_REFERENCE_LIMIT_RAD_S):
                fields["rate_limit_rad_s"] = limit
            self.trace.event("arm_command_rate_limit", stage=stage, **fields)
        else:
            if "deadline_ns" in fields and "checked_ns" in fields:
                fields["late_ns"] = fields["checked_ns"] - fields["deadline_ns"]
            self.trace.event("arm_command_expired", stage=stage, **fields)

    def _step(self, start_ns):
        from .teleop_executor import ExecutionContext, OfflineTarget
        with self.lock:
            now = self.clock()
            self.trace.observe("card_lock_wait", now-start_ns)
            if not self.running:
                return
            if self._previous_step_ns is not None:
                self.trace.observe("card_step_interval", now-self._previous_step_ns)
            self._previous_step_ns = now
            self.trace.event("card_step_started")
            drain_start = self.clock()
            events = self.bridge.drain()
            self.trace.observe("bridge_drain", self.clock()-drain_start)
            batch_start = self.clock()
            for event in events:
                if "bridge_child_emit_ns" in event and "bridge_parent_received_ns" in event:
                    self.trace.observe("bridge_pipe_and_reader", event["bridge_parent_received_ns"]-event["bridge_child_emit_ns"])
                    self.trace.observe("bridge_inbox_wait", self.clock()-event["bridge_parent_received_ns"])
                kind = event.get("kind")
                if kind == "input":
                    self.receive_json(event["data"])
                elif kind == "feedback":
                    self._robot_feedback(event)
                elif kind in ("mode", "estop") and self.control_cache is not None:
                    stamp = event.get("received_ns")
                    if kind == "mode" and type(stamp) is not int:
                        raise ValueError("invalid_control_state_time")
                    if stamp is None:
                        stamp = self.clock()
                    cache = self.control_cache
                    old = cache.samples.get(kind)
                    if old is None or stamp > old[1]:
                        update = cache.update_mode if kind == "mode" else cache.update_estop
                        update(event.get("value"), received_ns=stamp)
                elif kind == "authority" and self.mode == "live":
                    if not self.control_cache.update_authority(
                            motion_player_stopped=event.get("motion_player_stopped"),
                            received_ns=event.get("received_ns")):
                        self._pause_tracking("motion_player_active_detected")
                elif kind == "external_command" and self.mode == "live":
                    self.last_external_command_ns = self.clock()
                    self._pause_tracking("external_arm_command_detected")
                elif kind == "fault":
                    self._trace_rejected_command(event.get("deadline_timing"))
                    raise ValueError(event.get("reason") or "preview_bridge_overflow_or_fault")
                else:
                    raise ValueError("preview_bridge_overflow_or_fault")
            self.trace.observe("input_feedback_batch", self.clock()-batch_start)
            if events:
                self.trace.event("bridge_batch", count=len(events),
                    source_sequence=self.pipeline.session.latest["sequence"] if self.pipeline.session.latest else None)
            self.bridge.check()
            if self.replay and self.replay.active:
                feedback = self.pipeline.feedback
                if feedback is None or feedback.epoch != self.replay_epoch:
                    self.replay.stop("feedback_epoch_changed")
                else:
                    self.replay.tick(feedback.joints, feedback.received_ns)
                if not self.replay.active:
                    self.pipeline.session.start()
                return
            # A solver success is not an installation receipt. Observe a
            # scheduler fault before poll(), then recheck atomically at offer.
            if self.executor.state == "fault":
                self.pipeline.session.pause(self.executor.reason)
            result = self.pipeline.poll()
            if result:
                self.last_result = {k: v for k, v in result.items() if k != "token"}
                self.last_result["installed_in_reference_executor"] = False
                if result["accepted"]:
                    self.last_accepted_result = self.last_result
                if (not result["accepted"] and self.first_rejection is None
                        and result.get("reason") != "obsolete_or_expired_result"):
                    self.first_rejection = self.last_result
            if self.preparing:
                self.executor.pause("worker_preparing")
                return
            session = self.pipeline.session
            if self.executor.state == "fault":
                session.pause(self.executor.reason)
            token = session.intent_token()
            if token is None:
                self._pause_operator()
            else:
                try:
                    feedback = self.pipeline._feedback_for_mapping()
                except ValueError as exc:
                    self._pause_tracking(str(exc))
                    feedback = None
                if feedback is not None:
                    if self.mode == "live":
                        obs = self._live_observation()
                        mode_name = "MOTION" if obs.motion is True else "UNKNOWN"
                        controller_free = (obs.external_writer_absent is True and obs.motion_player_stopped is True)
                        estop = obs.estop
                    else:
                        mode_name, estop, controller_free = "MOTION", False, True
                    context = ExecutionContext(token, feedback.joints, feedback.received_ns,
                                               feedback.epoch, mode_name, estop, controller_free, True)
                    install_start = self.clock()
                    with self.executor.lock:
                        self.trace.observe("executor_lock_wait", self.clock()-install_start)
                        if self.executor.state == "fault":
                            session.pause(self.executor.reason)
                        elif session.accepts_inflight(token):
                            if self.executor.lease is None:
                                try:
                                    self.executor.arm(context)
                                except ValueError as exc:
                                    session.pause(str(exc))
                            else:
                                self.executor.update_context(context)
                            if self.executor.lease is not None and result and result["accepted"]:
                                if self.executor.offer(OfflineTarget.from_result(result)):
                                    self.last_result["installed_in_reference_executor"] = True
                                    self.last_installed_result = self.last_result
                                    installed_ns = self.clock()
                                    self.last_result["stage_timing"]["installed_ns"] = installed_ns
                                    self.trace.observe("poll_to_install", installed_ns-result["stage_timing"]["polled_ns"])
                    try:
                        self.pipeline.submit_latest()
                    except ValueError as exc:
                        self._pause_tracking(str(exc))
                    if session.engaged and not self.background:
                        self.executor.tick()
                    elif not session.engaged:
                        self._pause_operator()
                    if self.executor.state == "fault":
                        session.pause(self.executor.reason)
            if self.pipeline.session.latest is not None:
                publish_start = self.clock()
                self.bridge.publish(self.feedback())
                self.trace.observe("feedback_encode_enqueue", self.clock()-publish_start)

    def feedback(self):
        with self.lock:
            self.feedback_sequence += 1
            session = self.pipeline.session
            status = session.info()
            frame = session.latest
            live = self.mode == "live"
            engaged = bool(status["offline_engaged"])
            lease_held = bool(live and self.executor is not None and self.executor.lease is not None)
            output_active = bool(lease_held and self.executor.has_emitted)
            if live:
                state = "active" if (engaged and lease_held) else status["state"]
                reason = "live_dual_arm_following" if (engaged and lease_held) else status["reason"]
                text = "A3 双臂实时遥操已接通" if (engaged and lease_held) else "A3 双臂实时遥操就绪（未接通）"
                caps = ["dual_arm_teleop"]
            else:
                state = "hold" if engaged else status["state"]
                reason = "preview_only_no_motion" if engaged else status["reason"]
                text = "A3 只读预览，不控制机器人"
                caps = ["dual_arm_preview"]
            return {"schema": FEEDBACK_SCHEMA, "instance_id": frame["instance_id"],
                    "control_instance_id": self.instance_id, "server_epoch": self.epoch,
                    "clock_id": self.clock_id, "sequence": self.feedback_sequence,
                    "emitted_monotonic_ns": self.clock(), "source_sequence": frame["sequence"],
                    "connection_epoch": frame["connection_epoch"], "space_epoch": frame["space_epoch"],
                    "operator_session_id": None, "mapping_epoch": session.mapping_epoch,
                    "state": state, "reason": reason, "capabilities": caps, "receipts": [],
                    "text": text, "execution": {
                        "mode": self.mode, "output_active": output_active,
                        "ownership_held": lease_held, "physical_confirmed": False,
                        "synthetic_conditions": not live,
                        "simulation": self.executor.status()},
                    "visualization": {"available": False, "reason": "skeleton_not_implemented"}}

    def _shutdown(self, executor, bridge, pipeline):
        try:
            self._close_resources(executor, bridge, pipeline)
        finally:
            if executor is not None:
                with self.lock:
                    self.output_released = executor.bus.offline or executor.bus.owner is None
                    if not self.output_released:
                        self.error = "arm_stop_unconfirmed"
                if executor.capture is not None:
                    self._finish_recording(executor)

    def _run(self):
        while not self.cancel.wait(.005):
            try:
                self.step()
            except Exception as exc:
                with self.lock:
                    self.error = str(exc)
                    if self.replay and self.replay.active:
                        reason = ("arm_command_expired" if self.error == "arm_command_write_failed: arm_command_expired"
                                  else "replay_fault")
                        self.replay.stop(reason)
                    self.trace.event("card_fault", error=str(exc)[:160])
                    self.trace.freeze("card_fault", error=str(exc)[:160])
                    self._pause_tracking("preview_fault")
                self.cancel.set()
                break
        # Do not acquire management here: an external stop may own it while
        # joining this thread. Cleanup is idempotent and stop can repeat it.
        with self.lock:
            if not self.error:
                return
            self.running = False
            pipeline, bridge, executor = self.pipeline, self.bridge, self.executor
        try:
            self._shutdown(executor, bridge, pipeline)
        except Exception as exc:
            with self.lock:
                self.error += "; cleanup: " + str(exc)
        else:
            with self.lock:
                if self.pipeline is pipeline and self.error != "arm_stop_unconfirmed":
                    # Recording faults have no Replay object to retain the receipt.
                    if executor and not executor.bus.offline:
                        self._fault_receipt = (executor.bus.fault, executor.bus.last_stop)
                    self.pipeline = self.bridge = self.executor = self.thread = None

    def stop(self):
        self.cancel.set()
        with self.management:
            with self.lock:
                self.running = False
                if self.replay is not None:
                    self.replay.stop()
                thread = self.thread
                pipeline, bridge, executor = self.pipeline, self.bridge, self.executor
            if thread and thread is not threading.current_thread():
                thread.join(4.)
                if thread.is_alive():
                    raise RuntimeError("preview_thread_stop_unconfirmed")
            self._shutdown(executor, bridge, pipeline)
            with self.lock:
                self.pipeline = self.bridge = self.executor = self.thread = None
                self.control_cache = None
                self.live_started_ns = None
                self.input_topic = None
                self.mode = self.default_mode

    def _input_fresh(self):
        frame = self.pipeline.session.latest if self.pipeline else None
        return bool(frame and 0 <= self.clock() - frame["received_monotonic_ns"] <= MAX_INPUT_AGE_NS
                    and all(frame[name]["tracked"] for name in ("head_reference", "left", "right")))

    def info(self):
        with self.lock:
            live = self.mode == "live"
            feedback = self.pipeline.feedback if self.pipeline and live else None
            fresh = bool(feedback and 0 <= self.clock() - feedback.received_ns <= self.pipeline.FEEDBACK_AGE_NS)
            obs = self._live_observation() if self.control_cache and self.running else None
            ready = bool(obs and obs.motion is True and obs.estop is False
                         and obs.motion_player_stopped is True and obs.external_writer_absent is True)
            output_active = bool(live and self.running and self.executor is not None
                                 and self.executor.lease is not None and self.executor.has_emitted)
            replay = self.replay.status() if self.replay else None
            bus = self.executor.bus if live and self.executor else None
            if live and bus is None and self.error and self.replay:
                # Keep the original receipt visible after the fault closes the bridge.
                bus = self.replay.bus
            if replay and bus:
                replay["released"] = bus.owner is None
                output_active = bus.transmitted
            output_fault, last_stop = (bus.fault, bus.last_stop) if bus else self._fault_receipt
            capture = self.executor.capture if self.executor else None
            tool = self.get_tool()
            return {"state": "error" if self.error else "ready" if self.running else "idle",
                    "error": self.error, "mode": self.mode, "output_active": output_active,
                    "physical_confirmed": False, "authority_released": None,
                    "preview_only": not live, "last_result": self.last_result,
                    "motion_player_stopped": obs.motion_player_stopped if obs else None,
                    "input_fresh": self._input_fresh(), "feedback_fresh": fresh, "control_ready": ready,
                    "recording": capture.status() if capture else None,
                    "output_fault": output_fault, "last_stop": last_stop,
                    "last_recording": self.last_recording, "replay": replay,
                    "first_rejection": self.first_rejection,
                    "last_accepted_result": self.last_accepted_result,
                    "last_installed_result": self.last_installed_result,
                    "session": self.pipeline.session.info() if self.pipeline else None,
                    "reference_executor": self.executor.status() if self.executor else None,
                    "timing_trace": self.trace.snapshot(),
                    "topic_in": tool["topic_in"],
                    "topic_out": tool["topic_out"]}
