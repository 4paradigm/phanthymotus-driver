"""Opt-in A3 PICO teleop card supporting read-only preview (default) and live 14-DOF output."""
from __future__ import annotations

import json
import os
from pathlib import Path
import secrets
import threading
import time
from .teleop_trace import TimingTrace

from common.teleop_contract import FEEDBACK_SCHEMA, MAX_WIRE_BYTES


class TeleopPreviewCard:
    def __init__(self, *, pipeline_factory=None, bridge_factory=None, bus_factory=None,
                 motion_player_probe=None, default_mode=None,
                 clock=time.monotonic_ns, background=True, lock_path=None):
        self.clock = clock
        self.clock_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip() if Path(
            "/proc/sys/kernel/random/boot_id").exists() else "mac-offline"
        self.pipeline_factory, self.bridge_factory = pipeline_factory, bridge_factory
        self.bus_factory = bus_factory
        self.motion_player_probe = motion_player_probe
        resolved_default = default_mode or os.environ.get("A3_TELEOP_DEFAULT_MODE", "preview")
        if resolved_default not in ("preview", "live"):
            raise ValueError("unsupported_teleop_mode")
        self.default_mode = resolved_default
        self.lock_path = lock_path or os.environ.get(
            "A3_OUTPUT_LOCK_PATH", "/opt/phanthy-motus/data/a3-arm-output.lock")
        self.background = background
        self.lock = threading.RLock()
        self.management = threading.Lock()
        self.cancel = threading.Event()
        self.thread = self.pipeline = self.bridge = self.executor = None
        self.mode = self.default_mode
        self.control_cache = None
        self.last_external_command_ns = None
        self.live_started_ns = None
        self.motion_player_probe_sample = None
        self.running = False
        self.error = None
        self.input_topic = None
        self.instance_id = "teleop_control"
        self.epoch = secrets.token_hex(16)
        self.sequence = self.feedback_sequence = 0
        self.last_result = None
        self.first_rejection = None
        self.last_accepted_result = None
        self.last_installed_result = None
        self.trace = TimingTrace(clock=clock)
        self._previous_step_ns = None
        self.preparing = False

    def get_tool(self):
        return {"name": "teleop_control", "type": "actuator", "multiInstance": False,
                "description": "A3 PICO 双臂遥操：支持 14 关节实时双臂控制（自动校验 MOTION/急停/motion_player 端口）与只读 preview 模式。",
                "inputSchema": {"type": "object", "required": ["action"], "properties": {
                    "action": {"type": "string", "enum": ["info", "start", "stop", "prepare"]},
                    "input_topic": {"type": "string"}, "instance_id": {"type": "string"},
                    "mode": {"type": "string", "enum": ["preview", "live"]},
                    "motion_player_stopped": {"type": "boolean"}},
                    "x-action-params": {
                        "info": {"params": []},
                        "start": {"params": ["input_topic", "instance_id", "mode", "motion_player_stopped"]},
                        "stop": {"params": []},
                        "prepare": {"params": []}},
                    "x-resource": ["arm_l", "arm_r"]},
                "topic_in": [{"port_id": "command", "format": "data/teleop-cmd",
                              **({"topic": self.input_topic} if getattr(self, "input_topic", None) else {})}],
                "topic_out": [{"port_id": "state", "topic": "/teleop/state", "format": "data/teleop-state"}]}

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
            if action == "info":
                return self.info()
            if action == "start":
                return self.start_preview(args)
            if action == "stop":
                self.stop()
                return self.info()
            if action == "prepare":
                with self.lock:
                    if not self.running or self.preparing:
                        raise ValueError("preview_not_ready_for_prepare")
                    pipeline = self.pipeline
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
            raise ValueError("unsupported_preview_action")
        except Exception as exc:
            return {"state": "error", "error": str(exc), "output_active": False}

    def _live_observation(self):
        now = self.clock()
        quiet_since = (self.last_external_command_ns
                       if self.last_external_command_ns is not None
                       else self.live_started_ns)
        quiet = bool(quiet_since is not None and now - quiet_since >= 1_000_000_000)
        sample = self.motion_player_probe_sample
        mp_stopped = bool(sample is not None and sample[0] is True
                          and 0 <= now - sample[1] <= 5_000_000_000)
        old = self.control_cache.samples.get("authority")
        if old is None or now > old[1]:
            self.control_cache.update_authority(
                external_writer_absent=quiet,
                motion_player_stopped=mp_stopped,
                evidence_id="periodic_mdu_56444_probe+live_arm_monitor",
                received_ns=now)
        return self.control_cache.observation()

    def start_preview(self, args):
        mode = args.get("mode") or self.default_mode
        if mode not in ("preview", "live"):
            raise ValueError("unsupported_teleop_mode")
        if args.get("input_topic") != "/teleop/command":
            raise ValueError("connect_teleop_device_command_required")
        if mode == "live" and args.get("motion_player_stopped") is False:
            raise ValueError("motion_player_stopped_confirmation_required")
        with self.management:
            if self.cancel.is_set():
                self.cancel.clear()
            if self.running:
                if self.mode != mode:
                    raise ValueError("stop_before_changing_teleop_mode")
                return self.info()
            if self.pipeline is not None:
                raise ValueError("previous_preview_cleanup_pending")
            pipeline = bridge = executor = None
            control_cache = None
            try:
                from .teleop_pipeline import OfflinePipeline
                from .teleop_executor import OfflineBus, OfflineExecutor, ReferenceExecutor
                from .teleop_bridge import PreviewBridge
                from .teleop_output import ControlStateCache, RobotReferenceBus, verify_motion_player_stopped
                if mode == "live":
                    (self.motion_player_probe or verify_motion_player_stopped)()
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
                    bridge = self.bridge_factory(live=True) if self.bridge_factory else PreviewBridge(live=True)
                    control_cache = ControlStateCache(
                        clock_id=self.clock_id, clock=self.clock,
                        mode_age_ns=5_000_000_000, estop_age_ns=500_000_000)
                    self.control_cache = control_cache
                    self.last_external_command_ns = None
                    self.live_started_ns = self.clock()
                    self.motion_player_probe_sample = (True, self.clock())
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
                                and self.clock() - self.last_external_command_ns < 1_000_000_000):
                            return {"confirmed": False, "reason": "external_arm_command_active_during_stop"}
                        return {"confirmed": True, "strategy": "a3_t3d0_cut_velocity_verified",
                                "max_joint_velocity_rad_s": ack.get("max_joint_velocity_rad_s")}
                    if self.bus_factory is not None:
                        bus = self.bus_factory(bridge=bridge, observe=self._live_observation,
                                               stop_strategy=verified_a3_cut_stop,
                                               clock_id=self.clock_id, lock_path=self.lock_path)
                    else:
                        bus = RobotReferenceBus(
                            publish=bridge.send_arm_reference,
                            observe=self._live_observation,
                            stop_strategy=verified_a3_cut_stop,
                            clock_id=self.clock_id,
                            clock=self.clock,
                            lock_path=self.lock_path,
                            max_observation_age_ns=5_000_000_000)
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
                    self.last_result = None
                    self.first_rejection = None
                    self.last_accepted_result = None
                    self.last_installed_result = None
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
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError("duplicate_input_field")
            result[key] = value
        return result

    def receive_json(self, raw):
        with self.lock:
            if not self.running:
                return
            try:
                if not isinstance(raw, str) or len(raw.encode()) > MAX_WIRE_BYTES:
                    raise ValueError("invalid_input_size")
                value = json.loads(raw, object_pairs_hook=self._unique)
                previous_epoch = self.pipeline.session.mapping_epoch
                previous_generation = self.pipeline.session.generation
                self.pipeline.receive(value)
                if isinstance(value.get("received_monotonic_ns"), int):
                    self.trace.observe("source_to_session", self.clock()-value["received_monotonic_ns"])
                if self.pipeline.session.generation != previous_generation:
                    self.trace.event("session_transition", generation=self.pipeline.session.generation,
                        reason=self.pipeline.session.reason, sequence=value.get("sequence"))
                if self.pipeline.session.mapping_epoch != previous_epoch:
                    self.first_rejection = None
                # Every edge is processed before simulated output can resume.
                if not self.pipeline.session.engaged:
                    self.executor.pause("operator_not_engaged")
            except Exception:
                self.pipeline.session.pause("invalid_input")
                self.executor.pause("invalid_input")
                raise

    def _robot_feedback(self, value):
        from .teleop_kinematics import JOINT_NAMES, WAIST_NAMES
        groups = value["groups"]
        def ordered(group, names):
            if len(group["name"]) != len(group["position"]) or len(set(group["name"])) != len(group["name"]):
                raise ValueError("invalid_joint_feedback")
            mapping = dict(zip(group["name"], group["position"]))
            return [mapping[name] for name in names]
        arm, waist = groups["arm"], groups["waist"]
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
                elif kind == "mode" and self.control_cache is not None:
                    stamp = event.get("received_ns")
                    if stamp is None:
                        stamp = self.clock()
                    old = self.control_cache.samples.get("mode")
                    if old is None or stamp > old[1]:
                        self.control_cache.update_mode(event.get("value"), received_ns=stamp)
                elif kind == "estop" and self.control_cache is not None:
                    stamp = event.get("received_ns")
                    if stamp is None:
                        stamp = self.clock()
                    old = self.control_cache.samples.get("estop")
                    if old is None or stamp > old[1]:
                        self.control_cache.update_estop(event.get("value"), received_ns=stamp)
                elif kind == "authority" and self.mode == "live":
                    stamp = event.get("received_ns")
                    if stamp is None:
                        stamp = self.clock()
                    stopped = bool(event.get("motion_player_stopped"))
                    self.motion_player_probe_sample = (stopped, stamp)
                    if not stopped:
                        self.pipeline.session.pause("motion_player_active_detected")
                        self.executor.pause("motion_player_active_detected")
                elif kind == "external_command" and self.mode == "live":
                    self.last_external_command_ns = self.clock()
                    self.pipeline.session.pause("external_arm_command_detected")
                    self.executor.pause("external_arm_command_detected")
                else:
                    raise ValueError("preview_bridge_overflow_or_fault")
            self.trace.observe("input_feedback_batch", self.clock()-batch_start)
            if events:
                self.trace.event("bridge_batch", count=len(events),
                    source_sequence=self.pipeline.session.latest["sequence"] if self.pipeline.session.latest else None)
            self.bridge.check()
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
            intent = session.intent()
            if intent is None:
                self.executor.pause("operator_not_engaged")
            else:
                try:
                    feedback = self.pipeline._feedback_for_mapping()
                except ValueError as exc:
                    session.pause(str(exc))
                    self.executor.pause(str(exc))
                    feedback = None
                if feedback is not None:
                    if self.mode == "live":
                        obs = self._live_observation()
                        mode_name = "MOTION" if obs.motion is True else "UNKNOWN"
                        controller_free = (obs.external_writer_absent is True and obs.motion_player_stopped is True)
                        context = ExecutionContext(intent[0], feedback.joints, feedback.received_ns,
                            feedback.epoch, mode_name, obs.estop, controller_free, True)
                    else:
                        context = ExecutionContext(intent[0], feedback.joints, feedback.received_ns,
                            feedback.epoch, "MOTION", False, True, True)
                    install_start = self.clock()
                    with self.executor.lock:
                        self.trace.observe("executor_lock_wait", self.clock()-install_start)
                        if self.executor.state == "fault":
                            session.pause(self.executor.reason)
                        elif session.accepts_inflight(intent[0]):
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
                        session.pause(str(exc))
                        self.executor.pause(str(exc))
                    if session.engaged and not self.background:
                        self.executor.tick()
                    elif not session.engaged:
                        self.executor.pause("operator_not_engaged")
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

    def _run(self):
        while not self.cancel.wait(.005):
            try:
                self.step()
            except Exception as exc:
                with self.lock:
                    self.error = str(exc)
                    self.trace.event("card_fault", error=str(exc)[:160])
                    self.trace.freeze("card_fault", error=str(exc)[:160])
                    self.pipeline.session.pause("preview_fault")
                    self.executor.pause("preview_fault")
                self.cancel.set()
                break
        if self.error:
            # Do not acquire management here: an external stop may own it while
            # joining this thread. Cleanup is idempotent and stop can repeat it.
            with self.lock:
                self.running = False
                pipeline, bridge, executor = self.pipeline, self.bridge, self.executor
            try:
                self._close_resources(executor, bridge, pipeline)
            except Exception as exc:
                self.error += "; cleanup: " + str(exc)
            else:
                with self.lock:
                    if self.pipeline is pipeline:
                        self.pipeline = self.bridge = self.executor = self.thread = None

    def stop(self):
        self.cancel.set()
        with self.management:
            with self.lock:
                self.running = False
                thread = self.thread
                pipeline, bridge, executor = self.pipeline, self.bridge, self.executor
            if thread and thread is not threading.current_thread():
                thread.join(4.)
                if thread.is_alive():
                    raise RuntimeError("preview_thread_stop_unconfirmed")
            self._close_resources(executor, bridge, pipeline)
            with self.lock:
                self.pipeline = self.bridge = self.executor = self.thread = None
                self.control_cache = None
                self.live_started_ns = None
                self.motion_player_probe_sample = None
                self.input_topic = None
                self.mode = self.default_mode

    def info(self):
        with self.lock:
            live = self.mode == "live"
            output_active = bool(live and self.running and self.executor is not None
                                 and self.executor.lease is not None and self.executor.has_emitted)
            tool = self.get_tool()
            return {"state": "error" if self.error else "ready" if self.running else "idle",
                    "error": self.error, "mode": self.mode, "output_active": output_active,
                    "physical_confirmed": False, "authority_released": None,
                    "preview_only": not live, "last_result": self.last_result,
                    "first_rejection": self.first_rejection,
                    "last_accepted_result": self.last_accepted_result,
                    "last_installed_result": self.last_installed_result,
                    "session": self.pipeline.session.info() if self.pipeline else None,
                    "reference_executor": self.executor.status() if self.executor else None,
                    "timing_trace": self.trace.snapshot(),
                    "topic_in": tool["topic_in"],
                    "topic_out": tool["topic_out"]}
