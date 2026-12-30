"""G1 standalone arm IK or an external joint stream, with a single SDK owner."""
import json
import logging
from pathlib import Path
import threading
import time
import xml.etree.ElementTree as ET

from common.control import ControlSink, Outcome, Verdict, parse_descriptor
from common.motion.protocol import vector
from arm_sdk import ArmSdkChannel, JointStream, RAMP_HZ, ramp_weights
from arm_stream import (GravityCompensation, LOCKED_MOTOR_IDS, LOCKED_NAMES,
                        MOTOR_IDS, load_arm_profile)
from arm_playback import ApplyRejected, CHECK_TTL_S, LocalMotion, add_tools
from g1_joints import NAMES

log = logging.getLogger(__name__)

MODELS = {"g1_23": ("g1_23dof.urdf", 5), "g1_29": ("g1_model.urdf", 7)}
HZ = 30
NOMINAL_SPEED = 0.3
STEP = NOMINAL_SPEED / HZ
WATCHDOG_MS = 250
ARM_PROFILE = Path(__file__).parent / "motion" / "body23_fixed_hand.json"


def validate_config(cfg):
    plugins = cfg["plugins"]
    if not plugins.get("state", {}).get("enabled"):
        raise ValueError("arm_servo requires state for joints feedback")
    if plugins["arm_servo"].get("dry_run", True) is False:
        if not plugins.get("loco", {}).get("enabled"):
            raise ValueError("live arm_servo requires loco FSM feedback")


class ArmOwnership:
    """Serialize SDK claims. Teleop may claim from a worker outside bundle dispatch."""

    def __init__(self, card, arm, servos):
        self.card = card
        self.peers = [p for p in [arm, *servos] if p is not None and p is not card]
        self.claim = threading.Lock()
        self.reserved = threading.Event()

    def busy(self):
        # Never take the card lock under the teleop stream lock.
        return self.reserved.is_set() or self.card.sdk_busy.is_set()

    def dispatch(self, plugin, action, args):
        if plugin is self.card:
            claiming = action in ("start", "resume", "confirm_takeover")
        elif any(plugin is peer for peer in self.peers):
            claiming = action in ("start", "resume", "execute", "release", "finish")
        else:
            claiming = False
        if not claiming:
            return plugin.dispatch(action, args)
        if not self.claim.acquire(blocking=False):
            return {"error": "arm takeover in progress"}
        try:
            if plugin is self.card:
                # Reserve before inspecting the stream under its own lock. Its
                # claim path only reads the event, avoiding a lock inversion.
                self.reserved.set()
                if action != "confirm_takeover" and self.card.dry:
                    return plugin.dispatch(action, args)
                for peer in self.peers:
                    if peer.occupies_arms():
                        return {"error": f"{peer.PREFIX} owns arms, release it first"}
            elif self.busy():
                return {"error": "arm_servo owns arms, stop it first"}
            return plugin.dispatch(action, args)
        finally:
            if plugin is self.card:
                self.reserved.clear()
            self.claim.release()


def model_descriptor(model, topic):
    filename, n = MODELS[model]
    xml = (Path(__file__).parent / "resource" / filename).read_text(encoding="utf-8")
    root = ET.fromstring(xml)
    if model == "g1_29":
        # LowState carries no finger angles. Preserve the nominal hand geometry
        # as a rigid assembly, so IK does not repel the wrist from its own fingers.
        for joint in root.findall("joint"):
            if "_hand_" in joint.attrib["name"] and joint.get("type") == "revolute":
                joint.set("type", "fixed")
                for tag in ("axis", "limit"):
                    joint.remove(joint.find(tag))
        xml = ET.tostring(root, encoding="unicode")
    ids = tuple(base + i for base in (15, 22) for i in range(n))
    names = [NAMES[i] for i in ids]
    limits = [root.find(f"./joint[@name='{name}']/limit") for name in names]
    descriptor = {
        "control_interface": "motus.control/1", "mode": "joint_position",
        "dof": len(ids), "joint_names": names, "frame": "torso_link", "urdf_topic": topic,
        "units": {"angle": "rad", "time": "s"},
        "groups": [dict(name=k, resource=k, offset=i*n, count=n, unit="rad")
                   for i, k in enumerate(("arm_l", "arm_r"))],
        "limits": {"lower": [float(j.attrib["lower"]) for j in limits],
                   "upper": [float(j.attrib["upper"]) for j in limits],
                   "max_velocity": [2 * NOMINAL_SPEED] * len(ids), "max_delta_per_step": [STEP] * len(ids)},
        "rate": dict(expected_hz=HZ, max_hz=HZ, watchdog_ms=WATCHDOG_MS,
                     max_obs_age_ms=WATCHDOG_MS, max_command_ttl_ms=WATCHDOG_MS),
        "force_torque": None,
    }
    return ids, xml, descriptor


def _in_bounds(values, desc):
    return all(lo <= v <= hi for v, lo, hi in zip(values, desc.lower, desc.upper))


class _ArmSink(ControlSink):
    """G1 joint targets must be legal even before slew limiting."""

    def _clamp_step(self, values):
        if not _in_bounds(values, self.descriptor):
            # Preserve the illegal target for ControlSink's hard-limit rejection.
            return values, []
        return super()._clamp_step(values)

    def submit(self, message):
        try:
            return super().submit(message)
        except ApplyRejected as exc:
            # The failed callback left the applied baseline and watchdog intact.
            return self._count(Outcome(Verdict.REJECTED, str(exc)))


class G1ArmServo:
    PREFIX = "arm_servo"

    def __init__(self, cfg, namespace, executor, low_state, get_fsm):
        self.model = cfg.get("model", "g1_23")
        if self.model not in MODELS or type(cfg.get("dry_run", True)) is not bool:
            raise ValueError("Expected g1_23 or g1_29 and boolean dry_run")
        # Even a legacy live profile must not claim arms on project restart.
        self.dry = True
        self.enable_motion = False
        self.ids, self.xml, self.raw = model_descriptor(self.model, f"/{namespace}/arm_servo/urdf")
        self.desc = parse_descriptor(self.raw)
        self.executor, self.low_state, self.get_fsm = executor, low_state, get_fsm
        self.lock = threading.RLock()
        self.interrupt = threading.Event()
        # Lock-free for the teleop callback. Covers open through successful
        # handback, including ramp waits, failures and explicit stop retries.
        self.sdk_busy = threading.Event()
        self.node = self.sub = self.channel = self.sink = None
        self.topic = self.error = ""
        self.frames = self.generation = 0
        self.observation_floor = 0
        self.last_input_ns = None
        self._external_frame = None
        self.live_floor = None
        self.watchdog_state = None
        self.paused = self.releasing = False
        self.last = None
        self.joints_topic = f"/{namespace}/state/joints"
        self.local = False
        self.gravity = None
        self.motion = LocalMotion(self) if self.model == "g1_23" else None

    @property
    def active(self):
        return self.local or bool(self.topic)

    def occupies_arms(self):
        # Pause keeps the SDK channel. Only successful handback releases it.
        with self.lock:
            return self.channel is not None or self.sdk_busy.is_set()

    def get_tool(self):
        tool = {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "title": "G1 Arm Servo",
            # Persistent gear settings are never accepted as start parameters.
            # Keep config out of the functions expanded for decision_core.
            "configSchema": {"type": "object", "properties": {
                "enable_motion": {"type": "boolean", "default": False,
                                  "title": "真机运动使能",
                                  "description": "默认 No 空跑。启动前保存 Yes，启动后在卡片选择「确认接管双臂」并执行。每次启动都要重新确认。"},
            }},
            "description": f"G1 {self.model} 双臂关节位置，先左后右，弧度。以实时查询的 dry_run 和 owns_arms 为准",
            "topic_in": [{"format": "control/joint", "desc": f"外部关节流 {len(self.ids)} joints, rad"}],
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {"action": {"type": "string", "enum": ["info", "start", "pause", "resume", "stop", "config"]},
                               "input_topic": {"type": "string"}},
                "x-is-dangerous": True, "x-resource": ["arm_l", "arm_r"],
                # Only x-action-params entries become decision_core tools.
                # Lifecycle, config and operator takeover must stay out.
                "x-action-params": {"info": {"params": [], "description": "查看运行模式和接管状态"},
                                    "pause": {"params": [], "description": "暂停双臂"},
                                    "resume": {"params": [], "description": "恢复双臂"}},
                "x-hooks": {k: {"action": "pause"} for k in ("on_interrupt_motion", "on_interrupt_all")},
            },
        }

        if self.motion:
            add_tools(tool)
        # The canvas renders action.enum, including actions hidden from the
        # agent. Keep confirmation last so it cannot be the initial selection.
        actions = tool["inputSchema"]["properties"]["action"]
        actions["enum"].append("confirm_takeover")
        actions["oneOf"] = [
            {"const": name, "title": "确认接管双臂（真机）" if name == "confirm_takeover" else name}
            for name in actions["enum"]
        ]
        for name, field in tool["configSchema"]["properties"].items():
            tool["inputSchema"]["properties"][name] = {
                k: v for k, v in field.items() if k != "default"}
        return tool

    def start(self):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        node = Node("g1_arm_servo")
        try:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            pub = node.create_publisher(String, self.raw["urdf_topic"], qos)
            pub.publish(String(data=self.xml))
            node.create_timer(.025, self.tick)
            self.executor.add_node(node)
            self.node = node
        except Exception:
            node.destroy_node()
            raise

    def _subscribe(self, topic, generation):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        receive = self.motion.observe if self.local else self.receive
        return self.node.create_subscription(
            String, topic, lambda msg: receive(msg.data, generation),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _feedback(self):
        return self._checked_feedback(self.low_state.snapshot())

    def _checked_feedback(self, sample):
        if sample is None or not 0 <= time.monotonic_ns() - sample.sampled_ns <= 200_000_000:
            raise RuntimeError("stale arm feedback")
        motors = sample.message.motor_state
        if any(bool(motors[i].mode) != (i in self.ids) for i in range(15, 29)):
            raise RuntimeError("arm motor modes do not match selected model")
        q = tuple(float(motors[i].q) for i in self.ids)
        if not _in_bounds(q, self.desc):
            raise RuntimeError("invalid measured angles")
        if not self.dry:
            fsm = self.get_fsm()
            if fsm.get("fsm_id") != 500 or not 0 <= time.time() - fsm.get("ts", 0) <= .5:
                raise RuntimeError("missing or incompatible G1 FSM")
        return q

    def _new_gravity(self):
        profile, _, model_path, limits, torque = load_arm_profile(ARM_PROFILE)
        if (self.ids != MOTOR_IDS or profile["arm_joint_names"] != list(self.desc.joint_names)
                or limits != list(zip(self.desc.lower, self.desc.upper))
                or profile.get("runtime_baseline") != "fresh_low_state"
                or profile.get("locked_joint_names") != list(LOCKED_NAMES)
                or tuple(NAMES[i] for i in LOCKED_MOTOR_IDS) != LOCKED_NAMES):
            raise ValueError("incompatible G1_23 arm calibration")
        if any(not 0 < limit <= 5. for limit in torque):
            raise ValueError("invalid G1_23 feedforward limit")
        # Freeze the same 12 leg joints and waist yaw (motor 12) as arm_stream.
        sample = self.low_state.snapshot()
        self._checked_feedback(sample)
        motors = sample.message.motor_state
        locked = vector([float(motors[i].q) for i in LOCKED_MOTOR_IDS], len(LOCKED_NAMES), "body_q")
        profile["locked_joints"] = dict(zip(LOCKED_NAMES, locked))
        model = GravityCompensation(profile, model_path)

        def gravity(q):
            tau = vector(model(q), len(torque), "gravity_tau")
            if any(abs(t) > limit for t, limit in zip(tau, torque)):
                raise ValueError("gravity_torque_limit")
            return tau

        return gravity

    def _write(self, q, weight, *, valid_until=None):
        tau = None
        if not self.releasing:
            if self.gravity is not None:
                try:
                    tau = self.gravity(q)
                except Exception as exc:
                    raise RuntimeError(f"arm gravity failed: {exc}") from exc
            # Check a fresh observation and cancellation after the calculation.
            measured = self._feedback()
            if any(abs(a-b) > .1 for a, b in zip(q, measured)):
                raise RuntimeError("arm tracking error")
            if self.interrupt.is_set():
                raise RuntimeError("arm stream interrupted")
            if valid_until is not None and time.monotonic() >= valid_until:
                raise RuntimeError("arm playback deadline missed before SDK write")
        if self.gravity is None:
            written = self.channel.publish_servo_position(q, weight=weight)
        else:
            # During handback keep the last feedforward and ramp the shared
            # weight down. A failed model must never prevent stop or its retry.
            written = self.channel.publish_stream(q, tau, weight=weight)
        if not written:
            raise RuntimeError("rt/arm_sdk write failed")

    def _ramp(self, start, end, duration):
        up = end > start
        for weight in ramp_weights(start, end, duration):
            if up:
                if self.interrupt.is_set():
                    raise RuntimeError("arm takeover interrupted")
                deadline = time.monotonic() + CHECK_TTL_S
                target = self._feedback()
                self._write(target, weight, valid_until=deadline)
                self.last = target
            else:
                self._write(self.last, weight)
            time.sleep(1 / RAMP_HZ)

    def _apply(self, values, gripper):
        # Only called synchronously by the external sink after it has validated
        # the frame. A slow LowState read must not outlive either timestamp.
        try:
            frame = self._external_frame
            if frame is None:
                raise RuntimeError("missing external arm frame")
            now = time.monotonic()
            wall_ms = time.time_ns() / 1_000_000
            remaining_ms = min(frame["ttl_ms"],
                               frame["stamp_ms"] + frame["ttl_ms"] - wall_ms,
                               frame["obs_stamp_ms"] + self.desc.max_obs_age_ms - wall_ms)
            self._apply_step(values, valid_until=now + remaining_ms / 1000)
        except RuntimeError as exc:
            self.paused = True
            log.error("arm_servo fault pause: %s", exc)
            raise ApplyRejected(str(exc)) from exc

    def _apply_step(self, values, *, valid_until=None):
        if self.interrupt.is_set():
            raise RuntimeError("arm stream interrupted")
        if self.dry:
            self._feedback()
        else:
            self._write(values, 1., valid_until=valid_until)
        self.last = values
        self.frames += 1
        if self.watchdog_state:
            log.warning("arm_servo resumed from %s on valid command", self.watchdog_state)
            self.watchdog_state = None

    def _hold(self):
        if not self.watchdog_state:
            self.watchdog_state = "holding"
            self.error = "command watchdog: holding last target"
            log.warning("arm_servo holding last target, valid input will resume motion")

    def _stand_down(self):
        # Finite IK moves have idle gaps. Do not drop a load or reset sequence
        # history. Require a new observation after escalation before resuming.
        self.watchdog_state = "stood_down"
        self.observation_floor = time.time_ns() // 1_000_000
        self.error = "watchdog escalated: waiting for fresh observation and command"
        log.warning("arm_servo %s, retaining arms until stop", self.error)

    def _listen(self, topic):
        self._feedback()
        self.generation += 1
        self.local = not topic or topic == self.joints_topic
        if self.local:
            self.motion.skeleton = None
            self.sub = self._subscribe(topic, self.generation) if topic else None
            self.topic, self.paused, self.error = topic, False, ""
            self.watchdog_state = None
            return
        self.sink = self.new_sink(self._apply, self.last)
        # Seed the first step at takeover and resume. Pause retains the last
        # commanded position even if the measured joints have drifted.
        self.sub = self._subscribe(topic, self.generation)
        self.watchdog_state = None
        self.topic, self.paused, self.error = topic, False, ""

    def new_sink(self, apply, baseline):
        sink = _ArmSink(
            self.desc, apply, on_watchdog=self._hold, on_abort=self._stand_down,
            require_observation=True, require_live_lease=True, max_ttl_ms=WATCHDOG_MS,
            clock=lambda: time.monotonic_ns() // 1_000_000,
            future_tolerance_ms=50, min_stamp_ms=time.time_ns() // 1_000_000)
        sink.rebase(baseline)
        return sink

    def _detach(self):
        self.generation += 1
        if self.motion:
            self.motion.cancel()
            self.motion.skeleton = None
        self.sink = None
        self.watchdog_state = None
        if self.sub is not None:
            self.node.destroy_subscription(self.sub)
            self.sub = None

    def _release(self):
        self.releasing = True
        self._detach()
        if self.channel is not None:
            JointStream.handback(self.channel, self._ramp, retryable=True, active=self.active)
            self.channel = None
        self.gravity = None
        self.sdk_busy.clear()
        self.topic, self.paused, self.last = "", False, None
        self.local = False
        self.releasing = False

    def _configure(self, args):
        enabled = args.get("enable_motion")
        if type(enabled) is not bool:
            raise ValueError("set enable_motion to a boolean in the canvas gear")
        # Agent Core replays the saved gear before start AND manual calls.
        # Yes only permits confirmation for a session started with that gear.
        if self.active and enabled and not self.enable_motion:
            raise ValueError("save Yes before starting intelligent control")
        self.enable_motion = enabled
        if not enabled and not self.dry:
            self._switch_mode(False)

    def _confirm_takeover(self, args):
        if "_trace_id" in args or "concurrent" in args or "enable_motion" in args:
            raise ValueError("operator confirmation required on the arm_servo card")
        if not self.active or not self.enable_motion:
            raise ValueError("save Yes before starting intelligent control, then confirm on the card")
        if not self.dry:
            raise ValueError("arms already under control")
        if self.motion and self.motion.job:
            raise ValueError("wait for the standalone job to finish")
        if self.get_fsm is None:
            raise ValueError("live arm_servo requires loco FSM feedback")
        if self.paused or self.interrupt.is_set():
            raise ValueError("resolve pause or fault in dry run before enabling motion")
        if (self.last_input_ns is not None and
                time.monotonic_ns() - self.last_input_ns < WATCHDOG_MS * 1_000_000):
            raise ValueError("wait for the IK stream to stop before enabling motion")
        self._switch_mode(True)

    def _switch_mode(self, live):
        # Fence callbacks from the old subscription and never reuse a simulated
        # target as the physical ramp baseline. A failed release remains retryable.
        topic, local = self.topic, self.local
        self._release()
        self.paused, self.dry = True, not live
        self.frames = 0
        self.error = ""
        self.live_floor = None
        try:
            self.last = self._feedback()
            if live:
                if local:
                    self.gravity = self._new_gravity()
                    # Validate before opening the SDK, including cold RNEA.
                    self.gravity(self.last)
                    self.last = self._feedback()
                    if self.interrupt.is_set():
                        raise RuntimeError("arm takeover interrupted")
                self._takeover()
                self.live_floor = time.time_ns() // 1_000_000
            if self.interrupt.is_set():
                if live:
                    raise RuntimeError("arm takeover interrupted")
                self.topic, self.local = topic, local
                return
            self._listen(topic)
        except Exception:
            self._release()
            self.topic, self.paused, self.dry = topic, True, True
            self.local = local
            self.live_floor = None
            if live and not self.interrupt.is_set():
                try:
                    self.last = self._feedback()
                    self._listen(topic)
                except Exception:
                    log.exception("arm_servo could not restore dry run, remaining paused")
            raise
        log.warning("arm_servo mode switched dry_run=%s owns_arms=%s", self.dry, self.channel is not None)

    def _takeover(self):
        self.sdk_busy.set()
        self.channel = ArmSdkChannel(grippers=False, driven_arm_ids=self.ids,
                                     low_state=self.low_state)
        JointStream.takeover(self.channel, self._ramp)

    def dispatch(self, action, args):
        if action in ("get_pose", "draw", "follow_path"):
            if not self.motion:
                return {"ok": False, "error": "standalone IK requires g1_23"}
            return self.motion.dispatch(action, args)
        if action == "interrupt":
            # A new user turn may interrupt an already completed ACP action.
            # No local writer exists in that case. Active work still latches pause.
            if self.local:
                with self.lock:
                    if self.local and not self.motion.job and not self.paused and not self.releasing:
                        return {"ok": True, "stopped": False}
                    self.interrupt.set()
            action = "pause"
        # The takeover ramp holds the session lock. Signal cancellation first.
        if action in ("pause", "stop"):
            self.interrupt.set()
        with self.lock:
            try:
                if self.releasing and action != "stop":
                    raise RuntimeError("handback incomplete, retry stop")
                if action == "config":
                    self._configure(args)
                elif action == "confirm_takeover":
                    self._confirm_takeover(args)
                elif action == "start":
                    if self.active or self.channel is not None:
                        raise RuntimeError("stop existing session first")
                    # A start parameter alone can never grant permission.
                    if "enable_motion" in args:
                        if type(args["enable_motion"]) is not bool:
                            raise ValueError("enable_motion must be boolean")
                        if not args["enable_motion"]:
                            self.enable_motion = False
                    topics = args.get("input_topics", [])
                    if isinstance(topics, dict):
                        topics = list(topics.values())
                    # A single writer is required for this dual-arm stream.
                    if not isinstance(topics, (list, tuple)) or len(topics) > 1:
                        raise ValueError("connect one control/joint topic")
                    topic = args.get("input_topic", topics[0] if topics else "")
                    if topics and topic != topics[0]:
                        raise ValueError("conflicting input topics")
                    if (not isinstance(topic, str) or (topic and not topic.startswith("/"))
                            or (topics and not topic)
                            or self.node is None or (not self.motion and topic in ("", self.joints_topic))):
                        raise ValueError("start ROS and connect a single valid input or use standalone G1-23")
                    self.dry = True
                    self.interrupt.clear()
                    self.last = self._feedback()
                    self.frames = 0
                    self.live_floor = self.last_input_ns = None
                    try:
                        self._listen(topic)
                        log.warning("arm_servo started dry_run=%s standalone=%s", self.dry, self.local)
                    except Exception:
                        self._release()
                        raise
                elif action == "pause" and self.active and (not self.paused or self.sink is not None):
                    log.warning("arm_servo paused")
                    self.paused = True
                    self._detach()
                elif action == "resume":
                    if not self.active or not self.paused or (self.channel and self.channel.weight != 1):
                        raise RuntimeError("no paused session to resume")
                    self._detach()
                    self.interrupt.clear()
                    if self.last is None:
                        self.last = self._feedback()
                    self._listen(self.topic)
                    log.warning("arm_servo resumed by operator")
                elif action == "stop":
                    active = self.active or self.channel is not None
                    self._release()
                    self.enable_motion = False
                    self.dry = True
                    if active:
                        log.warning("arm_servo stopped, arms released")
                elif action not in ("pause", "info"):
                    return None
            except Exception as exc:
                self.error = str(exc)
                log.error("arm_servo %s failed: %s", action, exc)
                return dict(state="error", message=self.error)
            state = "paused" if self.paused else self.watchdog_state or ("running" if self.active else "idle")
            job = self.motion.job if self.motion else None
            return dict(state=state, enable_motion=self.enable_motion,
                        standalone=self.local, active_action_id=job.ident if job else None,
                        sent_frames=job.sent if job else None,
                        input=self.topic, owns_arms=self.channel is not None, dry_run=self.dry, model=self.model, accepted_frames=self.frames,
                        control_interface=self.raw, last_error=self.error,
                        sink=self.sink.stats() if self.sink else None)

    def receive(self, data, generation):
        with self.lock:
            if self.local or self.interrupt.is_set() or self.paused or generation != self.generation or self.sink is None:
                return
            try:
                self.last_input_ns = time.monotonic_ns()
                self.sink.tick()
                if not self.paused:
                    command = json.loads(data)
                    if self.live_floor is not None and isinstance(command, dict):
                        stamp = command.get("obs_stamp_ms")
                        if type(stamp) not in (int, float) or stamp <= self.live_floor:
                            self.error = "waiting for post-takeover observation"
                            return
                    if self.watchdog_state == "stood_down" and isinstance(command, dict):
                        stamp = command.get("obs_stamp_ms")
                        if type(stamp) not in (int, float) or stamp <= self.observation_floor:
                            self.error = "waiting for post-watchdog observation"
                            return
                    self._external_frame = command
                    try:
                        outcome = self.sink.submit(command)
                    finally:
                        self._external_frame = None
                    self.error = outcome.reason
            except Exception as exc:
                self.paused, self.error = True, str(exc)
                log.error("arm_servo fault pause: %s", exc)

    def tick(self):
        with self.lock:
            if self.local and not self.paused and not self.releasing and not self.motion.job:
                try:
                    self._feedback()
                except Exception as exc:
                    self.paused, self.error = True, str(exc)
                    self.interrupt.set()
                    self._detach()
                    log.error("arm_servo idle feedback fault: %s", exc)
            elif self.local:
                if self.sink is not None and not self.paused:
                    self.sink.tick()
            elif self.sink is not None and not self.paused:
                try:
                    self._feedback()
                    self.sink.tick()
                except Exception as exc:
                    self.paused, self.error = True, str(exc)
                    log.error("arm_servo fault pause: %s", exc)

    def stop(self):
        # Bundle shutdown cannot retry like an explicit dispatch("stop").
        self.interrupt.set()
        with self.lock:
            try:
                self._release()
                self.enable_motion = False
                self.dry = True
            except Exception:
                log.exception("arm_servo shutdown handback failed, verify robot before reuse")
                if self.channel is not None:
                    try:
                        self.channel.close()
                    except Exception:
                        log.exception("arm_servo channel close failed")
                    self.channel = None
            if self.node is not None:
                try:
                    self.executor.remove_node(self.node)
                except Exception:
                    log.exception("arm_servo executor cleanup failed")
                try:
                    self.node.destroy_node()
                except Exception:
                    log.exception("arm_servo node cleanup failed")
                self.node = None
