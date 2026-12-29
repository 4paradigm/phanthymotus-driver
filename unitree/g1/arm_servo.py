"""ActuCore IK joint stream for G1. Bundle startup only publishes the model."""
import json
import math
from pathlib import Path
import threading
import time
import xml.etree.ElementTree as ET

from common.control import ControlSink, parse_descriptor
from arm_sdk import ArmSdkChannel, HANDBACK_S, RAMP_HZ, TAKEOVER_S
from g1_joints import NAMES

MODELS = {"g1_23": ("g1_23dof.urdf", 5), "g1_29": ("g1_model.urdf", 7)}
HZ = 30
STEP = 0.3 / HZ
WATCHDOG_MS = 250


def validate_config(cfg):
    plugins = cfg["plugins"]
    if not plugins.get("state", {}).get("enabled"):
        raise ValueError("arm_servo requires state for joints feedback")
    if plugins["arm_servo"].get("dry_run", True) is False:
        if not plugins.get("loco", {}).get("enabled"):
            raise ValueError("live arm_servo requires loco FSM feedback")
        if (cfg.get("teleop_control", {}).get("enabled") or
                any(plugins.get(k, {}).get("enabled") for k in ("servo", "servo_eef", "arm"))):
            raise ValueError("live arm_servo requires exclusive arms: disable teleop_control, arm, servo and servo_eef")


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
                   "max_velocity": [0.6] * len(ids), "max_delta_per_step": [STEP] * len(ids)},
        "rate": dict(expected_hz=HZ, max_hz=HZ, watchdog_ms=WATCHDOG_MS,
                     max_obs_age_ms=250, max_command_ttl_ms=WATCHDOG_MS),
        "force_torque": None,
    }
    return ids, xml, descriptor


class G1ArmServo:
    PREFIX = "arm_servo"

    def __init__(self, cfg, namespace, executor, low_state, get_fsm):
        self.model = cfg.get("model", "g1_23")
        self.dry = cfg.get("dry_run", True)
        if self.model not in MODELS or type(self.dry) is not bool:
            raise ValueError("Expected g1_23 or g1_29 and boolean dry_run")
        self.ids, self.xml, self.raw = model_descriptor(self.model, f"/{namespace}/arm_servo/urdf")
        self.desc = parse_descriptor(self.raw)
        self.executor, self.low_state, self.get_fsm = executor, low_state, get_fsm
        self.lock = threading.RLock()
        self.interrupt = threading.Event()
        self.node = self.sub = self.channel = self.sink = None
        self.topic = self.error = ""
        self.frames = self.generation = 0
        self.paused = self.releasing = False
        self.last = None

    def occupies_arms(self):
        # Pause keeps the SDK channel. Only successful handback releases it.
        with self.lock:
            return self.channel is not None

    def get_tool(self):
        return {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "title": "G1 Arm Servo" + (" (dry run)" if self.dry else ""),
            "description": f"G1 {self.model} 双臂关节位置，先左后右，弧度。dry_run={self.dry}",
            "topic_in": [{"format": "control/joint", "desc": f"{len(self.ids)} joints, rad"}],
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {"action": {"type": "string", "enum": ["info", "start", "pause", "resume", "stop"]},
                               "input_topic": {"type": "string"}},
                "x-is-dangerous": True, "x-resource": ["arm_l", "arm_r"],
                "x-action-params": {"pause": {"params": [], "description": "暂停双臂"},
                                    "resume": {"params": [], "description": "恢复双臂"}},
                "x-hooks": {k: {"action": "pause"} for k in ("on_interrupt_motion", "on_interrupt_all")},
            },
        }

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
        return self.node.create_subscription(
            String, topic, lambda msg: self.receive(msg.data, generation),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _feedback(self):
        sample = self.low_state.snapshot()
        if sample is None or not 0 <= time.monotonic_ns() - sample.sampled_ns <= 200_000_000:
            raise RuntimeError("stale arm feedback")
        motors = sample.message.motor_state
        if any(bool(motors[i].mode) != (i in self.ids) for i in range(15, 29)):
            raise RuntimeError("arm motor modes do not match selected model")
        q = tuple(float(motors[i].q) for i in self.ids)
        if not all(lo <= v <= hi for v, lo, hi in zip(q, self.desc.lower, self.desc.upper)):
            raise RuntimeError("invalid measured angles")
        if not self.dry:
            fsm = self.get_fsm()
            if fsm.get("fsm_id") not in (500, 801) or not 0 <= time.time() - fsm.get("ts", 0) <= .5:
                raise RuntimeError("missing or incompatible G1 FSM")
        return q

    def _write(self, q, weight):
        if not self.channel.publish_servo_position(q, weight=weight):
            raise RuntimeError("rt/arm_sdk write failed")

    def _ramp(self, up):
        steps = int(RAMP_HZ * (TAKEOVER_S if up else HANDBACK_S))
        initial = self.channel.weight
        for i in range(1, steps + 1):
            t = i / steps
            if up:
                if self.interrupt.is_set():
                    raise RuntimeError("arm takeover interrupted")
                self.last = self._feedback()
            self._write(self.last, t*t if up else initial*(1-t))
            time.sleep(1 / RAMP_HZ)

    def _apply(self, values, gripper):
        if self.interrupt.is_set():
            raise RuntimeError("arm stream interrupted")
        measured = self._feedback()
        if not self.dry:
            if any(abs(a-b) > .1 for a, b in zip(values, measured)):
                raise RuntimeError("arm tracking error")
            self._write(values, 1.)
        self.last = values
        self.frames += 1

    def _hold(self):
        # IK emits no commands between finite moves. Keep the last position
        # and the sink's sequence history until a fresh frame passes all checks.
        self.error = "command watchdog: holding last target"

    def _listen(self, topic):
        self._feedback()
        self.generation += 1
        self.sink = ControlSink(
            self.desc, self._apply, on_watchdog=self._hold, on_abort=self._hold,
            require_observation=True, require_live_lease=True, max_ttl_ms=WATCHDOG_MS,
            future_tolerance_ms=50, min_stamp_ms=int(time.time()*1000))
        # Seed the first step at takeover and resume. Pause retains the last
        # commanded position even if the measured joints have drifted.
        self.sink.rebase(self.last)
        self.sub = self._subscribe(topic, self.generation)
        self.topic, self.paused, self.error = topic, False, ""

    def _detach(self):
        self.generation += 1
        self.sink = None
        if self.sub is not None:
            self.node.destroy_subscription(self.sub)
            self.sub = None

    def _release(self):
        self.releasing = True
        self._detach()
        if self.channel is not None:
            if self.channel.weight or self.topic:
                self._ramp(False)
            self.channel.close()
            self.channel = None
        self.topic, self.paused, self.last = "", False, None
        self.releasing = False

    def dispatch(self, action, args):
        # The takeover ramp holds the session lock. Signal cancellation first.
        if action in ("pause", "stop"):
            self.interrupt.set()
        with self.lock:
            try:
                if self.releasing and action != "stop":
                    raise RuntimeError("handback incomplete, retry stop")
                if action == "start":
                    if self.topic or self.channel is not None:
                        raise RuntimeError("stop existing session first")
                    topics = args.get("input_topics") or []
                    if isinstance(topics, dict):
                        topics = list(topics.values())
                    topic = args.get("input_topic") or (topics[0] if len(topics) == 1 else "")
                    if not isinstance(topic, str) or not topic.startswith("/") or self.node is None:
                        raise ValueError("connect one absolute control/joint topic and start ROS first")
                    self.interrupt.clear()
                    self.last = self._feedback()
                    self.frames = 0
                    try:
                        if not self.dry:
                            self.channel = ArmSdkChannel(grippers=False, driven_arm_ids=self.ids,
                                                         low_state=self.low_state)
                            self.channel.open()
                            self._ramp(True)
                        self._listen(topic)
                    except Exception:
                        self._release()
                        raise
                elif action == "pause" and self.topic:
                    self.paused = True
                    self._detach()
                elif action == "resume":
                    if not self.topic or not self.paused or (self.channel and self.channel.weight != 1):
                        raise RuntimeError("no paused session to resume")
                    self._detach()
                    self.interrupt.clear()
                    self._listen(self.topic)
                elif action == "stop":
                    self._release()
                elif action not in ("pause", "info"):
                    return None
            except Exception as exc:
                self.error = str(exc)
                return dict(state="error", message=self.error)
            return dict(state="paused" if self.paused else "running" if self.topic else "idle",
                        input=self.topic, dry_run=self.dry, model=self.model, accepted_frames=self.frames,
                        control_interface=self.raw, last_error=self.error,
                        sink=self.sink.stats() if self.sink else None)

    def receive(self, data, generation):
        with self.lock:
            if self.interrupt.is_set() or self.paused or generation != self.generation or self.sink is None:
                return
            try:
                self.sink.tick()
                if not self.paused:
                    command = json.loads(data)
                    # ControlSink checks physical bounds after step clamping.
                    # Do not let clamping hide an out-of-range absolute target.
                    raw = command.get("values") if isinstance(command, dict) else None
                    if isinstance(raw, list) and len(raw) == self.desc.dof:
                        for v, lo, hi in zip(raw, self.desc.lower, self.desc.upper):
                            if type(v) in (int, float) and not lo <= v <= hi:
                                self.error = "target outside joint limits"
                                return
                    outcome = self.sink.submit(command)
                    self.error = outcome.reason
            except Exception as exc:
                self.paused, self.error = True, str(exc)

    def tick(self):
        with self.lock:
            if self.sink is not None and not self.paused:
                try:
                    self._feedback()
                    self.sink.tick()
                except Exception as exc:
                    self.paused, self.error = True, str(exc)

    def stop(self):
        self.interrupt.set()
        with self.lock:
            self._release()
            if self.node is not None:
                self.executor.remove_node(self.node)
                self.node.destroy_node()
                self.node = None
