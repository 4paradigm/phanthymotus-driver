"""T800 bimanual joint-position stream. Only the periodic loop drives the arms."""
from __future__ import annotations

import copy
import json
import math
import threading
import time
from collections import Counter
from pathlib import Path

from arm_actions import add_tools
from arm_paths import IK_ACCEL, IK_JERK, IK_SPEED, MARGIN, MAX_STEP
from arm_playback import LocalMotion
from common.control import ControlSink, parse_descriptor
from control import (
    T800_JOINT_GROUPS, T800_JOINT_NAMES, T800_JOINT_POSITION_LIMITS,
    T800_JOINT_VELOCITY_LIMITS,
)
from teleop_control import DEFAULT_ARM_DAMPING, DEFAULT_ARM_STIFFNESS

ARMS = T800_JOINT_GROUPS["arms"]
NAMES = [T800_JOINT_NAMES[i] for i in ARMS]
LIMITS = [T800_JOINT_POSITION_LIMITS[i] for i in ARMS]
ZERO = [0.0] * len(ARMS)


def _number(value):
    return type(value) in (float, int) and math.isfinite(value)


def _positive(cfg, key, default, ceiling):
    value = cfg.get(key, default)
    if not _number(value) or not 0 < value <= ceiling:
        raise ValueError(f"arm_servo.{key} must be in (0, {ceiling}]")
    return value


def build_descriptor(cfg, *, standalone=False):
    if standalone:
        # Only the preflighted planner can use this private sink. The public
        # descriptor and the externally negotiated stream keep their old limits.
        hz = _positive(cfg, "control_rate_hz", 100, 100)
        speed = min(_positive(cfg, "ik_max_speed_rad_s", IK_SPEED, IK_SPEED), MAX_STEP * hz)
    else:
        hz = _positive(cfg, "expected_hz", 30, 100)
        speed = _positive(cfg, "max_speed_rad_s", 0.5, 1.0)
    velocities = [min(speed, T800_JOINT_VELOCITY_LIMITS[i]) for i in ARMS]
    return {
        "control_interface": "motus.control/1", "mode": "joint_position",
        "joint_names": list(NAMES), "dof": len(ARMS), "frame": "LINK_WAIST_YAW",
        "units": {"angle": "rad", "time": "s"},
        "groups": [
            {"name": side, "resource": side, "offset": offset, "count": 5, "unit": "rad"}
            for side, offset in (("arm_l", 0), ("arm_r", 5))
        ],
        "limits": {
            "lower": [lo for lo, _ in LIMITS], "upper": [hi for _, hi in LIMITS],
            "max_velocity": velocities, "max_delta_per_step": [v / hz for v in velocities],
        },
        "rate": {
            "expected_hz": hz, "max_hz": 100,
            "watchdog_ms": _positive(cfg, "watchdog_ms", 200, 500),
            "max_obs_age_ms": _positive(cfg, "max_obs_age_ms", 300, 600),
        },
        "force_torque": None,
    }


def _valid_positions(values):
    return (isinstance(values, list) and len(values) == len(ARMS)
            and all(_number(q) and lo <= q <= hi for q, (lo, hi) in zip(values, LIMITS)))


def read_arms(snapshot, timeout_ms):
    age = snapshot.get("age_sec")
    stamp = snapshot.get("timestamp_ms")
    if (snapshot.get("stale", True) or not _number(age) or not 0 <= age * 1000 < timeout_ms
            or type(stamp) is not int or stamp <= 0):
        raise ValueError("joint feedback stale")
    by_index = {}
    for joint in snapshot.get("joints", []):
        idx = joint.get("idx")
        if type(idx) is not int or idx in by_index or idx not in range(len(T800_JOINT_NAMES)):
            raise ValueError("invalid joint index")
        by_index[idx] = joint.get("q")
    values = [by_index.get(i) for i in ARMS]
    if not _valid_positions(values):
        raise ValueError("invalid arm feedback")
    return values, stamp


class ArmServoPlugin:
    PREFIX = "arm_servo"

    def __init__(self, config, namespace, ros2, state, group, *, planner=None, dance=None,
                 on_activity=None, notify=None, clock=time.perf_counter, wall=time.time):
        cfg = config["plugins"][self.PREFIX]
        self._raw = build_descriptor(cfg)
        self._raw["urdf_topic"] = f"/{namespace}/arm_servo/urdf"
        self._urdf_pub = None
        self._hz = _positive(cfg, "control_rate_hz", 100, 100)
        if self._hz < self._raw["rate"]["expected_hz"]:
            raise ValueError("control_rate_hz must cover expected_hz")
        self._raw["rate"]["max_hz"] = self._hz
        self._descriptor = parse_descriptor(self._raw)
        self._ik_raw = build_descriptor(cfg, standalone=True)
        self._ik_descriptor = parse_descriptor(self._ik_raw)
        self._ik_accel = _positive(cfg, "ik_max_accel_rad_s2", IK_ACCEL, IK_ACCEL)
        self._ik_jerk = _positive(cfg, "ik_max_jerk_rad_s3", IK_JERK, IK_JERK)
        self._feedback_ms = _positive(cfg, "feedback_timeout_ms", 200, 200)
        self._hold_ms = _positive(cfg, "hold_ms", 200, 500)
        self._lead = _positive(cfg, "max_lead_rad", 0.08, 0.2)
        self._ramp = _positive(cfg, "takeover_s", 0.5, 5)
        if self._ramp < 0.1:
            raise ValueError("arm_servo.takeover_s must be at least 0.1")
        self._dry = cfg.get("dry_run", True)
        if type(self._dry) is not bool:
            raise ValueError("arm_servo.dry_run must be boolean")
        self._stream_dry = self._dry
        self._local = self._enabled = False
        self._motion = LocalMotion(self, notify)
        self._joints_topic = f"/{namespace}/state/joints"
        self._temperature = config["control"].get("motor_warning_temperature_c", 70.0)
        if not _number(self._temperature) or self._temperature <= 0:
            raise ValueError("invalid motor warning temperature")
        self._override_topic = config["topics"]["joint_override"]
        self._state_topic = f"/{namespace}/arm_servo/state"
        self._ros, self._state, self._group = ros2, state, group
        self._planner, self._dance, self._activity = planner, dance, on_activity
        self._clock, self._wall = clock, wall
        self.admission_lock = threading.RLock()
        self._reserved = threading.Event()
        self._core = self._robot = self._sub = None
        self._thread = self._session = None
        self._sink = None
        self._owned = False
        self._phase, self._reason = "stopped", ""
        self._counts = Counter()
        self._actual = self._last_sent = self._goal = self._position = None
        self._stamp = self._last_feedback = None
        self._weight = 0.0
        self._topic = ""
        self._last_input = {}

    def get_tool(self):
        tool = {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": "T800 双臂 IK 画图或外部关节流，J13–J22，默认空跑。暂停交还控制权。",
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "info", "pause", "resume"]},
                    "input_topic": {"type": "string"},
                    "confirm": {"type": "boolean", "default": False,
                                "description": "真机启动或恢复前须明确确认现场安全"},
                },
                "x-action-params": {
                    "pause": {"params": [], "description": "暂停并释放双臂，保留订阅"},
                    "resume": {"params": ["confirm"], "description": "重新检查状态并等待新指令"},
                },
                "x-hooks": {hook: {"action": "pause"} for hook in
                            ("on_interrupt_motion", "on_interrupt_all")},
                "x-resource": ["arm_l", "arm_r"], "x-is-dangerous": True,
            },
            "topic_in": [{"format": "control/joint", "desc": "双臂绝对关节角，左五右五，rad"}],
            "topic_out": [{"format": "state/joint", "topic": self._state_topic,
                           "desc": "J13–J22 实测关节角，与指令同序"}],
        }
        add_tools(tool)
        return tool

    def start(self):
        # IK can negotiate via info before the canvas starts the motion session.
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        with self.admission_lock:
            if self._core is not None:
                return
            model = String()
            model.data = (Path(__file__).parent / "resource" / "serial_t800.urdf").read_text(
                encoding="utf-8")
            if not model.data.strip():
                raise ValueError("empty T800 URDF")
            core = Node("t800_arm_servo_core", context=self._ros.ctx_core)
            try:
                self._feedback_pub = core.create_publisher(String, self._state_topic, qos)
                model_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
                publisher = core.create_publisher(String, self._raw["urdf_topic"], model_qos)
                publisher.publish(model)
                self._ros.executor_core.add_node(core)
            except Exception:
                core.destroy_node()
                raise
            self._urdf_pub = publisher
            self._core = core

    def needs_exclusive_output(self, action, args):
        if action == "confirm_takeover":
            return self._manual(args)
        return action in ("start", "resume") and not self._stream_dry and args.get("confirm") is True

    def motion_active(self):
        return self._reserved.is_set()

    def _health(self):
        if self._dance is not None and self._dance.motion_active():
            raise ValueError("dance busy")
        motion = self._state.dispatch("motion_state", {})
        if motion.get("stale", True) or motion.get("current_motion_task") != "lower_body_balance":
            raise ValueError("fresh lower_body_balance required")
        power = self._state.dispatch("battery", {})
        if power.get("stale", True) or power.get("enabled") is not True or power.get("error_code") != 0:
            raise ValueError("power unavailable")
        motor = self._state.dispatch("motor_health", {})
        if motor.get("stale", True):
            raise ValueError("motor health stale")
        for field, expected in (("offline", 0), ("enabled", 1), ("error_code", 0)):
            data = motor.get(field, [])
            if len(data) != len(T800_JOINT_NAMES) or any(data[i] != expected for i in ARMS):
                raise ValueError(f"motor {field}")
        temperatures = motor.get("motor_temperature_c", [])
        if len(temperatures) != len(T800_JOINT_NAMES) or any(
                not _number(temperatures[i]) or temperatures[i] >= self._temperature for i in ARMS):
            raise ValueError("motor temperature unavailable or high")
        if self._planner is not None:
            plan = self._planner.dispatch("status", {})
            pending = plan.get("last_request", {}).get("request_id")
            # JointMotionPlanState.IDLE = 1. A sent request may still be awaiting feedback.
            if (plan.get("status", 1) != 1 or
                    (pending is not None and plan.get("request_id", -1) < pending)):
                raise ValueError("joint_plan busy")

    @staticmethod
    def _manual(args):
        return not {"_trace_id", "concurrent", "enable_motion"}.intersection(args)

    def _configure(self, args):
        enabled = args.get("enable_motion")
        if type(enabled) is not bool or "_trace_id" in args:
            raise ValueError("set enable_motion to a boolean in the canvas gear")
        if enabled and not self._enabled and self._session:
            raise ValueError("save Yes before starting intelligent control")
        if not enabled and self._local and self._enabled:
            if not self._pause("motion disabled"):
                raise ValueError(self._reason)
        self._enabled = enabled

    def _takeover(self, args):
        if not self._manual(args) or not self._enabled:
            raise ValueError("enable motion before start, then confirm manually on the arm_servo card")
        if (not self._local or self._phase != "running" or not self._dry
                or self._owned or self._motion.job):
            raise ValueError("takeover requires an idle standalone dry session")
        busy = self._group.blocking_outputs(exclude=(self.PREFIX, "speaker"))
        if busy:
            raise ValueError(f"motion busy: {busy}")
        self._health()
        self._read()
        gap = self._motion.planner.checker.clearance(self._actual, self._body)
        if not math.isfinite(gap) or gap < MARGIN:
            raise ValueError("self_collision at takeover")
        self._open_robot()
        self._position = self._actual
        self._weight = 0.
        self._last_tick = self._clock()
        self._dry = False
        self._reserved.set()

    def _new_sink(self):
        return ControlSink(
            self._ik_descriptor if self._local else self._descriptor, self._stage,
            clock=lambda: self._clock() * 1000,
            wall_clock=lambda: self._wall() * 1000,
            min_stamp_ms=int(self._wall() * 1000),
            require_live_lease=True, require_observation=True,
            max_ttl_ms=500, future_tolerance_ms=50,
        )

    @staticmethod
    def _input(args):
        topics = args.get("input_topics", [])
        if isinstance(topics, dict):
            topics = list(topics.values())
        if not isinstance(topics, (list, tuple)) or len(topics) > 1:
            raise ValueError("connect at most one input")
        topic = args.get("input_topic", topics[0] if topics else "")
        if (not isinstance(topic, str) or (topics and (not topic or topic != topics[0]))
                or (topic and not topic.startswith("/"))):
            raise ValueError("invalid or conflicting input topics")
        return topic

    def dispatch(self, action, args):
        if action == "stop":
            return self.stop()
        if action in ("draw", "follow_path"):
            return self._motion.submit(action, args)
        with self.admission_lock:
            try:
                if action == "info":
                    return self._info()
                if action == "get_pose":
                    return self._motion.get_pose()
                # Ignore an old ACP interrupt between drawings, but never
                # during takeover, release or a pending/active job.
                if (action == "interrupt" and self._local and not self._motion.job
                        and self._phase == "running" and (self._dry or self._weight == 1)):
                    return self._status()
                if action in ("pause", "interrupt"):
                    return self.halt()
                if action == "config":
                    self._configure(args)
                elif action == "confirm_takeover":
                    self._takeover(args)
                elif action in ("start", "resume"):
                    return self._activate(action, args)
                else:
                    raise ValueError(f"unknown arm_servo action: {action}")
                return self._status()
            except Exception as exc:
                return {"ok": False, "error": str(exc)}

    def _activate(self, action, args):
        if action == "start":
            if self._session is not None:
                return {"error": "already started"}
            if "enable_motion" in args:
                if type(args["enable_motion"]) is not bool:
                    raise ValueError("enable_motion must be boolean")
                self._enabled = self._enabled and args["enable_motion"]
            topic = self._input(args)
            local = topic in ("", self._joints_topic)
        elif self._phase == "paused":
            topic, local = self._topic, self._local
        else:
            return {"error": "resume requires a paused session"}
        if self._owned:
            return {"error": "override release pending"}
        # A previously enabled external stream must never make standalone
        # drawing live on startup or resume.
        dry = local or self._stream_dry
        if not dry:
            if args.get("confirm") is not True:
                return {"error": "live arm_servo requires confirm=true"}
            busy = self._group.blocking_outputs(exclude=(self.PREFIX, "speaker"))
            if busy:
                return {"error": "motion busy", "blocking_outputs": busy}
            self._health()
            self._read()
        self._topic, self._local, self._dry = topic, local, dry
        try:
            if action == "start":
                self._session = threading.Event()
                self._open_ros(self._session)
                self._last_feedback = None
                self._start_loop(self._session)
            self._sink = None if local else self._new_sink()
            self._goal = self._position = None
            self._last_input = {}
            self._weight = 0.0
            self._last_tick = self._clock()
            self._phase, self._reason = "running", ""
            if not dry:
                self._reserved.set()
            return self._info()
        except Exception:
            if action == "start":
                self._close()
            raise

    def response_sent(self, ident):
        with self.admission_lock:
            event = self._motion.pending.pop(ident, None)
            if event:
                event.set()

    def _status(self):
        job = self._motion.job
        return dict(state=self._phase, reason=self._reason, standalone=self._local,
                    enable_motion=self._enabled, dry_run=self._dry, owns_arms=self._owned,
                    weight=self._weight, active_action_id=job.ident if job else None,
                    sent_frames=job.sent if job else None, last_result=self._motion.last_result)

    def _info(self):
        return {
            **self._status(), "input": self._topic,
            "urdf_published": self._urdf_pub is not None,
            "control_interface": copy.deepcopy(self._raw),
            "control_rate_hz": self._hz, "thread_alive": bool(self._thread and self._thread.is_alive()),
            "reserved": self.motion_active(),
            "ik_limits": {"max_speed_rad_s": max(self._ik_descriptor.max_velocity),
                          "max_step_rad": max(self._ik_descriptor.max_delta_per_step),
                          "max_accel_rad_s2": self._ik_accel, "max_jerk_rad_s3": self._ik_jerk},
            "actual": self._actual, "stamp_ms": self._stamp, "target": self._goal,
            "feedback_age_ms": None if self._stamp is None else self._wall() * 1000 - self._stamp,
            "preview": self._position if self._dry else None,
            "last_published": self._last_sent, "last_input": self._last_input,
            "counts": dict(self._counts),
        }

    def _event(self, event, reason):
        if self._activity:
            try:
                self._activity({"event": event, "reason": reason})
            except Exception as exc:
                print(f"[arm_servo] motion event failed: {exc}", flush=True)

    def _pause(self, reason, *, fault=False):
        self._motion.finish("error" if fault else "cancelled", reason)
        self._goal = self._sink = None
        self._reason = reason
        if self._owned:
            try:
                self._publish(self._position, ZERO, 0.0)
            except Exception as exc:
                self._counts["release_errors"] += 1
                self._phase = "releasing"
                self._reason = f"release failed: {exc}"
                return False
        self._reserved.clear()
        if self._local:
            self._dry = True
        self._weight = 0.0
        if self._session is not None and self._phase != "paused":
            self._phase = "paused"
            self._event("paused", reason)
        return True

    def pause_for_explicit_command(self, reason):
        with self.admission_lock:
            return self._session is None or self._phase == "paused" or self._pause(reason)

    def halt(self):
        with self.admission_lock:
            if not self._pause("interrupted"):
                return {"error": self._reason}
            return {"state": self._phase}

    def _close(self):
        if self._session is not None:
            self._session.set()
            self._session = None
        self._phase = "stopped"
        self._local = self._enabled = False
        self._dry = self._stream_dry
        self._topic = ""
        if self._sub is not None:
            self._core.destroy_subscription(self._sub)
            self._sub = None

    def stop(self):
        with self.admission_lock:
            if not self._pause("stopped"):
                return {"error": self._reason}
            self._close()
            thread, self._thread = self._thread, None
        if thread and thread.ident is not None:
            thread.join()
        return {"state": "stopped"}

    def _open_robot(self):
        from rclpy.node import Node
        from interface_protocol.msg import JointOverrideCommand

        if self._robot is None:
            robot = Node("t800_arm_servo_pub", context=self._ros.ctx_robot)
            try:
                self._pub = robot.create_publisher(JointOverrideCommand, self._override_topic, 10)
                self._ros.executor_robot.add_node(robot)
            except Exception:
                robot.destroy_node()
                raise
            self._robot = robot

    def _open_ros(self, session):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        self.start()
        if self._local:
            # The optional /<namespace>/state/joints wire is published from
            # this very StatePlugin. Read its original timestamped snapshot.
            return
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if not self._dry:
            self._open_robot()
        self._sub = self._core.create_subscription(
            String, self._topic, lambda msg: self._receive(session, msg), qos)

    def _start_loop(self, session):
        def run():
            period = 1 / self._hz
            deadline = self._clock()
            while not session.is_set():
                start = self._clock()
                with self.admission_lock:
                    if session is not self._session:
                        return
                    self._control_step()
                # Anchor local playback to the sampling clock. Compensate for
                # small sleep overshoots only, never burst after a missed tick.
                if self._local:
                    deadline = max(deadline + period, start + .95 * period)
                else:
                    deadline = start + period
                delay = deadline - self._clock()
                # Event.wait rounds up to a coarse OS tick on Windows. Keep
                # short servo periods accurate without spinning or catching up.
                if 0 < delay <= .02:
                    time.sleep(delay)
                elif delay > 0:
                    session.wait(delay)

        self._thread = threading.Thread(target=run, name="t800-arm-servo", daemon=True)
        self._thread.start()

    def _control_step(self):
        try:
            self._tick()
        except Exception as exc:
            self._counts["execution_errors"] += 1
            self._pause(str(exc), fault=True)

    def _read(self):
        self._actual = self._stamp = None
        snapshot = self._state.dispatch("joints", {})
        self._actual, self._stamp = read_arms(snapshot, self._feedback_ms)
        if self._local:
            self._body = {j["idx"]: j["q"] for j in snapshot["joints"]}

    def _feedback(self):
        from std_msgs.msg import String

        if self._stamp == self._last_feedback:
            return
        msg = String()
        msg.data = json.dumps({
            "schema": "motus.control/1", "kind": "joint_state", "dof": len(ARMS),
            "joint_names": NAMES, "values": self._actual, "stamp_ms": self._stamp,
        }, allow_nan=False)
        self._feedback_pub.publish(msg)
        self._last_feedback = self._stamp
        self._counts["feedback"] += 1

    def _stage(self, values, gripper):
        self._goal = list(values)

    def _receive(self, session, message):
        sink = self._sink
        if self._local or sink is None or session is not self._session:
            return
        try:
            frame = json.loads(message.data)
        except (ValueError, TypeError, RecursionError):
            frame = None
        with self.admission_lock:
            if session is not self._session or sink is not self._sink:
                return
            try:
                if (not isinstance(frame, dict) or not _valid_positions(frame.get("values"))
                        or frame.get("joint_names", NAMES) != NAMES or "gripper" in frame):
                    raise ValueError("expected J13-J22 within joint limits")
                if not self._check_expiry(self._clock()):
                    return
                if self._goal is None:
                    self._read()
                    sink.rebase(self._actual)
                result = sink.submit(frame)
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                self._counts["rejected"] += 1
                self._last_input = {"verdict": "rejected", "reason": str(exc)}
                return
            self._counts[result.verdict.value] += 1
            self._last_input = {"verdict": result.verdict.value, "reason": result.reason}
            if result.applied:
                self._expires = result.expires_at_ms / 1000
                self._remaining = 1 / self._raw["rate"]["expected_hz"]
                self._phase = "running"
                self._reason = ""
            elif sink.aborted:
                self._pause(result.reason)

    def _check_expiry(self, now):
        # A delayed executor must never resume a session past the release deadline,
        # even if the next callback acquires the lock before the next tick.
        if self._goal is not None and now >= self._expires:
            self._goal = None
            self._phase = "holding"
            if self._position is None or self._dry:
                self._position = self._actual
            self._release_at = self._expires + self._hold_ms / 1000
            self._counts["expired"] += 1
            self._event("watchdog_hold", "command or observation expired")
        if self._phase == "holding" and now >= self._release_at:
            self._pause("hold expired")
            return False
        return True

    def _tick(self):
        if self._phase == "releasing":
            self._pause("release retry")
            return
        cycle_start = self._clock()
        try:
            self._read()
        except ValueError:
            if self._phase == "paused" or (self._dry and self._goal is None and not self._motion.job):
                self._last_tick = self._clock()
                return
            raise
        self._feedback()
        if self._phase == "paused":
            return
        if not self._dry:
            self._health()
        now = self._clock()
        dt = max(0.0, min(now - self._last_tick, 1 / self._hz))
        if self._local:
            if (not self._dry or self._motion.job) and now - self._last_tick >= .1:
                raise ValueError("arm control loop stalled")
            self._last_tick = now
            if dt > 0:
                self._motion.tick(cycle_start, dt)
            return
        self._last_tick = now
        self._sink.tick()
        if self._sink.aborted:
            self._pause("watchdog abort")
            return

        # Even an all-zero position vector is a motion command with a finite lease.
        if not self._check_expiry(now):
            return
        if self._phase == "holding":
            if self._owned:
                if max(abs(q - a) for q, a in zip(self._position, self._actual)) > self._lead:
                    self._pause("tracking error")
                    return
                self._position = [
                    q + max(-v * dt, min(v * dt, a - q))
                    for q, a, v in zip(self._position, self._actual, self._descriptor.max_velocity)]
                self._publish(self._position, ZERO, self._weight)
            return
        if self._goal is None or dt <= 0:
            return
        if self._position is None:
            self._position = self._actual
        previous = self._position
        target = []
        # Spread a 30 Hz target over the 100 Hz writes, sharing one phase
        # across all joints instead of sprinting to each sample then resting.
        fraction = dt / max(dt, self._remaining)
        self._remaining -= dt
        for q, desired, measured, speed in zip(
                previous, self._goal, self._actual, self._descriptor.max_velocity):
            step = speed * dt
            value = q + max(-step, min(step, (desired - q) * fraction))
            if abs(value - measured) > self._lead and not self._dry:
                self._pause("tracking error")
                return
            target.append(value)
        self._position = target
        if self._dry:
            self._counts["dry_run"] += 1
            return
        velocity = [(q - p) / dt for q, p in zip(target, previous)]
        self._publish(target, velocity, min(1.0, self._weight + dt / self._ramp))

    def _publish(self, position, velocity, weight):
        from interface_protocol.msg import JointOverrideCommand

        msg = JointOverrideCommand()
        msg.header.stamp = self._robot.get_clock().now().to_msg()
        msg.joint_indices = list(ARMS)
        msg.position = list(position)
        msg.velocity = list(velocity)
        msg.torque = list(ZERO)
        msg.feed_forward_torque = list(ZERO)
        msg.stiffness = list(DEFAULT_ARM_STIFFNESS if weight else ZERO)
        msg.damping = list(DEFAULT_ARM_DAMPING if weight else ZERO)
        msg.weight = weight
        # A publisher may fail after handing a packet to middleware.
        if weight:
            self._owned = True
        self._pub.publish(msg)
        self._owned = bool(weight)
        self._weight = weight
        self._last_sent = {"position": position, "velocity": velocity, "weight": weight}
        self._counts["published"] += 1
