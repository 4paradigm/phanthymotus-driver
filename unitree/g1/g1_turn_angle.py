"""G1 relative in-place turn card. Positive degrees turn left.

Independent card: import G1TurnAnglePlugin from g1_turn_angle in the bundle,
construct with config, namespace, executor, motion, admission and base_lock,
then append it to the bundle plugin list. Saving this file alone does not register it.
Canvas start only prepares feedback; action=turn explicitly starts motion.
Uses /<namespace>/loco/state (imu.rpy radians and yaw_speed rad/s).
Commands use the official LocoClient.SetVelocity/StopMove directly. The bundle
must initialize Unitree DDS on the robot interface before constructing this card.
SmartMotion is queried for base availability only; its command safety monitor
does not supervise these direct SDK commands. Commands remain bounded to .12 s.
"""
import json
import math
import threading
import time


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class TurnController:
    def __init__(self, angle_deg):
        if not finite(angle_deg) or not -180 <= angle_deg <= 180:
            raise ValueError("angle_deg must be finite and within [-180, 180]")
        self.target = math.radians(angle_deg)
        self.progress = 0.0
        self.previous = None

    def observe(self, yaw):
        if not finite(yaw):
            raise ValueError("invalid_yaw")
        if self.previous is not None:
            delta = math.atan2(math.sin(yaw-self.previous), math.cos(yaw-self.previous))
            if abs(delta) > .3:
                raise ValueError("heading_jump")
            self.progress += delta
        self.previous = yaw

    @property
    def error(self):
        return self.target-self.progress

    def velocity(self):
        if abs(self.error) <= math.radians(2):
            return 0.0
        return math.copysign(min(.2, max(.06, abs(self.error)*.6)), self.error)


class G1TurnAnglePlugin:
    PREFIX = "g1_turn_angle"

    def __init__(self, config, namespace, executor, motion=None,
                 admission=None, base_lock=None, clock=time.monotonic):
        self._executor, self._motion, self._admission = executor, motion, admission
        self._sdk = None
        self._base_lock = base_lock or threading.RLock()
        self._clock = clock
        self._lock = threading.RLock()
        self._node = None
        self._publisher = None
        self._message_type = None
        self._input = f"/{namespace}/loco/state"
        self._output = f"/{namespace}/turn_angle/decision"
        self._feedback = None
        self._feedback_at = None
        self._job = None
        self._thread = None
        self._cancel = threading.Event()
        self._last = {"state": "idle"}

    @property
    def active(self):
        with self._lock:
            return self._job is not None

    @property
    def blocks_base(self):
        return self.active

    def get_tool(self):
        return {"name": self.PREFIX, "type": "actuator", "multiInstance": False,
                "description": "G1 官方 LocoClient 接口指定角度原地转向。turn 的 angle_deg 为相对角度，正数向左、负数向右，范围 -180 至 180 度。start 仅准备反馈，不执行动作。使用 SetVelocity 短时指令与航向反馈闭环控制，2 度容差不代表真机精度保证。",
                "inputSchema": {"type": "object", "required": ["action"],
                    "properties": {"action": {"type": "string", "enum": ["start", "turn", "stop", "info"]},
                        "angle_deg": {"type": "number", "minimum": -180, "maximum": 180,
                                      "description": "相对转角（度），向左为正，向右为负"}},
                    "x-action-params": {"start": {"params": []}, "turn": {"params": ["angle_deg"]},
                                        "stop": {"params": []}, "info": {"params": []}},
                    "x-resource": "base"},
                "topic_out": [{"topic": self._output, "format": "data/json"}]}

    def start(self):
        # Bundle lifecycle must never initiate a turn.
        pass

    def _prepare(self):
        with self._lock:
            if self._node is not None:
                return
            from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
            # DDS ChannelFactory is already initialized by the G1 bundle.
            # Do not initialize a second factory with a guessed network interface.
            sdk = LocoClient()
            sdk.SetTimeout(3.0)
            sdk.Init()
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
            from std_msgs.msg import String
            node = Node("g1_specified_turn")
            try:
                qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
                node.create_subscription(String, self._input, self._on_feedback, qos)
                publisher = node.create_publisher(String, self._output, qos)
                self._executor.add_node(node)
            except Exception:
                node.destroy_node()
                raise
            self._node, self._publisher, self._message_type = node, publisher, String
            self._sdk = sdk

    def _on_feedback(self, message):
        try:
            payload = json.loads(message.data)
            yaw = payload["imu"]["rpy"][2]
            speed = payload["yaw_speed"]
            if not finite(yaw) or not finite(speed):
                raise ValueError("invalid_feedback")
            with self._lock:
                # Observe every received sample to unwrap +/-pi correctly.
                if self._job is not None and not self._cancel.is_set():
                    self._job["controller"].observe(yaw)
                self._feedback = (yaw, speed)
                self._feedback_at = self._clock()
        except (ValueError, TypeError, KeyError, IndexError):
            with self._lock:
                self._feedback_at = None
                if self._job is not None:
                    self._job["fault"] = "invalid_or_discontinuous_feedback"

    def dispatch(self, action, args):
        if action == "stop":
            self._cancel.set()
            return {"state": "stopping" if self.active else "idle",
                    "message": "停止发送新动作；已发送短指令到期停止，仍需核对实物状态"}
        if action == "info":
            with self._lock:
                return dict(self._last, state="running" if self._job else self._last.get("state", "idle"),
                            feedback_topic=self._input)
        if action not in ("start", "turn"):
            return None
        try:
            controller = TurnController(args.get("angle_deg")) if action == "turn" else None
            self._prepare()
        except Exception as exc:
            return {"state": "error", "error": str(exc)}
        if action == "start":
            return {"state": "ready", "message": "使用 turn 和 angle_deg 指定转角", "feedback_topic": self._input}
        with self._lock:
            if self._job is not None:
                return {"state": "error", "error": "turn_already_running"}
            if self._motion is None:
                return {"state": "error", "error": "motion_unavailable"}
            if self._feedback_at is None or self._clock()-self._feedback_at > .3:
                return {"state": "error", "error": "feedback_not_ready_or_stale", "feedback_topic": self._input}
            controller.observe(self._feedback[0])
            self._cancel.clear()
            self._job = {"controller": controller, "angle_deg": args["angle_deg"], "fault": None}
            self._last = {"state": "running", "target_deg": args["angle_deg"]}
            self._thread = threading.Thread(target=self._run, daemon=True, name="g1_specified_turn")
            self._thread.start()
        return {"state": "running", "target_deg": args["angle_deg"]}

    def _emit(self, state, reason, **extra):
        with self._lock:
            c = self._job["controller"]
            self._last = dict(state=state, reason=reason, target_deg=self._job["angle_deg"],
                              turned_deg=round(math.degrees(c.progress), 2),
                              error_deg=round(math.degrees(c.error), 2), **extra)
            payload = dict(self._last, timestamp=time.time())
        if self._publisher is not None:
            self._publisher.publish(self._message_type(data=json.dumps(payload, ensure_ascii=False)))

    def _run(self):
        started = self._clock()
        lease_until = started
        settled_since = None
        state, reason = "error", "internal_error"
        owned = False
        try:
            while True:
                now = self._clock()
                if self._cancel.is_set():
                    state, reason = "idle", "manual_stop"
                    break
                with self._lock:
                    job, feedback_at, feedback = self._job, self._feedback_at, self._feedback
                    error, velocity = job["controller"].error, job["controller"].velocity()
                if job["fault"] or feedback_at is None or now-feedback_at > .3:
                    reason = job["fault"] or "feedback_timeout"
                    break
                if now-started > max(15., abs(job["angle_deg"])/4.+10.):
                    reason = "turn_timeout"
                    break
                if now < lease_until:
                    self._cancel.wait(.03)
                    continue
                # Completion requires fresh, stationary feedback for .5 seconds.
                if abs(error) <= math.radians(2) and abs(feedback[1]) <= .05:
                    settled_since = now if settled_since is None else settled_since
                    if now-settled_since >= .5:
                        state, reason = "completed", "angle_reached"
                        break
                    self._emit("running", "settling")
                else:
                    settled_since = None
                    if velocity:
                        with self._base_lock:
                            admission = self._admission() if self._admission else {}
                            base = self._motion.get_state()
                            if admission.get("admitted") is not True or base.get("base_available") is not True:
                                reason = "base_not_ready"
                                break
                            with self._lock:
                                if self._feedback_at is None or self._clock()-self._feedback_at > .3:
                                    reason = "feedback_timeout"
                                    break
                                if self._job["fault"]:
                                    reason = self._job["fault"]
                                    break
                                velocity = self._job["controller"].velocity()
                            if self._cancel.is_set():
                                state, reason = "idle", "manual_stop"
                                break
                            if not velocity:
                                continue
                            # Official RPC returns an integer code, not a dict.
                            # Set ownership before the call: a timeout may still
                            # mean the robot accepted the request.
                            owned = True
                            ret = self._sdk.SetVelocity(0., 0., velocity, .12)
                            result = {"ret": ret, "interface": "LocoClient.SetVelocity"}
                            lease_until = self._clock()+.3
                            if result.get("ret") != 0:
                                reason = "motion_error"
                                break
                            self._emit("running", "turning", motion_result=result)
                self._cancel.wait(.05)
        except Exception as exc:
            reason = "exception: "+str(exc)
        finally:
            if owned:
                try:
                    ret = self._sdk.StopMove()
                    # The official helper currently discards SetVelocity's return
                    # code, so None is not a physical stop confirmation.
                    if ret not in (None, 0):
                        state, reason = "error", "stop_rpc_failed"
                except Exception as exc:
                    state, reason = "error", "stop_rpc_error: "+str(exc)
            # Preserve base ownership while the last bounded command expires.
            remaining = lease_until-self._clock()
            if remaining > 0:
                time.sleep(remaining)
            try:
                self._emit(state, reason)
            finally:
                with self._lock:
                    self._job = None

    def stop(self):
        self._cancel.set()
        worker = self._thread
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=2.)
        # A blocked RPC may still finish; do not destroy its publisher underneath it.
        if self.active:
            return
        with self._lock:
            node, self._node = self._node, None
            self._publisher = None
            self._feedback_at = None
        if node is not None:
            self._executor.remove_node(node)
            node.destroy_node()
