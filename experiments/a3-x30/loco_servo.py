"""A3 velocity-stream input, with preview as the deployment default."""

import json
import math
import re
import threading
import time
from copy import deepcopy

from common.control import ControlSink
from common.vendor_runtime import tool

# Preview timing only. Live activation needs measured command latency and stop bounds.
WATCHDOG_MS = 300
EXPECTED_HZ = 20
ZERO_TWIST = (0.0,) * 6

# Bench limits for checking the canvas connection. Live motion must derive its
# limits from the A3 firmware and share ownership with the existing loco card.
_PREVIEW_INTERFACE = {
    "control_interface": "motus.control/1",
    "mode": "twist",
    "dof": 6,
    "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"],
    "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
    "limits": {
        "lower": [-0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
        "upper": [0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
    },
    "frame": "base_link",
    "rate": {"expected_hz": EXPECTED_HZ, "max_hz": 20, "watchdog_ms": WATCHDOG_MS,
             "max_obs_age_ms": 200},
    "force_torque": None,
    "dry_run": True,
}


class LocoServoPlugin:
    def __init__(self, nodes, *, acceleration, motion=None, live_options=None,
                 clock=None, wall_clock=None):
        self._nodes = nodes
        forward_step = acceleration["forward"] / EXPECTED_HZ
        yaw_step = math.radians(acceleration["angular"]) / EXPECTED_HZ
        self._interface = deepcopy(_PREVIEW_INTERFACE)
        # The four unsupported axes remain pinned to zero by lower/upper.
        self._interface["limits"]["max_delta_per_step"] = [forward_step] * 5 + [yaw_step]
        self._interface["limits"]["zero_immediate"] = True
        self._interface["dry_run"] = motion is None
        self._live_topic = None
        if motion is not None:
            self._configure_live(live_options or {})
        self._state_guard = nodes.source_watch if motion is not None else None
        if motion is not None and self._state_guard is None:
            raise ValueError("missing A3 telemetry guard")
        self._generation = None
        self._motion = motion
        self._feedback28 = PreviewLedger28() if motion is None else None
        if self._feedback28 is not None:
            self._leg30 = LegOutput30(nodes,self._feedback28)
            nodes.leg_samples28 = self._leg30
        self._motion_owner = None
        self._clock = clock if clock is not None else lambda: int(time.monotonic() * 1000)
        self._wall_clock = wall_clock if wall_clock is not None else lambda: time.time_ns() // 1_000_000
        self._lifecycle = threading.Lock()
        self._lock = threading.Lock()
        self._session = None
        self._subscription = None
        self._timer = None
        self._topic = ""
        self._preview = ZERO_TWIST
        self._expires_at_ms = None
        self._last_result = None

    def _configure_live(self, options):
        topic = options.get("live_topic")
        if (
            not isinstance(topic, str)
            or not re.fullmatch(r"(?:/[a-zA-Z_][a-zA-Z0-9_]*)+", topic)
            or topic == "/actucore/navi/cmd"
            or any(part == "preview" or part.endswith("_preview") for part in topic.split("/"))
        ):
            raise ValueError("live_topic must be a dedicated absolute ROS topic")
        self._live_topic = topic

        limits = self._interface["limits"]
        for index, name in ((0, "live_vx_max"), (5, "live_wz_max")):
            value = options.get(name)
            if type(value) not in (int, float) or not 0 <= value <= limits["upper"][index]:
                raise ValueError(f"{name} must be between 0 and {limits['upper'][index]}")
            limits["upper"][index] = value
            limits["lower"][index] = -value
        if not any(limits["upper"]):
            raise ValueError("live motion requires a nonzero speed limit on at least one axis")

        if (options.get("live_expected_hz")!=20 or options.get("live_watchdog_ms")!=300
                or options.get("live_max_obs_age_ms")!=200 or options.get("live_wz_max")!=0):
            raise ValueError("X21 requires the verified straight-only profile")
        rate = self._interface["rate"]
        watchdog = options.get("live_watchdog_ms")
        if type(watchdog) is not int or not 1000 / EXPECTED_HZ < watchdog <= WATCHDOG_MS:
            raise ValueError(f"live_watchdog_ms must exceed one command period and be at most {WATCHDOG_MS}")
        obs_age = options.get("live_max_obs_age_ms")
        if type(obs_age) is not int or not 0 < obs_age <= rate["max_obs_age_ms"]:
            raise ValueError(f"live_max_obs_age_ms must be between 1 and {rate['max_obs_age_ms']}")
        rate["watchdog_ms"] = watchdog
        rate["max_obs_age_ms"] = obs_age
        # Opt-in on the staged deployment only. The default, watchdog
        # and observation limits stay unchanged. Preserve acceleration/s.
        requested = options.get("live_expected_hz", EXPECTED_HZ)
        if type(requested) is not int or requested not in (10, 20) or requested > rate["max_hz"]:
            raise ValueError("unsupported A3 stream cadence")
        if requested != EXPECTED_HZ:
            rate["expected_hz"] = requested
            limits["max_delta_per_step"] = [
                limit * EXPECTED_HZ / requested for limit in limits["max_delta_per_step"]
            ]

    def get_tool(self):
        description = (
            "A3 实走速度流。启动后从配置的专用话题接收指令并驱动底盘。"
            if self._motion is not None
            else "A3 连续速度流预览，显示校验结果和目标速度，部署后不驱动机器人。"
        )
        return tool(
            "loco_servo", "actuator", description,
            {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "info"]},
                    "input_topic": {"type": "string"},
                    "input_topics": {"type": "array", "items": {"type": "string"}},
                },
                "required": ["action"],
                "x-resource": ["base", "leg"],
                **({"x-is-dangerous": True} if self._motion is not None else {}),
                "x-hooks": {"on_interrupt_motion": {"action": "stop"},
                            "on_interrupt_all": {"action": "stop"}},
            },
            topic_in=[{"format": "control/velocity", "desc": "motus.control/1 twist"}],
        )

    def start(self):
        # Bundle startup leaves this card idle until the canvas connects a topic.
        return None

    def stop(self):
        with self._lifecycle:
            self._close()

    def dispatch(self, action, args):
        if action == "start":
            topics = args.get("input_topics") or []
            topic = (args.get("input_topic") or next(iter(topics), "")).strip()
            if not topic:
                return {"state": "error", "reason": "请连接一路 control/velocity 输入"}
            if self._live_topic is not None and topic != self._live_topic:
                return {"state": "error", "reason": f"实走只接受专用话题 {self._live_topic}"}
            with self._lifecycle:
                if self._topic != topic:
                    self._close()
                    try:
                        self._open(topic)
                    except Exception as exc:
                        self._close()
                        return {"state": "error", "reason": str(exc)}
                return self._info()
        if action == "stop":
            self.stop()
        if action in ("stop", "info"):
            return self._info()
        return {"state": "error", "reason": f"loco_servo 不支持 {action!r}"}

    def _open(self, topic):
        if self._motion is not None:
            self._generation = self._state_guard.check()
            self._motion_owner = self._motion.open_velocity_stream()
            self._state_guard.check(self._generation)
        sink = ControlSink(
            self._interface, self._apply_preview,
            on_watchdog=self._end_expired_stream, on_abort=self._end_expired_stream,
            clock=self._clock, wall_clock=self._wall_clock,
            require_observation=True, require_live_lease=True,
            future_tolerance_ms=0, max_ttl_ms=100,
            min_stamp_ms=self._wall_clock(),
        )
        sink.rebase(ZERO_TWIST)
        with self._lock:
            if self._feedback28 is not None:
                self._feedback28.reset()
            self._session = sink
            self._topic = topic
        self._subscription = self._nodes.core.create_subscription(
            self._nodes._String, topic, lambda message: self._receive(sink, message), 1,
        )
        # The robot node is spun even when the core-domain socket is bridged.
        self._timer = self._nodes.robot.create_timer(0.05, lambda: self._tick(sink))

    def _close(self):
        with self._lock:
            self._session = None
            self._release_motion()
            self._topic = ""
            self._last_result = None
            self._clear_preview()
        # Destroy outside the callback lock: bridge shutdown joins its callback thread.
        if self._timer is not None:
            self._nodes.robot.destroy_timer(self._timer)
            self._timer = None
        if self._subscription is not None:
            self._nodes.core.destroy_subscription(self._subscription)
            self._subscription = None

    def _receive(self, sink, message):
        entry_ns=time.monotonic_ns() if self._feedback28 is not None else None
        try:
            command = json.loads(message.data)
        except json.JSONDecodeError:
            command = None
        with self._lock:
            if sink is not self._session or self._motion_faulted():
                return
            # A packet arriving just before the timer must not revive expired motion.
            if self._motion is not None and self._expire_lease():
                return
            reason = self._outside_velocity_limits(command, sink.descriptor)
            if reason:
                self._last_result = {"verdict": "rejected", "reason": reason}
                if self._feedback28 is not None:
                    self._feedback28.record(message.data,command,self._last_result,None,self._preview,entry_ns)
                return
            outcome = sink.submit(command)
            if outcome.applied:
                self._expires_at_ms = outcome.expires_at_ms
            self._remember(outcome)
            if self._feedback28 is not None:
                self._feedback28.record(message.data,command,self._last_result,
                                        outcome.expires_at_ms,self._preview,entry_ns)
            if outcome.applied and self._motion is not None:
                self._send_motion(outcome)

    @staticmethod
    def _outside_velocity_limits(command, descriptor):
        # ControlSink applies step limits first. Reject excessive requests here
        # so rounding a large request down to one step cannot renew the lease.
        values = command.get("values") if isinstance(command, dict) else None
        if not isinstance(values, list) or len(values) != descriptor.dof:
            return None
        for axis, value, lower, upper in zip(
            descriptor.joint_names, values, descriptor.lower, descriptor.upper,
        ):
            if isinstance(value, (int, float)) and (value < lower or value > upper):
                return f"{axis}={value} outside [{lower}, {upper}]"
        return None

    def _send_motion(self, outcome):
        try:
            if any(outcome.values):
                self._state_guard.check(self._generation)
            self._motion.submit_velocity_stream(
                self._motion_owner, outcome.values, outcome.expires_at_ms / 1000,
            )
        except (ValueError, RuntimeError) as exc:
            self._release_motion()
            self._clear_preview()
            self._last_result = {"verdict": "rejected", "reason": str(exc)}

    def _release_motion(self):
        if self._motion_owner is not None:
            self._motion.close_velocity_stream(self._motion_owner)
            self._motion_owner = None

    def _motion_faulted(self):
        return self._motion is not None and self._motion_owner is None

    def _end_expired_stream(self):
        self._release_motion()
        self._clear_preview()

    def _expire_lease(self):
        if self._expires_at_ms is None or self._clock() < self._expires_at_ms:
            return False
        self._end_expired_stream()
        self._last_result = {"verdict": "dropped", "reason": "command lease expired"}
        return True

    def _tick(self, sink):
        with self._lock:
            if sink is self._session and not self._motion_faulted():
                if self._state_guard is not None:
                    try:
                        self._state_guard.check(self._generation)
                    except RuntimeError as exc:
                        self._end_expired_stream()
                        self._last_result = {"verdict": "dropped", "reason": str(exc)}
                        return
                outcome = sink.tick()
                self._expire_lease()
                self._remember(outcome)

    def _remember(self, outcome):
        if outcome is not None:
            self._last_result = {"verdict": outcome.verdict.value, "reason": outcome.reason}

    def _apply_preview(self, values, _gripper):
        if self._motion is None or self._motion_owner is not None:
            self._preview = values

    def _clear_preview(self):
        self._preview = ZERO_TWIST
        self._expires_at_ms = None
        if self._motion is None and self._session is not None:
            self._session.rebase(ZERO_TWIST)

    def _source_status(self):
        watch=getattr(self._nodes,"source_watch",None)
        if watch is None:
            return {"ready":False,"reason":"no source watch"}
        try:
            revision=watch.check()
            if type(revision) is not int:
                return {"ready":False,"reason":"invalid source revision"}
            return {"ready":True,"revision":revision}
        except RuntimeError as error:
            return {"ready":False,"reason":str(error)}

    def _info(self):
        with self._lock:
            state = "idle"
            if self._session is not None:
                state = "error" if self._motion_faulted() else "running"
            return {
                "state": state,
                "input": self._topic,
                "dry_run": self._motion is None,
                "live_topic": self._live_topic,
                "preview_velocity": list(self._preview),
                "last": self._last_result,
                "source_status":self._source_status(),
                "leg30":self._leg30.info() if self._feedback28 is not None else None,
                "feedback28":self._feedback28.snapshot() if self._feedback28 is not None else None,
                "preview_raw22":(self._nodes.preview22.snapshot()
                    if self._motion is None and hasattr(self._nodes,"preview22") else None),
                "control_interface": deepcopy(self._interface),
            }


"""Diagnostic data for the dry-run receiver. No control actions or ROS endpoints."""
from collections import deque
import hashlib
import math
import threading
import time
import uuid


class LegSamples28:
    """Capture native twist as reported, without inferring the body frame or units from a command."""
    def __init__(self):
        self.lock=threading.Lock()
        self.last=None
        self.count=0
        self.errors=0
        self.reason=""
        self.max_gap_ns=0
        self.history=deque(maxlen=256)

    def record(self,msg,clock_ns):
        try:
            stamp=msg.header.stamp
            ns=stamp.sec*1_000_000_000+stamp.nanosec
            age=clock_ns-ns
            frames=[msg.header.frame_id,msg.child_frame_id]
            twist=msg.twist.twist
            axes=[twist.linear.x,twist.linear.y,twist.angular.z]
            if not (0<=stamp.nanosec<1_000_000_000 and ns>0 and 0<=age<200_000_000):
                raise ValueError("source clock or age")
            if not all(isinstance(v,str) and v.strip() for v in frames) or frames[0]==frames[1]:
                raise ValueError("frames")
            if not all(type(v) in (int,float) and math.isfinite(v) for v in axes):
                raise ValueError("invalid twist")
            sample=dict(source_ns=ns,callback_ns=time.monotonic_ns(),age_ns=age,frames=frames,twist=axes)
            sample["wall_ns"]=time.time_ns()
            with self.lock:
                if self.last:
                    gap=ns-self.last["source_ns"]
                    self.max_gap_ns=max(self.max_gap_ns,gap)
                    if gap<=0 or gap>=200_000_000 or frames!=self.last["frames"]:
                        self.errors+=1
                        self.reason="timestamp gap, reversal or frame change"
                self.last=sample
                self.history.append(sample)
                self.count+=1
        except Exception as exc:
            with self.lock:
                self.errors+=1
                self.reason=str(exc)[:90]

    def snapshot(self,zero_ns=None):
        with self.lock:
            summary=None
            if zero_ns and self.history:
                after=[m for m in self.history if m["callback_ns"]-m["age_ns"]>zero_ns]
                if after:
                    summary=dict(zero_ns=zero_ns,n=len(after),
                        covers_zero=self.history[0]["callback_ns"]<=zero_ns,
                        span_ms=round((after[-1]["source_ns"]-after[0]["source_ns"])/1e6,3),
                        peak=[max(abs(m["twist"][i]) for m in after) for i in range(3)])
            return dict(count=self.count,errors=self.errors,reason=self.reason,
                        max_gap_ns=self.max_gap_ns,last=self.last,after_zero=summary)


class PreviewLedger28:
    """Called under the servo lock. A bounded ring is read by the existing info poll."""
    def __init__(self):
        self.leg=LegSamples28()
        self.reset()

    def reset(self):
        self.session=uuid.uuid4().hex
        self.recent=deque(maxlen=24)
        self.count=0
        self.errors=0

    def record(self,wire,command,result,expires_ms,preview,entry_ns):
        self.count+=1
        try:
            done=time.monotonic_ns()
            seq=command.get("seq") if isinstance(command,dict) else None
            row=dict(index=self.count,seq=seq if type(seq) is int else None,
                     entry_ns=entry_ns,done_ns=done,wall_ms=time.time_ns()//1_000_000,
                     expires_ms=expires_ms,verdict=result["verdict"],reason=result["reason"][:100],
                     vx=preview[0],zero=not any(preview),digest=hashlib.sha256(wire.encode()).hexdigest())
            self.recent.append(row)
        except Exception:
            self.errors+=1

    def snapshot(self):
        last=self.recent[-1] if self.recent else None
        zero=last["done_ns"] if last and last["zero"] and last["verdict"]=="applied" else None
        return dict(session=self.session,count=self.count,errors=self.errors,recent=list(self.recent),
                    leg=self.leg.snapshot(zero),now_ns=time.monotonic_ns())

