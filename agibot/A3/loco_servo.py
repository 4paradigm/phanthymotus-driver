"""A3 velocity-stream input. The first integration runs in preview mode."""

import json
import math
import threading
import time
from copy import deepcopy

from common.control import ControlSink
from common.vendor_runtime import tool

# Preview timing only. Live activation needs measured command latency and stop bounds.
WATCHDOG_MS = 500
EXPECTED_HZ = 10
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
        "lower": [-0.2, 0.0, 0.0, 0.0, 0.0, -0.4],
        "upper": [0.2, 0.0, 0.0, 0.0, 0.0, 0.4],
    },
    "frame": "base_link",
    "rate": {"expected_hz": EXPECTED_HZ, "max_hz": 20, "watchdog_ms": WATCHDOG_MS,
             "max_obs_age_ms": 500},
    "force_torque": None,
    "dry_run": True,
}


class LocoServoPlugin:
    def __init__(self, nodes, *, acceleration, motion=None, clock=None, wall_clock=None):
        self._nodes = nodes
        forward_step = acceleration["forward"] / EXPECTED_HZ
        yaw_step = math.radians(acceleration["angular"]) / EXPECTED_HZ
        self._interface = deepcopy(_PREVIEW_INTERFACE)
        # The four unsupported axes remain pinned to zero by lower/upper.
        self._interface["limits"]["max_delta_per_step"] = [forward_step] * 5 + [yaw_step]
        self._interface["limits"]["zero_immediate"] = True
        self._interface["dry_run"] = motion is None
        self._motion = motion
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

    def get_tool(self):
        return tool(
            "loco_servo", "actuator", "A3 连续速度流预览，显示校验结果和目标速度，部署后不驱动机器人。",
            {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "info"]},
                    "input_topic": {"type": "string"},
                    "input_topics": {"type": "array", "items": {"type": "string"}},
                },
                "required": ["action"],
                "x-resource": ["base", "leg"],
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
            self._motion_owner = self._motion.open_velocity_stream()
        sink = ControlSink(
            self._interface, self._apply_preview,
            on_watchdog=self._clear_preview, on_abort=self._clear_preview,
            clock=self._clock, wall_clock=self._wall_clock,
            require_observation=True, require_live_lease=True,
            # Navi and this receiver use the same ADU wall clock. A future
            # timestamp must never buy extra command or observation lifetime.
            future_tolerance_ms=0, max_ttl_ms=WATCHDOG_MS,
            min_stamp_ms=self._wall_clock(),
        )
        sink.rebase(ZERO_TWIST)
        with self._lock:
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
        try:
            command = json.loads(message.data)
        except json.JSONDecodeError:
            command = None
        with self._lock:
            if sink is not self._session or self._motion_faulted():
                return
            reason = self._outside_velocity_limits(command, sink.descriptor)
            if reason:
                self._last_result = {"verdict": "rejected", "reason": reason}
                return
            outcome = sink.submit(command)
            if outcome.applied:
                self._expires_at_ms = outcome.expires_at_ms
            self._remember(outcome)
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

    def _tick(self, sink):
        with self._lock:
            if sink is self._session and not self._motion_faulted():
                outcome = sink.tick()
                if self._expires_at_ms is not None and self._clock() >= self._expires_at_ms:
                    self._clear_preview()
                    self._last_result = {"verdict": "dropped", "reason": "command lease expired"}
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

    def _info(self):
        with self._lock:
            # A read may fall between lease expiry and the next 50 ms timer.
            # Report the effective preview without ticking or rebasing the sink.
            expired = (self._motion is None and self._expires_at_ms is not None
                       and self._clock() >= self._expires_at_ms)
            state = "idle"
            if self._session is not None:
                state = "error" if self._motion_faulted() else "running"
            return {
                "state": state,
                "input": self._topic,
                "dry_run": self._motion is None,
                "preview_velocity": list(ZERO_TWIST if expired else self._preview),
                "preview_lease_expired": expired,
                "last": self._last_result,
                "control_interface": deepcopy(self._interface),
            }
