"""Opt-in M20 Pro static six-axis control. Feedback owns transitions."""
import math
import threading
import time
from functools import wraps

from common.vendor_runtime import action_schema, tool

POSE = 0xF001
AXES = ("X", "Y", "Z", "Roll", "Pitch", "Yaw")
GAITS = (0x1001, 0x1003, 0x3002, 0x3003)


def guarded(dispatch):
    """Reserve other actuator calls without holding a lock across their I/O."""
    @wraps(dispatch)
    def call(plugin, action, args):
        pose = getattr(plugin.nodes, "pose", None)
        if not isinstance(pose, BodyPose) or action in ("info", "status", "start", "cancel", "stop_charging"):
            return dispatch(plugin, action, args)
        with pose.lock:
            if action in ("soft_estop", "stopmotion", "stop"):
                if pose.phase != "idle":
                    pose.fault("external stop")
            elif pose.phase != "idle":
                raise RuntimeError("body_pose owns motion")
            pose.busy += 1
        try:
            return dispatch(plugin, action, args)
        finally:
            with pose.lock:
                pose.busy -= 1
    return call


def number(x, limit):
    return type(x) in (int, float) and -limit <= x <= limit and math.isfinite(x)


class BodyPose:
    def __init__(self, nodes, publish, enabled, topic='/lynx_m20/body_pose/state'):
        self.outputs = [{'topic': topic, 'format': 'data/json'}]
        self.nodes, self.publish = nodes, publish
        self.enabled = enabled is True and nodes.is_pro and nodes.native.enabled is True
        self.phase, self.reason = "idle", ""
        self.lock = threading.RLock()
        self.busy = 0
        self.target = None
        self.original = None
        self.closed = threading.Event()
        self.stand_pending = False
        self.worker = threading.Thread(target=self.run, daemon=True, name="m20-body-pose")

    def get_tool(self):
        props = {a.lower(): {"type": "number", "minimum": -.2, "maximum": .2}
                 for a in AXES}
        props["duration"] = {"type": "number", "minimum": .1, "maximum": 2, "default": .5}
        return tool("body_pose", "actuator", "M20 Pro 静止六轴姿态控制，须先确认固件", action_schema({
            "enter": ([], "请求六轴步态，等待 ready"),
            "adjust": (list(props), "短时归一化指令，未设置轴为零"),
            "stop": ([], "停止刷新并发送零帧"),
            "reset": ([], "发送中立轴指令，不保证物理回中"),
            "exit": ([], "请求恢复进入前步态"),
            "status": ([], "读取反馈与控制阶段"),
        }, props), topic_out=self.outputs)

    def start(self):
        if self.enabled and not self.worker.is_alive():
            self.worker.start()

    def stop(self):
        self.closed.set()
        with self.lock:
            if self.phase != "idle":
                self.fault("shutdown")
        if self.worker.is_alive():
            self.worker.join(timeout=1)

    def sample(self):
        with self.nodes.lock:
            d = self.nodes.values.get("motion_info", {}).get("data", {})
            stamp = self.nodes._received_at.get("motion_info", -1)
        if not isinstance(d, dict):
            return False, None, stamp, None
        gait_state = d.get("gait_state")
        gait = gait_state.get("gait") if isinstance(gait_state, dict) else None
        safe = (0 <= time.monotonic() - stamp <= .3
                and isinstance(d.get("motion_state"), dict)
                and d["motion_state"].get("state") == 17
                and all(number(d.get(k), .02) for k in ("vel_x", "vel_y", "vel_yaw")))
        return safe, gait, stamp, d.get("height")

    def zero(self):
        self.target = None
        error = None
        for _ in range(3):
            try:
                self.nodes.native.send_velocity(21, dict.fromkeys(AXES, 0.0))
            except Exception as exc:
                error = exc
        if error is not None:
            self.phase, self.reason = "fault", "zero send failed"
            raise error

    def fault(self, reason):
        self.phase, self.reason = "fault", reason
        try:
            self.zero()
        except Exception:
            self.reason += "; zero send failed"

    def check(self):
        safe, gait, stamp, height = self.sample()
        now = time.monotonic()
        if self.phase in ("entering", "exiting"):
            entering = self.phase == "entering"
            if now > self.deadline or not safe:
                self.fault("transition timeout or invalid feedback")
            elif stamp > self.after and gait == (POSE if entering else self.original):
                self.phase = "ready" if entering else "idle"
        if self.phase == "ready" and (not safe or gait != POSE):
            self.fault("lost stationary pose feedback")
        return {"phase": self.phase, "reason": self.reason, "enabled": self.enabled,
                "gait": gait, "height": height if safe else None, "stationary": safe,
                "active": self.target is not None, "command": self.target}

    def run(self):
        while not self.closed.is_set():
            started = time.monotonic()
            try:
                with self.lock:
                    state = self.check()
                    if self.target:
                        now = time.monotonic()
                        if now >= self.until:
                            self.zero()
                        elif now - self.sent > .15:
                            self.fault("refresh delayed")
                        elif now - self.sent >= .045:
                            self.nodes.native.send_velocity(21, self.target)
                            self.sent = now
                    report = self.phase != "idle" or getattr(self, "last", None) != self.phase
                    if report:
                        state = self.check()
                        self.last = self.phase
                if report:
                    self.publish(state)
            except Exception as exc:
                with self.lock:
                    if self.phase not in ("idle", "fault"):
                        self.fault(type(exc).__name__)
            self.closed.wait(max(.001, .05 - (time.monotonic() - started)))

    def dispatch(self, action, args):
        with self.lock:
            state = self.check()
            if action in ("info", "start"):
                return {**state, "state": "running" if action == "start" else "ready",
                        "topic_out": self.outputs}
            if action == "stop" and self.phase == "idle":
                return {**state, "state": "idle"}
            if action == "status":
                return state
            if not self.enabled or not self.worker.is_alive() or self.closed.is_set():
                raise RuntimeError("body_pose disabled or stopped")
            if action in ("stop", "reset"):
                if self.phase == "ready":
                    self.zero()
                elif self.phase != "idle":
                    self.fault("stop")
                return {**self.check(), "state": "idle"}
            if action == "adjust":
                if self.phase != "ready":
                    raise RuntimeError("pose not confirmed")
                keys = set(args) - {"duration", "_tool_name"}
                duration = args.get("duration", .5)
                if (not keys or not keys <= {a.lower() for a in AXES}
                        or not number(duration, 2) or duration < .1
                        or not all(number(args[k], .2) for k in keys)):
                    raise ValueError("invalid axis or duration")
                frame = {a: args.get(a.lower(), 0.) for a in AXES}
                self.sent = time.monotonic()
                self.until = self.sent + duration
                try:
                    self.nodes.native.send_velocity(21, frame)
                except Exception:
                    self.fault("initial send failed")
                    raise
                self.target = frame
                return self.check()
            if self.busy or self.stand_pending or self.nodes._motion_shutdown or not state["stationary"] or self.nodes._motion_command is not None:
                raise RuntimeError("requires fresh stationary feedback and exclusive control")
            if action == "enter" and self.phase == "idle" and state["gait"] in GAITS:
                self.original = state["gait"]
                self.phase, gait = "entering", POSE
            elif action == "exit" and self.phase in ("ready", "fault"):
                if state["gait"] not in (POSE, self.original):
                    raise RuntimeError("unexpected gait")
                self.zero()
                self.phase, gait = "exiting", self.original
            else:
                raise RuntimeError("invalid pose transition")
            self.reason = ""
            self.after = float("inf")
            self.deadline = time.monotonic() + 3
            self.busy += 1
        try:
            self.nodes.native.request(2, 23, {"GaitParam": gait})
        except Exception:
            with self.lock:
                self.fault("gait request failed")
            raise
        finally:
            with self.lock:
                self.busy -= 1
                self.after = time.monotonic()
        with self.lock:
            return self.check()
