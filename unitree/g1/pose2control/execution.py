"""Receive named joint targets, explicitly engage, and report measured motion."""

import numpy as np

from .joints import G1_MOTORS, JOINTS, TARGET_SCHEMA

MAX_AGE = 0.55
SPEED_RAD_S = 1.0


class JointExecution:
    def __init__(self, robot):
        self.robot = robot
        self.state = "idle"
        self.reason = None
        self.goal = None
        self.capture = None
        self.commanded = None

    def bind(self, connected):
        self.stop()
        self.state = "ready" if connected else "idle"

    def stop(self):
        if self.commanded is not None:
            self.pause("releasing")
            self.robot.release()
        self.commanded = self.goal = self.capture = None
        self.state, self.reason = "idle", None

    def receive(self, packet, now):
        if self.state == "idle":
            return
        if not isinstance(packet, dict) or packet.get("schema") != TARGET_SCHEMA:
            raise ValueError("不是 G1 关节目标消息")
        names = packet["joint_names"]
        values = packet["position_rad"]
        if len(names) != len(JOINTS) or set(names) != set(JOINTS) or len(values) != len(names):
            raise ValueError("需要全部 11 个具名关节，每个关节出现一次")
        by_name = dict(zip(names, values))
        goal = np.array([by_name[name] for name in JOINTS], dtype=float)
        if goal.shape != (len(JOINTS),) or not np.isfinite(goal).all():
            raise ValueError("关节角必须是有限的弧度值")
        if np.any(goal < self.robot.limits[:, 0]) or np.any(goal > self.robot.limits[:, 1]):
            raise ValueError("关节目标超出模型限位")
        sent = float(packet["timestamp_s"])
        captured = float(packet.get("source_capture_time_s", sent))
        if not (0 <= now - sent <= MAX_AGE and 0 <= now - captured <= MAX_AGE):
            return
        if self.capture is None or captured >= self.capture:
            self.goal, self.capture = goal, captured

    def fresh(self, now):
        return self.capture is not None and 0 <= now - self.capture <= MAX_AGE

    def engage(self, now):
        if self.state == "executing":
            return
        if self.reason == "releasing":
            raise ValueError("请先完成上一次控制权交还")
        if not self.fresh(now):
            raise ValueError("请先让上游持续输出新鲜的关节目标")
        measured, _ = self.robot.feedback()
        if self.commanded is None:
            self.robot.claim()
        self.commanded = measured.copy()
        self.state, self.reason = "executing", None

    def pause(self, reason):
        if self.state == "executing":
            self.state = "paused"
        self.reason = reason

    def invalidate(self, reason):
        self.goal = self.capture = None
        self.pause(reason)

    def tick(self, now, dt):
        if self.state == "executing":
            if not self.fresh(now):
                self.invalidate("target_stale")
            else:
                try:
                    self.robot.feedback()
                    delta = np.clip(self.goal - self.commanded, -dt * SPEED_RAD_S, dt * SPEED_RAD_S)
                    command = self.commanded + delta
                    self.robot.write(command)
                    self.commanded = command
                except (ValueError, RuntimeError, OSError) as exc:
                    self.pause(str(exc))

    def status(self, now):
        try:
            position, velocity = self.robot.feedback()
        except (ValueError, RuntimeError):
            position = velocity = []
        return {"state": self.state, "reason": self.reason, "feedback_source": self.robot.source,
                "target_fresh": self.fresh(now), "source_capture_time_s": self.capture,
                "joints": [{"name": name, "idx": G1_MOTORS[i], "q": float(q), "dq": float(dq),
                            "target_q": None if self.goal is None else float(self.goal[i]),
                            "commanded_q": None if self.commanded is None else float(self.commanded[i])}
                           for i, (name, q, dq) in enumerate(zip(JOINTS, position, velocity))]}
