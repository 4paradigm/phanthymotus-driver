"""Fixed-station vertical button press. No ROS import or motion on discovery."""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from statistics import median
from uuid import uuid4

from weigh import JOINT_LIMITS_DEG, _default_acp_notify

MOTIONS = ("prepare", "press", "reset")
POINT = (100, 100, 100, 0, 92, 0)
OPEN = (0,) * 6
# Commissioning is exclusive. Other writers must not start before OR during a press.
CONFLICTS = ("arm", "hand", "arm_gesture", "servo", "weigh", "waist", "nav",
             "home", "chassis_raw", "loco_servo", "controlled_spatial", "controlled_spatial_map",
             "arm_servo",
             "eef_grasp", "teleop_control")


class Refused(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def require(ok, code, message):
    if not ok:
        raise Refused(code, message)


def finite(x):
    return type(x) in (int, float) and abs(x) < 1e100 and math.isfinite(x)


def distance(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


@dataclass(frozen=True)
class Profile:
    approach: tuple  # first pose is home, last pose is just clear of the panel
    stroke: tuple    # individually taught points, no extrapolation
    normal: tuple    # unit reaction direction in wrist sensor coordinates
    unloaded: tuple       # taught ready-pose wrist reading (N), right hand pointing
    contact_n: float
    limit_n: float
    torque_nm: float
    absolute_n: float
    settle_deg: float

    @classmethod
    def parse(cls, data):
        def valid(condition):
            require(condition, "invalid_profile", "点位标定不完整或超出限制，请检查本机配置")

        valid(isinstance(data, dict) and data.get("commissioned") is True)

        def path(name, minimum, maximum):
            rows = data.get(name)
            valid(isinstance(rows, list) and minimum <= len(rows) <= maximum)
            for row in rows:
                valid(isinstance(row, list) and len(row) == 7)
                valid(all(finite(x) and lo <= x <= hi
                          for x, (lo, hi) in zip(row, JOINT_LIMITS_DEG["right"])))
            return tuple(map(tuple, rows))

        approach = path("approach_deg", 2, 60)
        stroke = path("stroke_deg", 1, 20)
        normal = data.get("normal")
        valid(isinstance(normal, list) and len(normal) == 3 and all(map(finite, normal))
              and abs(math.hypot(*normal) - 1) < 0.001)
        unloaded = data.get("unloaded_n")
        valid(isinstance(unloaded, list) and len(unloaded) == 3 and all(map(finite, unloaded)))
        values = [data.get(k) for k in
                  ("contact_n", "limit_n", "torque_nm", "absolute_n", "settle_deg")]
        valid(all(finite(v) and v > 0 for v in values))
        contact, limit, torque, absolute, tol = values
        valid(contact < limit < absolute and tol <= 0.25 and math.hypot(*unloaded) < absolute)
        valid(all(2 * tol < distance(a, b) <= 8 for a, b in zip(approach, approach[1:])))
        valid(all(2 * tol < distance(a, b) <= 0.5
                  for a, b in zip((approach[-1],) + stroke, stroke)))
        valid(sum(distance(a, b) for a, b in zip((approach[-1],) + stroke, stroke)) <= 4)
        return cls(approach, stroke, tuple(normal), tuple(unloaded), contact, limit, torque, absolute, tol)


@dataclass(frozen=True)
class Frame:
    arm: tuple            # deg
    speed: float          # rad/s, maximum absolute joint velocity
    fingers: tuple        # closure percentages
    force: tuple          # N
    torque: tuple         # Nm
    force_seq: int
    arm_seq: int
    hand_seq: int


class Cycle:
    """All motion is local. The IO layer rejects stale, unsafe and incomplete frames."""
    def __init__(self, io, profile, cancel, lock, clock=time.monotonic, sleep=time.sleep):
        self.io, self.p, self.cancel, self.lock = io, profile, cancel, lock
        self.clock, self.sleep = clock, sleep
        self.deadline = clock() + 45
        self.stage = "preflight"
        self.baseline = None
        self.peak = 0.0
        self.contact = self.retracted = self.sent = False
        self.pointed = False
        self.released = False
        self.hold_sent = None
        self.warnings = []

    def warn(self, code, message):
        # Keep the result bounded even when a noisy signal persists.
        if not any(w["stage"] == self.stage and w["code"] == code for w in self.warnings):
            self.warnings.append({"stage": self.stage, "code": code, "message": message})

    def hold_once(self):
        # A published target is not proof that the controller stopped.
        if self.hold_sent is None:
            self.hold_sent = False
            try:
                self.hold_sent = bool(self.io.hold())
            except Exception:
                pass
        return self.hold_sent

    def check(self):
        require(not self.cancel.is_set(), "cancelled", "动作已取消")
        require(self.clock() < self.deadline, "timeout", "按压任务超时")

    def read(self):
        self.check()
        f = self.io.read()
        self.check()
        require(math.hypot(*f.force) < self.p.absolute_n and
                math.hypot(*f.torque) < self.p.torque_nm, "overload", "腕部受力或力矩超限")
        if self.pointed:
            require(distance(f.fingers, POINT) <= 10, "hand_changed", "指向手型已改变")
        if self.baseline is not None:
            diff = tuple(a - b for a, b in zip(f.force, self.baseline))
            axial = sum(a * b for a, b in zip(diff, self.p.normal))
            self.peak = max(self.peak, axial)
            lateral = math.hypot(*(v - axial * n for v, n in zip(diff, self.p.normal)))
            require(math.hypot(*diff) < self.p.limit_n and lateral < self.p.contact_n
                    and axial > -self.p.contact_n, "unexpected_force", "接触力超限或方向异常")
            if self.stage == "withdraw":
                if axial < self.p.contact_n:
                    self.released = True
                else:
                    require(self.contact and not self.released, "new_contact", "回撤时出现新接触，请现场接管")
            return f, axial
        return f, 0.0

    def send(self, kind, pose):
        f, force = self.read()
        with self.lock:
            self.check()
            if self.stage == "advance":
                require(force < self.p.contact_n, "early_contact", "推进前已有接触，请复查标定")
            if self.stage == "return" and self.baseline is not None:
                require(force < self.p.contact_n, "not_released", "离开预备位前仍有接触，请现场接管")
                # The reference load is only valid near the taught panel pose.
                self.baseline = None
            self.hold_sent = None
            self.sent = True
            getattr(self.io, kind)(pose)
            return f

    def hand(self, pose):
        self.stage = "point" if pose == POINT else "open"
        self.pointed = False
        first = self.send("hand", pose)
        end = self.clock() + 3
        while self.clock() < end:
            f, _ = self.read()
            if f.hand_seq > first.hand_seq and distance(f.fingers, pose) <= 10:
                self.pointed = pose == POINT
                return
            self.sleep(0.01)
        raise Refused("hand_timeout", "手指未到位")

    def confirm_contact(self, first):
        self.stage = "contact"
        with self.lock:
            self.check()
            require(self.hold_once(), "hold_failed", "无法保持当前位置，请现场接管")
        seq, samples = first.force_seq, 1
        until = self.clock() + 0.25
        while self.clock() < until:
            self.sleep(0.005)
            f, force = self.read()
            if f.force_seq > seq:
                require(force >= self.p.contact_n, "unstable_contact", "接触信号不稳定")
                seq, samples = f.force_seq, samples + 1
                if samples >= 3 and f.arm_seq > first.arm_seq and f.speed < 0.02:
                    self.contact = True
                    return
        raise Refused("contact_timeout", "未确认稳定接触和机械臂静止")

    def move(self, pose, stage):
        self.stage = stage
        first = self.send("arm", pose)
        end = self.clock() + 3
        last = first.arm_seq
        steady = 0
        while self.clock() < end:
            f, axial = self.read()
            if stage == "advance" and axial >= self.p.contact_n:
                return self.confirm_contact(f)
            if f.arm_seq > last:
                last = f.arm_seq
                arrived = distance(f.arm, pose) <= self.p.settle_deg and f.speed < 0.02
                steady = steady + 1 if arrived else 0
                if steady >= 3:
                    if stage in ("advance", "withdraw"):
                        self.check_settled_force(pose, f.force_seq)
                    return
            self.sleep(0.005)
        raise Refused("arm_timeout", "关节未在规定时间内到位")

    def check_settled_force(self, pose, seq):
        # Joint and wrist feedback are asynchronous. A cached zero is not clearance.
        end = self.clock() + 0.25
        samples = 0
        steady = 3  # move() already confirmed three stationary joint frames.
        last_arm = None
        at_ready = self.stage == "withdraw" and pose == self.p.approach[-1]
        while self.clock() < end:
            self.sleep(0.005)
            f, axial = self.read()
            if self.stage == "advance" and axial >= self.p.contact_n:
                return self.confirm_contact(f)
            require(distance(f.arm, pose) <= self.p.settle_deg,
                    "not_stationary", "等待腕力时手臂偏离标定点")
            if f.speed >= 0.02:
                self.warn("speed_fluctuation", "到位后速度波动，重新确认静止")
                steady, last_arm = 0, f.arm_seq
            if steady < 3:
                if f.arm_seq > last_arm:
                    steady, last_arm = steady + 1, f.arm_seq
                seq, samples = f.force_seq, 0
                continue
            if f.force_seq > seq:
                seq = f.force_seq
                samples = 0 if at_ready and not self.released else samples + 1
                if samples >= 3:
                    return
        require(steady >= 3, "not_stationary", "未能在时限内重新确认静止")
        if at_ready and not self.released:
            raise Refused("not_released", "回到预备位仍未脱离，请现场接管")
        raise Refused("force_timeout", "到位后腕力样本不足，停止运动")

    def tare(self):
        self.stage = "tare"
        readings = []
        seq = -1
        end = self.clock() + 1
        while len(readings) < 12:
            require(self.clock() < end, "force_timeout", "腕力样本不足")
            f, _ = self.read()
            require(distance(f.arm, self.p.approach[-1]) <= self.p.settle_deg,
                    "not_stationary", "手臂偏离预备位")
            if f.speed >= 0.02:
                self.warn("speed_fluctuation", "预备位速度波动，重新采集静止样本")
                readings.clear()
                seq = f.force_seq
            elif f.force_seq > seq:
                readings.append(f.force)
                seq = f.force_seq
            self.sleep(0.005)
        self.baseline = tuple(map(median, zip(*readings)))
        require(math.dist(self.baseline, self.p.unloaded) < self.p.contact_n / 2,
                "preloaded", "腕力与预备位空载值不符，禁止带载去皮")
        require(max(math.dist(v, self.baseline) for v in readings) < self.p.contact_n / 3,
                "unstable_force", "空载基线不稳定")

    def execute(self, action, prepared):
        p = self.p
        start = p.approach[-1] if prepared else p.approach[0]
        for _ in range(5):
            f, _ = self.read()
            require(f.speed < 0.02 and distance(f.arm, start) <= p.settle_deg,
                    "wrong_start", "请核对固定站位、右臂起始姿态和标定点")
            require(distance(f.fingers, POINT if prepared else OPEN) <= 10,
                    "wrong_hand", "右手未处于指定起始手型，请现场检查")
            self.sleep(0.02)
        if not prepared:
            self.hand(POINT)
            for q in p.approach[1:]:
                self.move(q, "approach")
        self.pointed = True
        self.tare()
        if action == "prepare":
            self.stage = "ready"
            return
        if action == "press":
            visited = [p.approach[-1]]
            for q in p.stroke:
                self.move(q, "advance")
                if self.contact:
                    break
                visited.append(q)
            if not self.contact:
                self.warn("no_contact", "已到标定终点，未检测到接触，请检查站位和标定")
                visited.pop()
            for q in reversed(visited):
                self.move(q, "withdraw")
        for q in reversed(p.approach[:-1]):
            self.move(q, "return")
        self.hand(OPEN)
        self.retracted = True
        self.stage = "home"

    def result(self):
        return {"stage": self.stage, "contact_detected": self.contact, "warnings": self.warnings,
                "peak_normal_n": round(self.peak, 3), "retracted": self.retracted,
                "trigger_verified": False}


def error(code, message):
    return {"state": "error", "code": code, "error": message, "trigger_verified": False}


class PressButtonPlugin:
    def __init__(self, cfg, io_factory, *, notify=_default_acp_notify, simulated=False):
        targets = cfg.get("targets", {})
        self.targets = targets if isinstance(targets, dict) and all(
            isinstance(k, str) and k.strip() for k in targets) else {}
        self.enabled = cfg.get("allow_motion") is True
        self.factory, self.notify, self.simulated = io_factory, notify, simulated
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.worker = self.io = self.prepared = self.active = self.last = None
        self.fault = False

    def get_tool(self):
        description = ("天轶右手按固定站位的竖直实体按钮。先核对点位，确认周围无人且底盘静止。"
                       "press 自动伸指、靠近、按压并收回。接触不表示按钮已触发，请检查指示灯。"
                       "按空收回也会完成，须检查 contact_detected 和 warnings。无需视觉，禁止自动重试。")
        if self.simulated:
            description = "【离线模拟，不连接真机】" + description
        args = ["target", "confirm_motion"]
        verbs = {"prepare": "到达预备位，不接触按钮", "press": "按一次并自动收回",
                 "reset": "从已确认的预备位收回"}
        actions = {k: {"description": v, "params": args, "required": args} for k, v in verbs.items()}
        actions["cancel"] = {"description": "取消当前动作，异常后请现场接管", "params": []}
        actions["info"] = {"description": "查看可用点位、状态及上次结果", "params": []}
        target = {"type": "string", "description": "本机已标定的按钮名，先用 info 查看"}
        if self.targets:
            target["enum"] = sorted(self.targets)
        return {"name": "press_button", "type": "actuator", "multiInstance": False,
                "description": description, "default_action": "info",
                "inputSchema": {"type": "object", "required": ["action"],
                    "properties": {"action": {"type": "string", "enum": list(actions)},
                                   "target": target, "confirm_motion": {"type": "boolean",
                                   "description": "仅在现场人员确认安全并同意动作后设为 true"}},
                    "x-action-params": actions, "x-is-dangerous": True,
                    "x-resource": ["arm_r", "hand_r", "waist", "base"],
                    "x-completion": {"actions": list(MOTIONS), "timeout": 55}}}

    def start(self):
        # No motion or ROS side effects during discovery or canvas wiring.
        pass

    def stop(self):
        with self.lock:
            self.cancel.set()
            worker = self.worker
        if worker and worker is not threading.current_thread():
            worker.join(timeout=2)

    def dispatch(self, action, args):
        if action == "stop":
            self.stop()
        with self.lock:
            if action in ("info", "start", "config", "stop"):
                return {"state": "moving" if self.active else ("running" if action == "start" else "idle"),
                        "action_id": self.active,
                        "allow_motion": self.enabled, "targets": sorted(self.targets),
                        "simulated": self.simulated, "prepared": self.prepared,
                        "manual_check_required": self.fault, "last_result": self.last}
            if action == "cancel":
                self.cancel.set()
                return {"state": "cancelling" if self.active else "idle", "action_id": self.active,
                        "prepared": self.prepared, "manual_check_required": self.fault}
            if action not in MOTIONS:
                return error("unknown_action", "不支持该动作")
            if self.active:
                return error("busy", "正在执行上一次动作")
            if self.fault:
                return error("manual_check", "故障锁定，请现场检查，安全复位后重启驱动")
            if not self.enabled:
                return error("motion_disabled", "真机运动默认关闭，须先完成现场标定")
            target = args.get("target")
            if not isinstance(target, str) or not target or target not in self.targets:
                return error("unknown_target", "没有这个标定点，请用 info 查看可选点位")
            if args.get("confirm_motion") is not True:
                return error("confirm_required", "请现场确认站位、空手、净空和急停可用")
            if any(k not in ("target", "confirm_motion") and not k.startswith("_") for k in args):
                return error("invalid_argument", "仅支持右手和本机标定点位")
            if self.prepared and (target != self.prepared or action == "prepare"):
                return error("already_prepared", "请先收回当前点位的手臂")
            if action == "reset" and not self.prepared:
                return error("not_prepared", "当前没有可安全收回的预备姿态")
            try:
                profile = Profile.parse(self.targets[target])
            except Refused as exc:
                return error(exc.code, str(exc))
            self.cancel.clear()
            uid = "press-" + uuid4().hex
            self.active = uid
            self.worker = threading.Thread(target=self._run, args=(uid, target, action, profile),
                                           name=uid, daemon=True)
            try:
                self.worker.start()
            except Exception:
                self.active = self.worker = None
                raise
            return {"state": "moving", "action_id": uid, "target": target,
                    "action": action, "simulated": self.simulated}

    def _run(self, uid, target, action, profile):
        io = cycle = None
        result = {"state": "completed", "trigger_verified": False}
        try:
            io = self.factory(profile)
            cycle = Cycle(io, profile, self.cancel, self.lock)
            io.start(self.cancel)
            cycle.execute(action, bool(self.prepared))
        except Refused as exc:
            result = error(exc.code, str(exc))
        except Exception as exc:
            result = error("io_error", f"驱动异常 {type(exc).__name__}，请现场检查")
        if cycle is not None:
            result.update(cycle.result())
            if result["state"] == "error" and cycle.sent and not cycle.retracted:
                result["hold_sent"] = cycle.hold_once()
                result["manual_check_required"] = True
        if io is not None:
            try:
                io.close()
            except Exception:
                result.update(error("close_failed", "通信关闭异常，请现场检查"),
                              manual_check_required=True)
        result.update(action_id=uid, target=target, action=action, simulated=self.simulated)
        with self.lock:
            self.fault = result.get("manual_check_required", False)
            if self.fault or result.get("retracted"):
                self.prepared = None
            elif result["state"] == "completed" and action == "prepare":
                self.prepared = target
            result["manual_check_required"] = self.fault
            if self.fault:
                result["outcome"] = "manual_check"
            elif result["state"] == "error":
                result["outcome"] = "not_started"
            elif action == "press" and not result["contact_detected"]:
                result["outcome"] = "miss_retracted"
            else:
                result["outcome"] = {"prepare": "ready", "press": "contact_retracted",
                                     "reset": "reset_home"}[action]
            self.last = result
            self.active = None
        status = "cancelled" if result.get("code") == "cancelled" else result["state"]
        self.notify(uid, status, result, "press_button")
