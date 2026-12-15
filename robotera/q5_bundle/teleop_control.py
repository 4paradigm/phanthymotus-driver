"""Q5 双臂遥操控制卡（PICO 遥操链路的 Q5 接收适配）。

把 PICO 输入帧映射成 Q5 双臂关节角：相对映射输出每臂末端目标，再用数值逆解
得到 7 个手臂关节。与 G1 一致，live 是默认模式，PICO 输入不做配对/HMAC；
操作员边界由 X+A 基准、双握把 deadman、preview 确认、Y+B 复位和 identity
失效保护。所有 live 输出都经过 common.control.ControlSink 的契约/新鲜度/
仲裁/步长钳制/硬限位/看门狗检查。

安全要点：
- 校准必须基于新鲜关节反馈，反馈缺失或过期直接拒绝，绝不回退到 HOME 假姿态；
- live 模式要求先完成厂商位置直控准备、Q5 FSM 处于 READY/ACTIVE，且存在已 start
  的操作员会话，否则 calibrate/submit_frame 一律拒绝；
- 输入停止后 ControlSink 看门狗触发，停止下发新命令，厂商控制器保持当前位置。
本卡的纯数值计算不依赖 rclpy，可在 STUB 环境用 mock client 单测。
"""
from __future__ import annotations

import copy
import hashlib
import math
import os
import threading
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

try:
    import numpy as np
    _NUMPY_OK = True
except Exception:  # pragma: no cover - 极小镜像缺 numpy 时降级
    _NUMPY_OK = False

from body_command import get_router
from common.control import SCHEMA, ControlSink, parse_descriptor
from common.teleop_contract import (
    COMMAND_FORMAT,
    COMMAND_TOPIC,
    FEEDBACK_FORMAT,
    FEEDBACK_SCHEMA,
    STATE_TOPIC,
    validate_input,
)
from control_contract import q5_is_control_ready
from q5_acp import notify as _acp_notify
from trajectory_control import TrajectoryControl

CARD = "teleop_control"
TYPE = "actuator"
URDF_PATH = Path(__file__).parent / "resource" / "q5_model.urdf"
PROFILE_ID = "robotera_q5_dual_arm_v1"
PROFILE_VERSION = "1"


def _urdf_sha256():
    try:
        return hashlib.sha256(URDF_PATH.read_bytes()).hexdigest()
    except OSError:
        return "unavailable"



def _host_boot_id():
    try:
        return Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        return None
SIDES = ("left", "right")
POS_TOL = 1e-3
ROT_TOL = 1e-3
MAX_ITER = 80
DAMPING = 5e-2
EPS = 1e-6
HOME = (0.0, 0.0, 0.0, -1.2, 0.0, 0.0, 0.0)  # 弯肘非奇异锚点构型
# 安全时间常量（ms）——【占位保守默认，尚未标定】。
# 下列 300ms 档位是 dry-run 阶段的临时保守取值：期望遥操帧周期约 33ms
# （expected_hz=30，见 descriptor），300ms ≈ 9 个帧周期，用于覆盖一次排队抖动 +
# 连续若干次丢帧的窗口，并把断链后手臂继续跟随旧指令的时长限制在 0.3s 内。
# 但这些边界决定双臂在延迟尖峰/输入丢失下还能继续接受命令多久，按连续控制契约必须
# 来自真机实测的端到端 latency、排队分布与断链停机(stop)行为，不能是临时偏好。
# 前置条件：真机 shadow/live 部署前必须先完成 latency·stop 标定并据此重定界；
# 标定完成前，live 模式不得开放。三者取同档位，避免看门狗/新鲜度/命令存活窗口错位。
WATCHDOG_MS = 300       # 看门狗：连续无新鲜帧超过该时长即安全停止/hold（待实测标定）
LIVE_TTL_MS = 300      # 下发命令在 ControlSink 内的存活时间，超时视为陈旧指令（待实测标定）
MAX_OBS_AGE_MS = 300   # 观测新鲜度上限：帧观测年龄超过该值直接拒绝下发（待实测标定）
MAX_STEP_RAD = 0.05
MAX_VELOCITY_RADPS = 1.0
# G1 uses 300ms preview/command validity, a 1s two-hand button dwell and a
# 300ms gap that invalidates an in-progress button gesture. Keep the same
# operator-facing timing on Q5 so the live state machine behaves identically.
PREVIEW_TTL_NS = 300_000_000
BUTTON_HOLD_NS = 1_000_000_000
# Q5 reaches PICO through the bridge/MCP path, not G1's direct TeleopBus.
# A 300ms gap is too easy to hit when the card is busy; keep the 1s dwell but
# allow the bridge to deliver the next fresh sample later.
BUTTON_GAP_NS = 1_500_000_000


# ---------- 基础变换 ----------
def rpy_to_R(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def T_hom(R, t):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = np.asarray(t, float)
    return M


def log3(R):
    c = np.clip((np.trace(R) - 1) / 2, -1, 1)
    theta = np.arccos(c)
    if theta < 1e-7:
        return 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return w * theta / (2 * math.sin(theta))


# ---------- 单臂运动链 ----------
class UrdfArm:
    def __init__(self, base_link, tip_link):
        root = ET.parse(URDF_PATH).getroot()
        self.joints, self.children = {}, {}
        for j in root.findall("joint"):
            name = j.get("name")
            o = j.find("origin")
            a = j.find("axis")
            lim = j.find("limit")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()] if o is not None else [0, 0, 0]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()] if o is not None else [0, 0, 0]
            axis = [float(v) for v in a.get("xyz", "1 0 0").split()] if a is not None else [1, 0, 0]
            lower = float(lim.get("lower")) if lim is not None and lim.get("lower") else None
            upper = float(lim.get("upper")) if lim is not None and lim.get("upper") else None
            self.joints[name] = dict(type=j.get("type"), parent=j.find("parent").get("link"),
                                     child=j.find("child").get("link"), xyz=xyz, rpy=rpy,
                                     axis=axis, lower=lower, upper=upper)
            self.children.setdefault(j.find("parent").get("link"), []).append((name, j.find("child").get("link")))
        self.chain_joints = self._find_chain(base_link, tip_link)
        self.names = [n for n in self.chain_joints if self.joints[n]["type"] == "revolute"]
        self.lower = np.array([self.joints[n]["lower"] for n in self.names])
        self.upper = np.array([self.joints[n]["upper"] for n in self.names])

    def _find_chain(self, start, goal):
        stack = [(start, [])]
        seen = set()
        while stack:
            link, path = stack.pop()
            if link == goal:
                return path
            if link in seen:
                continue
            seen.add(link)
            for jn, child in self.children.get(link, []):
                stack.append((child, path + [jn]))
        raise RuntimeError(f"no chain {start} -> {goal}")

    def _joint_transform(self, name, q):
        j = self.joints[name]
        T_origin = T_hom(rpy_to_R(j["rpy"]), j["xyz"])
        if j["type"] != "revolute":
            return T_origin
        ax = np.asarray(j["axis"], float)
        K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
        Rq = np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * (K @ K)
        return T_origin @ T_hom(Rq, [0, 0, 0])

    def fk(self, q):
        M = np.eye(4)
        qi = 0
        for name in self.chain_joints:
            if self.joints[name]["type"] == "revolute":
                M = M @ self._joint_transform(name, q[qi])
                qi += 1
            else:
                M = M @ self._joint_transform(name, 0)
        return M[:3, 3].copy(), M[:3, :3].copy()

    def chain_points(self, q):
        """Return the kinematic chain positions, mirroring G1 visualization."""
        M = np.eye(4)
        qi = 0
        points = []
        for name in self.chain_joints:
            if self.joints[name]["type"] == "revolute":
                M = M @ self._joint_transform(name, q[qi])
                qi += 1
            else:
                M = M @ self._joint_transform(name, 0)
            points.append([float(v) for v in M[:3, 3]])
        return points

    def jacobian(self, q):
        J = np.zeros((6, len(q)))
        for i in range(len(q)):
            qp, qm = q.copy(), q.copy()
            qp[i] += EPS
            qm[i] -= EPS
            pp, Rp = self.fk(qp)
            pm, Rm = self.fk(qm)
            J[:3, i] = (pp - pm) / (2 * EPS)
            J[3:, i] = log3(Rp @ Rm.T) / (2 * EPS)
        return J

    def solve_ik(self, target_p, target_R, seed):
        q = np.clip(seed.copy(), self.lower, self.upper)
        for it in range(1, MAX_ITER + 1):
            p, R = self.fk(q)
            e = np.concatenate([target_p - p, log3(target_R @ R.T)])
            np_, nr = np.linalg.norm(target_p - p), np.linalg.norm(log3(target_R @ R.T))
            if np_ < POS_TOL and nr < ROT_TOL:
                return q, np_, nr, it
            J = self.jacobian(q)
            dq = J.T @ np.linalg.solve(J @ J.T + DAMPING ** 2 * np.eye(6), e)
            step = 1.0
            cur = np_ + nr
            while step > 1e-3:
                qn = np.clip(q + step * dq, self.lower, self.upper)
                pp, RR = self.fk(qn)
                ep = np.linalg.norm(target_p - pp)
                er = np.linalg.norm(log3(target_R @ RR.T))
                if ep + er <= cur:
                    q = qn
                    break
                step *= 0.5
            else:
                return q, np_, nr, it
        return q, np_, nr, MAX_ITER


# ---------- 四元数工具 ----------
def q_mul(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return np.array([w * X + x * W + y * Z - z * Y,
                     w * Y - x * Z + y * W + z * X,
                     w * Z + x * Y - y * X + z * W,
                     w * W - x * X - y * Y - z * Z])


def q_inv(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def q_rotate(q, p):
    return q_mul(q_mul(q, np.array([*p, 0.0])), q_inv(q))[:3]


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [x * z - y * w, 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def R_to_quat(R):
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = 2 * math.sqrt(tr + 1)
        return np.array([(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s,
                         (R[1, 0] - R[0, 1]) / s, 0.25 * s])
    idx = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    if idx == 0:
        s = 2 * math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2])
        return np.array([0.25 * s, (R[0, 1] + R[1, 0]) / s,
                         (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s])
    if idx == 1:
        s = 2 * math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2])
        return np.array([(R[0, 1] + R[1, 0]) / s, 0.25 * s,
                         (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s])
    s = 2 * math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1])
    return np.array([(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s,
                     0.25 * s, (R[1, 0] - R[0, 1]) / s])


def yaw_alignment(head_quat):
    forward = q_rotate(head_quat, np.array([1.0, 0.0, 0.0]))
    yaw = math.atan2(forward[1], forward[0])
    return np.array([0.0, 0.0, math.sin(-yaw / 2), math.cos(-yaw / 2)])


# ---------- 相对映射 ----------
class Q5RelativeMapping:
    def __init__(self, scale):
        self.scale = scale
        self.anchor = None

    def calibrate(self, frame, robot_poses):
        self.anchor = {"frame": frame, "poses": robot_poses,
                       "alignment": yaw_alignment(frame["head_reference"]["orientation_xyzw"])}

    def _palm(self, frame, side):
        pose = frame[side]  # 默认 controller 即 palm，后续可叠加 controller->palm 标定
        return np.asarray(pose["position"], float), np.asarray(pose["orientation_xyzw"], float)

    def targets(self, frame):
        if self.anchor is None:
            raise ValueError("needs_calibration")
        origin, alignment, poses = self.anchor["frame"], self.anchor["alignment"], self.anchor["poses"]
        out = {}
        for side, robot in zip(SIDES, poses):
            cur_p, cur_q = self._palm(frame, side)
            org_p, org_q = self._palm(origin, side)
            target_p = robot[0] + self.scale * q_rotate(alignment, cur_p - org_p)
            rel = q_mul(cur_q, q_inv(org_q))
            aligned = q_mul(q_mul(alignment, rel), q_inv(alignment))
            out[side] = (target_p, q_mul(aligned, robot[1]))
        return out


def _failure(code, message, **details):
    return {"ok": False, "code": code, "message": message, "details": details}


class Plugin:
    def __init__(self, plugin_config, namespace, executor, client):
        # 保留传入的配置：示教层的 TrajectoryControl 直接读这里取 data_dir，
        # 不能只靠构造参数，否则 config.yaml 里的目录对轨迹录制不生效。
        self.plugin_config = dict(plugin_config or {})
        if not _NUMPY_OK:
            self._available = False
            self._binding = None
            return
        self._available = True
        self._client = client
        self._router = get_router(client, executor)
        # 直连 MCP 纵深校验用：本机 boot_id（与 bridge 同口径）+ 单调时钟；
        # 测试可覆写这两个属性注入假时钟/约定 clock_id。
        self._clock_id = plugin_config.get("clock_id") or _host_boot_id() or "boot-1"
        self._clock = time.monotonic_ns
        # 捕获时刻反推用：mono 同源契约时钟(ns)，wall 为 Unix 毫秒；测试可覆写。
        self._mono_ns = time.monotonic_ns
        self._wall_now_ms = lambda: time.time() * 1000
        self._mono_ms = lambda: time.monotonic_ns() / 1e6
        # 终态 completion 回调引用，测试可覆写为桩，避免 worker 被真实 HTTP 阻塞。
        self._notify_completion = _acp_notify
        self._mode = plugin_config.get("mode", "shadow")
        if self._mode not in ("shadow", "live"):
            raise ValueError("invalid_mode")
        # G1 的 live 流程由输入状态机、preview 和硬件租约保护，不依赖 PICO
        # 输入 HMAC。Q5 保留可选的白名单/签名，但默认与 G1 一样不要求密钥；
        # 未配置来源准入时不拦截输入。
        self._watchdog_ms = WATCHDOG_MS
        self._live_ttl_ms = LIVE_TTL_MS
        self._max_obs_age_ms = MAX_OBS_AGE_MS
        scale = float(plugin_config.get("position_scale", 0.5))
        if not 0 < scale <= 1:
            raise ValueError("invalid_position_scale")
        self._arms = {
            "left": UrdfArm("waist_yaw_link", "left_hand_palm_link"),
            "right": UrdfArm("waist_yaw_link", "right_hand_palm_link"),
        }
        self._mapping = Q5RelativeMapping(scale)
        self._prev = {side: np.array(HOME) for side in SIDES}
        self._joint_order = (
            list(self._arms["left"].names) + list(self._arms["right"].names)
        )
        self._descriptor_raw, self._descriptor = self._build_descriptor()
        self._sink = None
        self._preparer = None
        self._guard_node = None
        # G1 uses a re-entrant lock: submit_frame may establish the baseline
        # synchronously while already holding the operator-state lock.
        self._lock = threading.RLock()
        self._started = False
        self._calibrated = False
        # live 校准走后台 worker：厂商位置直控准备是十几秒的长动作，不能在
        # MCP 请求线程里同步阻塞，否则桥接侧超时会把进行中的准备误判为失败，
        # 而卡片线程仍在后台执行物理准备。状态机：idle/preparing/ready/failed。
        self._calib_state = "idle"
        self._calib_error = None
        self._calib_thread = None
        self._calib_action_id = None
        # 每次校准使用独立的 cancel event + generation。旧 worker 即使还卡在
        # 厂商准备里，也只会看到自己那一代的 event；新会话不会把旧 worker 的
        # 取消标志清掉，旧 worker 也不能再写新会话的 calibration/session 状态。
        self._calib_stop = threading.Event()
        self._calib_generation = 0
        self._frames = 0
        self._seq = 0
        self._generation = 0
        self._operator = None
        self._binding = None
        self._closed = threading.Event()
        self._watchdog_held = False
        self._escalated = False
        self._last_guard = None
        self._last = None
        # Latest validated PICO frame. Live calibration must anchor to the
        # post-prepare identity, not to the frame that requested calibration.
        self._latest_frame = None
        # G1-compatible display feedback: the canvas needs measured/IK/target
        # poses and alignment readiness, not just joint residuals.
        self._feedback_sequence = 0
        self._server_epoch = uuid.uuid4().hex
        self._mapping_epoch = 0
        self._visualization = None
        # 只读诊断指标：最近一次 submit_frame 的耗时与双臂 IK 质量。
        self._last_submit = None
        # 输入帧防重放基线：identity=(device_id, connection_epoch, space_epoch)
        self._input_identity = None
        self._input_sequence = -1
        # G1 同款 live 状态机：mapping identity、preview、双握把和双键手势。
        self._mapping_identity = None
        self._mapping_instance = None
        self._needs_calibration = True
        self._input_changed = False
        self._enabled = False
        self._gripped = False
        self._ready_on_release = True
        self._engage_sequence = None
        self._processed = None
        self._decision = None
        self._buttons = {}
        self._operator_state = "idle"
        self._operator_reason = None
        # 与 G1 一致：PICO 输入不做 HMAC/配对，卡片不构造来源准入器。
        # 厂商位置直控准备与看门狗定时器都依赖 rclpy，STUB 环境降级为 None。
        if self._mode == "live":
            try:
                from legacy_direct_control import PositionControlPreparer
                self._preparer = PositionControlPreparer(
                    {}, namespace, executor, client)
                from rclpy.node import Node
                self._guard_node = Node("q5_teleop_guard")
                executor.add_node(self._guard_node)
                self._guard_node.create_timer(0.1, self._tick_sink)
            except Exception as exc:  # pragma: no cover - STUB 无 rclpy
                print(f"[teleop_control] live guard unavailable: {exc}", flush=True)
        # 示教录制/回放适配：执行器视图 + 轨迹控制器。回放与录制在 shadow 下
        # 只算不发，live 路径待真机 latency/stop 标定后开放。
        self.executor = _Q5Executor(self)
        self.trajectory = TrajectoryControl(self, notify=self._notify_completion)

    @property
    def live(self):
        return self._mode == "live"

    @property
    def clock(self):
        return self._clock

    def can_record(self):
        """录制前置：必须是 live 映射遥操、会话已开始且基准已建立、输入新鲜。

        shadow 模式结构性返回 False，与 live 红线一致；示教轨迹只能在
        真机 live 标定开放后录制。
        """
        if self._mode != "live" or not self._started or not self._calibrated:
            return False
        return self._fresh_feedback() is not None

    def input_status(self):
        if not self._started:
            return {"state": "waiting_binding", "hint": "请先 start 建立操作员会话"}
        if self._escalated:
            return {"state": "transport_error", "hint": "输入已升级停止，等待新鲜输入恢复"}
        return {"state": "fresh", "hint": None}

    def _fresh_feedback(self):
        """读当前真实关节角与角速度；任一关节缺失/反馈陈旧返回 None。"""
        if not self._available or self._client is None:
            return None
        try:
            snap = self._client.snapshot()
        except (ValueError, RuntimeError, OSError):
            return None
        if not isinstance(snap, dict) or not snap.get("fresh"):
            return None
        joints = snap.get("joints", {})
        vels = snap.get("velocities", {})
        q, dq = [], []
        for name in self._joint_order:
            value = joints.get(name)
            if value is None or not math.isfinite(float(value)):
                return None
            q.append(float(value))
            velocity = vels.get(name, 0.0)
            dq.append(float(velocity) if velocity is not None and math.isfinite(float(velocity)) else 0.0)
        return q, dq

    def _record_frame(self, frame, values14):
        """把一帧成功解算的目标连同本体反馈写入示教录制器（若正在录制）。"""
        sink = getattr(self.executor, "record_sink", None)
        if sink is None:
            return
        feedback = self._fresh_feedback()
        if feedback is None:
            return
        q, dq = feedback
        now_ns = int(self._mono_ns())
        sink.append({
            "kind": "target",
            "target_q": [float(v) for v in values14],
            "feedback_q": q,
            "feedback_dq": dq,
            "t_ns": now_ns,
            "feedback_ns": now_ns,
            "source_sequence": int(frame.get("sequence") or self._seq),
            "mapping_epoch": self._calib_generation,
            "session_id": self._operator or "local",
            "sdk_sequence": self._seq,
        })

    def _time_basis(self):
        return ("live_joint_position" if self._mode == "live"
                else "shadow_only_no_live_output")

    def _build_descriptor(self):
        lower = list(self._arms["left"].lower) + list(self._arms["right"].lower)
        upper = list(self._arms["left"].upper) + list(self._arms["right"].upper)
        raw = {
            "control_interface": SCHEMA,
            "mode": "joint_position",
            "dof": 14,
            "joint_names": list(self._joint_order),
            "units": {"angle": "rad", "time": "s"},
            "frame": "waist_yaw_link",
            "groups": [
                {"name": "arm_l", "offset": 0, "count": 7,
                 "unit": "rad", "resource": "arm_l"},
                {"name": "arm_r", "offset": 7, "count": 7,
                 "unit": "rad", "resource": "arm_r"},
            ],
            "limits": {
                "lower": [float(x) for x in lower],
                "upper": [float(x) for x in upper],
                "max_velocity": [MAX_VELOCITY_RADPS] * 14,
                "max_delta_per_step": [MAX_STEP_RAD] * 14,
            },
            "rate": {"max_hz": 50, "expected_hz": 30,
                     "watchdog_ms": self._watchdog_ms,
                     "max_obs_age_ms": self._max_obs_age_ms,
                     "time_basis": self._time_basis()},
            "force_torque": None,
        }
        return raw, parse_descriptor(raw)

    def get_tool(self):
        usage_guide = {"type": "string", "title": "使用说明（固定，无需配置）",
                       "enum": ["无需配置"], "default": "无需配置",
                       "scope": "instance"}
        command_topic = (self._binding or {}).get("command_topic", COMMAND_TOPIC)
        return {
            "name": CARD, "type": TYPE, "multiInstance": False,
            "description": "Q5 双臂遥操（G1 同款 live 门控）：PICO 输入帧经相对映射+逆解计算双臂目标；X+A 建立基准、双握把 deadman、preview 确认后下发，Y+B 复位，identity 变化自动 hold 并要求重校准。支持轨迹录制、检查与回放。",
            "configSchema": {"type": "object", "additionalProperties": False,
                             "properties": {"usage_guide": usage_guide}},
            "inputSchema": {
                "type": "object", "required": ["action"], "additionalProperties": False,
                "properties": {
                    "action": {"type": "string", "enum": [
                        "info", "config", "start", "stop", "record_start",
                        "record_stop", "recordings", "inspect",
                        "start_difference", "play", "action_status"]},
                    "input_topic": {"type": "string"},
                    "filename": {"type": "string"},
                    "action_id": {"type": "string"},
                },
                "x-resource": ["arm_l", "arm_r"],
                "x-action-params": {
                    "info": {"params": []}, "config": {"params": []},
                    "start": {"params": ["input_topic"]}, "stop": {"params": []},
                    "record_start": {"params": []},
                    "record_stop": {"params": []},
                    "recordings": {"params": []},
                    "inspect": {"params": ["filename"]},
                    "start_difference": {"params": ["filename"]},
                    "play": {"params": ["filename"]},
                    "action_status": {"params": ["action_id"]},
                },
                # 与 G1 对齐：play 是长动作，直放（filename 即可）。
                "x-completion": {"actions": ["play"], "timeout": 620},
            },
            # Canvas needs the same port metadata G1 advertises: without it the
            # PICO output port and this card's command input cannot be wired.
            "topic_in": [{"port_id": "command", "format": COMMAND_FORMAT,
                          "topic": command_topic}],
            "topic_out": [{"port_id": "state", "format": FEEDBACK_FORMAT,
                           "topic": STATE_TOPIC}],
        }

    def _check_frame(self, frame):
        if not isinstance(frame, dict):
            raise ValueError("invalid_frame")
        head = frame.get("head_reference")
        if not isinstance(head, dict) or not head.get("tracked"):
            raise ValueError("head_not_tracked")
        for side in SIDES:
            pose = frame.get(side)
            if not isinstance(pose, dict) or not pose.get("tracked"):
                raise ValueError(f"{side}_not_tracked")
            if len(pose.get("position", [])) != 3 or len(pose.get("orientation_xyzw", [])) != 4:
                raise ValueError(f"{side}_invalid_pose")
        return frame

    def _check_contract(self, frame):
        """直连 MCP 纵深校验：完整输入契约 + 本机 clock_id + 观测新鲜度。

        与 bridge DDS 侧走同一套 validate_input，避免直连方绕过契约/新鲜度边界，
        把已签名但陈旧的旧会话帧当新鲜观测送进 IK 与下发链路。
        """
        return validate_input(
            frame, clock_id=self._clock_id, now_ns=self._clock(),
            instance_id=None)

    @staticmethod
    def _identity(frame):
        return (frame.get("device_id"),
                frame.get("connection_epoch"),
                frame.get("space_epoch"))

    @staticmethod
    def _grip(frame, side):
        try:
            value = float((frame.get(side) or {}).get("grip", 0.0))
        except (TypeError, ValueError):
            return 0.0
        return value if math.isfinite(value) else 0.0

    @classmethod
    def _held(cls, frame):
        return all(cls._grip(frame, side) >= 0.5 for side in SIDES)

    @classmethod
    def _released(cls, frame):
        return all(cls._grip(frame, side) < 0.5 for side in SIDES)

    @staticmethod
    def _pressed(frame, left, right):
        def pressed(side, name):
            controls = (frame.get(side) or {}).get("controls") or {}
            buttons = controls.get("buttons") or {}
            value = buttons.get(name) or {}
            return (value.get("available") is True
                    and value.get("pressed") is True)
        return pressed("left", left) and pressed("right", right)

    def _button_event(self, frame, name, pressed):
        """Require a 1s dwell on distinct fresh samples, like G1."""
        if not pressed:
            self._buttons.pop(name, None)
            return False
        stamp = frame.get("received_monotonic_ns")
        if type(stamp) is not int or isinstance(stamp, bool) or stamp < 0:
            stamp = int(frame.get("sequence") or 0)
        start, last, fired = self._buttons.get(name, (stamp, stamp, False))
        if stamp - last > BUTTON_GAP_NS:
            start = stamp
        event = not fired and stamp - start >= BUTTON_HOLD_NS
        self._buttons[name] = (start, stamp, fired or event)
        return event

    def _stop_output_locked(self, reason, *, release=False):
        """G1-style hold: stop accepting output and leave the current pose held."""
        self._enabled = False
        self._engage_sequence = None
        self._operator_state = "hold"
        self._operator_reason = reason
        if self._mode == "live" and self._started:
            try:
                self._publish_current_hold()
            except (ValueError, RuntimeError, OSError):
                pass
            if release:
                try:
                    self._router.release(CARD)
                except (ValueError, RuntimeError, OSError):
                    pass

    def _invalidate_mapping_locked(self, reason):
        self._needs_calibration = True
        self._calibrated = False
        self._input_changed = True
        self._processed = None
        self._buttons.clear()
        self._stop_output_locked(reason, release=True)

    def _check_mapping_identity_locked(self, frame):
        identity = self._identity(frame)
        changed = False
        if (self._mapping_identity is not None
                and identity != self._mapping_identity):
            changed = True
        if self._mapping_instance is not None and (
                frame.get("instance_id") != self._mapping_instance):
            changed = True
        if changed:
            self._invalidate_mapping_locked("input_generation_changed")
        return changed

    def _check_replay(self, frame):
        """卡片侧防重放/乱序/代次回退。

        与 G1 一致，PICO 输入不做 HMAC；这里只做本地可判的序列号与代次单调。
        同身份下 sequence 必须严格前进，连接/空间代次不得回退。monotonic 新鲜度
        由 bridge 的 DDS 侧负责（跨主机 monotonic 不可比）。
        """
        seq = frame.get("sequence")
        if type(seq) is not int or isinstance(seq, bool) or seq < 0:
            raise ValueError("invalid_sequence")
        identity = self._identity(frame)
        with self._lock:
            old = self._input_identity
            if old is not None and identity[0] == old[0] and (
                    (identity[1] or 0) < (old[1] or 0)
                    or (identity[2] or 0) < (old[2] or 0)):
                raise ValueError("old_input_generation")
            if identity == old and seq <= self._input_sequence:
                raise ValueError("old_input_sequence")
            self._input_identity = identity
            self._input_sequence = seq

    # 机器人锚点：必须基于当前真实关节反馈，任一关节缺失即拒绝，不回退 HOME。
    def _robot_anchor_poses(self, snap):
        joints = snap.get("joints", {})
        poses = []
        for side, arm in self._arms.items():
            q_values = [joints.get(n) for n in arm.names]
            if any(v is None or not math.isfinite(v) for v in q_values):
                raise ValueError("arm_joint_feedback_missing")
            q = np.array(q_values, float)
            p, R = arm.fk(q)
            self._prev[side] = q
            poses.append((p, R_to_quat(R)))
        return poses

    def _ensure_live_ready(self, cancel_event=None):
        if self._preparer is None:
            raise ValueError("live_preparer_unavailable")
        # 把取消令牌传入厂商准备序列，让它在阶段之间尽早退出；已经发出的
        # 厂商动作无法凭空撤销，所以 stop() 在 worker 真正结束前不会宣称 idle。
        prepared = self._preparer._prepare(cancel_event=cancel_event)
        if (isinstance(prepared, dict)
                and prepared.get("code") == "PREPARE_CANCELLED"):
            raise ValueError("calibration_cancelled")
        if not (isinstance(prepared, dict) and prepared.get("ok")):
            raise ValueError("position_control_prepare_failed")
        ready, _status = q5_is_control_ready(self._client)
        if not ready:
            raise ValueError("q5_not_control_ready")

    def _apply(self, values, gripper):
        if gripper is not None:
            raise ValueError("teleop_no_gripper_field")
        if len(values) != 14:
            raise ValueError("invalid_dof")
        positions = {n: float(values[i]) for i, n in enumerate(self._joint_order)}
        if not self._router.acquire(CARD):
            raise RuntimeError("command_in_progress")
        if not self._router.publish(positions):
            raise RuntimeError("publish_unavailable")

    def _capture_wall_ms(self, frame):
        """把 `received_monotonic_ns`（接收主机单调时钟）经本机
        monotonic→wall 偏移反推成 Unix 时间。

        `received_monotonic_ns` 由 PICO driver 在接收主机上用与机器人同内核的
        boot monotonic 打出，时钟域可比。`source_monotonic_ns` 是头显客户端自身
        时钟，跨设备不可比，只用于追踪来源，**不参与观测年龄计算**。不采纳
        `capture_wall_ms` 传输注解。字段缺失/异常时回退本地接收时刻兜底。
        """
        received = frame.get("received_monotonic_ns")
        if (type(received) is not int or isinstance(received, bool)
                or received < 0):
            return int(self._wall_now_ms())
        mono_now = self._mono_ns()
        wall_now_ms = self._wall_now_ms()
        obs_ms = int(wall_now_ms - (mono_now - received) / 1e6)
        if not math.isfinite(obs_ms):
            return int(wall_now_ms)
        return obs_ms

    def _current_joint_positions(self):
        """读当前真实关节反馈；不可用/陈旧/缺失任一关节则返回 None。"""
        if not self._available or self._client is None:
            return None
        try:
            snap = self._client.snapshot()
        except (ValueError, RuntimeError, OSError):
            return None
        if not isinstance(snap, dict) or not snap.get("fresh"):
            return None
        joints = snap.get("joints", {})
        current = {}
        for name in self._joint_order:
            value = joints.get(name)
            if value is None or not math.isfinite(float(value)):
                return None
            current[name] = float(value)
        return current

    def _publish_current_hold(self):
        """回发当前关节位置一次，让控制器保持当前姿态而非延续上一条指令。

        反馈不可用/陈旧时不臆造位置：只保留 hold 标志，等待升级回调处理。
        """
        current = self._current_joint_positions()
        if not current:
            return
        try:
            if self._router.acquire(CARD):
                self._router.publish(current)
        except (ValueError, RuntimeError, OSError):
            pass

    def _on_watchdog(self):
        # 首次超时：先回发当前位置 hold 住姿态，再暂停下发，等待新鲜输入恢复会话。
        self._watchdog_held = True
        self._enabled = False
        self._engage_sequence = None
        self._ready_on_release = True
        self._operator_state = "hold"
        self._operator_reason = "input_stale"
        self._publish_current_hold()

    def _on_abort(self):
        # 升级（stand-down）：显式 hold 当前真实位置再释放租约。不锁死：sink 保持
        # 可恢复，但操作员必须释放并重新握把，不能靠新帧静默恢复执行力。
        self._watchdog_held = True
        self._escalated = True
        self._enabled = False
        self._engage_sequence = None
        self._ready_on_release = True
        self._operator_state = "hold"
        self._operator_reason = "transport_error"
        if not self._available:
            return
        self._publish_current_hold()
        self._router.release(CARD)

    def _tick_sink(self):
        # 与 submit_frame 共用同一把锁，避免 tick/submit 在看门狗边界竞争。
        with self._lock:
            if self._sink is None:
                return
            outcome = self._sink.tick()
            if outcome is not None:
                self._last_guard = {
                    "verdict": outcome.verdict.value,
                    "reason": outcome.reason}

    def start(self):
        # Bundle 生命周期钩子（start_all 调用）：无副作用，仅返回状态，
        # 不建立操作员会话。真正的会话开始走 begin_session（MCP action=start）。
        # 生命周期启动必须报告 ready：平台开启智能控制后据此判断卡片是否已启动；
        # 操作员会话是否建立由 started 单独表达，不能把未开会话当成卡片未启动。
        if not self._available:
            return {"state": "unavailable", "reason": "numpy_unavailable"}
        return {"ok": True, "state": "ready", "mode": self._mode,
                "started": self._started, "session_started": self._started}

    def begin_session(self, args=None):
        if not self._available:
            return {"state": "unavailable", "reason": "numpy_unavailable"}
        args = args or {}
        input_topic = args.get("input_topic") or COMMAND_TOPIC
        with self._lock:
            old_calib = self._calib_thread
            # 使旧 worker 的这一代失效；即使它还在厂商准备中，也不能再写
            # 新会话的 calibration/session 状态。新事件在下面成功 start 后建立。
            self._calib_generation += 1
            self._calib_stop.set()
        if old_calib is not None and old_calib is not threading.current_thread():
            old_calib.join(timeout=1.0)
        if old_calib is not None and old_calib.is_alive():
            # 厂商准备序列无法被强行打断时，拒绝假装新会话已经建立。
            with self._lock:
                self._calib_state = "stopping"
                self._started = False
                self._calibrated = False
                if self._available:
                    self._router.release(CARD)
            return _failure(
                "CALIBRATION_STILL_STOPPING",
                "上一次校准仍在停止厂商准备序列，请等 worker 退出后再 start")
        with self._lock:
            self._started = True
            self._calibrated = False
            self._frames = 0
            self._seq = 0
            self._watchdog_held = False
            self._escalated = False
            self._input_identity = None
            self._input_sequence = -1
            self._mapping_identity = None
            self._mapping_instance = None
            self._needs_calibration = True
            self._input_changed = False
            self._enabled = False
            self._gripped = False
            self._ready_on_release = True
            self._engage_sequence = None
            self._processed = None
            self._decision = None
            self._buttons = {}
            self._operator_state = "ready"
            self._operator_reason = "waiting_baseline_confirmation"
            self._calib_state = "idle"
            self._calib_error = None
            self._calib_thread = None
            self._calib_action_id = None
            self._calib_stop = threading.Event()
            self._operator = f"op-{uuid.uuid4().hex}"
            self._closed.clear()
            self._generation += 1
            self._binding = {"command_topic": input_topic,
                             "feedback_topic": STATE_TOPIC}
            if self._mode == "live" and self._sink is None:
                self._sink = ControlSink(
                    self._descriptor, self._apply,
                    on_watchdog=self._on_watchdog,
                    on_abort=self._on_abort,
                    require_observation=True,
                    clock=self._mono_ms,
                    wall_clock=lambda: int(self._wall_now_ms()))
        return {"ok": True, "state": "ready",
                "reason": "waiting_calibration", "mode": self._mode}

    def _finish_calib(self, state, error, generation):
        with self._lock:
            # 只有当前代 worker 能写状态；旧代 worker 即使完成/失败，也不得把
            # 新会话标成 ready，或把新会话的错误覆盖掉。
            if generation != self._calib_generation:
                return
            self._calib_state = state
            self._calib_error = error
            self._calibrated = (state == "ready")

    def _calib_is_current(self, generation, cancel_event):
        return (generation == self._calib_generation
                and not cancel_event.is_set()
                and self._started)

    def _run_calibration(self, frame, generation, cancel_event):
        """后台 worker：先跑厂商长动作准备，再基于新鲜反馈落基准。

        每次校准持有自己的 generation + cancel_event：stop/新 start 只取消
        对应代，不会把新代的事件清掉，也不会让旧 worker 改写新会话状态。
        准备阶段不持有 _lock，避免十几秒的厂商序列卡住 info/tick/提交；
        基准标定与 sink rebase 在锁内完成。注意 _lock 不可重入，锁内
        不得再调用 _finish_calib（否则同一线程二次 acquire 自死锁）。
        calibrate 不是公开动作，也不走 ACP completion；bridge 通过 info
        轮询 calibration_state 获取终态。
        """
        state, error = "failed", "calibration_failed"
        try:
            if not self._calib_is_current(generation, cancel_event):
                state, error = "failed", "calibration_cancelled"
                return
            self._ensure_live_ready(cancel_event)
            if not self._calib_is_current(generation, cancel_event):
                state, error = "failed", "calibration_cancelled"
                return
            # G1 refreshes the source sample after the prepare sequence; Q5 must
            # do the same. PICO may reconnect during the multi-second vendor
            # prepare, so the frame that requested calibration can already have
            # a stale device/space identity.
            with self._lock:
                latest = copy.deepcopy(self._latest_frame)
            if latest is not None:
                received = latest.get("received_monotonic_ns")
                if (type(received) is not int or isinstance(received, bool)
                        or not 0 <= self._clock() - received
                        <= MAX_OBS_AGE_MS * 1_000_000):
                    state, error = "failed", "input_stale_for_calibration"
                    return
                frame = latest
            snap = self._client.snapshot()
            if not snap.get("fresh"):
                state, error = "failed", "joint_state_stale"
                return
            cancelled = False
            with self._lock:
                if not self._calib_is_current(generation, cancel_event):
                    cancelled = True
                else:
                    robot_poses = self._robot_anchor_poses(snap)
                    self._mapping.calibrate(frame, robot_poses)
                    self._mapping_identity = self._identity(frame)
                    self._mapping_instance = frame.get("instance_id")
                    self._mapping_epoch += 1
                    self._needs_calibration = False
                    self._input_changed = False
                    self._enabled = False
                    self._gripped = self._held(frame)
                    self._ready_on_release = not self._gripped
                    self._engage_sequence = None
                    self._processed = None
                    self._buttons.clear()
                    self._operator_state = "ready"
                    self._operator_reason = "release_buttons_then_regrip"
                    if self._sink is not None:
                        joints = snap.get("joints", {})
                        baseline = [float(joints[n]) for n in self._joint_order]
                        self._sink.rebase(baseline)
            if cancelled:
                state, error = "failed", "calibration_cancelled"
                return
            state, error = "ready", None
        except Exception as exc:  # noqa: BLE001 - 后台线程不允许抛出未捕获异常
            state, error = "failed", f"{type(exc).__name__}: {exc}"
        finally:
            self._finish_calib(state, error, generation)

    def _begin_live_calibration(self, frame):
        with self._lock:
            if self._calib_state == "preparing":
                return {"ok": True, "state": "preparing",
                        "reason": "calibration_in_progress"}
            if self._calib_state == "stopping":
                return _failure(
                    "CALIBRATION_STILL_STOPPING",
                    "上一次校准仍在停止厂商准备序列，请稍后再 calibrate")
            if self._calib_state == "ready":
                return {"ok": True, "state": "calibrated"}
            self._calib_generation += 1
            generation = self._calib_generation
            cancel_event = threading.Event()
            self._calib_stop = cancel_event
            self._calib_action_id = None
            self._calib_state = "preparing"
            self._calib_error = None
            self._calibrated = False
            self._calib_thread = threading.Thread(
                target=self._run_calibration,
                args=(frame, generation, cancel_event),
                daemon=True, name="q5-teleop-calib")
            self._calib_thread.start()
        return {"ok": True, "state": "preparing",
                "reason": "calibration_queued"}

    def _calibrate_impl(self, frame):
        """Private calibration path shared by submit_frame; not an MCP action."""
        if not self._started:
            return _failure("NOT_STARTED", "请先 start 建立操作员会话")
        snap = self._client.snapshot()
        if not snap.get("fresh"):
            return _failure(
                "JOINT_STATE_UNAVAILABLE",
                "缺少新鲜关节反馈，拒绝基于虚构姿态校准")
        if self._mode == "live":
            return self._begin_live_calibration(frame)
        # shadow：纯数值标定，毫秒级，保持同步。
        with self._lock:
            robot_poses = self._robot_anchor_poses(snap)
            self._mapping.calibrate(frame, robot_poses)
            self._mapping_identity = self._identity(frame)
            self._mapping_instance = frame.get("instance_id")
            self._mapping_epoch += 1
            self._needs_calibration = False
            self._input_changed = False
            self._enabled = False
            self._gripped = self._held(frame)
            self._ready_on_release = not self._gripped
            self._engage_sequence = None
            self._processed = None
            self._buttons.clear()
            self._operator_state = "ready"
            self._operator_reason = "release_buttons_then_regrip"
            self._calibrated = True
            self._calib_state = "ready"
            self._calib_error = None
        return {"ok": True, "state": "calibrated"}

    def calibrate(self, frame):
        frame = self._check_frame(frame)
        frame = self._check_contract(frame)
        self._check_replay(frame)
        return self._calibrate_impl(frame)

    def submit_frame(self, frame):
        try:
            frame = self._check_frame(frame)
        except ValueError as exc:
            # G1 holds immediately when tracking is lost; do not wait for the
            # 300ms sink watchdog before releasing live output.
            with self._lock:
                if self._started and self._mode == "live":
                    reason = ("tracking_lost"
                              if "tracked" in str(exc) else "invalid_input")
                    self._stop_output_locked(reason, release=True)
            raise
        frame = self._check_contract(frame)
        self._check_replay(frame)
        with self._lock:
            self._latest_frame = copy.deepcopy(frame)
        if not self._started:
            return _failure("NOT_STARTED", "请先 start 建立操作员会话")
        result = {"mode": self._mode, "arms": {}}
        started = time.perf_counter()
        with self._lock:
            self._check_mapping_identity_locked(frame)
            if not self._calibrated:
                if self._calib_state == "preparing":
                    return {"ok": True, "state": "preparing",
                            "reason": "calibration_in_progress"}
                if self._mode == "shadow":
                    # Shadow keeps the existing auto-calibration behaviour; it
                    # never publishes and is not an operator live session.
                    return self._calibrate_impl(frame)
                # G1: X+A while both grips are released establishes the
                # baseline. Do not auto-calibrate a live session.
                confirm = (self._released(frame)
                           and self._pressed(frame, "x", "a"))
                if self._button_event(frame, "confirm", confirm):
                    return self._calibrate_impl(frame)
                self._operator_state = "ready"
                self._operator_reason = "waiting_baseline_confirmation"
                return {"ok": True, "state": "waiting_calibration",
                        "reason": self._operator_reason}

            # G1: Y+B while released requests a full mapping reset. The next
            # live output requires a fresh X+A calibration.
            reset = (self._released(frame)
                     and self._pressed(frame, "y", "b"))
            confirm = (self._released(frame)
                       and self._pressed(frame, "x", "a"))
            if self._mode == "live" and self._button_event(
                    frame, "reset", reset and not confirm):
                self._needs_calibration = True
                self._calibrated = False
                self._mapping.anchor = None
                self._mapping_identity = None
                self._mapping_instance = None
                self._processed = None
                self._buttons.clear()
                self._stop_output_locked("reset_requested", release=True)
                self._operator_state = "ready"
                self._operator_reason = "waiting_baseline_confirmation"
                return {"ok": True, "state": "waiting_calibration",
                        "reason": self._operator_reason}

            # G1: once enabled, X+A is an operator pause, not a live command.
            if (self._mode == "live" and self._enabled
                    and self._button_event(frame, "confirm",
                                           confirm and not reset)):
                self._stop_output_locked("operator_pause", release=True)
                self._gripped = self._held(frame)
                self._ready_on_release = not self._gripped
                self._operator_state = "ready"
                self._operator_reason = "release_buttons_then_regrip"
                return {"ok": True, "published": False,
                        "reason": self._operator_reason}

            targets = self._mapping.targets(frame)
            values14 = []
            solutions = {}
            all_solved = True
            for side, arm in self._arms.items():
                tp, tq = targets[side]
                q, pres, rres, iters = arm.solve_ik(
                    tp, quat_to_R(tq), self._prev[side])
                solutions[side] = q
                # 统一转原生 Python 标量：numpy float64/bool_/int 不能被
                # HTTP 层 json.dumps 序列化，会把成功响应变成 500。
                pres, rres = float(pres), float(rres)
                iters = int(iters)
                solved = bool(pres < POS_TOL and rres < ROT_TOL)
                all_solved = all_solved and solved
                if solved:
                    # 仅接受收敛解作为下一帧种子，停滞解不污染基线。
                    self._prev[side] = q
                values14.extend(float(v) for v in q)
                result["arms"][side] = {
                    "position_residual": pres, "rotation_residual": rres,
                    "ik_iterations": iters, "ik_solved": solved,
                    "joints_deg": [round(math.degrees(float(v)), 2) for v in q],
                }
            result["ik_solved"] = bool(all_solved)
            self._frames += 1
            self._decision = {
                "state": "preview" if all_solved else "hold",
                "source_seq": int(frame.get("sequence") or 0),
                "solved": bool(all_solved),
                "monotonic_ns": self._clock(),
            }
            self._update_visualization(frame, targets, solutions, all_solved)
            if all_solved and (self._mode == "shadow" or self._enabled):
                self._record_frame(frame, values14)
            # 仅用于诊断：区分映射目标不可达、IK 迭代过多、还是 CPU/超时。
            self._last_submit = {
                "duration_ms": round((time.perf_counter() - started) * 1000, 3),
                "ik_solved": bool(all_solved),
                "arms": {
                    side: {key: arm[key] for key in (
                        "position_residual", "rotation_residual",
                        "ik_iterations", "ik_solved", "joints_deg")}
                    for side, arm in result["arms"].items()
                },
            }
            if self._mode != "live":
                result["published"] = False
                self._last = result
                return {"ok": True, **result}

            # G1 live gate: preview must be solved, both grips form the
            # deadman, and the grip edge must happen after the baseline.
            held = self._held(frame)
            rising = held and not self._gripped
            self._gripped = held
            if not held:
                if self._enabled:
                    self._stop_output_locked("operator_pause", release=True)
                self._engage_sequence = None
                self._ready_on_release = True
                self._operator_state = "ready"
                self._operator_reason = "regrip_required"
                result["published"] = False
                result["reason"] = self._operator_reason
                self._last = result
                return {"ok": True, **result}
            elif not self._enabled:
                if rising:
                    self._engage_sequence = (
                        int(frame.get("sequence") or 0)
                        if self._ready_on_release else None)
                    self._ready_on_release = False
                elif self._engage_sequence is not None:
                    decision = self._decision or {}
                    fresh = (decision.get("state") == "preview"
                             and 0 <= self._clock() - decision.get(
                                 "monotonic_ns", 0) <= PREVIEW_TTL_NS)
                    if (fresh and decision.get("solved") is True
                            and decision.get("source_seq", -1)
                            >= self._engage_sequence):
                        self._enabled = True
                        self._processed = None
                        self._engage_sequence = None
                        self._operator_state = "active"
                        self._operator_reason = None
                if not self._enabled:
                    result["published"] = False
                    result["reason"] = self._operator_reason or "regrip_required"
                    self._last = result
                    return {"ok": True, **result}
            if self._enabled and not all_solved:
                self._stop_output_locked("ik_unavailable", release=True)
                result["published"] = False
                result["reason"] = "ik_unavailable"
                self._last = result
                return {"ok": True, **result}

            self._seq += 1
            # obs_stamp_ms 取签名内 received_monotonic_ns（接收主机时刻）反推，
            # 不用本地接收时刻盖（否则观测年龄恒近零，陈旧观测被当新鲜放行）；
            # source 头显时钟跨设备不可比，不参与；未签名 capture_wall_ms 不采纳。
            obs_ms = self._capture_wall_ms(frame)
            message = {
                "schema": SCHEMA, "mode": "joint_position",
                "dof": 14, "source": CARD, "seq": self._seq,
                "stamp_ms": int(self._wall_now_ms()),
                "obs_stamp_ms": obs_ms,
                "ttl_ms": self._live_ttl_ms, "values": values14,
            }
            outcome = self._sink.submit(message)
            result["sink_verdict"] = outcome.verdict.value
            result["reason"] = outcome.reason
            result["published"] = outcome.applied
            if outcome.applied:
                if self._watchdog_held:
                    result["announcement"] = "control_resumed"
                self._escalated = False
                self._watchdog_held = False
        self._last = result
        return {"ok": True, **result}

    def _update_visualization(self, frame, targets, solutions, all_solved):
        """Build the G1-style measured/IK/target pose sample for the canvas."""
        feedback = self._fresh_feedback()
        now = self._clock()
        if feedback is None:
            self._visualization = {
                "schema": "motus.g1-visualization.v1",
                "available": False, "reason": "feedback_unavailable",
                "sampled_ns": now, "mapping_epoch": self._mapping_epoch,
                "measured": [], "ik": [], "command": [], "targets": [],
                "alignment": {"state": "unavailable", "ready": False},
            }
            return
        q_measured, _ = feedback
        measured, ik, target_points = {}, {}, {}
        split = len(self._arms["left"].names)
        for index, (side, arm) in enumerate(self._arms.items()):
            measured_q = np.asarray(
                q_measured[index * split:(index + 1) * split], float)
            chain = getattr(arm, "chain_points", None)
            measured[side] = (chain(measured_q) if chain is not None
                              else [arm.fk(measured_q)[0].tolist()])
            if all_solved and side in solutions:
                ik[side] = (chain(solutions[side]) if chain is not None
                            else [arm.fk(solutions[side])[0].tolist()])
            target_points[side] = [float(v) for v in targets[side][0]]
        alignment = {
            "state": "ready" if all_solved else "unreachable",
            "ready": bool(all_solved),
            "error_reference": "ik" if all_solved else "requested_target",
        }
        for side in SIDES:
            reference = (ik[side] if all_solved and ik.get(side)
                         else measured[side])
            point = reference[-1] if reference else target_points[side]
            alignment[side] = {
                "position_error_m": float(math.dist(point, target_points[side])),
                "orientation_error_rad": 0.0,
                "position_tolerance_m": 0.03,
                "orientation_tolerance_rad": math.radians(15),
            }
        self._visualization = {
            "schema": "motus.g1-visualization.v1",
            "available": True,
            "mode": self._mode,
            "state": self._operator_state,
            "reason": self._operator_reason or "",
            "feedback_fresh": True,
            "feedback_age_ms": 0.0,
            "intent_received_ns": frame.get("received_monotonic_ns"),
            "sampled_ns": now,
            "valid_until_ns": now + 200_000_000,
            "mapping_epoch": self._mapping_epoch,
            "alignment": alignment,
            "measured": [measured["left"], measured["right"]],
            "ik": [ik["left"], ik["right"]] if all_solved else [],
            "command": ([ik["left"], ik["right"]]
                        if self._enabled and all_solved else []),
            "targets": [target_points["left"], target_points["right"]],
            "torso": [],
        }

    def display_feedback(self):
        """Return the same visualization/alignment shape G1 exposes to Canvas."""
        visual = copy.deepcopy(
            self._visualization
            or {"available": False, "reason": "feedback_unavailable"})
        alignment = visual.pop(
            "alignment", {"state": "unavailable", "ready": False})
        now = self._clock()
        valid = (self._calibrated and not self._needs_calibration
                 and not self._input_changed and visual.get("available") is True)
        if not valid:
            visual.update(available=False, stale=False, measured=[], ik=[],
                          command=[], targets=[], torso=[])
            alignment = {"state": "unavailable", "ready": False}
        else:
            sampled = visual.get("sampled_ns", 0)
            intent = visual.get("intent_received_ns") or sampled
            visual["intent_age_ms"] = max(0.0, (now - intent) / 1e6)
            visual["feedback_age_ms"] = max(0.0, (now - sampled) / 1e6)
            visual["stale"] = (
                not 0 <= now - sampled <= 200_000_000
                or now >= visual.get("valid_until_ns", 0))
            if visual["stale"]:
                visual["feedback_fresh"] = False
                alignment = {"state": "unavailable", "ready": False}
            elif (self._enabled
                  and alignment.get("state") not in ("unavailable",
                                                      "unreachable")):
                alignment.update(state="active", ready=False)
        return {"visualization": visual, "alignment": alignment}

    def feedback(self):
        """G1-compatible feedback object consumed by the teleop canvas."""
        with self._lock:
            self._feedback_sequence += 1
            input_status = self.input_status()
            execution = {
                "state": self._operator_state,
                "reason": self._operator_reason,
                "output_active": self._enabled,
                "ownership_held": self._started,
                "hold_confirmed": not self._watchdog_held,
                "stop_confirmed": not self._started,
                "applied_sequence": self._seq,
                "armed": self._started,
                "started": bool(self._operator),
                "mode": self._mode,
            }
            identity = self._input_identity or (None, 0, 0)
            visualization = self.display_feedback()
            return {
                "schema": FEEDBACK_SCHEMA,
                "text": (f"遥操：{self._operator_state} | "
                         f"输入：{input_status['state']} | "
                         f"帧：{self._input_sequence} | "
                         f"下发：{self._enabled}"),
                "instance_id": self._mapping_instance or "",
                "control_instance_id": CARD,
                "server_epoch": self._server_epoch,
                "sequence": self._feedback_sequence,
                "emitted_monotonic_ns": self._clock(),
                "clock_id": self._clock_id,
                "source_sequence": self._input_sequence,
                "connection_epoch": identity[1] or 0,
                "space_epoch": identity[2] or 0,
                "operator_session_id": self._operator,
                "mapping_epoch": self._mapping_epoch,
                "state": self._operator_state,
                "reason": self._operator_reason,
                "input_status": input_status,
                "execution": execution,
                "decision": copy.deepcopy(self._decision),
                "receipts": [],
                "capabilities": [],
                **visualization,
            }

    def info(self):
        thread = self._calib_thread
        state = self._calib_state
        if state == "stopping" and (thread is None or not thread.is_alive()):
            state = "idle"
        return {
            "ok": True,
            "state": ("active" if self._started else "idle"),
            "mode": self._mode, "calibrated": self._calibrated,
            "live_available": self._mode == "live",
            "live_blocked_reason": (
                None if self._mode == "live" else "shadow_mode"),
            "needs_calibration": self._needs_calibration,
            "output_enabled": self._enabled,
            "operator_state": self._operator_state,
            "operator_reason": self._operator_reason,
            "decision": self._decision,
            "input_status": self.input_status(),
            "mapped": bool(self._calibrated and not self._needs_calibration),
            "operator_session_id": self._operator,
            "mapping_epoch": self._mapping_epoch,
            "feedback": self.feedback() if self._started else None,
            "calibration_state": state,
            "calibration_error": self._calib_error,
            "calibration_action_id": self._calib_action_id,
            "calibration_thread_alive": bool(thread is not None and thread.is_alive()),
            "time_basis": self._time_basis(),
            "frames_processed": self._frames,
            "watchdog_held": self._watchdog_held,
            "escalated": self._escalated,
            "last_guard": self._last_guard,
            "last_submit": self._last_submit,
            "descriptor": self._descriptor_raw,
            "sink_counters": (dict(self._sink.counters)
                               if self._sink is not None else {}),
            "router": self._router.status() if self._available else None,
            "binding": self._binding,
            **self.trajectory.info(),
            **{k: self.get_tool()[k] for k in ("topic_in", "topic_out")},
        }

    def stop(self):
        with self._lock:
            # 先让当前代 worker 看到取消，并立即停止接收新帧/释放命令租约；
            # 但厂商准备序列可能已经发出动作，worker 未退出前不能宣称 idle。
            self._calib_stop.set()
            calib_thread = self._calib_thread
            self._started = False
            self._calibrated = False
            self._watchdog_held = False
            self._escalated = False
            self._input_identity = None
            self._input_sequence = -1
            self._generation += 1
            self._closed.set()
            self._operator = None
            self._binding = None
            if getattr(self.executor, "record_sink", None) is not None:
                self.executor.record_sink = None
            self.trajectory.stop()
            if self._available:
                self._router.release(CARD)
        if calib_thread is not None and calib_thread is not threading.current_thread():
            calib_thread.join(timeout=1.0)
        with self._lock:
            if calib_thread is not None and calib_thread.is_alive():
                # 不谎报 stop 完成：worker 还在等厂商动作/服务返回，状态保持
                # stopping，后续 stop/info 可继续观察；旧 worker 已因 generation
                # 失效，不会把当前会话标成 ready。
                self._calib_state = "stopping"
                return {"ok": True, "state": "stopping",
                        "reason": "calibration_still_running"}
            self._calib_state = "idle"
            self._calib_error = None
            self._calib_thread = None
            self._calib_action_id = None
        return {"ok": True, "state": "idle"}

    def dispatch(self, action, args):
        try:
            if action in ("info", "config"):
                return self.info()
            if action == "start":
                return self.begin_session(args)
            # 与 G1 对齐的轨迹动作，直接复用同一个 TrajectoryControl；
            # calibrate/submit_frame 仍保留为 bridge 内部动作，不进入下拉。
            if action in ("record_start", "record_stop", "recordings",
                          "inspect", "start_difference", "play", "action_status"):
                if action == "play":
                    args = dict(args, _tool=CARD)
                return self.trajectory.dispatch(action, args)
            if action == "submit_frame":
                return self.submit_frame(args.get("frame"))
            if action == "stop":
                return self.stop()
            return None
        except (ValueError, RuntimeError, OSError) as exc:
            return _failure("TELEOP_ERROR", str(exc))


class _Q5Executor:
    """Arm/feedback view exposed to the teaching workbench.

    Does not own motion or leases; the teleop controller remains the only
    caller of the shared router. This adapter only reads state and exposes
    profile/limits/feedback expected by the trajectory layer.
    """

    def __init__(self, control):
        self.control = control
        arm_lower = list(control._arms["left"].lower) + list(control._arms["right"].lower)
        arm_upper = list(control._arms["left"].upper) + list(control._arms["right"].upper)
        self.limits = list(zip(arm_lower, arm_upper))
        self.profile = {
            "profile_id": PROFILE_ID,
            "version": PROFILE_VERSION,
            "arm_joint_names": list(control._joint_order),
            "urdf_sha256": _urdf_sha256(),
            "locked_joints": {},
        }
        self.record_sink = None
        self.last_q = None

    @property
    def lock(self):
        return self.control._lock

    @property
    def boot_id(self):
        return self.control._clock_id

    @property
    def session_id(self):
        return self.control._operator

    @property
    def feedback_epoch(self):
        return self.control._frames

    @property
    def profile_sha256(self):
        return self.profile["urdf_sha256"]

    @property
    def state(self):
        return "active" if self.control._started else "idle"

    @property
    def opening(self):
        return self.control._calib_thread is not None

    def status(self):
        return {
            "state": self.state,
            "ownership_held": self.control._started,
            "opening": self.opening,
            "release": {"operation_id": None, "completed": bool(not self.control._started)},
        }

    def _fresh(self):
        feedback = self.control._fresh_feedback()
        if feedback is None:
            raise ValueError("no_fresh_feedback")
        q, dq = feedback
        self.last_q = q
        return self.boot_id, q, dq


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)
