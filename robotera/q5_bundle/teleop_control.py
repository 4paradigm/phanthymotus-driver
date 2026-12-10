"""Q5 双臂遥操控制卡（PICO 遥操链路的 Q5 接收适配）。

把 PICO 输入帧映射成 Q5 双臂关节角：相对映射输出每臂末端目标，再用数值逆解
得到 7 个手臂关节。默认 shadow 模式只算不发，live 模式经共享 BodyCommandRouter
发往 /wr1_controller/commands。本卡不依赖 rclpy 即可完成映射计算，无硬件时
可在 STUB 环境用于验证与演示；ROS topic 桥接在真机阶段对齐 G1 teleop_bus。
"""
from __future__ import annotations

import math
import threading
import xml.etree.ElementTree as ET
from pathlib import Path

try:
    import numpy as np
    _NUMPY_OK = True
except Exception:  # pragma: no cover - 极小镜像缺 numpy 时降级
    _NUMPY_OK = False

from body_command import get_router

CARD = "teleop_control"
TYPE = "actuator"
URDF_PATH = Path(__file__).parent / "resource" / "q5_model.urdf"
SIDES = ("left", "right")
POS_TOL = 1e-3
ROT_TOL = 1e-3
MAX_ITER = 80
DAMPING = 5e-2
EPS = 1e-6
HOME = (0.0, 0.0, 0.0, -1.2, 0.0, 0.0, 0.0)  # 弯肘非奇异锚点构型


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
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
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
        if not _NUMPY_OK:
            self._available = False
            return
        self._available = True
        self._client = client
        self._router = get_router(client, executor)
        self._mode = plugin_config.get("mode", "shadow")
        if self._mode not in ("shadow", "live"):
            raise ValueError("invalid_mode")
        scale = float(plugin_config.get("position_scale", 0.5))
        if not 0 < scale <= 1:
            raise ValueError("invalid_position_scale")
        self._arms = {
            "left": UrdfArm("waist_yaw_link", "left_hand_palm_link"),
            "right": UrdfArm("waist_yaw_link", "right_hand_palm_link"),
        }
        self._mapping = Q5RelativeMapping(scale)
        self._prev = {side: np.array(HOME) for side in SIDES}
        self._lock = threading.Lock()
        self._started = False
        self._calibrated = False
        self._frames = 0
        self._last = None

    # 机器人锚点：优先用当前关节反馈，缺失时退回 home
    def _robot_anchor_poses(self):
        poses = []
        snap = self._client.snapshot() if hasattr(self._client, "snapshot") else {}
        joints = snap.get("joints", {}) if snap.get("fresh") else {}
        for side, arm in self._arms.items():
            q = np.array([joints.get(n) for n in arm.names], float)
            if np.any(~np.isfinite(q)):
                q = np.array(HOME)
            p, R = arm.fk(q)
            self._prev[side] = q
            poses.append((p, R_to_quat(R)))
        return poses

    def get_tool(self):
        return {
            "name": CARD, "type": TYPE, "multiInstance": False,
            "description": "Q5 双臂遥操：PICO 输入帧经相对映射+逆解驱动双臂。先 start，再 calibrate 确认基准，之后逐帧 submit_frame。默认 shadow 只算不发；切 live 前确认运动空间无人无障碍。",
            "inputSchema": {
                "type": "object", "required": ["action"], "additionalProperties": False,
                "properties": {
                    "action": {"type": "string", "enum": [
                        "start", "calibrate", "submit_frame", "stop", "info"]},
                    "frame": {"type": "object", "description": "PICO 输入帧：head_reference/left/right，各含 tracked、position、orientation_xyzw"},
                },
                "x-action-params": {
                    "start": {"params": []},
                    "calibrate": {"params": ["frame"]},
                    "submit_frame": {"params": ["frame"]},
                    "stop": {"params": []},
                    "info": {"params": []},
                },
            },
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

    def start(self):
        if not self._available:
            return {"state": "unavailable", "reason": "numpy_unavailable"}
        self._started = True
        self._calibrated = False
        self._frames = 0
        return {"ok": True, "state": "ready", "reason": "waiting_calibration", "mode": self._mode}

    def calibrate(self, frame):
        frame = self._check_frame(frame)
        with self._lock:
            robot_poses = self._robot_anchor_poses()
            self._mapping.calibrate(frame, robot_poses)
            self._calibrated = True
        return {"ok": True, "state": "calibrated"}

    def submit_frame(self, frame):
        frame = self._check_frame(frame)
        if not self._calibrated:
            return _failure("NOT_CALIBRATED", "请先 calibrate 再 submit_frame")
        result = {"mode": self._mode, "arms": {}}
        positions = {}
        with self._lock:
            targets = self._mapping.targets(frame)
            for side, arm in self._arms.items():
                tp, tq = targets[side]
                q, pres, rres, iters = arm.solve_ik(tp, quat_to_R(tq), self._prev[side])
                self._prev[side] = q
                for n, v in zip(arm.names, q):
                    positions[n] = float(v)
                result["arms"][side] = {
                    "position_residual": pres, "rotation_residual": rres,
                    "ik_iterations": iters,
                    "joints_deg": [round(math.degrees(v), 2) for v in q],
                }
            self._frames += 1
            if self._mode == "live":
                if not self._router.acquire(CARD):
                    return _failure("COMMAND_IN_PROGRESS", "另一张 body 卡正占用命令发布器")
                result["published"] = self._router.publish(positions)
        self._last = result
        return {"ok": True, **result}

    def info(self):
        return {"ok": True, "state": ("active" if self._started else "idle"),
                "mode": self._mode, "calibrated": self._calibrated,
                "frames_processed": self._frames,
                "router": self._router.status() if self._available else None}

    def stop(self):
        with self._lock:
            if self._available:
                self._router.release(CARD)
            self._started = False
        return {"ok": True, "state": "stopped"}

    def dispatch(self, action, args):
        try:
            if action == "start":
                return self.start()
            if action == "calibrate":
                return self.calibrate(args.get("frame"))
            if action == "submit_frame":
                return self.submit_frame(args.get("frame"))
            if action == "stop":
                return self.stop()
            if action == "info":
                return self.info()
            return None
        except (ValueError, RuntimeError, OSError) as exc:
            return _failure("TELEOP_ERROR", str(exc))


def make_plugin(plugin_config, namespace, executor, client):
    return Plugin(plugin_config, namespace, executor, client)
