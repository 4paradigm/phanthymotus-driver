"""x-humanoid/tianyi2.0/weigh.py — 天轶2.0 腕部六维力托举称重卡（实验性）。

一张普通的 actuator 卡。怎么用写在卡片描述里，由调用方（大模型或画布）按步骤调用；
本卡不调用 Agent Core 的任何接口之外的东西，也不调用其他卡片：

  1. ``prepare``（会动，要 confirm=true）：抬到托举姿态（掌心朝上）、四指立起围住掌心、
     空手去皮。调用前掌心必须是空的。约 20 秒，走 ACP。
  2. 调用方告诉用户把东西放到掌心。
  3. ``weigh``（不动）：等物品放上、读数稳定后测量，同步返回重量。称完手臂保持举起，
     拿走物品后可以接着再 ``weigh`` 下一件。
  4. ``reset``（会动，要 confirm=true）：张开手指、放下手臂、清除零点。走 ACP。
  ``read``：只读状态（是否在托举姿态、零点、掌上读数、最近一次结果）。

手臂和手指的指令由本卡自己的发布者直接下发到 ``/arm/cmd_pos`` 和
``/inspire_hand/ctrl/{left,right}_hand``（与 arm / hand 卡下发的是同一种消息），
不经过那两张卡。发指令前本卡自己做安全预检：关节状态新鲜、没有电机报错、没有急停、
手臂静止（静止才说明没有别的程序在驱动它）、目标在关节限位内。

为什么 ``weigh`` 是同步的：Agent Core 对成功的 ACP 完成通知只保留耗时类字段，
重量放在完成通知里会被丢掉。测量最长约 45 秒，在 actuator 的 60 秒同步时限之内。

原理：传感器读数 = 零点偏置 + 手自身重力 + 物体重力。姿态不变时前两项不变，
所以 mass = |F − F₀| / g / scale，用三维力向量，不只看 fz。姿态一变 F₀ 就失效，
因此去皮时记录 7 个关节角，称重时偏差超过阈值就判无效。

2026-11-23 可行性测试（右手，肘 −90°、腕 yaw −90°，0.2–1.28 kg）：
  - 原始读数偏高约 7%（scale ≈ 1.068，见 DEFAULT_SCALE），0.2–1.2 kg 符合同一个比例；
  - 20 分钟内零点漂移 ≤ 8 g；空载 |ΔF| 有 5–8 g 的正偏差（噪声向量的长度）；
  - 1.28 kg 时肩、肘角度不变，腕 roll 下压 0.76°，电流约为额定的 40%。
2026-11-25 电子秤标定见 low_load_correction 的注释。结果一律标 ``experimental``。

计算和动作编排（``WeighEngine``）不依赖 ROS，单元测试见 tests/test_tianyi_weigh.py。
"""

from __future__ import annotations

import json
import math
import os
import tempfile
import threading
import time
from collections import deque
from pathlib import Path
from uuid import uuid4

G = 9.81

SIDES = ("right", "left")

ARM_JOINT_IDS = {
    "right": (21, 22, 23, 24, 25, 26, 27),
    "left": (11, 12, 13, 14, 15, 16, 17),
}

# 天轶 2.0 关节规格（与 device.py 的 _RATED_MOTOR_CURRENT_A、ArmPlugin 的限位表一致；
# 测试 test_constants_match_device 核对）。本模块不依赖 rclpy，所以单独保留一份。
RATED_CURRENT_A = {
    11: 35.0, 12: 23.0, 13: 8.0, 14: 8.0, 15: 8.0, 16: 5.0, 17: 5.0,
    21: 35.0, 22: 23.0, 23: 8.0, 24: 8.0, 25: 8.0, 26: 5.0, 27: 5.0,
}
JOINT_LIMITS_DEG = {
    "left": [(-170, 170), (-15, 150), (-170, 170), (-150, 15), (-170, 170), (-45, 60), (-95, 75)],
    "right": [(-170, 170), (-150, 15), (-170, 170), (-150, 15), (-170, 170), (-45, 60), (-75, 95)],
}

FORCE_TOPICS = {"right": "/arm_6dof_right", "left": "/arm_6dof_left"}
ARM_STATUS_TOPIC = "/arm/status"
POWER_STATUS_TOPIC = "/power/board/key_status"
ARM_CMD_TOPIC = "/arm/cmd_pos"
HAND_CMD_TOPICS = {"right": "/inspire_hand/ctrl/right_hand", "left": "/inspire_hand/ctrl/left_hand"}
HAND_FINGERS = ("little", "ring", "middle", "index", "thumb_bend", "thumb_rotation")

# 2026-11-23 用一加 13（官方 213 g）称 5 次得 1.068 ± 0.021。部署后用 calibrate 写入每只手的值
# （2026-11-25 电子秤：右 1.066、左 1.075）；没标定时结果带 uncalibrated_default_scale 警告。
DEFAULT_SCALE = 1.068
DEFAULT_SCALE_SOURCE = "default_phone_ref_2026-11-23"
MAX_DURATION_S = 5.0

DEFAULTS = {
    "sides": ["left", "right"],      # 订阅并允许使用的手
    "state_file": "/opt/phanthy-motus/data/tianyi-weigh.json",
    "default_scale": DEFAULT_SCALE,
    "scale_min": 0.85,
    "scale_max": 1.15,
    "block_s": 0.5,                  # 分块长度
    "block_step_n": 0.15,            # 相邻块均值差上限（约 15 g）
    "window_drift_n": 0.25,          # 任一块与首块的差上限
    "block_sd_n": 0.5,               # 块内标准差上限
    "min_rate_hz": 80.0,             # 力数据最低频率
    "max_gap_s": 0.5,                # 力/关节数据断流上限
    "joint_speed_rad_s": 0.02,       # 关节静止判据
    "joint_span_deg": 0.5,           # 窗口内关节角跨度上限
    # 相对去皮时的关节偏差上限。重力方向偏 θ 时读数误差约 1−cos θ：1.5° 时 < 0.04%，可以忽略；
    # 0.5° 太紧——600 g 物体就把腕部压下 0.3–0.4°，1.28 kg 压下 0.76°。
    "joint_dev_deg": 1.5,
    # 电流 / 额定电流 上限，同时充当负载上限（腕部电机最先吃紧）。实测 0.6 kg 约 19–24%，
    # 1.28 kg（掌心摊开）约 40%；60% 按比例估算掌心约 2 kg，未实测。
    "current_ratio_max": 0.6,
    "tare_ttl_s": 900.0,             # 去皮有效期
    "load_limit_kg": None,           # 固定重量上限（kg）；None = 不设，由 current_ratio_max 判定
    "resolution_kg": 0.02,           # 分辨率；低于此值标 below_resolution
    "min_calibration_kg": 0.2,       # 实测校准的最小参考质量
    "max_calibration_kg": 3.0,       # 未设 load_limit_kg 时，实测校准参考质量的上限（防输错单位）
    "default_duration_s": 3.0,
    "default_timeout_s": 8.0,
    "max_timeout_s": 10.0,           # 单次稳定窗口等待上限
    "data_grace_s": 2.0,             # 刚启动时等数据到达的宽限
    "history_s": 12.0,               # 缓冲区保留时长（≥ 最长窗口 5 s）
    "poll_s": 0.2,
    "joint_min_interval_s": 0.02,    # /arm/status 抽帧间隔（原始约 490 Hz）
    "status_max_age_s": 2.0,         # 动作前要求 /arm/status 不旧于此
    # ── 托举姿态（左臂默认取右臂的镜像）──
    # [肩pitch,肩roll,肩yaw,肘pitch,腕yaw,腕pitch,腕roll]（度），2026-11-23 可行性测试实测姿态
    "pose_deg": [5.0, 5.6, 0.0, -90.0, -90.0, 9.0, 0.1],
    "rest_deg": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],   # 手臂垂下的位置；reset 回到这里
    "rest_zone_deg": 20.0,           # 每个关节离 rest_deg 不超过此值算"垂下"：prepare 从当前角度直接抬
    # 大致垂下但超出 rest_zone_deg（2026-11-27 真机：驱动重启后右腕 pitch 坠到 20.6°）：先慢速回到
    # rest_deg 再抬。离 rest_deg 更远的姿态不自动动。
    "hang_zone_deg": 35.0,
    "pose_speed": 0.3,               # rad/s，与可行性测试一致
    "arrive_tol_deg": 3.0,           # 到位容差（与 arm 卡的反馈容差一致）
    "arrive_speed_rad_s": 0.02,
    # 动作前手臂须静止：关节速度超过这个值，说明有别的程序（arm / servo 卡等）正在驱动它
    "busy_speed_rad_s": 0.05,
    "pose_settle_s": 1.0,            # 到位后静置再去皮
    "pose_extra_timeout_s": 8.0,     # 每段超时 = 最大角度差 / 速度 + 此值
    "retract_max_load_kg": 0.05,     # 掌上读数超过此值不收回（东西会掉下去）
    # 手型（0=张开 100=握紧，顺序见 HAND_FINGERS）。cup：四指立起围住掌心，2026-11-23 现场确认 65；
    # 物体落在掌心、力臂一致，比摊开时读数稳定。
    "hand_shapes": {
        "cup": {"little": 65, "ring": 65, "middle": 65, "index": 65, "thumb_bend": 0, "thumb_rotation": 0},
        "open": {"little": 0, "ring": 0, "middle": 0, "index": 0, "thumb_bend": 0, "thumb_rotation": 0},
    },
    "default_hand": "cup",
    "hand_settle_s": 1.5,            # 手指动作后静置再去皮 / 再动手臂
    # ── weigh：等物品放上 ──
    "detect_kg": 0.05,               # 掌上读数超过此值算"放上了物品"
    "default_wait_s": 20.0,          # weigh 默认等物品放上的时间
    "max_wait_s": 30.0,              # wait_s 上限：加上测量 ≤ 10 s，留在 60 s 同步时限之内
    "measure_timeout_s": 10.0,       # 检测到物品后，等读数稳定并测量的上限
    # 等物品时允许的瞬时问题（放东西时手腕被推偏、某一小段没采到力数据）持续多久才算失败
    "transient_s": 2.0,
    # 掌上读数和上一次称出的重量相差不到这么多，就认为上一件还没拿走（kg，或其 10%，取大者）
    "same_object_kg": 0.02,
    # 轻物体偏高的修正（分段线性）。每只手一张表 [[原始读数 kg, 修正系数], ...]，按原始读数升序：
    # mass = raw / (scale × f(raw))，f 在表内线性插值，低于第一个点取第一个点的值，高于最后一个点取 1。
    # 数据：2026-11-25 电子秤实测（水瓶 102–813 g，每个点 3 次、每组之前重新去皮）。400 g 以上
    # 原始读数和真实重量是同一个比例，越轻越偏高：100 g 时右手高约 11%、左手高约 17%。
    # 留一法估计，表内没测过的重量误差约 ±2.5%。
    "low_load_correction": {
        "right": [[0.1213, 1.115], [0.2296, 1.0845], [0.5397, 1.0]],
        "left": [[0.1308, 1.1695], [0.2291, 1.0758], [0.3381, 1.0242], [0.4310, 1.0]],
    },
}

# 托举序列的中间段：先抬肘、掌心朝内（腕 yaw 保持出发值），再转腕 yaw 让掌心朝上。
# 2026-11-23 现场确认：腕 yaw 负方向掌心朝上；先转腕再抬肘则掌心朝下，所以顺序不能反。
_WRIST_YAW = 4

# 这些原因说明"再等也没用"，立即返回。
_FATAL = {"no_force_data", "no_joint_data", "joint_error"}
# 窗口不稳定时，这些原因说明是数据或电机的问题，不是物体在晃。
_SENSOR_REASONS = {"no_force_data", "force_stream_stale", "force_stream_gap", "force_rate_low",
                   "force_window_incomplete", "no_joint_data", "joint_stream_stale", "joint_error"}


def _log(message: str) -> None:
    print(message, flush=True)


def _fmt_deg(values) -> str:
    if values is None:
        return "None"
    return "[" + ", ".join(f"{v:.1f}" for v in values) + "]"


def _iso(ts: float) -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(ts))


def _sub(a, b):
    return [x - y for x, y in zip(a, b)]


def _norm(v) -> float:
    return math.sqrt(sum(x * x for x in v))


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _mean_rows(rows, n):
    return [sum(r[i] for r in rows) / len(rows) for i in range(n)]


def _r(x, nd=4):
    return None if x is None else round(float(x), nd)


class Cancelled(BaseException):
    """stop() 取消了进行中的动作。BaseException：不被 except Exception 吞掉。"""


class WeighEngine:
    """缓冲 + 稳定判据 + 去皮/称重/校准 + 托举/收回编排。线程安全；不依赖 ROS。

    ``clock`` 是单调时钟，``wall`` 是墙钟（只用于记录），``sleep`` 用于等待。
    ``publish_arm(targets, speed)``：targets 为 {side: 7 关节角（度）}，下发到 /arm/cmd_pos；
    ``publish_hand(side, percents)``：6 指 0–100，下发到 /inspire_hand/ctrl/{side}_hand。
    测试时都可以替换。
    """

    def __init__(self, config: dict | None = None, clock=time.monotonic, wall=time.time,
                 sleep=time.sleep, log=_log, publish_arm=None, publish_hand=None):
        cfg = dict(DEFAULTS)
        cfg.update(config or {})
        cfg["sides"] = [s for s in SIDES if s in (cfg.get("sides") or SIDES)] or ["right"]
        self.cfg = cfg
        self._clock = clock
        self._wall = wall
        self._raw_sleep = sleep
        self._log = log
        self._publish_arm = publish_arm
        self._publish_hand = publish_hand
        self._cancel = threading.Event()             # stop() 置位：不再下发任何手臂/手指指令
        # 每条手臂/手指指令都在 _cmd_lock 内"先查取消再发"，并在同一把锁内登记正在运动的手臂；
        # stop 置位取消后拿到这把锁再发"停在当前位置"，所以停住指令总在最后。
        self._cmd_lock = threading.RLock()
        self._moving_sides: set = set()
        self._lock = threading.Lock()
        self._force = {s: deque() for s in SIDES}    # (t, fx, fy, fz, tx, ty, tz)
        self._joints = {s: deque() for s in SIDES}   # (t, pos[7], speed[7], current[7], error_max)
        self._latest = {}                            # motor_id → (pos, speed, current, error)
        self._latest_t = {}                          # motor_id → 收到时间
        self._power = None                           # (t, is_estop, is_remote_estop, is_power_on)
        self._tare = {s: None for s in SIDES}
        self._hand = {s: None for s in SIDES}        # 本卡最后一次下发的手型；None = 不确定
        self._last = {s: None for s in (*SIDES, "both")}
        self._scales = self._load_scales()
        self._check_targets()

    def _check_targets(self) -> None:
        """配置的托举/垂下姿态必须在关节限位内：配错了在启动时就报出来，而不是动的时候。"""
        for s in SIDES:
            for name, target in (("pose_deg", self._pose_deg(s)), ("rest_deg", self._rest_deg(s))):
                for i, (v, (lo, hi)) in enumerate(zip(target, JOINT_LIMITS_DEG[s])):
                    if not lo <= v <= hi:
                        raise ValueError(f"weigh: {s} {name}[{i}]={v} outside joint limit [{lo}, {hi}]")

    # ── 数据输入（ROS 回调线程调用，必须很快） ─────────────────────────────

    def add_force(self, side: str, values, t: float | None = None) -> None:
        t = self._clock() if t is None else t
        row = (t,) + tuple(float(v) for v in values[:6])
        with self._lock:
            buf = self._force[side]
            buf.append(row)
            self._trim(buf, t)

    def add_motor_status(self, entries, t: float | None = None) -> None:
        """entries: 可迭代的 (motor_id, pos, speed, current, error)。"""
        t = self._clock() if t is None else t
        touched = set()
        with self._lock:
            for mid, pos, speed, current, error in entries:
                try:
                    mid = int(mid)
                except (TypeError, ValueError):
                    continue
                self._latest[mid] = (float(pos), float(speed), float(current), int(error))
                self._latest_t[mid] = t
                for side, ids in ARM_JOINT_IDS.items():
                    if mid in ids:
                        touched.add(side)
            for side in touched:
                ids = ARM_JOINT_IDS[side]
                if not all(i in self._latest for i in ids):
                    continue
                vals = [self._latest[i] for i in ids]
                row = (t, tuple(v[0] for v in vals), tuple(v[1] for v in vals),
                       tuple(v[2] for v in vals), max(abs(v[3]) for v in vals))
                buf = self._joints[side]
                buf.append(row)
                self._trim(buf, t)

    def clear_streams(self) -> None:
        with self._lock:
            for s in SIDES:
                self._force[s].clear()
                self._joints[s].clear()
            self._latest.clear()
            self._latest_t.clear()

    def _trim(self, buf, t):
        horizon = t - self.cfg["history_s"]
        while buf and buf[0][0] < horizon:
            buf.popleft()

    # ── 比例系数 ────────────────────────────────────────────────────────────

    def _scale_ok(self, value) -> bool:
        try:
            v = float(value)
        except (TypeError, ValueError):
            return False
        return math.isfinite(v) and self.cfg["scale_min"] <= v <= self.cfg["scale_max"]

    def _load_scales(self) -> dict:
        path = Path(self.cfg["state_file"])
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return {}
        except Exception as exc:
            self._log(f"[weigh] WARNING: ignoring unreadable {path}: {exc}")
            return {}
        out = {}
        for side, entry in (data.get("sides") or {}).items():
            if side in SIDES and isinstance(entry, dict) and self._scale_ok(entry.get("scale")):
                out[side] = dict(entry, scale=float(entry["scale"]))
            else:
                self._log(f"[weigh] WARNING: ignoring invalid scale entry for {side!r} in {path}")
        return out

    def _save_scales(self) -> None:
        path = Path(self.cfg["state_file"])
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = {"version": 1, "sides": self._scales}
        fd, tmp = tempfile.mkstemp(prefix=path.name + ".tmp-", dir=str(path.parent))
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                json.dump(payload, fh, ensure_ascii=False, indent=2)
                fh.write("\n")
                fh.flush()
                os.fsync(fh.fileno())
            os.replace(tmp, path)
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)

    def scale_info(self, side: str) -> dict:
        entry = self._scales.get(side)
        if entry:
            return {"scale": entry["scale"], "scale_source": entry.get("source", "unknown"),
                    "calibrated": True, "scale_updated_at": entry.get("updated_at")}
        return {"scale": float(self.cfg["default_scale"]), "scale_source": DEFAULT_SCALE_SOURCE,
                "calibrated": False, "scale_updated_at": None}

    # ── 窗口分析 ────────────────────────────────────────────────────────────

    def analyze(self, side: str, duration: float, now: float | None = None) -> dict:
        """分析最近 duration 秒。返回均值、稳定性和问题列表（不改状态）。"""
        cfg = self.cfg
        now = self._clock() if now is None else now
        start = now - duration
        with self._lock:
            force_all = list(self._force[side])
            joints_all = list(self._joints[side])
        force = [r for r in force_all if r[0] >= start]
        joints = [r for r in joints_all if r[0] >= start]
        reasons = []
        out = {"side": side, "duration_s": duration, "samples": len(force), "reasons": reasons,
               "stable": False, "F": None, "q": None}

        # 力数据：是否有、是否新鲜、频率、断流
        if not force_all:
            reasons.append("no_force_data")
        else:
            age = now - force_all[-1][0]
            out["force_age_s"] = _r(age, 3)
            if age > cfg["max_gap_s"]:
                reasons.append("force_stream_stale")
        if force:
            times = [start] + [r[0] for r in force] + [now]
            gap = max(b - a for a, b in zip(times, times[1:]))
            out["max_gap_s"] = _r(gap, 3)
            rate = len(force) / duration
            out["rate_hz"] = _r(rate, 1)
            if gap > cfg["max_gap_s"] and "force_stream_stale" not in reasons:
                reasons.append("force_stream_gap")
            if rate < cfg["min_rate_hz"]:
                reasons.append("force_rate_low")

        # 0.5 s 分块的稳定判据
        block = cfg["block_s"]
        n_blocks = max(1, int(round(duration / block)))
        min_count = max(3, int(block * cfg["min_rate_hz"] * 0.8))
        blocks = []
        for k in range(n_blocks):
            lo, hi = start + k * block, start + (k + 1) * block
            rows = [r[1:4] for r in force if lo <= r[0] < hi or (k == n_blocks - 1 and r[0] == hi)]
            if len(rows) < min_count:
                blocks = None
                break
            m = _mean_rows(rows, 3)
            sd = max(math.sqrt(sum((r[i] - m[i]) ** 2 for r in rows) / len(rows)) for i in range(3))
            blocks.append((m, sd))
        if force:
            out["F"] = _mean_rows([r[1:7] for r in force], 6)
        if blocks:
            steps = [_norm(_sub(b[0], a[0])) for a, b in zip(blocks, blocks[1:])]
            drift = max(_norm(_sub(b[0], blocks[0][0])) for b in blocks)
            sd = max(b[1] for b in blocks)
            out["block_step_max_n"] = _r(max(steps) if steps else 0.0, 3)
            out["drift_n"] = _r(drift, 3)
            out["block_sd_max_n"] = _r(sd, 3)
            out["noise_kg"] = _r(max(drift, max(steps) if steps else 0.0) / G, 4)
            if (steps and max(steps) >= cfg["block_step_n"]) or drift >= cfg["window_drift_n"] \
                    or sd >= cfg["block_sd_n"]:
                reasons.append("force_unstable")
        elif force_all:
            reasons.append("force_window_incomplete")

        # 关节：是否有、是否新鲜、是否静止、error、电流
        if not joints_all:
            reasons.append("no_joint_data")
        else:
            jage = now - joints_all[-1][0]
            out["joint_age_s"] = _r(jage, 3)
            if jage > cfg["max_gap_s"]:
                reasons.append("joint_stream_stale")
            window = joints or [joints_all[-1]]
            ids = ARM_JOINT_IDS[side]
            q = [sum(r[1][i] for r in window) / len(window) for i in range(7)]
            span = max(max(r[1][i] for r in window) - min(r[1][i] for r in window) for i in range(7))
            speed = max(abs(v) for r in window for v in r[2])
            ratio = max(abs(r[3][i]) / RATED_CURRENT_A[ids[i]] for r in window for i in range(7))
            err = max(r[4] for r in window)
            out.update({"q": q, "joint_span_deg": _r(math.degrees(span), 3),
                        "max_joint_speed": _r(speed, 4), "max_current_ratio": _r(ratio, 3),
                        "joint_error": int(err)})
            if err:
                reasons.append("joint_error")
            if speed >= cfg["joint_speed_rad_s"] or math.degrees(span) > cfg["joint_span_deg"]:
                reasons.append("joint_moving")

        out["stable"] = not reasons
        return out

    # ── 动作 ────────────────────────────────────────────────────────────────

    def _sides_of(self, side) -> list:
        """side 参数 → 实际要处理的手列表。both = 左右两只手，结果相加。"""
        side = str(side or "right")
        sides = list(SIDES) if side == "both" else [side]
        bad = [s for s in sides if s not in SIDES or s not in self.cfg["sides"]]
        if bad:
            raise ValueError(f"side {side!r} is not enabled (enabled: {self.cfg['sides']})")
        return sides

    @staticmethod
    def _side_arg(args: dict) -> str:
        """缺省为 right（卡片上的默认值）。每次调用各自决定用哪只手，卡片不保存"当前手"
        去替别的调用方做选择。"""
        value = (args or {}).get("side")
        return "right" if value in (None, "") else str(value)

    def validate_side(self, args: dict) -> str:
        """Validate requested side against enabled sides and return 'left', 'right', or 'both'."""
        sides = self._sides_of(self._side_arg(args))
        return "both" if len(sides) == 2 else sides[0]

    def _wait_stable_multi(self, sides, duration, timeout, extra_fatal=()):
        """轮询直到所有手的窗口都稳定、遇到致命问题或超时。返回 ({side: analysis}, waited_s, timed_out)。

        只接受调用之后采到的数据：窗口起点必须晚于调用时刻。否则"刚放上物体就调用
        weigh"会直接拿到缓冲区里放物体之前那 3 秒的空载数据。
        """
        t0 = self._clock()
        while True:
            now = self._clock()
            waited = now - t0
            res = {s: self.analyze(s, duration, now) for s in sides}
            fresh = waited >= duration - 1e-6
            if fresh and all(a["stable"] for a in res.values()):
                return res, waited, False
            fatal = [r for a in res.values() for r in a["reasons"] if r in _FATAL or r in extra_fatal]
            # 刚启动订阅时数据还没到，给一个宽限期
            if fatal and not (waited < self.cfg["data_grace_s"]
                              and set(fatal) <= {"no_force_data", "no_joint_data"}):
                return res, waited, False
            if waited >= timeout:
                return res, waited, True
            self._sleep(self.cfg["poll_s"])

    def _wait_stable(self, side, duration, timeout, extra_fatal=()):
        res, waited, timed_out = self._wait_stable_multi([side], duration, timeout, extra_fatal)
        return res[side], waited, timed_out

    def _params(self, args: dict):
        side = self._side_arg(args)
        sides = self._sides_of(side)
        try:
            duration = float(args.get("duration_s") or self.cfg["default_duration_s"])
            timeout = float(args.get("timeout_s") or self.cfg["default_timeout_s"])
        except (TypeError, ValueError):
            raise ValueError("duration_s / timeout_s must be numbers")
        if not math.isfinite(duration) or not math.isfinite(timeout):
            raise ValueError("duration_s / timeout_s must be finite")
        duration = min(max(duration, 1.0), MAX_DURATION_S, self.cfg["max_timeout_s"] - 1.0)
        timeout = min(max(timeout, duration + 1.0), self.cfg["max_timeout_s"])
        return side, sides, duration, timeout

    @staticmethod
    def _prefixed(side, items, sides):
        """both 时给原因/警告加上 left:/right: 前缀，单手时原样返回。"""
        return list(items) if len(sides) == 1 else [f"{side}:{x}" for x in items]

    def _fail_multi(self, code, side, sides, res, timed_out, hint):
        if len(sides) == 1:
            return self._fail(code, side, res[sides[0]], timed_out, hint)
        reasons = [r for s in sides for r in self._prefixed(s, res[s]["reasons"], sides)]
        out = self._error(code, side, hint, valid=False, stable=False, timed_out=timed_out,
                          reasons=reasons)
        out["per_side"] = {s: self._fail(code, s, res[s], timed_out, None) for s in sides}
        return out

    # ── tare ──

    def _record_tare(self, side, a, waited):
        now_wall = self._wall()
        warnings = []
        prev = self._tare[side]
        info = {}
        if prev is not None:
            dev = max(abs(x - y) for x, y in zip(a["q"], prev["q"]))
            if math.degrees(dev) <= self.cfg["joint_dev_deg"]:
                shift = _norm(_sub(a["F"][:3], prev["F"][:3])) / G
                info["shift_from_previous_tare_kg"] = _r(shift)
                if shift > 0.05:
                    # 同一姿态下零点变了 50 g 以上：可能手上有东西，或零点漂移
                    warnings.append("differs_from_previous_tare")
        self._tare[side] = {"F": a["F"], "q": a["q"], "t": self._clock(), "wall": now_wall,
                            "noise_kg": a.get("noise_kg")}
        self._last[side] = None
        self._log(f"[weigh] tare {side}: noise={a.get('noise_kg')} kg")
        return {"state": "tared", "side": side, "experimental": True,
                "tared_at": _iso(now_wall), "noise_kg": a.get("noise_kg"),
                "joints_deg": [_r(math.degrees(x), 2) for x in a["q"]],
                "waited_s": _r(waited, 2), "warnings": warnings, **info}

    def tare(self, args: dict) -> dict:
        side, sides, duration, timeout = self._params(args)
        res, waited, timed_out = self._wait_stable_multi(sides, duration, timeout)
        if not all(res[s]["stable"] for s in sides):
            return self._fail_multi("tare_failed", side, sides, res, timed_out,
                                    "掌心空着、手臂静止时再去皮" if timed_out else None)
        per = {s: self._record_tare(s, res[s], waited) for s in sides}
        if len(sides) == 1:
            return per[side]
        self._last["both"] = None
        return {"state": "tared", "side": "both", "experimental": True,
                "noise_kg": max(p["noise_kg"] or 0 for p in per.values()),
                "waited_s": _r(waited, 2),
                "warnings": [w for s in sides for w in self._prefixed(s, per[s]["warnings"], sides)],
                "per_side": per}

    def _tare_problem(self, side):
        tare = self._tare[side]
        if tare is None:
            return "not_tared", None
        age = self._clock() - tare["t"]
        if age > self.cfg["tare_ttl_s"]:
            return "tare_expired", age
        return None, age

    def _low_load_factor(self, side, raw) -> float:
        """low_load_correction 表在 raw（kg，未除比例）处的修正系数；没有表或表无效时为 1。"""
        table = (self.cfg.get("low_load_correction") or {}).get(side) or []
        try:
            pts = sorted((float(r), float(f)) for r, f in table)
        except (TypeError, ValueError):
            return 1.0
        if not pts or any(not (0.5 <= f <= 2.0) for _, f in pts):
            return 1.0
        if raw <= pts[0][0]:
            return pts[0][1]
        for (r0, f0), (r1, f1) in zip(pts, pts[1:]):
            if raw <= r1:
                return f0 + (f1 - f0) * (raw - r0) / (r1 - r0) if r1 > r0 else f1
        return 1.0

    def _measure(self, side, a, tare, scale):
        cfg = self.cfg
        dF = _sub(a["F"][:3], tare["F"][:3])
        dT = _sub(a["F"][3:6], tare["F"][3:6])
        n = _norm(dF)
        raw = n / G
        f = self._low_load_factor(side, raw)
        mass = raw / (scale * f)
        lever = None
        if n > 0.5:
            lever = _norm(_cross(dF, dT)) / (n * n)
        dev = math.degrees(max(abs(x - y) for x, y in zip(a["q"], tare["q"])))
        reasons = []
        if dev > cfg["joint_dev_deg"]:
            reasons.append("pose_changed")
        if a["max_current_ratio"] > cfg["current_ratio_max"]:
            reasons.append("current_high")
        if cfg["load_limit_kg"] and mass > cfg["load_limit_kg"]:
            reasons.append("over_load_limit")
        return {"raw_kg": raw, "mass_kg": mass, "low_load_factor": f, "lever_arm_m": lever,
                "max_joint_dev_deg": dev, "reasons": reasons,
                "force_direction": [x / n for x in dF] if n > 0.5 else None}

    # ── weigh ──

    def _weigh_result(self, side, a, waited, duration, tare_age):
        sc = self.scale_info(side)
        m = self._measure(side, a, self._tare[side], sc["scale"])
        warnings = []
        if m["mass_kg"] < self.cfg["resolution_kg"]:
            warnings.append("below_resolution")
        if not sc["calibrated"]:
            warnings.append("uncalibrated_default_scale")
        result = {
            "state": "weighed", "side": side, "experimental": True,
            "valid": not m["reasons"], "stable": True, "reasons": m["reasons"],
            "mass_kg": _r(m["mass_kg"]), "mass_g": _r(m["mass_kg"] * 1000, 1),
            "raw_kg": _r(m["raw_kg"]), "low_load_factor": _r(m["low_load_factor"], 4),
            **{k: (_r(v) if isinstance(v, float) else v) for k, v in sc.items()},
            "lever_arm_m": _r(m["lever_arm_m"], 3),
            "max_joint_dev_deg": _r(m["max_joint_dev_deg"], 3),
            "max_current_ratio": a["max_current_ratio"],
            "noise_kg": a.get("noise_kg"),
            "tare_age_s": _r(tare_age, 1),
            "window_s": duration, "samples": a["samples"], "waited_s": _r(waited, 2),
            "measured_at": _iso(self._wall()),
            "warnings": warnings,
        }
        return result, m

    def weigh(self, args: dict, *, _for_calibration: bool = False) -> dict:
        side, sides, duration, timeout = self._params(args)
        for s in sides:
            problem, _ = self._tare_problem(s)
            if problem:
                return self._error(problem, side, f"{s} 手先在空载、静止的托举姿态下调用 tare")
        res, waited, timed_out = self._wait_stable_multi(sides, duration, timeout)
        ages = {}
        for s in sides:
            problem, ages[s] = self._tare_problem(s)
            if problem:
                return self._error(problem, side, f"等待期间 {s} 手的去皮已过期，请重新 tare")
        if not all(res[s]["stable"] for s in sides):
            # 数据断流、电机报错和"物体在晃"要分开报：前者让用户把东西放稳是错的建议
            sensor = {r for s in sides for r in res[s]["reasons"]} & _SENSOR_REASONS
            out = self._fail_multi("sensor_problem" if sensor else "not_stable", side, sides, res, timed_out,
                                   "力或关节数据异常（见 reasons），不是物体的问题" if sensor
                                   else "物体或手臂还在晃动")
            prov = []
            for s in sides:
                a = res[s]
                if a.get("F") is not None and a.get("q") is not None:
                    prov.append(self._measure(s, a, self._tare[s], self.scale_info(s)["scale"])["mass_kg"])
            if len(prov) == len(sides):
                out["provisional_mass_kg"] = _r(sum(prov))
            return out
        per, raw = {}, {}
        for s in sides:
            per[s], raw[s] = self._weigh_result(s, res[s], waited, duration, ages[s])
        if len(sides) == 1:
            result = per[side]
            if _for_calibration:
                result["_raw"] = raw[side]
            else:
                self._last[side] = dict(result)
            return result
        total = sum(raw[s]["mass_kg"] for s in sides)
        reasons = [r for s in sides for r in self._prefixed(s, per[s]["reasons"], sides)]
        if self.cfg["load_limit_kg"] and total > self.cfg["load_limit_kg"] * len(sides):
            reasons.append("over_load_limit")
        warnings = [w for s in sides for w in self._prefixed(s, per[s]["warnings"], sides)]
        if total < self.cfg["resolution_kg"]:
            warnings.append("below_resolution")
        result = {"state": "weighed", "side": "both", "experimental": True,
                  "valid": not reasons, "stable": True, "reasons": reasons,
                  "mass_kg": _r(total), "mass_g": _r(total * 1000, 1),
                  "max_joint_dev_deg": max(per[s]["max_joint_dev_deg"] for s in sides),
                  "max_current_ratio": max(per[s]["max_current_ratio"] for s in sides),
                  "tare_age_s": max(per[s]["tare_age_s"] for s in sides),
                  "window_s": duration, "waited_s": _r(waited, 2),
                  "measured_at": _iso(self._wall()), "warnings": warnings,
                  "per_side": per}
        self._last["both"] = dict(result)
        return result

    # ── calibrate ──

    def _store_scale(self, side, entry):
        prev_entry = self._scales.get(side)
        self._scales[side] = entry
        try:
            self._save_scales()
        except Exception as exc:
            if prev_entry is None:
                self._scales.pop(side, None)
            else:
                self._scales[side] = prev_entry
            return f"写入 {self.cfg['state_file']} 失败：{exc}"
        self._last[side] = None
        return None

    def calibrate(self, args: dict) -> dict:
        side = self._side_arg(args)
        try:
            sides = self._sides_of(side)
        except ValueError as exc:
            return self._error("bad_side", side, str(exc))
        has_mass = args.get("known_mass_kg") not in (None, "")
        has_scale = args.get("scale") not in (None, "")
        if has_mass == has_scale:
            return self._error("bad_arguments", side,
                               "known_mass_kg（实测校准）和 scale（手动设定）必须且只能给一个")
        if has_mass and len(sides) > 1:
            return self._error("bad_arguments", side,
                               "实测校准请每只手分别做（side=left / right）；side=both 只能配合 scale 手动设定")
        lo, hi = self.cfg["scale_min"], self.cfg["scale_max"]
        if has_scale:
            try:
                new = float(args["scale"])
            except (TypeError, ValueError):
                return self._error("bad_arguments", side, "scale 必须是数字")
            if not self._scale_ok(new):
                return self._error("scale_out_of_range", side, f"scale 必须在 {lo}–{hi} 之间，已保留原值")
            entries = {s: {"scale": new, "source": "manual", "updated_at": _iso(self._wall())} for s in sides}
        else:
            try:
                known = float(args["known_mass_kg"])
            except (TypeError, ValueError):
                return self._error("bad_arguments", side, "known_mass_kg 必须是数字")
            upper = self.cfg["load_limit_kg"] or self.cfg["max_calibration_kg"]
            if not (math.isfinite(known) and self.cfg["min_calibration_kg"] <= known <= upper):
                return self._error("bad_arguments", side,
                                   f"known_mass_kg 必须在 {self.cfg['min_calibration_kg']}–{upper} kg 之间")
            r = self.weigh(args, _for_calibration=True)
            if r.get("state") != "weighed":
                return r
            m = r.pop("_raw")
            blocking = [x for x in m["reasons"] if x != "over_load_limit"]
            if blocking:
                return self._error("calibration_rejected", side,
                                   "测量无效：" + ",".join(blocking), reasons=blocking)
            # 比例系数对应 400 g 以上的直线段；轻物体先扣掉 low_load_correction 的修正
            new = m["raw_kg"] / (known * m.get("low_load_factor", 1.0))
            if not self._scale_ok(new):
                return self._error("scale_out_of_range", side,
                                   f"算出 scale={new:.4f}，不在 {lo}–{hi} 之间。检查物体是否放稳、"
                                   "重量是否填对、去皮时掌心是否空着。已保留原值",
                                   computed_scale=_r(new))
            entries = {side: {"scale": new, "source": "measured", "updated_at": _iso(self._wall()),
                              "reference_mass_kg": known, "raw_kg": _r(m["raw_kg"]),
                              "lever_arm_m": _r(m["lever_arm_m"], 3)}}
        per = {}
        for s, entry in entries.items():
            old = self.scale_info(s)
            err = self._store_scale(s, entry)
            if err:
                return self._error("save_failed", side, err)
            self._log(f"[weigh] calibrate {s}: {old['scale']:.4f} -> {entry['scale']:.4f} ({entry['source']})")
            per[s] = {"state": "calibrated", "side": s, "experimental": True,
                      "old_scale": _r(old["scale"]), "old_scale_source": old["scale_source"],
                      "scale": _r(entry["scale"]), "scale_source": entry["source"],
                      "reference_mass_kg": entry.get("reference_mass_kg"),
                      "state_file": self.cfg["state_file"],
                      "warnings": []}
        if len(sides) == 1:
            return per[side]
        self._last["both"] = None
        return {"state": "calibrated", "side": "both", "experimental": True,
                "scale": _r(new), "scale_source": "manual", "per_side": per}

    # ── 手臂状态与安全预检 ──────────────────────────────────────────────────

    def add_power_status(self, is_estop: bool, is_remote_estop: bool, is_power_on: bool,
                         t: float | None = None) -> None:
        t = self._clock() if t is None else t
        with self._lock:
            self._power = (t, bool(is_estop), bool(is_remote_estop), bool(is_power_on))

    def _arm_deg(self, side: str, now: float):
        """当前 7 关节角（度）。数据缺失或过期返回 None。"""
        ids = ARM_JOINT_IDS[side]
        with self._lock:
            if not all(i in self._latest for i in ids):
                return None
            if any(now - self._latest_t[i] > self.cfg["max_gap_s"] for i in ids):
                return None
            return [math.degrees(self._latest[i][0]) for i in ids]

    def _arm_state(self, side: str):
        ids = ARM_JOINT_IDS[side]
        with self._lock:
            vals = [self._latest.get(i) for i in ids]
        if any(v is None for v in vals):
            return None
        return {"deg": [math.degrees(v[0]) for v in vals], "speed": max(abs(v[1]) for v in vals),
                "error": max(abs(v[3]) for v in vals)}

    def _preflight(self, sides, side) -> dict | None:
        """动作前的安全预检（与 arm 卡下发前检查的项目相同，外加"手臂静止"）。None = 可以动。"""
        cfg = self.cfg
        now = self._clock()
        if self._publish_arm is None or self._publish_hand is None:
            return self._error("publisher_not_initialized", side, "称重卡的指令发布者没有建立（卡片未启动）")
        for s in sides:
            ids = ARM_JOINT_IDS[s]
            with self._lock:
                missing = [i for i in ids if i not in self._latest]
                stale = [i for i in ids if i in self._latest_t
                         and now - self._latest_t[i] > cfg["status_max_age_s"]]
            if missing or stale:
                return self._error("arm_status_unavailable", side,
                                   f"{s} 臂没有新鲜的 {ARM_STATUS_TOPIC}；确认机器人已完成自检、处于 Ready")
            st = self._arm_state(s)
            if st["error"]:
                return self._error("joint_error", side, f"{s} 臂电机报错，不运动")
            if st["speed"] > cfg["busy_speed_rad_s"]:
                return self._error("arm_busy", side,
                                   f"{s} 臂正在运动，可能有别的程序（arm / servo 卡等）在驱动它；等它停下再调用")
        with self._lock:
            power = self._power
        if power is not None and now - power[0] <= cfg["status_max_age_s"]:
            if power[1] or power[2]:
                return self._error("emergency_stop_active", side, "急停已按下，不运动")
            if not power[3]:
                return self._error("robot_power_off", side, "电源板报告未上电，不运动")
        return None

    @staticmethod
    def _within(a, b, tol):
        return max(abs(x - y) for x, y in zip(a, b)) <= tol

    @staticmethod
    def _mirror(deg):
        """右臂角度 → 左臂镜像：肩 roll、肩 yaw、腕 yaw、腕 roll（索引 1/2/4/6）取反（同 arm 卡说明）。"""
        return [-v if i in (1, 2, 4, 6) else v for i, v in enumerate(deg)]

    def _pose_deg(self, side):
        pose = [float(x) for x in self.cfg["pose_deg"]]
        if side == "left":
            left = self.cfg.get("pose_deg_left")
            return [float(x) for x in left] if left else self._mirror(pose)
        return pose

    def _rest_deg(self, side):
        rest = [float(x) for x in self.cfg["rest_deg"]]
        return self._mirror(rest) if side == "left" else rest

    def _in_pose(self, side, now=None) -> bool:
        now = self._clock() if now is None else now
        cur = self._arm_deg(side, now)
        return cur is not None and self._within(cur, self._pose_deg(side), self.cfg["arrive_tol_deg"])

    # ── 取消与指令下发 ──────────────────────────────────────────────────────

    def cancel(self) -> None:
        self._cancel.set()

    def clear_cancel(self) -> None:
        self._cancel.clear()

    def _check_cancel(self) -> None:
        if self._cancel.is_set():
            raise Cancelled()

    def _sleep(self, dt: float) -> None:
        """所有等待都经这里：取消后立即退出，不再进入下一步。"""
        self._check_cancel()
        self._raw_sleep(dt)
        self._check_cancel()

    def _send_arm(self, targets: dict) -> None:
        with self._cmd_lock:
            self._check_cancel()
            self._publish_arm({s: [round(x, 2) for x in t] for s, t in targets.items()},
                              self.cfg["pose_speed"])
            self._moving_sides = set(targets)

    def _send_hand(self, shape: str, sides) -> None:
        fingers = self.cfg["hand_shapes"][shape]
        percents = [float(fingers.get(name, 0)) for name in HAND_FINGERS]
        with self._cmd_lock:
            self._check_cancel()
            for s in sides:
                self._publish_hand(s, percents)
                self._hand[s] = shape

    def hold(self) -> dict:
        """stop 用：正在运动的手臂停在当前位置。先 cancel() 再调用，之后不会再有指令出去。"""
        with self._cmd_lock:
            sides, self._moving_sides = sorted(self._moving_sides), set()
            if not sides:
                return {"sent": False}
            now = self._clock()
            cur = {s: self._arm_deg(s, now) for s in sides}
            if any(v is None for v in cur.values()):
                return {"sent": False, "reason": "no_joint_data"}
            self._publish_arm({s: [round(x, 2) for x in v] for s, v in cur.items()},
                              self.cfg["pose_speed"])
            self._log(f"[weigh] hold {sides} at current position")
            return {"sent": True, "sides": sides}

    def _move_stage(self, targets: dict, label: str) -> dict:
        """targets: {side: 目标角度（度）}。阻塞到到位、故障或超时；失败时手臂停在当前位置。"""
        cfg = self.cfg
        now = self._clock()
        cur = {s: self._arm_deg(s, now) for s in targets}
        for s in targets:
            self._log(f"[weigh] stage {label}: {s} {_fmt_deg(cur[s])} -> {_fmt_deg(targets[s])}")
        delta = max(abs(a - b) for s in targets for a, b in zip(cur[s], targets[s]))
        timeout = math.radians(delta) / cfg["pose_speed"] + cfg["pose_extra_timeout_s"]
        self._send_arm(targets)
        t0 = self._clock()
        try:
            while True:
                st = {s: self._arm_state(s) for s in targets}
                if all(v is not None for v in st.values()):
                    if any(st[s]["error"] for s in targets):
                        self.hold()
                        return {"ok": False, "code": "joint_error", "stage": label,
                                "error": "运动中电机报错，已停在当前位置"}
                    if all(self._within(st[s]["deg"], targets[s], cfg["arrive_tol_deg"])
                           and st[s]["speed"] < cfg["arrive_speed_rad_s"] for s in targets):
                        with self._cmd_lock:
                            self._moving_sides = set()
                        self._log(f"[weigh] stage {label}: arrived in {self._clock() - t0:.1f}s")
                        return {"ok": True, "stage": label, "seconds": _r(self._clock() - t0, 2)}
                if self._clock() - t0 > timeout:
                    self.hold()
                    return {"ok": False, "code": "arrive_timeout", "stage": label,
                            "error": f"{timeout:.0f} 秒内没有到位，已停在当前位置"}
                self._sleep(0.1)
        except Cancelled:
            self.hold()                  # stop 已经发过时这里什么也不做
            raise

    @staticmethod
    def _merge_stages(order, per_side):
        """per_side: {side: [(label, target), ...]} → 按 order 合并成 [(label, {side: target})]。"""
        merged = []
        for label in order:
            targets = {s: t for s, stages in per_side.items() for lb, t in stages if lb == label}
            if targets:
                merged.append((label, targets))
        return merged

    def _run_stages(self, stages, side):
        for label, targets in stages:
            r = self._move_stage(targets, label)
            if not r["ok"]:
                return self._error(r["code"], side, r["error"], stage=label)
        return None

    # ── 掌上读数 ────────────────────────────────────────────────────────────

    def _palm_load(self, side, now=None, max_age=None):
        """用零点估计掌上重量（kg，已除比例）。返回 (load, problem)，problem 非 None 时 load 为 None：
        not_tared / tare_expired / force_data_unavailable / pose_changed_since_tare。

        max_age 可以比去皮有效期长：只回答"掌上有没有东西"时，同一姿态下一小时内的零点就够用
        （20 分钟漂移 ≤ 8 g，远小于 50 g 的判据），称重结果则必须在有效期内。"""
        tare = self._tare[side]
        if tare is None:
            return None, "not_tared"
        now = self._clock() if now is None else now
        if now - tare["t"] > (self.cfg["tare_ttl_s"] if max_age is None else max_age):
            return None, "tare_expired"
        live = self.analyze(side, self.cfg["block_s"], now)
        if live.get("F") is None or live.get("q") is None:
            return None, "force_data_unavailable"
        dev = math.degrees(max(abs(x - y) for x, y in zip(live["q"], tare["q"])))
        if dev > self.cfg["joint_dev_deg"]:
            return None, "pose_changed_since_tare"
        return _norm(_sub(live["F"][:3], tare["F"][:3])) / G / self.scale_info(side)["scale"], None

    def _ready_problem(self, side):
        """能不能直接 weigh：在托举姿态、手型是 cup、零点有效且姿态没变。None = 可以。"""
        if not self._in_pose(side):
            return "not_in_pose"
        if self._hand.get(side) != self.cfg["default_hand"]:
            return "hand_not_cupped"
        return self._palm_load(side)[1]

    # ── 卡片动作 ────────────────────────────────────────────────────────────

    def prepare(self, args: dict) -> dict:
        """抬到托举姿态、四指立起、空手去皮。调用方保证掌心是空的。"""
        side = self._side_arg(args)
        try:
            sides = self._sides_of(side)
        except ValueError as exc:
            return self._error("bad_side", side, str(exc))
        if all(self._ready_problem(s) is None for s in sides):
            return {"state": "ready", "side": side, "experimental": True, "already_ready": True}
        bad = self._preflight(sides, side)
        if bad:
            return bad
        cfg = self.cfg
        now = self._clock()
        tol = cfg["arrive_tol_deg"]
        per_side = {}
        for s in sides:
            pose, rest, cur = self._pose_deg(s), self._rest_deg(s), self._arm_deg(s, now)
            if self._within(cur, pose, tol):
                # 已经举着：旧零点（同一姿态）还能用时，先看掌上是不是空的。读数说有东西就不去皮——
                # 把物品当成零点，之后的读数就全错了。
                load, problem = self._palm_load(s, max_age=3600.0)
                if problem is None and load > cfg["detect_kg"]:
                    return self._error("object_on_hand", side,
                                       f"{s} 手掌上还有约 {load * 1000:.0f} g，去皮前掌心须空着；请用户先拿走",
                                       load_kg=_r(load))
                per_side[s] = []
                continue
            mid = list(pose)
            mid[_WRIST_YAW] = cur[_WRIST_YAW] if self._within(cur, rest, cfg["rest_zone_deg"]) else rest[_WRIST_YAW]
            if self._within(cur, mid, tol):
                per_side[s] = [("palm_up", pose)]
            elif self._within(cur, rest, cfg["rest_zone_deg"]):
                per_side[s] = [("raise_forearm", mid), ("palm_up", pose)]
            elif self._within(cur, rest, cfg["hang_zone_deg"]):
                per_side[s] = [("to_rest", rest), ("raise_forearm", mid), ("palm_up", pose)]
            else:
                return self._error("unknown_start_pose", side,
                                   f"{s} 臂离垂下的位置太远（有关节离 rest_deg 超过 {cfg['hang_zone_deg']:g}°），"
                                   "也不在托举姿态，不自动运动。请先用 arm 卡把手臂放下",
                                   joints_deg=[_r(x, 2) for x in cur])
        for s in sides:
            self._tare[s] = None                 # 姿态或手型要变，旧零点作废
            self._last[s] = None
        self._last["both"] = None
        failed = self._run_stages(self._merge_stages(("to_rest", "raise_forearm", "palm_up"), per_side), side)
        if failed:
            return failed
        self._send_hand(cfg["default_hand"], sides)
        self._sleep(cfg["hand_settle_s"] + cfg["pose_settle_s"])
        t = self.tare({"side": side})
        if t.get("state") != "tared":
            return self._error("tare_failed", side,
                               "已到托举姿态，但去皮没有成功（掌心须空着、手臂静止）。不要往掌心放东西；"
                               "确认掌心是空的后再 prepare，或 reset", tare=t)
        return {"state": "ready", "side": side, "experimental": True, "tare": t}

    def _wait_for_object(self, sides, wait_s):
        """等每只手的读数都超过 detect_kg（both 时两只手都放上了）。到时间只放了一部分也照样测，
        一件都没有才是 no_object。零点暂时不能用（放东西时手腕被推偏、一小段没采到数据）
        持续超过 transient_s 才算失败。返回 problem（None 表示可以测量）。"""
        cfg = self.cfg
        t0 = self._clock()
        bad_since = {}
        while True:
            now = self._clock()
            loads, problems = {}, {}
            for s in sides:
                loads[s], problems[s] = self._palm_load(s, now)
            for s in sides:
                if problems[s] is None:
                    bad_since.pop(s, None)
                elif problems[s] in ("not_tared", "tare_expired"):
                    return problems[s]
                elif now - bad_since.setdefault(s, now) >= cfg["transient_s"]:
                    return problems[s]
            placed = [s for s in sides if loads[s] is not None and loads[s] >= cfg["detect_kg"]]
            if len(placed) == len(sides):
                return None
            if now - t0 >= wait_s:
                return None if placed else "no_object"
            self._sleep(cfg["poll_s"])

    def _leftover(self, side, sides):
        """掌上读数和上一次称出的重量基本相同：上一件还没拿走，这次称的会是同一件。"""
        last = self._last.get(side)
        if not last or not last.get("valid"):
            return None
        loads = []
        for s in sides:
            load, problem = self._palm_load(s)
            if problem:
                return None
            loads.append(load)
        total = sum(loads)
        if total < self.cfg["detect_kg"]:
            return None
        if abs(total - last["mass_kg"]) <= max(self.cfg["same_object_kg"], 0.1 * last["mass_kg"]):
            return total
        return None

    def weigh_placed(self, args: dict) -> dict:
        """卡片的 weigh：不动手臂。等物品放上、读数稳定后测量，同步返回。"""
        side = self._side_arg(args)
        try:
            sides = self._sides_of(side)
        except ValueError as exc:
            return self._error("bad_side", side, str(exc))
        for s in sides:
            problem = self._ready_problem(s)
            if problem:
                return self._error("not_ready", side,
                                   f"{s} 手还不能称重（{problem}）。先调用 prepare（会动手臂），"
                                   "成功后再让用户放物品", reason=problem)
        leftover = self._leftover(side, sides)
        if leftover is not None:
            return self._error("previous_object_on_hand", side,
                               f"掌上还是上一次称过的那件（约 {leftover * 1000:.0f} g）。请用户先拿走，"
                               "再放要称的东西", load_kg=_r(leftover))
        try:
            wait_s = float(args.get("wait_s") or self.cfg["default_wait_s"])
        except (TypeError, ValueError):
            return self._error("bad_arguments", side, "wait_s 必须是数字")
        wait_s = min(max(wait_s, 0.0), self.cfg["max_wait_s"])
        problem = self._wait_for_object(sides, wait_s)
        if problem == "no_object":
            return self._error("no_object", side,
                               f"{wait_s:g} 秒内掌上没有放上物品（阈值 {self.cfg['detect_kg']} kg）；手臂保持举起")
        if problem:
            return self._error(problem, side, f"零点不能用了（{problem}），需要重新 prepare",
                               reason=problem)
        return self.weigh({"side": side, "timeout_s": self.cfg["measure_timeout_s"]})

    def reset(self, args: dict) -> dict:
        """张开手指、放下手臂、清除零点。掌上还有东西（或判断不了、而手臂要动）时不动。"""
        side = self._side_arg(args)
        try:
            sides = self._sides_of(side)
        except ValueError as exc:
            return self._error("bad_side", side, str(exc))
        bad = self._preflight(sides, side)
        if bad:
            return bad
        cfg = self.cfg
        now = self._clock()
        tol = cfg["arrive_tol_deg"]
        palm_empty = args.get("palm_empty") in (True, "true", "True", 1, "1")
        per_side = {}
        for s in sides:
            pose, rest, cur = self._pose_deg(s), self._rest_deg(s), self._arm_deg(s, now)
            if self._within(cur, rest, tol):
                per_side[s] = []                 # 已经垂下：只张开手指
                continue
            if self._within(cur, rest, cfg["hang_zone_deg"]):
                per_side[s] = [("lower_arm", rest)]   # 大致垂下、掌心没朝上：托不住东西，直接回去
                continue
            mid = list(pose)
            mid[_WRIST_YAW] = rest[_WRIST_YAW]
            if self._within(cur, pose, tol):
                per_side[s] = [("palm_inward", mid), ("lower_arm", rest)]
            elif self._within(cur, mid, tol):
                per_side[s] = [("lower_arm", rest)]
            else:
                return self._error("unknown_start_pose", side,
                                   f"{s} 臂不在托举姿态，也离垂下的位置太远，不自动运动。请用 arm 卡操作",
                                   joints_deg=[_r(x, 2) for x in cur])
            # 掌心朝上的手臂要动：张开手指、转腕都可能让掌上的东西掉下去
            load, problem = self._palm_load(s, max_age=3600.0)
            if problem is None and load > cfg["retract_max_load_kg"] and not palm_empty:
                return self._error("object_on_hand", side,
                                   f"{s} 手掌上还有约 {load * 1000:.0f} g，请用户先拿走再复位", load_kg=_r(load))
            if problem is not None and not palm_empty:
                return self._error("palm_unknown", side,
                                   f"判断不了 {s} 手掌上有没有东西（{problem}）。请用户看一眼；"
                                   "用户确认掌心是空的，再带 palm_empty=true 调用", reason=problem)
        # 先张开手指（四指立着时转腕会碰到或甩掉东西），再动手臂。手臂已经垂下时也张开。
        self._send_hand("open", sides)
        self._sleep(cfg["hand_settle_s"])
        failed = self._run_stages(self._merge_stages(("palm_inward", "lower_arm"), per_side), side)
        for s in sides:
            self._tare[s] = None
            self._last[s] = None
        self._last["both"] = None
        if failed:
            return failed
        return {"state": "reset", "side": side, "experimental": True,
                "moved": any(per_side[s] for s in sides)}

    def read(self, args: dict) -> dict:
        """只读：每只手是否在托举姿态、手型、零点、掌上读数、最近一次结果。"""
        side = self._side_arg(args)
        try:
            sides = self._sides_of(side)
        except ValueError as exc:
            return self._error("bad_side", side, str(exc))
        out = {"state": "read", "side": side, "experimental": True, "sides": {}}
        for s in sides:
            problem, age = self._tare_problem(s)
            load, load_problem = self._palm_load(s)
            out["sides"][s] = {
                "in_pose": self._in_pose(s), "hand": self._hand[s],
                "ready": self._ready_problem(s) is None,
                "tare": problem or "ok", "tare_age_s": _r(age, 1),
                "palm_load_kg": _r(load), "palm_load_problem": load_problem,
                "last": self._last[s], **self.scale_info(s)}
        if side == "both":
            out["both_last"] = self._last["both"]
        return out

    def _error(self, code, side, message=None, **extra):
        out = {"state": "error", "code": code, "side": side, "experimental": True,
               "error": message or code}
        out.update(extra)
        return out

    def _fail(self, code, side, a, timed_out, hint):
        out = self._error(code, side, hint, valid=False, stable=False, timed_out=timed_out,
                          reasons=a["reasons"])
        for k in ("samples", "rate_hz", "max_gap_s", "noise_kg", "drift_n", "block_step_max_n",
                  "block_sd_max_n", "joint_span_deg", "max_joint_speed", "max_current_ratio",
                  "joint_error"):
            if k in a:
                out[k] = a[k]
        return out


# ══════════════════════════════════════════════════════════════════════════════
# WeighPlugin — MCP 卡片（name=weigh）
# ══════════════════════════════════════════════════════════════════════════════

_RELIABLE_DEPTH = 10

# prepare / reset 会动手臂，耗时十几到三十几秒，走 ACP：先返回 action_id，做完通知 Agent Core。
# weigh / read 同步返回（重量要放在调用结果里，见模块说明）。
ASYNC_ACTIONS = ("prepare", "reset")
SYNC_ACTIONS = ("weigh", "read")
CARD_ACTIONS = ("prepare", "weigh", "reset", "read")
# 维护用，不在卡片上显示，经 MCP 直接调用：calibrate 设定比例系数。
MAINTENANCE_ACTIONS = ("calibrate",)
MOVING_ACTIONS = ASYNC_ACTIONS
# 最坏情况：三段摆臂各约 13 s + 手指 1.5 s + 静置 1 s + 去皮 ≤ 8 s ≈ 50 s，留出余量。
COMPLETION_TIMEOUT_S = 120


def _default_acp_notify(action_id: str, status: str, result: dict, tool: str = "") -> None:
    """ACP 完成通知，用 bundle 里通用的 device._acp_notify。延迟导入，保持本模块不依赖 ROS。"""
    from device import _acp_notify
    _acp_notify(action_id, status, result, tool)


class WeighPlugin:
    """腕部六维力称重卡。手臂和手指的指令由自己的发布者下发，不调用其他卡片。"""

    PREFIX = "weigh"

    def __init__(self, plugin_config: dict, namespace: str, ros2, acp_notify=None, hand_arbiter=None):
        self._acp_notify = acp_notify or _default_acp_notify
        self._ns = namespace
        self._ros2 = ros2
        self._hand = hand_arbiter
        self._engine = WeighEngine(plugin_config, publish_arm=None, publish_hand=None)
        self._sides = self._engine.cfg["sides"]
        self._node = None
        self._executor = None
        self._thread = None
        self._stop_event = None
        self._start_lock = threading.Lock()     # 只护住 _node 等字段的读写，不跨 node 创建/销毁
        self._busy = threading.Lock()           # 同一时间只做一个动作
        self._worker = None

    # ── 卡片定义 ────────────────────────────────────────────────────────────

    def _side_choices(self) -> list:
        return list(self._sides) + (["both"] if len(self._sides) == 2 else [])

    def get_tool(self) -> dict:
        cfg = self._engine.cfg
        return {
            "name": "weigh",
            "type": "actuator",
            "description": (
                "天轶2.0 用手掌称重（实验性，误差约 ±3%，不能替代电子秤）。按顺序调用："
                "1) prepare：机器人把手臂抬成掌心朝上、四指立起，并在空手时去皮，约 20 秒。"
                "调用前先请用户确认掌心是空的、手臂周围没有人和东西。"
                "2) 告诉用户把物品放到掌心，放好后手拿开。"
                "3) weigh：等物品放上、放稳后测量，返回 mass_g（valid=true 才可用），手臂不动。"
                "要称下一件：请用户拿走上一件、放上新的，再 weigh；不用再 prepare。"
                "4) 用完后 reset：张开手指、放下手臂。"
                "prepare 和 reset 会动手臂，只在用户要求称重或收手时调用，必须带 confirm=true；"
                "失败时把 error 告诉用户，不要自行重试。read 只查看状态，不动。"
                "side 选 right（默认）、left，或 both（两只手各放一件，重量相加）。"
                "使用期间不要用 arm、hand、servo 卡操作同一只手臂。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": list(CARD_ACTIONS)},
                    "side": {"type": "string", "enum": self._side_choices(),
                             "default": "right" if "right" in self._sides else self._sides[0],
                             "description": "用哪只手，默认右手；both=两只手各放一件，结果相加"},
                    "confirm": {"type": "boolean",
                                "description": "会动手臂的动作必须填 true，表示用户要求了这个动作"},
                    "wait_s": {"type": "number", "minimum": 0, "maximum": cfg["max_wait_s"],
                               "description": f"等物品放上的最长时间（秒），默认 {cfg['default_wait_s']:g}"},
                    "palm_empty": {"type": "boolean",
                                   "description": "只在 reset 返回 palm_unknown、且用户确认掌心是空的之后填 true"},
                },
                "required": ["action"],
                "x-action-params": {
                    "prepare": {"params": ["side", "confirm"], "required": ["confirm"],
                                "description": "抬臂到掌心朝上、四指立起、空手去皮（会动手臂）。掌心须是空的"},
                    "weigh": {"params": ["side", "wait_s"],
                              "description": "等物品放上并测量，返回 mass_g、valid。需要先 prepare 成功"},
                    "reset": {"params": ["side", "confirm", "palm_empty"], "required": ["confirm"],
                              "description": "张开手指、放下手臂、清除零点（会动手臂）。掌上还有东西时不动"},
                    "read": {"params": ["side"],
                             "description": "查看状态：是否已 prepare、掌上读数、最近一次结果"},
                },
                "x-completion": {"actions": list(ASYNC_ACTIONS), "timeout": COMPLETION_TIMEOUT_S},
                "x-resource": ["arm_l", "arm_r", "hand_l", "hand_r"],
                "x-is-dangerous": True,
            },
        }

    # ── 生命周期 ────────────────────────────────────────────────────────────

    def start(self) -> None:
        """订阅力、关节和电源状态，建立手臂和手指的指令发布者。用本卡**自己的**执行器和线程。

        不挂到共用的 ros2.executor_tianyi 上：2026-11-23 在 release.261123 镜像上实测，
        共用的单线程执行器已经被各插件的高频话题占满——本卡挂在上面只收到 26–42 Hz 的
        力数据（单独执行器是 100 Hz）。

        /arm/status 约 490 Hz、每帧 14 个电机。这里先收原始字节（raw=True，不反序列化），
        按 joint_min_interval_s（默认 20 ms，约 50 Hz）抽一帧再解码。
        """
        with self._start_lock:
            if self._node is not None:
                return
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
        from rclpy.serialization import deserialize_message
        from geometry_msgs.msg import WrenchStamped
        from sensor_msgs.msg import JointState
        from bodyctrl_msgs.msg import (CmdSetMotorPosition, MotorStatusMsg, PowerBoardKeyStatus,
                                       SetMotorPosition)

        ctx = self._ros2.ctx_tianyi
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                         depth=_RELIABLE_DEPTH, durability=DurabilityPolicy.VOLATILE)
        node = Node("tianyi2_weigh", context=ctx)
        engine = self._engine
        for side in self._sides:
            def on_force(msg, side=side):
                w = msg.wrench
                engine.add_force(side, (w.force.x, w.force.y, w.force.z,
                                        w.torque.x, w.torque.y, w.torque.z))
            node.create_subscription(WrenchStamped, FORCE_TOPICS[side], on_force, qos)

        min_interval = float(engine.cfg.get("joint_min_interval_s", 0.02))
        last = [0.0]

        def on_status_raw(data):
            now = time.monotonic()
            if now - last[0] < min_interval:
                return
            last[0] = now
            msg = deserialize_message(data, MotorStatusMsg)
            engine.add_motor_status(
                ((s.name, s.pos, s.speed, s.current, s.error) for s in msg.status), t=now)
        node.create_subscription(MotorStatusMsg, ARM_STATUS_TOPIC, on_status_raw, qos, raw=True)
        node.create_subscription(
            PowerBoardKeyStatus, POWER_STATUS_TOPIC,
            lambda m: engine.add_power_status(m.is_estop.data, m.is_remote_estop.data, m.is_power_on.data),
            qos)

        arm_pub = node.create_publisher(CmdSetMotorPosition, ARM_CMD_TOPIC, qos)
        hand_pubs = {s: node.create_publisher(JointState, HAND_CMD_TOPICS[s], qos) for s in self._sides}

        def publish_arm(targets, speed):
            # 与 arm 卡 move_pos 下发的消息相同：每个关节一条，电流上限取额定电流
            msg = CmdSetMotorPosition()
            cmds = []
            for side, degs in targets.items():
                for motor_id, deg in zip(ARM_JOINT_IDS[side], degs):
                    cmd = SetMotorPosition()
                    cmd.name = motor_id
                    cmd.pos = math.radians(deg)
                    cmd.spd = float(speed)
                    cmd.cur = RATED_CURRENT_A[motor_id]
                    cmds.append(cmd)
            msg.cmds = cmds
            arm_pub.publish(msg)

        def publish_hand(side, percents):
            # 与 hand 卡 set_fingers_raw 相同：0=张开 100=握紧，硬件里 1.0=张开，所以取反。
            # 所有会调用这里的动作（prepare / reset / weigh / calibrate）都已在 dispatch / _start_async 持有手部仲裁。
            msg = JointState()
            msg.name = [str(i + 1) for i in range(6)]
            msg.position = [(100.0 - p) / 100.0 for p in percents]
            hand_pubs[side].publish(msg)

        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        stop_event = threading.Event()

        def spin():
            failures = 0
            while not stop_event.is_set() and rclpy.ok(context=ctx):
                try:
                    executor.spin_once(timeout_sec=0.1)
                except Exception as exc:
                    failures += 1
                    if failures == 1 or failures % 100 == 0:
                        print(f"[weigh] callback failed (count={failures}): {str(exc)[:200]}", flush=True)
        thread = threading.Thread(target=spin, name="weigh-spin", daemon=True)
        thread.start()
        with self._start_lock:
            if self._node is not None:          # 另一个 start 抢先建好了：拆掉这一份
                stop_event.set()
                thread.join(timeout=2.0)
                node.destroy_node()
                return
            engine._publish_arm, engine._publish_hand = publish_arm, publish_hand
            self._node, self._executor, self._stop_event, self._thread = node, executor, stop_event, thread
        print(f"[weigh] subscribed {[FORCE_TOPICS[s] for s in self._sides]} + {ARM_STATUS_TOPIC}; "
              f"commands on {ARM_CMD_TOPIC} and hand topics; scale state {engine.cfg['state_file']}",
              flush=True)

    def stop(self) -> None:
        """取消进行中的动作：先置取消（不拿锁），再让正在运动的手臂停在当前位置，然后拆订阅。"""
        self._engine.cancel()
        held = self._engine.hold()
        if held.get("sent"):
            print(f"[weigh] stop: held {held['sides']}", flush=True)
        worker = self._worker
        if worker is not None and worker.is_alive():
            worker.join(timeout=5.0)
        with self._start_lock:
            node, self._node = self._node, None
            executor, thread, stop_event = self._executor, self._thread, self._stop_event
            self._executor = self._thread = self._stop_event = None
            self._engine._publish_arm = self._engine._publish_hand = None
        if node is None:
            return
        stop_event.set()
        thread.join(timeout=2.0)
        try:
            executor.remove_node(node)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception as exc:
            print(f"[weigh] node teardown failed: {exc}", flush=True)
        try:
            executor.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        self._engine.clear_streams()

    # ── 调用 ────────────────────────────────────────────────────────────────

    def dispatch(self, action: str, args: dict) -> dict | None:
        args = {k: v for k, v in (args or {}).items() if not k.startswith("_")}
        if action == "info":
            return {"state": "running" if self._node is not None else "idle", "experimental": True}
        if action in ("start", "config"):
            self.start()
            self._engine.clear_cancel()
            return {"state": "running", "experimental": True}
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        if action not in (*CARD_ACTIONS, *MAINTENANCE_ACTIONS):
            return None
        if action in MOVING_ACTIONS and args.get("confirm") not in (True, "true", "True"):
            return {"state": "error", "code": "confirm_required", "experimental": True,
                    "error": f"{action} 会移动手臂，需要用户同意后带 confirm=true 调用"}
        if self._node is None:
            self.start()
            self._engine.clear_cancel()
        if action == "read":
            return self._engine.read(args)
        if not self._busy.acquire(blocking=False):
            return {"state": "error", "code": "busy", "experimental": True,
                    "error": "上一个称重动作还没结束"}
        if action in ASYNC_ACTIONS:
            return self._start_async(action, args)
        method = {"weigh": self._engine.weigh_placed, "calibrate": self._engine.calibrate}[action]
        claim_side = None
        if self._hand is not None:
            try:
                claim_side = self._engine.validate_side(args)
            except ValueError as exc:
                self._busy.release()
                return {"state": "error", "code": "internal_error", "experimental": True,
                        "error": str(exc)[:300]}
        try:
            if claim_side is not None:
                with self._hand.claim_motion(claim_side, f"weigh.{action}"):
                    return self._run(method, args)
            return self._run(method, args)
        finally:
            self._busy.release()

    def _run(self, method, args) -> dict:
        try:
            return method(args)
        except Cancelled:
            return {"state": "error", "code": "cancelled", "experimental": True, "error": "已停止"}
        except Exception as exc:
            print(f"[weigh] {getattr(method, '__name__', method)} failed: {exc}", flush=True)
            return {"state": "error", "code": "internal_error", "experimental": True, "error": str(exc)[:300]}

    def _start_async(self, action: str, args: dict) -> dict:
        action_id = f"weigh-{action}-{uuid4().hex[:8]}"
        method = {"prepare": self._engine.prepare, "reset": self._engine.reset}[action]
        claim = None
        if self._hand is not None:
            try:
                claim_side = self._engine.validate_side(args)
            except ValueError as exc:
                self._busy.release()
                return {"state": "error", "code": "internal_error", "experimental": True,
                        "error": str(exc)[:300]}
            try:
                # Claim spans the async worker lifetime; __exit__ is idempotent
                # and released in work()'s finally block.
                claim = self._hand.claim_motion(claim_side, f"weigh.{action}")
                claim.__enter__()
            except Exception:
                self._busy.release()
                raise

        def work():
            try:
                res = self._run(method, args)
            finally:
                if claim is not None:
                    claim.__exit__(None, None, None)
                self._busy.release()
            status = ("completed" if res.get("state") != "error"
                      else "cancelled" if res.get("code") == "cancelled" else "error")
            print(f"[weigh] {action} {res.get('side')}: {res.get('state')} {res.get('code') or ''}", flush=True)
            self._acp_notify(action_id, status, res, self.PREFIX)

        try:
            self._worker = threading.Thread(target=work, name=action_id, daemon=True)
            self._worker.start()
        except Exception:
            if claim is not None:
                claim.__exit__(None, None, None)
            self._busy.release()
            raise
        return {"state": "moving", "action_id": action_id, "action": action,
                "side": args.get("side") or "right", "experimental": True}
