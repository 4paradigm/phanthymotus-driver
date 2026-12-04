"""Bounded right-arm grasp execution for a calibrated A3 Ultra work area."""

import math
import threading
import time

from common.control.kinematics import ArmChain
from common.control.rotation import is_unit


PERIOD_S = 0.01
MAX_STEP_RAD = 0.0035
MAX_TRAJECTORY_POINTS = 3000
ESTOP_MAX_AGE_S = 2.0
WAIST = ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")


class GraspCancelled(Exception):
    pass


def _vector(values, size, name):
    if (not isinstance(values, (list, tuple)) or len(values) != size
            or not all(type(x) in (int, float) and math.isfinite(x) for x in values)):
        raise ValueError(f"{name} 必须包含 {size} 个有限数值")
    return tuple(values)


def _error(left, right):
    return max(abs(a - b) for a, b in zip(left, right))


def _interpolate(start, goal, max_step):
    steps = max(1, math.ceil(_error(start, goal) / max_step))
    for i in range(1, steps + 1):
        yield tuple(float(a + (b - a) * i / steps) for a, b in zip(start, goal))


def _check_cancel(cancel):
    if cancel.is_set():
        raise GraspCancelled()


class GraspPlanner:
    def __init__(self, urdf, joints, config):
        import numpy as np
        import pinocchio as pin

        self.np, self.pin = np, pin
        self.workspace_min = np.array(_vector(config.get("workspace_torso_min_m"), 3, "工作范围下界"))
        self.workspace_max = np.array(_vector(config.get("workspace_torso_max_m"), 3, "工作范围上界"))
        if np.any(self.workspace_min >= self.workspace_max):
            raise ValueError("工作范围上下界无效")
        self.joint_min = _vector(config.get("right_arm_min_rad"), 7, "右臂关节下界")
        self.joint_max = _vector(config.get("right_arm_max_rad"), 7, "右臂关节上界")
        self.orientation = _vector(config.get("palm_orientation_torso_xyzw"), 4, "手掌朝向")
        if not is_unit(self.orientation):
            raise ValueError("手掌朝向必须是单位四元数 xyzw")
        self.clearance = _vector([config.get("clearance_torso_z_m")], 1, "离桌最低高度")[0]
        self.approach, self.lift = _vector([config.get("approach_m"), config.get("lift_m")], 2, "接近和抬升距离")
        if not (0.02 <= self.approach <= 0.15 and 0.02 <= self.lift <= 0.15):
            raise ValueError("接近和抬升距离必须在 0.02 到 0.15 米之间")

        self.arm = ArmChain(urdf, tip_link="right_hand_palm_Link", joint_names=joints)
        self.torso = ArmChain(urdf, tip_link="torso_Link", joint_names=joints)
        self.clearance_links = [ArmChain(urdf, tip_link=link, joint_names=joints) for link in (
            "right_elbow_Link", "right_wrist_yaw_Link",
        )]
        if any(not model_lo <= lo < hi <= model_hi for model_lo, lo, hi, model_hi in
               zip(self.arm.lower, self.joint_min, self.joint_max, self.arm.upper)):
            raise ValueError("现场关节范围必须处于 URDF 限位内")

    def _rotation(self, quaternion):
        x, y, z, w = quaternion
        return self.pin.Quaternion(w, x, y, z).matrix()

    def plan(self, point, seed, waist, cancel):
        np = self.np
        center = np.array(_vector(list(point), 3, "抓取目标"))
        approach = center + [0, 0, self.approach]
        lift = center + [0, 0, self.lift]
        for waypoint in (center, approach, lift):
            if np.any(waypoint < self.workspace_min) or np.any(waypoint > self.workspace_max):
                raise ValueError("目标或接近/抬升位置超出已标定工作范围")

        torso = self.torso.forward(seed, waist)
        origin = np.array(torso[:3])
        rotation = self._rotation(torso[3:])
        palm_orientation = self.pin.Quaternion(rotation @ self._rotation(self.orientation)).coeffs()
        joints = seed
        segments = []
        total = 0

        def check_configuration(values):
            if any(not lo <= q <= hi for q, lo, hi in zip(values, self.joint_min, self.joint_max)):
                raise ValueError("右臂轨迹超出现场关节范围")
            for chain in (self.arm, *self.clearance_links):
                link = np.array(chain.forward(values, waist)[:3])
                local = rotation.T @ (link - origin)
                if local[2] < self.clearance:
                    raise ValueError("手掌、手腕或肘部的桌面间隙不足")
                if chain is self.arm and (np.any(local < self.workspace_min) or np.any(local > self.workspace_max)):
                    raise ValueError("手掌轨迹超出已标定工作范围")

        check_configuration(seed)
        for name, waypoints in (
            ("approach", (approach,)),
            ("descend", self._vertical(approach, center)),
            ("lift", self._vertical(center, lift)),
        ):
            segment = []
            for waypoint in waypoints:
                _check_cancel(cancel)
                pose = [*(origin + rotation @ waypoint), *palm_orientation]
                solution, position_error, rotation_error, _ = self.arm.solve(pose, joints, waist)
                if not (position_error <= 0.003 and rotation_error <= 0.03):
                    raise ValueError(f"{name} 末端位姿不可达")
                for values in _interpolate(joints, solution, MAX_STEP_RAD):
                    _check_cancel(cancel)
                    check_configuration(values)
                    total += 1
                    if total > MAX_TRAJECTORY_POINTS:
                        raise ValueError("抓取轨迹过长")
                    segment.append(values)
                joints = solution
            segments.append((name, segment))
        return segments

    @staticmethod
    def _vertical(start, end):
        count = max(1, math.ceil(abs(start[2] - end[2]) / 0.02))
        return [start + (end - start) * i / count for i in range(1, count + 1)]


class A3GraspMotion:
    def __init__(self, nodes, config, urdf, arm_joints, motion_gate):
        self.nodes, self.config, self.urdf = nodes, config, urdf
        self.left, self.right = arm_joints["left"], arm_joints["right"]
        self.motion_gate = motion_gate
        self._planner = None

    def _feedback(self):
        with self.nodes.lock:
            emergency = self.nodes.values.get("estop") or {}
            emergency_at = self.nodes._grasp_estop_at
        if (emergency.get("grasp_estop_clear") is not True or emergency_at is None
                or time.monotonic() - emergency_at > ESTOP_MAX_AGE_S):
            raise ValueError("急停已触发或缺少新鲜的急停状态")
        with self.nodes._joint_cache_lock:
            groups = {name: self.nodes._joint_cache.get(name) for name in ("arm_state", "waist_state", "hand_state")}
            stamps = {name: self.nodes._joint_cache_at.get(name, 0) for name in groups}
        if any(not groups[name] or time.monotonic() - stamp > 0.25 for name, stamp in stamps.items()):
            raise ValueError("手臂、腰或手指反馈缺失或过期")
        for group in groups.values():
            stamp = group.get("header", {}).get("stamp", {})
            captured = stamp.get("sec", 0) + stamp.get("nanosec", 0) / 1e9
            if not -0.05 <= time.time() - captured <= 0.3:
                raise ValueError("关节反馈源时间戳过期或未同步")
        return groups

    @staticmethod
    def _positions(state, names):
        values = dict(zip(state["name"], state["position"]))
        return _vector([values.get(name) for name in names], len(names), "关节反馈")

    def run(self, label, point, cancel, refresh, publish_lock):
        lock = self.nodes._joint_output_lock
        if not lock.acquire(blocking=False):
            return {"state": "busy"}
        try:
            if self.nodes._joint_hold_count:
                return {"state": "busy", "message": "手臂或灵巧手已有持续指令"}
            return self._run(label, point, cancel, refresh, publish_lock)
        except GraspCancelled:
            return {"state": "cancelled"}
        finally:
            lock.release()

    def _run(self, label, point, cancel, refresh, publish_lock):
        deadline = time.monotonic() + 40.0
        if self.config.get("direct_control_verified") is not True:
            return {"state": "direct_control_unverified", "message": "需要确认 MDU motion_player 已停止并验收直接控制区域"}
        objects = self.config.get("allowed_objects") or {}
        if label not in objects:
            return {"state": "object_unconfigured", "target": label}
        offset = _vector(objects[label], 3, "目标表面到手掌的偏移")
        if math.dist(offset, (0, 0, 0)) > 0.15:
            raise ValueError("抓取偏移超过 0.15 米")
        table_z = _vector([self.config.get("table_surface_torso_z_m")], 1, "桌面高度")[0]
        clearance = _vector([self.config.get("clearance_torso_z_m")], 1, "离桌最低高度")[0]
        if clearance <= table_z or point[2] - table_z < 0.025:
            raise ValueError("目标深度与桌面间距不足，请检查是否量到了桌面")
        _check_cancel(cancel)
        rejected = self.motion_gate(self.nodes.rpc, "tabletop_grasp")
        if rejected:
            return rejected
        groups = self._feedback()
        arm_state, hand_state = groups["arm_state"], groups["hand_state"]
        if hand_state.get("header", {}).get("frame_id") != "O10Hand":
            return {"state": "hand_type_unavailable", "expected": "O10Hand"}
        names = hand_state["name"]
        hand_names = [name for name in names if name.lower().startswith(("right_", "r_"))]
        if not hand_names and names == [f"hand_joint_{i}" for i in range(20)]:
            hand_names = names[10:]
        open_hand = self._finger_pose("open_hand", hand_names)
        close_hand = self._finger_pose("close_hand", hand_names)
        if _error(open_hand, close_hand) < 150:
            raise ValueError("张开和合拢配置之间至少要有一个可验收的手指行程")
        scale = _vector([self.config.get("hand_feedback_to_command_scale")], 1, "手指反馈到命令的比例")[0]
        if not 0 < scale <= 1:
            raise ValueError("手指反馈到命令的比例必须大于 0 且不超过 1")
        hand = self._hand_positions(hand_state, hand_names, scale)
        left = self._positions(arm_state, self.left)
        seed = self._positions(arm_state, self.right)
        waist_values = self._positions(groups["waist_state"], WAIST)
        if (_error(left, _vector(self.config.get("left_arm_rest_rad"), 7, "左臂休息姿势")) > 0.06
                or _error(waist_values, _vector(self.config.get("waist_rest_rad"), 3, "腰部休息姿势")) > 0.04):
            raise ValueError("左臂或腰部偏离现场验证过的抓取姿势")
        if self._planner is None:
            self._planner = GraspPlanner(self.urdf, self.right, self.config)
        center = tuple(a + b for a, b in zip(point, offset))
        segments = self._planner.plan(center, seed, dict(zip(WAIST, waist_values)), cancel)

        _check_cancel(cancel)
        rejected = self.motion_gate(self.nodes.rpc, "tabletop_grasp")
        if rejected:
            return rejected
        current = refresh().get("localization") or {}
        if current.get("state") != "localized" or math.dist(point, current["point_torso_m"]) > 0.025:
            return {"state": "target_moved", "message": "请重新观察目标后再抓取"}
        stop_monitor = threading.Event()
        mode_status = [time.monotonic()]
        monitor = threading.Thread(target=self._watch_mode, args=(stop_monitor, mode_status), daemon=True)
        monitor.start()
        try:
            return self._execute(segments, seed, left, waist_values, hand_names, hand, open_hand,
                                 close_hand, scale, cancel, publish_lock, deadline, mode_status)
        finally:
            stop_monitor.set()

    def _watch_mode(self, stop, status):
        while not stop.wait(0.18):
            if self.motion_gate(self.nodes.rpc, "tabletop_grasp"):
                status[0] = None
                return
            status[0] = time.monotonic()

    def _execute(self, segments, seed, left, waist_values, hand_names, hand, open_hand,
                 close_hand, scale, cancel, publish_lock, deadline, mode_status):
        right = seed
        fingers = hand
        last_tick = None

        def send(arm, hand_command):
            nonlocal last_tick, right, fingers
            _check_cancel(cancel)
            now = time.monotonic()
            if now > deadline or (last_tick is not None and now - last_tick > 0.03):
                raise ValueError("关节控制周期或抓取动作超时")
            checked = mode_status[0]
            if checked is None or now - checked > 0.8:
                raise ValueError("MOTION 状态已变化或运控状态查询超时")
            groups = self._feedback()
            actual_right = self._positions(groups["arm_state"], self.right)
            if (_error(actual_right, right) > (0.04 if last_tick is None else 0.15)
                    or _error(self._positions(groups["arm_state"], self.left), left) > 0.08
                    or _error(self._positions(groups["waist_state"], WAIST), waist_values) > 0.04):
                raise ValueError("关节未跟上目标或机器人姿势发生变化")
            with publish_lock:
                _check_cancel(cancel)
                self.nodes.publish_joint_command("arm_command_pub", dict(zip(self.left + self.right, (*left, *arm))))
                self.nodes.publish_joint_command("hand_command_pub", dict(zip(hand_names, hand_command)), frame_id="O10Hand")
            right, fingers = arm, hand_command
            last_tick = now
            cancel.wait(max(0, PERIOD_S - (time.monotonic() - now)))

        def settle_arm():
            hold_until = time.monotonic() + 0.8
            while time.monotonic() < hold_until:
                send(right, fingers)
                if _error(self._positions(self._feedback()["arm_state"], self.right), right) <= 0.035:
                    return
            raise ValueError("右臂到位超时")

        for command in _interpolate(fingers, open_hand, 20):
            send(right, command)
        open_until = time.monotonic() + 0.8
        while _error(self._hand_positions(self._feedback()["hand_state"], hand_names, scale), open_hand) > 100:
            if time.monotonic() >= open_until:
                raise ValueError("右手张开到位超时")
            send(right, fingers)
        for name, segment in segments:
            for arm in segment:
                send(arm, fingers)
            settle_arm()
            if name == "descend":
                before = self._hand_positions(self._feedback()["hand_state"], hand_names, scale)
                for command in _interpolate(fingers, close_hand, 15):
                    send(right, command)
                for _ in range(30):
                    send(right, fingers)
                after = self._hand_positions(self._feedback()["hand_state"], hand_names, scale)
                if not any(abs(goal - old) >= 150 and (new - old) * math.copysign(1, goal - old) >= 60
                           for old, new, goal in zip(before, after, close_hand)):
                    raise ValueError("未观测到 O10Hand 合拢，停止抬升")
        for _ in range(100):
            send(right, fingers)
        _check_cancel(cancel)
        return {"state": "motion_completed", "grasp_verified": None,
                "message": "右臂到达抬升位并短暂停留，控制流已结束，物体是否握住需现场确认"}

    def _hand_positions(self, state, names, scale):
        values = tuple(value * scale for value in self._positions(state, names))
        if any(not 0 <= value <= 2000 for value in values):
            raise ValueError("O10Hand 反馈换算后超出命令范围")
        return values

    def _finger_pose(self, key, names):
        if len(names) != 10 or len(set(names)) != 10:
            raise ValueError("右侧 O10Hand 必须报告十个不同的控制通道")
        values = self.config.get(key)
        if not isinstance(values, dict) or set(values) != set(names):
            raise ValueError(f"{key} 必须按真机反馈名称配置十个通道")
        result = _vector([values[name] for name in names], 10, key)
        if any(not 0 <= x <= 2000 for x in result):
            raise ValueError(f"{key} 超出 AimDK 3.2 手指命令范围")
        return result
