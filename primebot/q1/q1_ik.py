"""Q1 wrist-circle planner and producer for the joint_servo card."""

import json
import math
from threading import Event, RLock, Thread
import time

import numpy as np

from common.vendor_runtime import action_schema, tool
from joint_servo import JOINT_STREAM_SOURCE, MAX_OBS_AGE_MS, RATE_HZ
from teleop_kinematics import DUAL_ARM_INDICES, Q1ArmKinematics, WAIST_INDICES

RADIUS_M = 0.006
SEGMENTS = 48
POSITION_TOLERANCE_M = 0.001
# Conservative demonstration limits for a lowered, outward-facing right arm.
MAX_JOINT_TRAVEL_RAD = 0.20
PLAN_SPEED_RAD_S = 0.06
MAX_DURATION_S = 20
START_DRIFT_RAD = 0.02
CLOSE_TOLERANCE_M = 0.002
CLOSE_SETTLE_FRAMES = RATE_HZ // 2
CLOSE_TIMEOUT_FRAMES = RATE_HZ * 4
CLOSE_TRIM_LIMIT_RAD = 0.035
CLOSE_TRIM_SPEED_RAD_S = 0.018
COMMANDS = {"右臂画园", "右臂画圆", "右手画园", "右手画圆"}


def plan_circle(model, right, waist, cancelled):
    """Solve the complete trajectory before publishing the first frame."""
    start = np.asarray(right)
    pose = model.fk_arm("right", start, waist=waist)
    x, y, z = pose["position"]
    shoulder_y = pose["chain_points"][0][1]
    if y > shoulder_y - 0.06 or not -0.02 <= z <= 0.18:
        raise ValueError("请先让右臂处于自然下垂、手腕位于身体右侧的姿态")

    waypoints = [start]
    for index in range(1, SEGMENTS):
        phase = math.tau * index / SEGMENTS
        target = (x + RADIUS_M * math.sin(phase), y - RADIUS_M * (1 - math.cos(phase)), z)
        result = model.solve_arm_ik(
            "right", target, pose["orientation_xyzw"], waypoints[-1], waist=waist,
            orientation_weight=0.0, damping=0.008, max_iterations=40,
            position_tolerance_m=POSITION_TOLERANCE_M / 2, max_iter_step_rad=0.03,
        )
        if cancelled.is_set():
            raise ValueError("画圆已取消")
        if not result.converged:
            raise ValueError(f"右腕圆轨迹第 {index} 点无法求解")
        waypoints.append(np.asarray(result.q_arm))
    waypoints.append(start)

    points = np.asarray(waypoints)
    segment_travel = np.max(np.abs(np.diff(points, axis=0)), axis=1)
    max_step = float(np.max(segment_travel))
    if not np.isfinite(points).all() or np.max(np.abs(points - start)) > MAX_JOINT_TRAVEL_RAD or max_step > 0.04:
        raise ValueError("右腕圆轨迹超过关节位移限制")
    travel = np.concatenate(([0.0], np.cumsum(segment_travel)))
    duration = max(4.0, 1.875 * travel[-1] / PLAN_SPEED_RAD_S)
    if duration > MAX_DURATION_S:
        raise ValueError("当前姿态不适合右腕画圆")
    frames = []
    steps = math.ceil(duration * RATE_HZ)
    for index in range(steps + 1):
        t = index / steps
        distance = travel[-1] * t**3 * (10 + t * (-15 + 6 * t))
        position = np.interp(distance, travel, np.arange(SEGMENTS + 1))
        segment = min(int(position), SEGMENTS - 1)
        fraction = position - segment
        q = points[segment] + fraction * (points[segment + 1] - points[segment])
        current = model.fk_arm("right", q, waist=waist)
        angle = math.tau * position / SEGMENTS
        expected = (x + RADIUS_M * math.sin(angle), y - RADIUS_M * (1 - math.cos(angle)), z)
        if (math.dist(current["position"], expected) > POSITION_TOLERANCE_M
                or any(p[1] > shoulder_y - 0.03 for p in current["chain_points"][3:])):
            raise ValueError("右腕圆轨迹超出精度或外侧工作区限制")
        frames.append(q.tolist())
    return frames


class Q1IKCard:
    PREFIX = "q1_ik"

    def __init__(self, namespace, ros, read_joints, urdf_path, ik_session):
        self._ik_session = ik_session
        self._ros = ros
        self._read_joints = read_joints
        self._model = Q1ArmKinematics(urdf_path)
        self._topic = f"/{namespace}/control/ik"
        self._output = [{"topic": self._topic, "format": "control/joint"}]
        self._lock = RLock()
        self._cancel = Event()
        self._worker = self._node = self._publisher = None
        self._running = False
        self._seq = self._published = 0
        self._error = None
        self._trace = []
        self._closure = None

    def get_tool(self):
        schema = action_schema({
            "start": ([], "启动 Q1 IK 轨迹输出"),
            "stop": ([], "停止轨迹输出"),
            "info": ([], "查询状态和发布帧数"),
            "trajectory": ([], "读取上次画圆同步记录，坐标系 pelvis，位置单位米"),
            "draw_circle": (["text"], "收到右臂画园或右臂画圆时调用一次，text 填原话"),
            "interrupt": ([], "取消画圆"),
        }, {"text": {"type": "string", "description": "右臂画园"}})
        schema["x-is-dangerous"] = True
        schema["x-resource"] = ["arm_r"]
        schema["x-hooks"] = {name: {"action": "interrupt"} for name in
                             ("on_interrupt_motion", "on_interrupt_all")}
        return tool(self.PREFIX, "processor", "Q1 专用 IK。右臂画园时调用 draw_circle。", schema,
                    topic_out=self._output)

    def start(self):
        from rclpy.node import Node
        from std_msgs.msg import String

        self._node = Node("primebot_q1_ik", context=self._ros.ctx_core)
        self._publisher = self._node.create_publisher(String, self._topic, 1)
        self._message_type = String

    def stop(self):
        with self._lock:
            self._running = False
            self._cancel.set()
            if self._node is not None:
                self._node.destroy_node()
                self._node = self._publisher = None

    def dispatch(self, action, args):
        with self._lock:
            if action == "trajectory":
                return {"frame": "pelvis", "closure": self._closure, "error": self._error,
                        "samples": list(self._trace)}
            if action == "start":
                self._running = self._publisher is not None and self._model.from_urdf
                if not self._running:
                    return {"state": "error", "error": "Q1 URDF 或轨迹发布器不可用"}
            if action in ("stop", "interrupt"):
                self._cancel.set()
                if action == "stop":
                    self._running = False
            if action == "draw_circle":
                if str(args.get("text", "")).strip().rstrip("。！!") not in COMMANDS:
                    return {"ok": False, "error": "请输入右臂画园"}
                if not self._running or not self._publisher.get_subscription_count():
                    return {"ok": False, "error": "请启动画布并连接 joint_servo"}
                if self._worker is not None and self._worker.is_alive():
                    return {"ok": False, "error": "右臂画圆正在执行"}
                session = self._ik_session(self._topic)
                if session is None:
                    return {"ok": False, "error": "请先启用 joint_servo 并确认 ik_ready=true，再发送画圆指令"}
                self._cancel.clear()
                self._error = None
                self._closure = None
                self._trace = []
                self._published = 0
                self._worker = Thread(target=self._draw, args=(session,), name="q1-ik-circle", daemon=True)
                self._worker.start()
                return {"ok": True, "accepted": True, "arm": "right", "radius_m": RADIUS_M}
            return {"state": "running" if self._running else "idle", "topic_out": self._output,
                    "published": self._published, "last_error": self._error, "closure": self._closure,
                    "busy": self._worker is not None and self._worker.is_alive()}

    def _feedback(self):
        q, error, age = self._read_joints()
        if q is None or error or age is None or not 0 <= age * 1000 < MAX_OBS_AGE_MS:
            raise ValueError(error or "Q1 关节反馈已过期")
        return np.asarray([q[i] for i in WAIST_INDICES + DUAL_ARM_INDICES]), age

    def _draw(self, session):
        try:
            start, _ = self._feedback()
            waist, left, right = start[:2], start[2:6], start[6:]
            frames = plan_circle(self._model, right, waist, self._cancel)
            measured, _ = self._feedback()
            if np.max(np.abs(measured - start)) > START_DRIFT_RAD:
                raise ValueError("规划期间关节起点已变化")
            origin = self._model.fk_arm("right", right, waist=waist)["position"]
            previous = right
            trim = np.zeros_like(right)
            stable = 0
            sweep = last_angle = 0.0
            max_drawing_error = 0.0
            lower, upper = self._model.limits("right")
            for index in range(len(frames) + CLOSE_TIMEOUT_FRAMES):
                if self._cancel.is_set():
                    return
                if self._ik_session(self._topic) is not session:
                    raise ValueError("关节伺服已停止或控制权已变更，画圆终止")
                tick = time.monotonic()
                measured, age = self._feedback()
                if np.max(np.abs(measured[:6] - start[:6])) > 0.06:
                    raise ValueError("腰部或左臂偏移超过 0.06 rad")
                if np.max(np.abs(measured[6:] - previous)) > 0.08:
                    raise ValueError("右臂跟随误差超过 0.08 rad")
                closing = index >= len(frames)
                goal = right if closing else frames[index]
                actual = self._model.fk_arm("right", measured[6:], waist=measured[:2])["position"]
                target = self._model.fk_arm("right", goal, waist=waist)["position"]
                error = math.dist(target, actual)
                radial_x = actual[0] - origin[0]
                radial_y = actual[1] - origin[1] + RADIUS_M
                if math.hypot(radial_x, radial_y) >= RADIUS_M / 2:
                    angle = math.atan2(radial_x, radial_y)
                    sweep += math.remainder(angle - last_angle, math.tau)
                    last_angle = angle
                if not closing:
                    max_drawing_error = max(max_drawing_error, error)
                if closing:
                    stable = stable + 1 if error <= CLOSE_TOLERANCE_M else 0
                    if stable == 0:
                        # Slowly remove steady-state joint error near the starting pose.
                        # Keep the trim and its slew below the normal drawing limits.
                        step = CLOSE_TRIM_SPEED_RAD_S / RATE_HZ
                        trim += np.clip((right - measured[6:]) * 0.15, -step, step)
                        trim = np.clip(trim, -CLOSE_TRIM_LIMIT_RAD, CLOSE_TRIM_LIMIT_RAD)
                        trim = np.clip(right + trim, lower, upper) - right
                frame = np.asarray(goal) + trim
                command = self._model.fk_arm("right", frame, waist=waist)
                if closing and (math.dist(command["position"], origin) > 0.012
                                or command["position"][1] > command["chain_points"][0][1] - 0.05):
                    raise ValueError("回位补偿超出右腕工作区")
                stamp = time.time_ns() // 1_000_000
                with self._lock:
                    if self._cancel.is_set():
                        return
                    self._seq += 1
                    packet = {"schema": "motus.control/1", "mode": "joint_position", "dof": 8,
                              "source": JOINT_STREAM_SOURCE, "seq": self._seq, "stamp_ms": stamp,
                              "obs_stamp_ms": stamp - math.ceil(age * 1000), "ttl_ms": 90,
                              "values": left.tolist() + frame.tolist()}
                    self._publisher.publish(self._message_type(data=json.dumps(packet, allow_nan=False)))
                    self._published += 1
                    self._trace.append({"target_ms": stamp, "observation_ms": packet["obs_stamp_ms"],
                                        "phase": "closing" if closing else "drawing", "target_m": target,
                                        "command_m": command["position"], "actual_m": actual,
                                        "error_m": error})
                    if closing:
                        self._closure = {"ok": stable >= CLOSE_SETTLE_FRAMES and sweep >= math.tau - 0.4,
                                         "error_m": error, "sweep_deg": math.degrees(sweep),
                                         "max_drawing_error_m": max_drawing_error,
                                         "start_m": origin, "actual_m": actual}
                previous = frame
                if stable >= CLOSE_SETTLE_FRAMES:
                    if sweep < math.tau - 0.4:
                        raise ValueError("右腕已回到起点，但实测轨迹未完成一圈")
                    return
                self._cancel.wait(max(0, 1 / RATE_HZ - (time.monotonic() - tick)))
            raise ValueError("回位超时，右腕未稳定回到起点")
        except Exception as exc:
            with self._lock:
                self._error = str(exc)
