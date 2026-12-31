"""Q1 wrist-circle planner and producer for the joint_servo card."""

import json
import math
from collections import deque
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

    # PR #558 spatial/planner.plan_arc: anchor the sweep at the measured wrist.
    center_y = y - RADIUS_M
    theta0 = math.atan2(y - center_y, 0.0)
    waypoints = [start]
    for index in range(1, SEGMENTS):
        phase = math.tau * index / SEGMENTS
        theta = theta0 - phase
        target = (x + RADIUS_M * math.cos(theta), center_y + RADIUS_M * math.sin(theta), z)
        result = model.solve_arm_ik(
            "right", target, pose["orientation_xyzw"], waypoints[-1], waist=waist,
            orientation_weight=0.0, damping=0.008, adaptive_damping=True, max_iterations=40,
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
    steps = math.ceil(duration * RATE_HZ)
    # PR #544 ik/trajectory: minimum-jerk time law and zero-phase smoothing.
    # Verify the smoothed samples, including endpoints, before any motion.
    frames = []
    phases = []
    for index in range(steps + 1):
        t = index / steps
        distance = travel[-1] * t**3 * (10 + t * (-15 + 6 * t))
        position = np.interp(distance, travel, np.arange(SEGMENTS + 1))
        segment = min(int(position), SEGMENTS - 1)
        fraction = position - segment
        q = points[segment] + fraction * (points[segment + 1] - points[segment])
        frames.append(q)
        phases.append(math.tau * position / SEGMENTS)
    frames = np.asarray(frames)
    for _ in range(3):
        frames[1:-1] = 0.25 * frames[:-2] + 0.5 * frames[1:-1] + 0.25 * frames[2:]
    if np.max(np.abs(np.diff(frames, axis=0))) * RATE_HZ > PLAN_SPEED_RAD_S + 1e-9:
        raise ValueError("画圆轨迹超出关节速度限制")
    for q, angle in zip(frames, phases):
        current = model.fk_arm("right", q, waist=waist)
        expected = (x + RADIUS_M * math.sin(angle), y - RADIUS_M * (1 - math.cos(angle)), z)
        if (math.dist(current["position"], expected) > POSITION_TOLERANCE_M
                or any(p[1] > shoulder_y - 0.03 for p in current["chain_points"][3:])):
            raise ValueError("右腕圆轨迹超出精度或外侧工作区限制")
    return frames.tolist()


def standalone_circle_frames(model, feedback, cancel, prepared):
    """Settle on the original command before measuring right-arm progress."""
    held, _ = prepared

    def sample():
        measured, age = feedback()
        if np.max(np.abs(measured[:2] - held[:2])) > 0.01:
            raise RuntimeError("画圆期间腰部偏移超限")
        if np.max(np.abs(measured[2:6] - held[2:6])) > 0.02:
            raise RuntimeError("画圆期间左臂偏移超限")
        return measured, age

    # Hold all ten pre-entry targets through the controller's initial
    # transient. Do not count this motion towards the circle.
    recent = deque(maxlen=RATE_HZ // 3)
    origin = model.fk_arm("right", held[6:], waist=held[:2])["position"]
    for i in range(2 * RATE_HZ):
        if cancel.is_set():
            return
        measured, age = sample()
        if np.max(np.abs(measured - held)) > START_DRIFT_RAD:
            raise RuntimeError("接管后上肢偏移超限，已取消画圆")
        recent.append(measured)
        if i >= RATE_HZ and np.max(np.ptp(recent, axis=0)) <= 0.002:
            break
        actual = model.fk_arm("right", measured[6:], waist=measured[:2])["position"]
        yield held[:2], held[2:], age, None, {
            "phase": "settling", "frame_index": i, "waiting": True,
            "waist_rad": measured[:2].tolist(), "actual_rad": measured[6:].tolist(),
            "target_rad": held[6:].tolist(), "command_rad": held[6:].tolist(),
            "actual_m": actual, "actual_pelvis_m": actual, "target_m": origin, "command_m": origin,
            "error_m": math.dist(actual, origin),
        }
    else:
        raise RuntimeError("接管后上肢未稳定，已取消画圆")
    yield from circle_steps(model, sample, cancel, lambda: not cancel.is_set(), prepared=prepared)


def circle_steps(model, feedback, cancel, valid, *, prepared=None):
    """Share the same path, tracking checks and closure test across both execution modes."""
    start, _ = feedback()
    if prepared is None:
        held = start
        frames = plan_circle(model, start[6:], start[:2], cancel)
    else:
        # Standalone control has already held the pre-entry command until the
        # arm settled. Measure motion relative to that loaded equilibrium.
        held, frames = prepared
    waist, left, right = held[:2], held[2:6], held[6:]
    bias = start[6:] - right
    measured, _ = feedback()
    if np.max(np.abs(measured - held)) > START_DRIFT_RAD or np.max(np.abs(start - held)) > START_DRIFT_RAD:
        raise ValueError("规划期间关节起点已变化")
    origin = model.fk_arm("right", start[6:], waist=waist)["position"]
    pelvis_origin = model.fk_arm("right", start[6:], waist=start[:2])["position"]
    nominal_origin = model.fk_arm("right", right, waist=waist)["position"]
    previous = right
    trim = np.zeros_like(right)
    stable = 0
    sweep = last_angle = 0.0
    max_drawing_error = 0.0
    lower, upper = model.limits("right")
    index = stalled = 0
    while index < len(frames) + CLOSE_TIMEOUT_FRAMES:
        if cancel.is_set():
            return
        if not valid():
            raise ValueError("关节伺服已停止或控制权已变更，画圆终止")
        measured, age = feedback()
        if np.max(np.abs(measured[:6] - start[:6])) > 0.06:
            raise ValueError("腰部或左臂偏移超过 0.06 rad")
        if np.max(np.abs(measured[6:] - previous)) > 0.08:
            raise ValueError("右臂跟随误差超过 0.08 rad")
        closing = index >= len(frames)
        nominal = right if closing else np.asarray(frames[index])
        goal = nominal + bias
        # A waist rotation cannot count as progress of the right arm. Keep
        # the pelvis measurement as a separate diagnostic in standalone mode.
        pelvis = model.fk_arm("right", measured[6:], waist=measured[:2])["position"]
        actual = pelvis if prepared is None else model.fk_arm("right", measured[6:], waist=waist)["position"]
        target = model.fk_arm("right", goal, waist=waist)["position"]
        if prepared is not None:
            planned = model.fk_arm("right", nominal, waist=waist)["position"]
            if (np.any(goal < lower) or np.any(goal > upper)
                    or math.dist(np.subtract(target, origin), np.subtract(planned, nominal_origin)) > POSITION_TOLERANCE_M):
                raise ValueError("稳定后的右腕起点与预检轨迹不一致")
        error = math.dist(target, actual)
        radial_x = actual[0] - origin[0]
        radial_y = actual[1] - origin[1] + RADIUS_M
        if math.hypot(radial_x, radial_y) >= RADIUS_M / 2:
            angle = math.atan2(radial_x, radial_y)
            sweep += math.remainder(angle - last_angle, math.tau)
            last_angle = angle
        if not closing:
            max_drawing_error = max(max_drawing_error, error)
            if prepared is not None and error > 0.0025:
                stalled += 1
                if stalled > RATE_HZ:
                    raise ValueError("右腕连续 1 秒未跟上目标，已停止画圆")
            else:
                stalled = 0
        if closing:
            pelvis_error = math.dist(pelvis, pelvis_origin)
            stable = stable + 1 if max(error, pelvis_error) <= CLOSE_TOLERANCE_M else 0
        step = CLOSE_TRIM_SPEED_RAD_S / RATE_HZ
        if (closing and error > CLOSE_TOLERANCE_M) or stalled > RATE_HZ // 5:
            # Correct only while holding a waypoint, using the same bounded
            # joint trim as the return phase.
            trim += np.clip((goal - measured[6:]) * 0.15, -step, step)
            trim = np.clip(trim, -CLOSE_TRIM_LIMIT_RAD, CLOSE_TRIM_LIMIT_RAD)
        elif not closing and not stalled:
            trim -= np.clip(trim, -step, step)
        trim = np.clip(nominal + trim, lower, upper) - nominal
        frame = nominal + trim
        command = model.fk_arm("right", frame, waist=waist)
        if prepared is not None and (np.max(np.abs(frame - right)) > MAX_JOINT_TRAVEL_RAD
                                     or math.dist(command["position"], planned) > RADIUS_M
                                     or math.dist(command["position"], target) > RADIUS_M
                                     or any(p[1] > command["chain_points"][0][1] - 0.03
                                            for p in command["chain_points"][3:])):
            raise ValueError("画圆跟随补偿超出安全范围")
        if closing and (math.dist(command["position"], origin) > 0.012
                        or command["position"][1] > command["chain_points"][0][1] - 0.05):
            raise ValueError("回位补偿超出右腕工作区")
        closure = None
        if closing:
            closure = {"ok": stable >= CLOSE_SETTLE_FRAMES and sweep >= math.tau - 0.4,
                       "error_m": error, "sweep_deg": math.degrees(sweep),
                       "pelvis_error_m": pelvis_error,
                       "max_drawing_error_m": max_drawing_error,
                       "start_m": origin, "actual_m": actual}
        yield waist, left.tolist() + frame.tolist(), age, closure, {
            "phase": "closing" if closing else "drawing", "target_m": target,
            "command_m": command["position"], "actual_m": actual, "error_m": error,
            "actual_pelvis_m": pelvis, "waist_rad": measured[:2].tolist(),
            "target_rad": list(goal), "actual_rad": measured[6:].tolist(),
            "command_rad": frame.tolist(), "frame_index": index, "waiting": bool(stalled),
        }
        previous = frame
        if not stalled:
            index += 1
        if stable >= CLOSE_SETTLE_FRAMES:
            if sweep < math.tau - 0.4:
                raise ValueError("右腕已回到起点，但实测轨迹未完成一圈")
            return
    raise ValueError("回位超时，右腕未稳定回到起点")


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
            valid = lambda: self._ik_session(self._topic) is session
            for _, values, age, closure, sample in circle_steps(self._model, self._feedback, self._cancel, valid):
                tick = time.monotonic()
                stamp = time.time_ns() // 1_000_000
                with self._lock:
                    if self._cancel.is_set() or not valid():
                        return
                    self._seq += 1
                    packet = {"schema": "motus.control/1", "mode": "joint_position", "dof": 8,
                              "source": JOINT_STREAM_SOURCE, "seq": self._seq, "stamp_ms": stamp,
                              "obs_stamp_ms": stamp - math.ceil(age * 1000), "ttl_ms": 90,
                              "values": values}
                    self._publisher.publish(self._message_type(data=json.dumps(packet, allow_nan=False)))
                    self._published += 1
                    self._trace.append(dict(sample, target_ms=stamp, observation_ms=packet["obs_stamp_ms"]))
                    self._closure = closure
                self._cancel.wait(max(0, 1 / RATE_HZ - (time.monotonic() - tick)))
        except Exception as exc:
            with self._lock:
                self._error = str(exc)
