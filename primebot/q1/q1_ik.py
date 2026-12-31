"""Q1 wrist-circle planner and producer for the joint_servo card."""

import json
import math
from collections import deque
from dataclasses import dataclass
from threading import Event, RLock, Thread
import time

import numpy as np

from common.vendor_runtime import action_schema, tool
from joint_servo import JOINT_STREAM_SOURCE, MAX_OBS_AGE_MS, RATE_HZ
from teleop_kinematics import DUAL_ARM_INDICES, Q1ArmKinematics, WAIST_INDICES

RADIUS_M = 0.006
MAX_RADIUS_M = 0.100
COMMAND_PLAN_LIMIT_S = 100
COMMAND_SPEED_RAD_S = 0.15  # Reserve speed for feedback trim and 30 -> 100 Hz interpolation.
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
# Independent of the requested circle radius. Both the planned XYZ and the
# bias-adjusted target must remain within 6 mm of every command.
MAX_TRIM_M = 0.006
PATH_TOLERANCE_M = 0.0025
COMMANDS = {"右臂画园", "右臂画圆", "右手画园", "右手画圆"}


@dataclass
class CirclePath:
    frames: np.ndarray
    radius_m: float
    center: np.ndarray
    angle0: float
    approach_steps: int
    travel_limit: float

    @property
    def last_arc_index(self):
        return len(self.frames) - self.approach_steps - 1

    def phase(self, index):
        if index < self.approach_steps:
            return "approaching"
        if index <= self.last_arc_index:
            return "drawing"
        return "returning" if index < len(self.frames) else "closing"


def _minimum_jerk(t):
    return t**3 * (10 + t * (-15 + 6 * t))


def plan_circle(model, right, waist, cancelled):
    """Keep the original 6 mm streaming interface for q1_ik and joint_servo."""
    return plan_command_circle(model, right, waist, cancelled, RADIUS_M).frames.tolist()


def plan_command_circle(model, right, waist, cancelled, radius_m):
    """Preflight a horizontal loop and both transfers before acquiring upper control."""
    if not RADIUS_M <= radius_m <= MAX_RADIUS_M:
        raise ValueError("画圆半径应在 6 到 100 毫米之间")
    start = np.asarray(right, dtype=float)
    pose = model.fk_arm("right", start, waist=waist)
    x, y, z = pose["position"]
    shoulder_y = pose["chain_points"][0][1]
    if y > shoulder_y - 0.06 or not -0.02 <= z <= 0.18:
        raise ValueError("请先让右臂处于自然下垂、手腕位于身体右侧的姿态")

    # The lowered wrist cannot sweep a 200 mm diameter at its current height.
    # Interpolate between the original tangent circle and a Q1-specific plane
    # below and outboard of the shoulder roll pivot. Never shrink the radius.
    scale = (radius_m - RADIUS_M) / (MAX_RADIUS_M - RADIUS_M)
    small = np.array([x, y - RADIUS_M, z])
    large = np.asarray(pose["chain_points"][1]) + [0.035, -0.130, -0.128]
    center = small + scale * (large - small)
    # Enter on the forward, inboard quadrant. Moving the entry farther
    # outboard at large radii loads the roll joint before the arc starts.
    angle0 = min(2.25 * scale, math.pi / 3)  # clockwise from +Y
    speed = PLAN_SPEED_RAD_S + scale * (COMMAND_SPEED_RAD_S - PLAN_SPEED_RAD_S)
    # Keep the original small-motion cap at 6 mm. Allow at most 0.025
    # rad per additional mm, with an independent 2 rad excursion ceiling.
    travel_limit = min(2.0, MAX_JOINT_TRAVEL_RAD + 25 * (radius_m - RADIUS_M))
    limit_s = COMMAND_PLAN_LIMIT_S if scale else MAX_DURATION_S

    # #558 spatial.plan_arc: continue from the previous position-only solution
    # with shared ancestors locked. #544 generate_circle_waypoints also bounds
    # the length of each arc segment, not just the angle.
    segments = max(SEGMENTS, math.ceil(math.tau * radius_m / 0.003))

    def point(angle):
        return center + radius_m * np.array([math.sin(angle), math.cos(angle), 0.0])

    def solve(index, seed):
        if cancelled.is_set():
            raise ValueError("画圆已取消")
        target = point(angle0 + math.tau * index / segments)
        result = model.solve_arm_ik(
            "right", target, pose["orientation_xyzw"], seed, waist=waist,
            orientation_weight=0.0, damping=0.008, adaptive_damping=True, max_iterations=75,
            position_tolerance_m=0.00005 if scale else POSITION_TOLERANCE_M / 2, max_iter_step_rad=0.03,
        )
        if not result.converged:
            raise ValueError(f"右腕圆轨迹第 {index}/{segments} 点无法求解，残差 {result.position_error_m*1000:.2f} mm")
        return np.asarray(result.q_arm)

    entry = solve(0, start) if scale else start
    waypoints = [entry]
    for index in range(1, segments):
        waypoints.append(solve(index, waypoints[-1]))
    if scale:
        # A redundant 4-DOF arm can close in XYZ but finish on a different
        # swivel. Distribute this drift in the seeds and re-project onto the
        # circle instead of jumping to the initial joints at the seam.
        drift = solve(segments, waypoints[-1]) - entry
        for i in range(1, segments):
            waypoints[i] = solve(i, waypoints[i] - (i / segments) * drift)
    waypoints.append(entry)

    points = np.asarray(waypoints)
    segment_travel = np.max(np.abs(np.diff(points, axis=0)), axis=1)
    max_step = float(np.max(segment_travel))
    if not np.isfinite(points).all() or np.max(np.abs(points - start)) > travel_limit or max_step > 0.04:
        raise ValueError("右腕圆轨迹超过关节位移限制")
    travel = np.concatenate(([0.0], np.cumsum(segment_travel)))
    # #544 solve_sequence uses an independent MoveJ approach, so the wrist
    # stops at the first point. Reverse the same checked approach after the loop.
    lead = math.ceil(1.875 * np.max(np.abs(entry - start)) * RATE_HZ / speed)
    duration = max(4.0, 1.875 * travel[-1] / speed)
    if duration + 2 * lead / RATE_HZ > limit_s:
        raise ValueError("当前姿态不适合右腕画圆")
    steps = math.ceil(duration * RATE_HZ)
    # PR #544 ik/trajectory: minimum-jerk time law and zero-phase smoothing.
    # Verify the smoothed samples, including endpoints, before any motion.
    distance = travel[-1] * _minimum_jerk(np.linspace(0, 1, steps + 1))
    position = np.interp(distance, travel, np.arange(segments + 1))
    phases = angle0 + math.tau * position / segments
    frames = np.column_stack([np.interp(distance, travel, joint) for joint in points.T])
    for _ in range(3):
        frames[1:-1] = 0.25 * frames[:-2] + 0.5 * frames[1:-1] + 0.25 * frames[2:]
    if lead:
        u = _minimum_jerk(np.arange(lead) / lead)
        approach = start + u[:, None] * (entry - start)
        frames = np.vstack([approach, frames, approach[::-1]])
    if np.max(np.abs(np.diff(frames, axis=0))) * RATE_HZ > speed + 1e-9:
        raise ValueError("画圆轨迹超出关节速度限制")
    lower, upper = model.limits("right")
    if not np.isfinite(frames).all() or np.any(frames < lower) or np.any(frames > upper):
        raise ValueError("右腕圆轨迹超过关节限位")
    for i, q in enumerate(frames):
        if cancelled.is_set():
            raise ValueError("画圆已取消")
        current = model.fk_arm("right", q, waist=waist)
        if lead <= i <= lead + steps and math.dist(current["position"], point(phases[i-lead])) > POSITION_TOLERANCE_M:
            raise ValueError(f"右腕圆轨迹第 {i-lead} 帧超出位置精度限制")
        if any(p[1] > shoulder_y - 0.03 for p in current["chain_points"][3:]):
            raise ValueError(f"右臂第 {i} 帧超出外侧工作区限制")
    excursion = np.max(np.abs(points - start)) + CLOSE_TRIM_LIMIT_RAD
    return CirclePath(frames, radius_m, center, angle0, lead, min(travel_limit, excursion))


def standalone_circle_frames(model, feedback, cancel, prepared, *, body_stable=None):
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
        if (i >= RATE_HZ and np.max(np.ptp(recent, axis=0)) <= 0.002
                and (body_stable is None or body_stable())):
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
        raise RuntimeError("接管后上肢或机身未稳定，已取消画圆")
    yield from circle_steps(model, sample, cancel, lambda: not cancel.is_set(), prepared=prepared)


def _bounded_trim(model, waist, nominal, trim, planned, target):
    """Project a proposed correction back into both Cartesian budgets.

    Retain only the applied offset as integrator state. Repeated delayed
    feedback must not accumulate a hidden step beyond the command limit.
    """
    def evaluate(scale):
        offset = scale * trim
        command = model.fk_arm("right", nominal + offset, waist=waist)
        xyz = command["position"]
        return offset, command, max(math.dist(xyz, planned), math.dist(xyz, target))

    offset, command, distance = evaluate(1.0)
    if distance <= MAX_TRIM_M:
        return offset, command, False
    best, accepted, distance = evaluate(0.0)
    if not distance <= MAX_TRIM_M:
        raise ValueError("右腕目标与预检轨迹偏差超过 6 毫米")
    lo, hi = 0.0, 1.0
    for _ in range(8):
        mid = (lo + hi) / 2
        offset, command, distance = evaluate(mid)
        if distance <= MAX_TRIM_M:
            best, accepted, lo = offset, command, mid
        else:
            hi = mid
    return best, accepted, True


def _circle_error(actual, center, radius):
    """Shortest 3-D distance to the horizontal circle, independent of phase."""
    radial = math.hypot(actual[0] - center[0], actual[1] - center[1])
    return math.hypot(radial - radius, actual[2] - center[2])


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
    path = frames if isinstance(frames, CirclePath) else None
    if path is not None:
        frames = path.frames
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
    sweep = 0.0
    offset_circle = path is not None and path.approach_steps > 0
    radius = path.radius_m if path else RADIUS_M
    center = path.center if offset_circle else np.asarray(origin) - [0, radius, 0]
    last_angle = path.angle0 if offset_circle else 0.0
    travel_limit = path.travel_limit if path else MAX_JOINT_TRAVEL_RAD
    arc_end_error = None
    # Use recent commands on the transfers. On the loop the exact contour
    # is known, even when a dwell has evicted the previous waypoints.
    recent_targets = deque(maxlen=RATE_HZ // 2)
    recent_goals = deque(maxlen=RATE_HZ // 10 + 1)
    lag_limit = min(0.008, max(0.0025, radius * 0.08))
    max_drawing_error = 0.0
    lower, upper = model.limits("right")
    index = stalled = 0
    progress_at = 0
    best_error = math.inf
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
        phase = path.phase(index) if path else ("closing" if closing else "drawing")
        # Blend out the measured takeover bias on approach. The large arc
        # itself must follow the preflight Cartesian circle without distortion.
        weight = 1.0
        if offset_circle and not closing:
            remaining = min(index, len(frames) - 1 - index)
            weight = 1 - _minimum_jerk(min(1.0, remaining / path.approach_steps))
        goal = nominal + bias * weight
        # A waist rotation cannot count as progress of the right arm. Keep
        # the pelvis measurement as a separate diagnostic in standalone mode.
        pelvis = model.fk_arm("right", measured[6:], waist=measured[:2])["position"]
        actual = pelvis if prepared is None else model.fk_arm("right", measured[6:], waist=waist)["position"]
        target = model.fk_arm("right", goal, waist=waist)["position"]
        if prepared is not None:
            planned = model.fk_arm("right", nominal, waist=waist)["position"]
            if (np.any(goal < lower) or np.any(goal > upper)
                    or (not offset_circle and math.dist(np.subtract(target, origin),
                                                        np.subtract(planned, nominal_origin)) > POSITION_TOLERANCE_M)):
                raise ValueError("稳定后的右腕起点与预检轨迹不一致")
        error = math.dist(target, actual)
        if not stalled:
            recent_targets.append(target)
        on_arc = offset_circle and phase == "drawing"
        if on_arc:
            path_error = _circle_error(actual, center, radius)
        else:
            path_error = min(math.dist(p, actual) for p in recent_targets) if offset_circle else error
        radial_x = actual[0] - center[0]
        radial_y = actual[1] - center[1]
        if phase == "drawing" and math.hypot(radial_x, radial_y) >= radius / 2:
            angle = math.atan2(radial_x, radial_y)
            sweep += math.remainder(angle - last_angle, math.tau)
            last_angle = angle
        if not closing:
            if phase == "drawing":
                max_drawing_error = max(max_drawing_error, error)
            arc_end = path is not None and index == path.last_arc_index
            boundary = arc_end or (offset_circle and index == path.approach_steps)
            waiting = error > (CLOSE_TOLERANCE_M if boundary else lag_limit) or path_error > PATH_TOLERANCE_M
            if offset_circle and max(np.max(np.abs(goal - measured[6:])),
                                     np.max(np.abs(previous - measured[6:]))) > 0.055:
                waiting = True
            if prepared is not None and waiting:
                stalled += 1
                # Distinguish a slow catch-up from a frozen wrist. Only
                # cumulative improvement on this same waypoint earns time.
                if stalled == 1 or (path is not None and best_error - error >= 0.00025):
                    best_error, progress_at = error, stalled
                if stalled - progress_at >= RATE_HZ or stalled >= 2 * RATE_HZ:
                    if path is None:
                        raise ValueError("右腕连续 1 秒未跟上目标，已停止画圆")
                    stage = {"approaching": "起手", "drawing": "画圆", "returning": "回程"}[phase]
                    raise ValueError(f"右腕未跟上目标，{stage}第 {index} 帧目标误差 {error * 1000:.2f} mm，"
                                     f"轨迹偏差 {path_error * 1000:.2f} mm，已停止画圆")
            else:
                stalled = 0
                if arc_end:
                    arc_end_error = error
        if closing:
            pelvis_error = math.dist(pelvis, pelvis_origin)
            stable = stable + 1 if max(error, pelvis_error) <= CLOSE_TOLERANCE_M else 0
        step = CLOSE_TRIM_SPEED_RAD_S / RATE_HZ
        if offset_circle and not closing:
            # The arm has a persistent posture-dependent offset. Estimate
            # it against the recent joint goal, not the advancing tip of
            # the trajectory. Retain compensation during motion and let it
            # change sign on reversal, subject to the same trim limits.
            recent_goals.append(goal)
            residual = recent_goals[0] - measured[6:]
            trim += np.clip(residual * 0.06, -step, step)
            trim = np.clip(trim, -CLOSE_TRIM_LIMIT_RAD, CLOSE_TRIM_LIMIT_RAD)
        elif (closing and error > CLOSE_TOLERANCE_M) or stalled > RATE_HZ // 5:
            # The original streaming path corrects only on holds and closure.
            trim += np.clip((goal - measured[6:]) * 0.15, -step, step)
            trim = np.clip(trim, -CLOSE_TRIM_LIMIT_RAD, CLOSE_TRIM_LIMIT_RAD)
        elif not closing and not stalled:
            trim -= np.clip(trim, -step, step)
        trim = np.clip(nominal + trim, lower, upper) - nominal
        limited = False
        if path is not None:
            trim, command, limited = _bounded_trim(model, waist, nominal, trim, planned, target)
        else:
            command = model.fk_arm("right", nominal + trim, waist=waist)
        frame = nominal + trim
        if prepared is not None and (np.max(np.abs(frame - right)) > travel_limit
                                     or math.dist(command["position"], planned) > MAX_TRIM_M
                                     or math.dist(command["position"], target) > MAX_TRIM_M
                                     or any(p[1] > command["chain_points"][0][1] - 0.03
                                            for p in command["chain_points"][3:])):
            raise ValueError("画圆跟随补偿超出安全范围")
        if closing and (math.dist(command["position"], origin) > 0.012
                        or command["position"][1] > command["chain_points"][0][1] - 0.05):
            raise ValueError("回位补偿超出右腕工作区")
        closure = None
        if closing:
            closure = {"ok": stable >= CLOSE_SETTLE_FRAMES and abs(sweep - math.tau) <= 0.4,
                       "error_m": error, "sweep_deg": math.degrees(sweep),
                       "radius_m": radius, "center_m": center.tolist(), "arc_end_error_m": arc_end_error,
                       "pelvis_error_m": pelvis_error,
                       "max_drawing_error_m": max_drawing_error,
                       "start_m": origin, "actual_m": actual}
        yield waist, left.tolist() + frame.tolist(), age, closure, {
            "phase": phase, "target_m": target,
            "trim_limited": limited, "trim_m": math.dist(command["position"], target),
            "wait_frames": stalled,
            "path_error_m": path_error, "sweep_deg": math.degrees(sweep),
            "command_m": command["position"], "actual_m": actual, "error_m": error,
            "actual_pelvis_m": pelvis, "waist_rad": measured[:2].tolist(),
            "target_rad": list(goal), "actual_rad": measured[6:].tolist(),
            "command_rad": frame.tolist(), "frame_index": index, "waiting": bool(stalled),
        }
        previous = frame
        if not stalled:
            index += 1
        if stable >= CLOSE_SETTLE_FRAMES:
            if abs(sweep - math.tau) > 0.4:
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
