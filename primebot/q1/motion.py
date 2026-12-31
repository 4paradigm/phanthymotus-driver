"""Q1 SDK walking mode and velocity commands, on the vendor DDS participant."""
import json
import math
import time
from collections import deque
from contextlib import nullcontext
from threading import Event, Lock, Thread

from relative_motion import RelativeMotion, brake_sample, displacement, settled_sample
import joints
import joint_command
from imu_source import CircleTiltGuard
import waist

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from aimdk_msgs.msg import (CommonState, JointCommand, JointStateArray, McActionStatus, McCustomJointCommand,
                            McFormState, McInputAction, McLocomotionVelocity)
from aimdk_msgs.srv import GetMcAction, SetMcAction, SetMcInputSource

SOURCE = "phanthymotus_q1"
WALK, WALK_ACTION = waist.WALK
# Returning 60° at the 0.6 rad/s cosine peak takes up to 2.74 s. Settling and all
# WALK request/confirmation calls share the same 6 s, leaving 1 s for executor
# shutdown before the parent terminates the child at 7 s.
SHUTDOWN_BUDGET_S = 6
# On the robot the MC reports BIPED_CUSTOM_UPPER 12–14 ms after the request.
# Until then the MC ignores hold frames and stop_move cannot interrupt the wait.
ENTRY_WAIT_S = 2
CIRCLE_MAX_SPEED_RAD_S = 0.25
STANDING_MODES = waist.STANDING_MODES
ZERO = (0.0, 0.0, 0.0)
HELD_MESSAGE = "腰部保持中，请先用 waist 的 center 回正"


def body_fault(sample, fresh_s=.5):
    """Why no motion path may drive the robot now: "stale", "down", or None.

    The one guard shared by walking and the waist; add any new protection flag here.
    """
    if sample is None or time.monotonic() - sample[0] > fresh_s:
        return "stale"
    msg = sample[1]
    if msg.lift_state.is_lifted or msg.is_fallen or msg.form_state.current_form != McFormState.BIPEDAL:
        return "down"
    return None


class MotionCancelled(Exception):
    """The driver stopped dispatching an active mode transition."""


class MotionController:
    def __init__(self):
        self.node = rclpy.create_node("primebot_q1_loco", start_parameter_services=False)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.sample = None
        self.imu = {}
        self.circle_trace = []
        self.feedback = RelativeMotion()
        self.set_mode = self.node.create_client(SetMcAction, "/aimdk_5Fmsgs/srv/SetMcAction")
        self.mode = self.node.create_client(GetMcAction, "/aimdk_5Fmsgs/srv/GetMcAction")
        self.source = self.node.create_client(SetMcInputSource, "/aimdk_5Fmsgs/srv/SetMcInputSource")
        self.publisher = self.node.create_publisher(McLocomotionVelocity, "/aima/mc/locomotion/velocity", 10)
        self.lock = Lock()
        self.cancel = Event()
        # Set only by close(): a turn then returns at the speed cap so the child exits in time.
        self.close_deadline = None
        self.closing = Event()
        self.worker = None
        # The new upper-body motion card defaults to disabled on every restart. Operators use start (启用腰部卡) in the panel.
        self.disabled_tools = {waist.TOOL, joint_command.TOOL}
        self.active_tool = None
        self.cleanup_source = True
        self.state = {"state": "idle", "busy": False}
        # A waist turn with keep: the held angles and the commands waiting for the worker.
        self.held = None
        # The completion writer of the accepted command the worker reports next.
        self.pending = None

    def observe(self, msg):
        self.sample = (time.monotonic(), msg)

    def standing_mode(self, *, transitioning=False, target=WALK):
        return self._standing_mode(transitioning=transitioning, target=target)

    def teleop_stream_mode(self):
        """Validate telemetry for a caller already holding teleop authority."""
        return self._standing_mode(target=waist.CUSTOM_UPPER[0], teleop_stream=True)

    def _standing_mode(self, *, transitioning=False, target, teleop_stream=False):
        sample = self.sample
        fault = body_fault(sample)
        if fault == "stale":
            raise ValueError("未收到新鲜的 Q1 运控状态，请检查连接并确认机器人已站稳")
        msg = sample[1]
        info = msg.action_info
        mode = info.action_desc
        if mode == "STORE_DEFAULT":
            raise ValueError("机器人已折叠，请先将 Q1 展开并站稳，再执行 move")
        if mode != WALK and mode not in STANDING_MODES:
            raise ValueError(f"当前模式 {mode or '未知'} 无法移动，请先让 Q1 稳定站立")
        if fault == "down":
            raise ValueError("请将 Q1 双脚着地并站稳，待提起或跌倒状态解除后再移动")
        roll, pitch = msg.posture.roll, msg.posture.pitch
        if not (math.isfinite(roll) and math.isfinite(pitch) and math.cos(roll) * math.cos(pitch) > .85):
            raise ValueError("机身尚未直立，请先站稳再移动")
        if teleop_stream and mode != target:
            raise ValueError("Q1 已退出上肢遥操模式")
        if (msg.is_moving and not teleop_stream) or msg.motion_status.player_state.value != 0:
            raise ValueError("机器人正在移动或执行姿态动作，请等动作结束并站稳后再试")
        if not transitioning and (info.status.value != McActionStatus.RUNNING or
                                  (mode != target and not info.switch_ready)):
            raise ValueError("运控尚未就绪，请等机器人站稳且模式可切换后再试")
        return info

    def handle(self, action, args, completion=None):
        tool_name = args.pop("_tool_name")
        with self.lock:
            if action == "info":
                mode = self.sample[1].action_info.action_desc if self.sample else None
                return {**self.state, "last_mode": mode, "tool": self.active_tool}
            if action == "circle_trace" and tool_name == joint_command.TOOL:
                if self.state["busy"]:
                    return {"state": "busy", "message": "请在动作结束后读取轨迹"}
                return {"samples": list(self.circle_trace)}
            if action == "start":
                self.disabled_tools.discard(tool_name)
                return {"state": "ready"}
            if action == "stop":
                self.disabled_tools.add(tool_name)
                if self.active_tool == tool_name and self.state["busy"]:
                    self.cancel.set()
                    self.state = {**self.state, "state": "stopping"}
                return {"state": "idle"}
            if action == "stop_move":
                if self.state["busy"] and (tool_name != joint_command.TOOL or self.active_tool == tool_name):
                    self.cancel.set()
                    self.state = {**self.state, "state": "stopping"}
                return dict(self.state)
            if tool_name in self.disabled_tools:
                return {"error": "卡片已停用", "state": "idle", "disabled": True}
            if self.held is not None:
                if tool_name != waist.TOOL:
                    return {"error": HELD_MESSAGE, **self.state}
                return self.held_command(action, args, completion)
            if action == "center":
                return {**self.state, "accepted": False,
                        "message": "腰部没有处于保持状态，无需回正；转动中的腰部请用 stop_move 停止并回正"}
            if self.state["busy"]:
                return {"error": "上一条指令仍在执行", **self.state}
            self.active_tool = tool_name
            try:
                self.standing_mode()
            except ValueError as exc:
                self.state = {"state": "failed", "busy": False, "message": str(exc)}
                return {"error": str(exc), **self.state}
            self.cancel.clear()
            self.state = {"state": "preparing", "busy": True, "action": action}
            if action == joint_command.CIRCLE:
                self.circle_trace.clear()
                self.state.update(radius_mm=args["radius_mm"], radius_m=args["radius_mm"] / 1000,
                                  phase="preparing", drawing_frames=0, trim_limited_frames=0)
            if action == "move":
                self.state.update(requested_duration_s=args["duration"], applied_duration_s=args["publish_duration"])
            self.worker = Thread(target=self.run, args=(action, args), daemon=True)
            self.pending = completion
            try:
                self.worker.start()
            except RuntimeError as exc:
                self.worker = self.pending = None
                self.state = {"state": "failed", "busy": False, "message": str(exc)}
                return {"error": str(exc), **self.state}
            return {**self.state, "accepted": True}

    def held_command(self, action, args, completion):
        """A waist command while a turn with keep holds the waist; the caller holds the lock."""
        held = self.held
        if action == "center":
            if held["center"] is not None or self.cancel.is_set():
                return {"error": "腰部正在回正", **self.state}
            held["center"] = completion
            self.cancel.set()
            self.state = {**self.state, "state": "stopping"}
            return {**self.state, "accepted": True}
        if action != waist.ACTION or self.state["state"] != "held" or held["next"] is not None:
            return {"error": "上一条指令仍在执行", **self.state}
        try:
            target = waist.held_target(held["target"], args)
        except ValueError as exc:
            return {"error": str(exc), **self.state}
        held["next"] = (target, args["duration_s"], completion)
        return {**self.state, "accepted": True}

    def run(self, action, args):
        try:
            if action == waist.ACTION:
                result = self.turn_waist(args)
            elif action == joint_command.ACTION:
                result = self.turn_waist(args, single_joint=True)
            elif action == joint_command.CIRCLE:
                result = self.turn_waist(args, circle=True)
            else:
                result = self.move(action, args) or {}
            outcome = {"state": "failed" if result.get("message") else "completed", "busy": False, **result}
        except MotionCancelled:
            outcome = {"state": "stopped", "busy": False}
        except Exception as exc:
            outcome = {"state": "failed", "busy": False, "message": str(exc)}
        with self.lock:
            # center ends a held turn with a cancel, but its own command completes.
            if self.cancel.is_set() and outcome["state"] != "failed" and not outcome.get("centered"):
                outcome["state"] = "stopped"
            if outcome.get("centered"):
                outcome["action"] = "center"
            if self.held is not None:
                # keep_held normally clears these fields on the return path.  A
                # frame fault raises out of it, so clear the public hold marker
                # here as well before exposing the failed terminal state.
                self.state = {key: value for key, value in self.state.items()
                              if key not in ("held", "target_yaw_deg", "target_roll_deg")}
            self.state = {**self.state, **outcome, "action": outcome.get("action", action)}
            final = {**self.state, "tool": self.active_tool}
            # A fault can end a held turn with a relative turn queued or a center pending.
            writers = [self.pending]
            if self.held is not None:
                writers += [self.held["center"], self.held["next"] and self.held["next"][-1]]
            self.pending = self.held = None
        for completion in writers:
            self.report(completion, final, action)
        if action == joint_command.CIRCLE:
            # ACP can truncate the result before the stop reason. Keep one
            # compact record per attempt even after the next trace starts.
            keys = ("radius_mm", "state", "phase", "sent_count", "drawing_frames", "frame_index",
                    "sweep_deg", "path_error_m", "error_m", "peak_tilt_deg", "message")
            print("[joint_command] circle " + json.dumps(
                {key: final[key] for key in keys if key in final}, ensure_ascii=False), flush=True)

    @staticmethod
    def report(completion, result, action):
        """Send one terminal result to an accepted command's ACP reader."""
        if completion is None:
            return
        with completion:
            try:
                completion.send(result)
            except (BrokenPipeError, OSError) as exc:
                print(f"[loco] terminal {action}: {exc}", flush=True)

    def budget(self, seconds):
        if self.close_deadline is None:
            return seconds
        remaining = self.close_deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError("驱动正在关闭，已超出关闭时限")
        return min(seconds, remaining)

    def call(self, client, request, keep=None, *, cancel=None, request_pending=None):
        """One service call; *keep* runs at 100 Hz while it is pending (the waist's hold frames).

        *cancel* is the caller's stop event. It defaults to this worker's own, which a
        finished loco or waist command leaves set; teleop passes its takeover event.
        """
        cancel = self.cancel if cancel is None else cancel
        available = client.wait_for_service(timeout_sec=self.budget(1))
        self.budget(0)
        setting_mode = isinstance(request, SetMcAction.Request)
        entering_upper = setting_mode and request.command.action_desc == waist.CUSTOM_UPPER[0]
        # A stop can arrive during service discovery. Serialize only entry dispatch with stop_move.
        with self.lock if entering_upper else nullcontext():
            if entering_upper and cancel.is_set():
                raise MotionCancelled()
            if not available:
                raise RuntimeError(f"服务不可用：{client.srv_name}")
            header = request.header if setting_mode else request.request.header
            header.stamp = self.node.get_clock().now().to_msg()
            future = client.call_async(request)
            if request_pending is not None:
                request_pending.set()
        try:
            if keep is None:
                self.executor.spin_until_future_complete(future, timeout_sec=self.budget(2))
            else:
                period = 1 / waist.RATE_HZ
                next_tick = time.monotonic()
                deadline = next_tick + self.budget(2)
                while not future.done():
                    now = time.monotonic()
                    if now >= deadline:
                        break
                    if now >= next_tick:
                        keep()
                        next_tick = next_tick + period if next_tick + period > now else now + period
                    remaining = min(next_tick, deadline) - time.monotonic()
                    self.executor.spin_once(timeout_sec=self.budget(max(0, remaining)))
            self.budget(0)
            if not future.done():
                raise RuntimeError(f"服务超时：{client.srv_name}")
            return future.result()
        finally:
            if not future.done():
                client.remove_pending_request(future)

    def read_mode(self, keep=None):
        response = self.call(self.mode, GetMcAction.Request(), keep)
        if response.header.code:
            raise RuntimeError(f"GetMcAction 返回 {response.header.code}")
        return response.info

    def confirmed(self, live, desc, keep=None):
        """Telemetry and GetMcAction both show *desc* RUNNING."""
        if live.action_desc != desc or live.status.value != McActionStatus.RUNNING:
            return False
        rpc = self.read_mode(keep)
        return rpc.action_desc == desc and rpc.status.value == McActionStatus.RUNNING

    def confirmed_mode(self, target):
        rpc = self.read_mode()
        native = self.standing_mode(target=target)
        if (rpc.action_desc, rpc.status.value) != (native.action_desc, native.status.value):
            raise RuntimeError("运控模式正在变化，请等 Q1 站稳后重试")
        return native

    def request_mode(self, source, mode, code, keep=None, *, cancel=None, request_pending=None):
        req = SetMcAction.Request()
        req.source = source
        req.command.action_desc = mode
        req.command.action.value = code
        response = self.call(self.set_mode, req, keep, cancel=cancel, request_pending=request_pending).response
        if response.header.code or response.state.value != CommonState.SUCCESS:
            if request_pending is not None:
                request_pending.clear()
            raise RuntimeError(f"切换到 {mode} 被拒绝（code={response.header.code}, "
                               f"state={response.state.value}, reason={response.state.reason}）")

    def prepare_walking(self):
        native = self.confirmed_mode(WALK)
        if native.action_desc == WALK:
            return
        if self.cancel.is_set():
            raise MotionCancelled()
        self.request_mode(SOURCE, WALK, WALK_ACTION)
        deadline = time.monotonic() + 30
        while not self.cancel.is_set():
            live = self.standing_mode(transitioning=True)
            if live.action_desc not in (native.action_desc, WALK):
                raise RuntimeError(f"机器人已切换到 {live.action_desc}，本次移动已终止")
            if self.confirmed(live, WALK):
                return
            if time.monotonic() >= deadline:
                raise RuntimeError("等待走跑模式就绪超时，请确认机器人状态后重试")
            self.cancel.wait(.1)
        raise MotionCancelled()

    def input_source(self, action, missing_ok=False, *, source=SOURCE, timeout_ms=1000):
        req = SetMcInputSource.Request()
        req.action.value = action
        req.input_source.name = source
        if action == McInputAction.INPUTACTION_ADD:
            req.input_source.priority = 60
            req.input_source.timeout = timeout_ms
        response = self.call(self.source, req).response
        if not missing_ok and (response.header.code or response.state.value not in (CommonState.UNKNOWN, CommonState.SUCCESS)):
            raise RuntimeError(f"SetMcInputSource({action}) 返回 code={response.header.code}, state={response.state.value}")

    def publish(self, velocity):
        msg = McLocomotionVelocity()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.source = SOURCE
        msg.forward_velocity, msg.lateral_velocity, msg.angular_velocity = velocity
        self.publisher.publish(msg)

    def move(self, action, args):
        if action != "move":
            self.feedback.current()
        self.prepare_walking()
        if self.cancel.is_set():
            return
        if not self.publisher.get_subscription_count():
            raise RuntimeError("行走速度话题没有订阅者")
        # A stopped driver may have left its source registered on the controller.
        if self.cleanup_source:
            self.input_source(McInputAction.INPUTACTION_DELETE, missing_ok=True)
        if self.cancel.is_set():
            return
        self.cleanup_source = True
        self.input_source(McInputAction.INPUTACTION_ADD)
        start_pose = None
        started = None
        brake = {}
        try:
            if self.cancel.is_set():
                return
            if self.standing_mode().action_desc != WALK:
                raise RuntimeError("机器人已退出行走模式，本次移动已终止")
            if action != "move":
                return self.feedback.run(self, action, args)
            velocity = (args["vx"], args["vy"], math.radians(args["vyaw"]))
            start_pose = self.feedback.pose
            if start_pose and time.monotonic() - start_pose[0] > 0.5:
                start_pose = None
            started = time.monotonic()
            deadline = started + args["publish_duration"]
            while time.monotonic() < deadline:
                with self.lock:
                    if self.cancel.is_set():
                        break
                    self.publish(velocity)
                    self.state["state"] = "publishing"
                self.cancel.wait(min(0.02, max(0, deadline - time.monotonic())))
        finally:
            try:
                brake_pose = self.feedback.pose
                brake_ns = time.time_ns()
                self.publish(ZERO)
                if started is not None:
                    elapsed = time.monotonic() - started
                    with self.lock:
                        self.state["published_duration_s"] = elapsed
                if (start_pose and brake_pose and args.get("vyaw") == 0 and brake_pose[1] > start_pose[1]
                        and time.monotonic() - brake_pose[0] <= 0.5):
                    brake = brake_sample(start_pose, brake_pose, brake_ns)
            finally:
                self.input_source(McInputAction.INPUTACTION_DELETE)
                self.cleanup_source = False
        if self.cancel.is_set():
            return
        self.wait_for_standstill()
        if not self.cancel.is_set():
            return self.timed_result(args, start_pose, brake)

    def timed_result(self, args, start_pose, brake):
        if args["vyaw"] != 0:
            return {"requested_turn_deg": args["vyaw"] * args["duration"]}
        expected_x, expected_y = args["vx"] * args["duration"], args["vy"] * args["duration"]
        result = {"commanded_x_m": expected_x, "commanded_y_m": expected_y}
        end_pose = self.feedback.pose
        if start_pose and end_pose and end_pose[1] > start_pose[1] and time.monotonic() - end_pose[0] <= 0.5:
            x, y = displacement(start_pose, end_pose)
            if brake and end_pose[1] > int(brake["brake_odom_ns"]):
                speed = math.hypot(args["vx"], args["vy"])
                result.update(settled_sample(brake, x, y, end_pose, args["vx"] / speed, args["vy"] / speed))
            result.update(odom_forward_m=x, odom_left_m=y, error_x_m=x - expected_x, error_y_m=y - expected_y)
        return result

    def wait_for_standstill(self):
        started = time.monotonic()
        quiet_since = None
        with self.lock:
            if self.cancel.is_set():
                return
            self.state = {**self.state, "state": "settling"}
        while not self.cancel.is_set():
            now = time.monotonic()
            sample = self.sample
            fault = body_fault(sample)
            if fault == "stale":
                raise RuntimeError("收步期间运控状态过期")
            received, native = sample
            if fault == "down" or native.action_info.action_desc != WALK:
                raise RuntimeError("收步期间姿态或行走模式已改变")
            if received > started and not native.is_moving:
                if quiet_since is None:
                    quiet_since = received
                if received - quiet_since >= 0.6:
                    return
            else:
                quiet_since = None
            if now - started > 4:
                raise RuntimeError("等待机器人收步超时")
            self.cancel.wait(0.02)

    # -- waist turn through BIPED_CUSTOM_UPPER --------------------------------

    def turn_waist(self, args, *, single_joint=False, circle=False):
        """Run a bounded custom upper-body motion and restore WALK."""
        if circle:
            if self.confirmed_mode(WALK).action_desc != WALK:
                raise RuntimeError("请先让 Q1 在走跑模式下静止站稳")
        else:
            self.prepare_walking()
        if self.cancel.is_set():
            raise MotionCancelled()
        joint_state = {"sample": None}

        def observe_upper(msg):
            received = time.monotonic()
            pose = waist.upper_pose(msg.joints)
            if circle:
                stamp = msg.header.stamp
                age = time.time() - (stamp.sec + stamp.nanosec / 1e9)
                if not -0.05 <= age < waist.JOINT_FRESH_S:
                    pose = None
                received -= max(0.0, age)
            joint_state["sample"] = (received, pose)

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT) if circle else qos_profile_sensor_data
        feed = self.node.create_subscription(JointStateArray, joints.JOINT_TOPIC, observe_upper, qos)
        publisher = None
        stream = {"sequence": 0, "pose": None}
        if single_joint or circle:
            stream["joint_state"] = joint_state

        def keep():
            self.custom_state((WALK, waist.CUSTOM_UPPER[0]), waist.MC_FRESH_S)
            if single_joint and self.upper_sample(joint_state) is None:
                return
            self.publish_upper(publisher, stream)

        error = None
        requested = False
        try:
            # SDK: Best Effort / Volatile / depth 10 at 100 Hz.
            publisher = self.node.create_publisher(McCustomJointCommand, "/aima/mc/custom/joint/command",
                                                   QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
            # Discover the peer and read the starting pose before changing modes.
            # Circle commands wait for the mode to be confirmed.
            start = self.fresh_upper_pose(joint_state)
            self.wait_for_subscriber(publisher)
            if circle:
                try:
                    model, prepared = joint_command.prepare_circle(args["urdf_path"], start, self.cancel,
                                                                  args["radius_mm"])
                except ValueError:
                    if self.cancel.is_set():
                        raise MotionCancelled()
                    raise
                # Re-read after IK. Never take over with a plan for an old pose.
                current = self.fresh_upper_pose(joint_state)
                if max(abs(start[name] - current[name]) for name in start) > 0.005:
                    raise RuntimeError("画圆预检后关节起点已变化，未接管上肢")
                self.custom_state((WALK,), waist.MC_FRESH_S)
                self.standing_mode()
                stream["tilt"] = CircleTiltGuard(self.imu)
            if self.cancel.is_set():
                raise MotionCancelled()
            stream["pose"] = dict(start)
            requested = True
            try:
                self.switch_mode(*waist.CUSTOM_UPPER, (WALK,),
                                 keep=stream["tilt"].check if circle else keep, timeout=ENTRY_WAIT_S)
            except MotionCancelled:
                # Only possible before SetMcAction was dispatched. No WALK cleanup is needed.
                requested = False
                raise
            if circle:
                return self.draw_right_circle(publisher, stream, model, prepared)
            targets = {args["name"]: args["angle_rad"]} if single_joint else waist.waist_targets(args)
            target = {**start, **targets}
            span = waist.transition_time(start, target, args["duration_s"])
            with self.lock:
                self.state = {**self.state, "state": "turning", "transition_s": round(span, 3)}
            completed = self.ease(publisher, stream, start, target, span, stop=self.cancel)
            angles = {} if single_joint else {key: args[key] for key in waist.WAIST}
            centered = False
            if completed and not single_joint and args.get("keep"):
                self.hold(publisher, stream, waist.SETTLE_S, stop=self.cancel)
                if not self.cancel.is_set():
                    angles, centered = self.keep_held(publisher, stream, start, joint_state, angles, span)
            elif completed:
                with self.lock:
                    self.state = {**self.state, "state": "holding"}
                self.hold(publisher, stream, args["hold_s"], stop=self.cancel)
            with self.lock:
                stopped = self.cancel.is_set()
                measured = self.upper_sample(joint_state) if single_joint else self.measured_waist(joint_state)
                self.state = {**self.state, "state": "returning"}
            self.return_to(publisher, stream, start, args["duration_s"])
            if single_joint:
                name = args["name"]
                return {"name": name, "target_rad": targets[name],
                        "measured_rad": measured[name] if measured else None,
                        "transition_s": round(span, 3), "transition_completed": completed}
            result = {"target_yaw_deg": angles["yaw_deg"], "target_roll_deg": angles["roll_deg"],
                      "transition_s": round(span, 3), "transition_completed": completed}
            if centered:
                result["centered"] = True
            result.update(self.measurement_fields(measured, stopped=stopped, centered=centered))
            return result
        except BaseException as exc:
            error = exc
            raise
        finally:
            try:
                if requested:
                    with self.lock:
                        self.state = {**self.state, "state": "leaving_custom_upper"}
                        if circle:
                            self.state.update(stream["tilt"].status, sent_count=stream["sequence"])
                    # After a full return, hold the start pose until WALK is confirmed.
                    # A sample within 0.5 s still permits one WALK request, but keep()
                    # sends no frames once the sample exceeds MC_FRESH_S or reports
                    # a fall, lift or mode takeover.
                    # A cancelled or faulted circle must never replay its last arm target.
                    self.switch_mode(WALK, WALK_ACTION, (waist.CUSTOM_UPPER[0],), keep=None if circle else keep)
            except Exception as exc:
                recovery = "机器人可能仍在 BIPED_CUSTOM_UPPER 或另一控制者选择的模式，请用遥控器切回走跑模式"
                if self.closing.is_set():
                    print(f"[waist] 恢复走跑模式失败：{exc}。{recovery}", flush=True)
                elif error is not None:
                    print(f"[waist] 故障后未能恢复走跑模式：{exc}。{recovery}", flush=True)
                else:
                    print(f"[waist] 腰部已回正，但未能恢复走跑模式：{exc}。{recovery}", flush=True)
                if error is None:
                    raise RuntimeError(f"已回到起始姿态，但未能恢复走跑模式：{exc}；{recovery}") from exc
                if isinstance(error, Exception) and not isinstance(error, MotionCancelled):
                    raise RuntimeError(f"{error}；{recovery}") from error
            finally:
                self.node.destroy_subscription(feed)
                if publisher is not None:
                    self.node.destroy_publisher(publisher)

    def draw_right_circle(self, publisher, stream, model, prepared):
        """Interpolate right-arm IK directly on joint_command's 100 Hz vendor stream."""
        from q1_ik import CLOSE_TIMEOUT_FRAMES, MAX_DURATION_S, RATE_HZ, standalone_circle_frames
        from teleop_kinematics import RIGHT_ARM_JOINTS

        attitudes = deque(maxlen=RATE_HZ // 3)

        def body_stable():
            # Do not start a reach while the mode transition is still
            # shifting the body. Keep the original IMU baseline for aborts.
            return (len(attitudes) == attitudes.maxlen and
                    max(math.dist(rp, attitudes[-1]) for rp in attitudes) <= math.radians(0.15))

        def feedback():
            live = self.upper_sample(stream["joint_state"])
            if live is None:
                raise RuntimeError("画圆关节反馈过期或不完整")
            attitude = stream["tilt"].status.get("body_rp_rad")
            if attitude is not None:
                attitudes.append(attitude)
            stamp = stream["joint_state"]["sample"][0]
            return joint_command.checked_upper(model, live), time.monotonic() - stamp

        next_tick = time.monotonic()
        path = prepared[1]
        # Account for the two transfers and bounded holds when feedback lags.
        budget_s = min(195, max(MAX_DURATION_S, 3.0 * len(path.frames) / RATE_HZ))
        deadline = next_tick + 2 + budget_s + CLOSE_TIMEOUT_FRAMES / RATE_HZ
        previous = prepared[0][6:]
        closure = None
        frames = standalone_circle_frames(model, feedback, self.cancel, prepared, body_stable=body_stable)
        drawing_frames = limited_frames = 0
        for i, (_, arms, age, closure, point) in enumerate(frames):
            stamp_ms = time.time_ns() // 1_000_000
            # 30 Hz waypoints use alternating groups of 3, 3 and 4 vendor ticks.
            steps = (i + 1) * waist.RATE_HZ // RATE_HZ - i * waist.RATE_HZ // RATE_HZ
            target = arms[4:]
            if max(abs(a - b) for a, b in zip(previous, target)) > CIRCLE_MAX_SPEED_RAD_S * steps / waist.RATE_HZ:
                raise RuntimeError("右手画圆指令超过关节速度限制")
            for step in range(1, steps + 1):
                if self.cancel.is_set():
                    raise MotionCancelled()
                if time.monotonic() >= deadline:
                    raise RuntimeError("右手画圆超时")
                for name, a, b in zip(RIGHT_ARM_JOINTS, previous, target):
                    stream["pose"][name] = float(a + (b - a) * step / steps)
                next_tick = self.tick(publisher, stream, next_tick)
            previous = target
            status = {**stream["tilt"].status, "sent_count": stream["sequence"]}
            drawing_frames += int(point["phase"] == "drawing")
            limited_frames += int(point.get("trim_limited", False))
            with self.lock:
                self.circle_trace.append(dict(point, **status, radius_m=path.radius_m, stamp_ms=stamp_ms,
                                              observation_ms=stamp_ms - math.ceil(age * 1000)))
                self.state.update(status, state=point["phase"], radius_m=path.radius_m,
                                  phase=point["phase"], drawing_frames=drawing_frames,
                                  trim_limited_frames=limited_frames, wait_frames=point.get("wait_frames", 0),
                                  trim_m=point.get("trim_m", 0), sweep_deg=point.get("sweep_deg", 0),
                                  frame_index=point["frame_index"], error_m=point["error_m"],
                                  path_error_m=point.get("path_error_m"),
                                  target_m=point["target_m"], actual_m=point["actual_m"], closure=closure)
        if self.cancel.is_set():
            raise MotionCancelled()
        if not closure or not closure["ok"]:
            raise RuntimeError("右腕反馈未确认完成整圈")
        return {"closure": closure, "sent_count": stream["sequence"]}

    def keep_held(self, publisher, stream, start, joints, angles, span):
        """Report the arrival, then hold until center or a stop; relative turns ease in between.

        Every frame goes through tick(), so the stale, fall, lift and mode checks of a
        bounded turn apply for as long as the waist is held. There is no time limit.
        """
        held = {"target": dict(angles), "next": None, "center": None}

        def arrived(transition_s):
            measured = self.measurement_fields(self.measured_waist(joints))
            with self.lock:
                self.state = {**self.state, "state": "held", "held": True, **measured,
                              **{f"target_{key}": value for key, value in held["target"].items()}}
                result = {**self.state, "transition_s": round(transition_s, 3), "transition_completed": True,
                          "state": "completed", "tool": self.active_tool}
                # Keep the arrival note local to this completion snapshot.
                self.state.pop("measurement_note", None)
                completion, self.pending = self.pending, None
                self.held = held
            self.report(completion, result, waist.ACTION)

        def refresh_measurement():
            measured = self.measured_waist(joints)
            with self.lock:
                if self.held is not held:
                    return
                self.state = {key: value for key, value in self.state.items()
                              if key not in ("measured_yaw_deg", "measured_roll_deg")}
                if measured is not None:
                    self.state.update(measured)

        arrived(span)
        next_tick = time.monotonic()
        while not self.cancel.is_set():
            with self.lock:
                command, held["next"] = held["next"], None
                if command is not None:
                    self.pending = command[-1]
                    self.state = {**self.state, "state": "turning"}
            if command is None:
                next_tick = self.tick(publisher, stream, next_tick)
                refresh_measurement()
                continue
            target, duration, _ = command
            goal = {**start, **waist.waist_targets(target)}
            span = waist.transition_time(stream["pose"], goal, duration)
            with self.lock:
                self.state = {**self.state, "transition_s": round(span, 3)}
            completed = self.ease(publisher, stream, dict(stream["pose"]), goal, span, stop=self.cancel)
            if completed:
                self.hold(publisher, stream, waist.SETTLE_S, stop=self.cancel)
            if self.cancel.is_set():
                measured = self.measured_waist(joints)
                with self.lock:
                    completion, self.pending = self.pending, None
                    result = {**self.state, "state": "stopped", "busy": False, "tool": self.active_tool,
                              "target_yaw_deg": target["yaw_deg"], "target_roll_deg": target["roll_deg"],
                              "transition_completed": completed,
                              **self.measurement_fields(measured, stopped=True)}
                self.report(completion, result, waist.ACTION)
                break
            held["target"] = target
            arrived(span)
            next_tick = time.monotonic()
        with self.lock:
            queued, held["next"] = held["next"], None
            self.pending = held["center"]
            self.held = None
            self.state = {key: value for key, value in self.state.items()
                          if key not in ("held", "target_yaw_deg", "target_roll_deg")}
        if queued is not None:
            self.report(queued[-1], {**self.state, "state": "stopped", "busy": False, "tool": self.active_tool,
                                     "message": "腰部已开始回正，本次相对转动未执行"}, waist.ACTION)
        return held["target"], held["center"] is not None

    def switch_mode(self, desc, value, origins, *, keep=None, timeout=15, source=SOURCE, cancel=None,
                    wait_for_state=time.sleep, request_pending=None):
        """Request one SDK transition and wait until both telemetry and GetMcAction confirm it.

        A stop still leaves through this path. Confirmation normally allows 2 s for
        entry and 15 s for exit. During shutdown the request and all confirmation
        calls also share the deadline set by close().
        """
        self.budget(0)
        native = self.custom_state(origins + (desc,))
        if native.action_desc != desc:
            self.request_mode(source, desc, value, keep, cancel=cancel, request_pending=request_pending)
        started = time.monotonic()
        while True:
            self.budget(0)
            if keep is not None:
                keep()
            live = self.custom_state(origins + (desc,))
            self.budget(0)
            if self.confirmed(live, desc, keep):
                return
            delay = self.budget(1 / waist.RATE_HZ)
            if time.monotonic() - started >= timeout:
                raise RuntimeError(f"等待 {desc} 就绪超时，请确认机器人状态")
            wait_for_state(delay)

    def wait_for_subscriber(self, publisher):
        """Like move()'s check, but bounded: discovery of a new publisher can take a moment."""
        deadline = time.monotonic() + 1
        while not publisher.get_subscription_count():
            if self.cancel.is_set():
                raise MotionCancelled()
            if time.monotonic() >= deadline:
                raise RuntimeError("关节指令话题没有订阅者，未发送关节指令")
            self.executor.spin_once(timeout_sec=.02)

    def custom_state(self, allowed, fresh_s=.5):
        """Fresh, upright and in one of *allowed*; neither the waist nor teleop runs on a fallen or lifted robot."""
        sample = self.sample
        fault = body_fault(sample, fresh_s)
        if fault == "stale":
            raise RuntimeError("Q1 运控状态过期，已停止腰部和手臂控制")
        if fault == "down":
            raise RuntimeError("Q1 报告跌倒、被提起或非双足形态，已停止腰部和手臂控制")
        msg = sample[1]
        if msg.action_info.action_desc not in allowed:
            raise RuntimeError(f"机器人已切换到 {msg.action_info.action_desc or '未知模式'}，已停止腰部和手臂控制")
        return msg.action_info

    def fresh_upper_pose(self, joints):
        deadline = time.monotonic() + 1
        while True:
            if self.cancel.is_set():
                raise MotionCancelled()
            if time.monotonic() >= deadline:
                raise RuntimeError("未收到完整的上肢与腰部关节状态，未发送关节指令")
            self.executor.spin_once(timeout_sec=.02)
            pose = self.upper_sample(joints)
            if pose is not None:
                return dict(pose)

    @staticmethod
    def upper_sample(joints):
        sample = joints["sample"]
        if sample and sample[1] and time.monotonic() - sample[0] <= waist.JOINT_FRESH_S:
            return sample[1]
        return None

    def publish_upper(self, publisher, stream):
        if stream["pose"] is None:
            return
        msg = McCustomJointCommand()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.sequence = stream["sequence"]
        stream["sequence"] += 1
        for name in waist.UPPER_JOINTS:
            msg.joints.append(JointCommand(name=name, position=stream["pose"][name], velocity=0.0, effort=0.0,
                                           stiffness=waist.STIFFNESS, damping=waist.DAMPING))
        publisher.publish(msg)

    def tick(self, publisher, stream, next_tick):
        """Publish one frame at *next_tick* and return the time of the next one.

        The profile advances one step per frame, so a frame that comes a whole period late
        must not be made up for: resynchronising then stretches the transition instead of
        sending a burst. Smaller delays keep the 100 Hz schedule.
        """
        time.sleep(self.budget(max(0, next_tick - time.monotonic())))
        self.budget(0)
        if "joint_state" in stream:
            self.custom_state((waist.CUSTOM_UPPER[0],), waist.MC_FRESH_S)
            if self.upper_sample(stream["joint_state"]) is None:
                raise RuntimeError("Q1 关节状态过期或不完整，已停止单关节控制")
        if "tilt" in stream:
            if self.cancel.is_set():
                raise MotionCancelled()
            stream["tilt"].check()
            if not publisher.get_subscription_count():
                raise RuntimeError("关节指令话题已失去订阅者，停止画圆")
        self.publish_upper(publisher, stream)
        self.executor.spin_once(timeout_sec=0)
        # While frames stream, a stale MC state stops them within MC_FRESH_S.
        self.custom_state((waist.CUSTOM_UPPER[0],), waist.MC_FRESH_S)
        period = 1 / waist.RATE_HZ
        now = time.monotonic()
        return next_tick + period if next_tick + period > now else now + period

    def ease(self, publisher, stream, start, target, span, *, stop=None):
        """Cosine profile at 100 Hz; once *stop* is set it halts where it is and returns False."""
        steps = max(1, int(span * waist.RATE_HZ))
        next_tick = time.monotonic()
        for step in range(steps + 1):
            if stop is not None and stop.is_set():
                return False
            stream["pose"] = waist.blend(start, target, step / steps)
            next_tick = self.tick(publisher, stream, next_tick)
        return True

    def hold(self, publisher, stream, seconds, *, stop=None):
        end = time.monotonic() + seconds
        next_tick = time.monotonic()
        while time.monotonic() < end and not (stop is not None and stop.is_set()):
            next_tick = self.tick(publisher, stream, next_tick)

    def return_to(self, publisher, stream, start, duration):
        """Ease back to *start* and settle, using the speed cap after a stop."""
        if all(abs(stream["pose"][name] - value) < 1e-6 for name, value in start.items()):
            return
        while True:
            fast = self.cancel.is_set()
            span = waist.transition_time(stream["pose"], start, 0 if fast else duration)
            if self.ease(publisher, stream, dict(stream["pose"]), start, span,
                         stop=None if fast else self.cancel):
                self.hold(publisher, stream, self.budget(waist.SETTLE_S))
                return

    @staticmethod
    def measured_waist(joints):
        sample = joints["sample"]
        if not sample or not sample[1] or time.monotonic() - sample[0] > waist.JOINT_FRESH_S:
            return None
        return waist.card_angles(sample[1])

    @staticmethod
    def measurement_fields(measured, *, stopped=False, centered=False):
        if measured is None:
            note = ("停止时关节状态过期或不完整，未能读到实测角度" if stopped else
                    f"关节状态超过 {waist.JOINT_FRESH_S} s 未更新，未能读到实测角度")
            return {"measured_yaw_deg": None, "measured_roll_deg": None, "measurement_note": note}
        if centered:
            return {**measured, "measurement_note": "回正前的实测角度，随后已回正到起始姿态"}
        if stopped:
            return {**measured, "measurement_note": "停止时的实测角度，随后已回正到起始姿态"}
        return measured

    def close(self, spin=None):
        """Stop the worker; *spin* keeps the node that feeds observe() running meanwhile.

        *spin* handles one callback and returns True, or False once it cannot spin.
        """
        self.close_deadline = time.monotonic() + SHUTDOWN_BUDGET_S
        self.closing.set()
        self.cancel.set()
        if self.worker:
            # 6 s for return, settle and WALK + 0.5 s to unwind leaves at least
            # 0.5 s of the parent's 7 s for executor shutdown.
            deadline = self.close_deadline + .5
            while self.worker.is_alive() and time.monotonic() < deadline:
                if spin is None or not spin():
                    self.worker.join(timeout=min(.02, max(0, deadline - time.monotonic())))
        running = self.worker is not None and self.worker.is_alive()
        if running:
            if self.state.get("action") in (waist.ACTION, joint_command.ACTION, joint_command.CIRCLE):
                print("[waist] 关闭时腰部动作仍在运行，机器人可能仍在 BIPED_CUSTOM_UPPER，请用遥控器切回走跑模式", flush=True)
            else:
                print("[loco] 关闭时运动线程仍在运行，机器人状态未知，请确认 Q1 已停稳", flush=True)
            # The worker may still be spinning this executor. Leave both objects to
            # process exit rather than race it. The parent terminates us at 7 s.
            return
        self.executor.shutdown()
        self.node.destroy_node()
