"""Q1 SDK walking mode and velocity commands, on the vendor DDS participant."""
import math
import time
from threading import Event, Lock, Thread

from relative_motion import RelativeMotion, brake_sample, displacement, settled_sample

import rclpy
from rclpy.executors import SingleThreadedExecutor
from aimdk_msgs.msg import CommonState, McActionStatus, McFormState, McInputAction, McLocomotionVelocity
from aimdk_msgs.srv import GetMcAction, SetMcAction, SetMcInputSource

SOURCE = "phanthymotus_q1"
WALK = "BIPED_WALK_RUN"
# Stationary biped modes with a direct SDK transition to WALK.
STANDING_MODES = {"BIPED_STAND_DEFAULT", "BIPED_WHOLE_BODY_CTRL", "BIPED_CUSTOM_UPPER",
                  "BIPED_WALK_RUN_DEFAULT", "BIPED_BLIND_TERRAIN", "BIPED_RUN"}
ZERO = (0.0, 0.0, 0.0)


class MotionCancelled(Exception):
    """The driver stopped dispatching an active mode transition."""


class MotionController:
    def __init__(self):
        self.node = rclpy.create_node("primebot_q1_loco", start_parameter_services=False)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.sample = None
        self.feedback = RelativeMotion()
        self.set_mode = self.node.create_client(SetMcAction, "/aimdk_5Fmsgs/srv/SetMcAction")
        self.mode = self.node.create_client(GetMcAction, "/aimdk_5Fmsgs/srv/GetMcAction")
        self.source = self.node.create_client(SetMcInputSource, "/aimdk_5Fmsgs/srv/SetMcInputSource")
        self.publisher = self.node.create_publisher(McLocomotionVelocity, "/aima/mc/locomotion/velocity", 10)
        self.lock = Lock()
        self.cancel = Event()
        self.worker = None
        self.disabled_tools = set()
        self.active_tool = None
        self.speaker_session = None
        self.speaker_command = None
        self.cleanup_source = True
        self.state = {"state": "idle", "busy": False}

    def observe(self, msg):
        self.sample = (time.monotonic(), msg)

    def standing_mode(self, *, transitioning=False):
        sample = self.sample
        if sample is None or time.monotonic() - sample[0] > .5:
            raise ValueError("未收到新鲜的 Q1 运控状态，请检查连接并确认机器人已站稳")
        msg = sample[1]
        info = msg.action_info
        mode = info.action_desc
        if mode == "STORE_DEFAULT":
            raise ValueError("机器人已折叠，请先将 Q1 展开并站稳，再执行 move")
        if mode != WALK and mode not in STANDING_MODES:
            raise ValueError(f"当前模式 {mode or '未知'} 无法移动，请先让 Q1 稳定站立")
        if msg.lift_state.is_lifted or msg.is_fallen or msg.form_state.current_form != McFormState.BIPEDAL:
            raise ValueError("请将 Q1 双脚着地并站稳，待提起或跌倒状态解除后再移动")
        roll, pitch = msg.posture.roll, msg.posture.pitch
        if not (math.isfinite(roll) and math.isfinite(pitch) and math.cos(roll) * math.cos(pitch) > .85):
            raise ValueError("机身尚未直立，请先站稳再移动")
        if msg.is_moving or msg.motion_status.player_state.value != 0:
            raise ValueError("机器人正在移动或执行姿态动作，请等动作结束并站稳后再试")
        if not transitioning and (info.status.value != McActionStatus.RUNNING or
                                  (mode != WALK and not info.switch_ready)):
            raise ValueError("运控尚未就绪，请等机器人站稳且模式可切换后再试")
        return info

    def handle(self, action, args, completion=None):
        tool_name = args.pop("_tool_name")
        with self.lock:
            if tool_name == "speaker_facing":
                session = args.get("session")
                if not isinstance(session, str) or not session:
                    return {"error": "无效的跟随会话"}
                if action in ("speaker_begin", "speaker_update"):
                    stamp, yaw = args.get("stamp"), args.get("yaw")
                    if (type(stamp) not in (int, float) or type(yaw) not in (int, float)
                            or not math.isfinite(stamp) or not math.isfinite(yaw)
                            or not 0 <= time.monotonic() - stamp < .3
                            or not (yaw == 0 or .2 <= abs(yaw) <= .32)):
                        return {"error": "过期或无效的跟随指令"}
                if action != "speaker_begin":
                    if action == "speaker_end":
                        if self.active_tool != tool_name or session != self.speaker_session:
                            return {"error": self.state.get("message", "跟随已中断，请重新确认")}
                        if self.state["busy"]:
                            self.cancel.set()
                            self.state = {**self.state, "state": "stopping"}
                            return {"state": "stopping"}
                        if self.state.get("state") == "stopped":
                            return {"state": "stopped"}
                        message = self.state.get("message") or "底盘控制权释放失败，请核对运控状态"
                        return {"state": self.state.get("state", "failed"), "error": message, "message": message}
                    if (self.active_tool != tool_name or not self.state["busy"]
                            or session != self.speaker_session or self.cancel.is_set()
                            or self.speaker_command is None):
                        return {"error": self.state.get("message", "跟随已中断，请重新确认")}
                    if (action != "speaker_update" or stamp <= self.speaker_command[0]
                            or time.monotonic() - self.speaker_command[0] >= .3):
                        self.cancel.set()
                        return {"error": "无效跟随帧"}
                    self.speaker_command = (stamp, yaw)
                    return {"state": self.state["state"], "accepted": True}
            if action == "info":
                mode = self.sample[1].action_info.action_desc if self.sample else None
                return {**self.state, "last_mode": mode, "tool": self.active_tool}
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
                if self.state["busy"]:
                    self.cancel.set()
                    self.state = {**self.state, "state": "stopping"}
                return dict(self.state)
            if tool_name in self.disabled_tools:
                return {"error": "移动卡已停用", "state": "idle"}
            if self.state["busy"]:
                return {"error": "上一条指令仍在执行", **self.state}
            self.active_tool = tool_name
            try:
                mode = self.standing_mode()
                if action == "speaker_begin":
                    if mode.action_desc != WALK:
                        raise ValueError("跟随仅允许在已站稳的行走模式下启动")
                    self.speaker_session = args["session"]
                    self.speaker_command = (args["stamp"], args["yaw"])
            except ValueError as exc:
                self.state = {"state": "failed", "busy": False, "message": str(exc)}
                return {"error": str(exc), **self.state}
            self.cancel.clear()
            self.state = {"state": "preparing", "busy": True, "action": action}
            if action == "move":
                self.state.update(requested_duration_s=args["duration"], applied_duration_s=args["publish_duration"])
            self.worker = Thread(target=self.run, args=(action, args, completion), daemon=True)
            try:
                self.worker.start()
            except RuntimeError as exc:
                self.worker = None
                self.state = {"state": "failed", "busy": False, "message": str(exc)}
                return {"error": str(exc), **self.state}
            return {**self.state, "accepted": True}

    def run(self, action, args, completion):
        try:
            result = self.move(action, args) or {}
            outcome = {"state": "failed" if result.get("message") else "completed", "busy": False, **result}
        except MotionCancelled:
            outcome = {"state": "stopped", "busy": False}
        except Exception as exc:
            outcome = {"state": "failed", "busy": False, "message": str(exc)}
        with self.lock:
            if self.cancel.is_set() and outcome["state"] != "failed":
                outcome["state"] = "stopped"
            self.state = {**self.state, **outcome, "action": action}
            final = {**self.state, "tool": self.active_tool}
        if action == "speaker_begin":
            # The streaming client polls the same session on every update.
            return
        with completion:
            try:
                completion.send(final)
            except (BrokenPipeError, OSError) as exc:
                print(f"[loco] terminal {action}: {exc}", flush=True)

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=1):
            raise RuntimeError(f"服务不可用：{client.srv_name}")
        header = request.header if isinstance(request, SetMcAction.Request) else request.request.header
        header.stamp = self.node.get_clock().now().to_msg()
        future = client.call_async(request)
        self.executor.spin_until_future_complete(future, timeout_sec=2)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError(f"服务超时：{client.srv_name}")
        return future.result()

    def read_mode(self):
        response = self.call(self.mode, GetMcAction.Request())
        if response.header.code:
            raise RuntimeError(f"GetMcAction 返回 {response.header.code}")
        return response.info

    def prepare_walking(self):
        rpc = self.read_mode()
        native = self.standing_mode()
        if (rpc.action_desc, rpc.status.value) != (native.action_desc, native.status.value):
            raise RuntimeError("运控模式正在变化，请等 Q1 站稳后重试")
        if native.action_desc == WALK:
            return
        if self.cancel.is_set():
            raise MotionCancelled()
        req = SetMcAction.Request()
        req.source = SOURCE
        req.command.action_desc = WALK
        req.command.action.value = 1002
        response = self.call(self.set_mode, req).response
        if response.header.code or response.state.value != CommonState.SUCCESS:
            raise RuntimeError(f"切换行走模式被拒绝，请确认 Q1 已站稳（code={response.header.code}, "
                               f"state={response.state.value}, reason={response.state.reason}）")
        deadline = time.monotonic() + 30
        while not self.cancel.is_set():
            live = self.standing_mode(transitioning=True)
            if live.action_desc not in (native.action_desc, WALK):
                raise RuntimeError(f"机器人已切换到 {live.action_desc}，本次移动已终止")
            if live.action_desc == WALK and live.status.value == McActionStatus.RUNNING:
                rpc = self.read_mode()
                if rpc.action_desc == WALK and rpc.status.value == McActionStatus.RUNNING:
                    return
            if time.monotonic() >= deadline:
                raise RuntimeError("等待走跑模式就绪超时，请确认机器人状态后重试")
            self.cancel.wait(.1)
        raise MotionCancelled()

    def input_source(self, action, missing_ok=False):
        req = SetMcInputSource.Request()
        req.action.value = action
        req.input_source.name = SOURCE
        if action == McInputAction.INPUTACTION_ADD:
            req.input_source.priority = 60
            req.input_source.timeout = 1000
        response = self.call(self.source, req).response
        if not missing_ok and (response.header.code or response.state.value not in (CommonState.UNKNOWN, CommonState.SUCCESS)):
            raise RuntimeError(f"SetMcInputSource({action}) 返回 code={response.header.code}, state={response.state.value}")

    def publish(self, velocity):
        msg = McLocomotionVelocity()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.source = SOURCE
        msg.forward_velocity, msg.lateral_velocity, msg.angular_velocity = velocity
        self.publisher.publish(msg)

    def _speaker_loop(self):
        # Independent watchdog in the DDS process: a blocked IPC call, inference
        # stall or parent exit cannot keep a stale turn alive.
        started = time.monotonic()
        owned = False
        while not self.cancel.is_set():
            with self.lock:
                if self.cancel.is_set():
                    return
                now = time.monotonic()
                stamp, yaw = self.speaker_command
                if not 0 <= now - stamp < .3 or now - started > 61:
                    raise RuntimeError("跟随帧超时")
                if not (yaw == 0 or .2 <= abs(yaw) <= .32):
                    raise RuntimeError("跟随角速度越界")
                sample = self.sample
                if not sample or not 0 <= now - sample[0] <= .5:
                    raise RuntimeError("跟随运控状态过期")
                msg = sample[1]
                if (msg.is_fallen or msg.lift_state.is_lifted
                        or msg.form_state.current_form != McFormState.BIPEDAL
                        or msg.action_info.action_desc != WALK
                        or msg.action_info.status.value != McActionStatus.RUNNING
                        or msg.motion_status.player_state.value != 0
                        or not math.cos(msg.posture.roll) * math.cos(msg.posture.pitch) > .85):
                    raise RuntimeError("跟随期间运控状态改变")
                if msg.input_source.name == SOURCE and sample[0] >= started:
                    owned = True
                elif owned or now - started >= .5:
                    raise RuntimeError("跟随未持有运控输入源")
                self.publish((0., 0., yaw if owned else 0.))
                self.state["state"] = "publishing" if owned else "preparing"
            self.cancel.wait(.02)

    def move(self, action, args):
        if action not in ("move", "speaker_begin"):
            self.feedback.current()
        if action != "speaker_begin":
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
            if action == "speaker_begin":
                return self._speaker_loop()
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
            if not sample or now - sample[0] > 0.5:
                raise RuntimeError("收步期间运控状态过期")
            received, native = sample
            if native.is_fallen or native.lift_state.is_lifted or native.action_info.action_desc != WALK:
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

    def close(self):
        self.cancel.set()
        if self.worker:
            self.worker.join()
        self.executor.shutdown()
        self.node.destroy_node()
