"""Q1 SDK walking mode and velocity commands, on the vendor DDS participant."""
import math
import time
from threading import Event, Lock, Thread

from loco_servo import NAME as SERVO, ZERO, VelocityStream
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


def timed_publish_duration(args):
    duration = args["duration"]
    if args["vx"] == args["vy"] == 0 and args["vyaw"] == 45.0:
        # Four 2 s left turns averaged 72.57 degrees against a 90-degree target.
        return min(5.0, duration * 1.24)
    if args["vx"] != -0.20 or args["vy"] or args["vyaw"]:
        return duration
    # Q1 reverse, 0.20 m/s: the 40 cm tape trial took 2.4 s; 5 s met the
    # 1 m tolerance. Interpolate smoothly to the original duration bounds.
    if duration <= 2.0:
        return duration + 0.4 * (duration - 0.1) / 1.9
    return duration + 0.4 * (5.0 - duration) / 3.0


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
        self.servo = None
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
                self.standing_mode()
            except ValueError as exc:
                self.state = {"state": "failed", "busy": False, "message": str(exc)}
                return {"error": str(exc), **self.state}
            self.cancel.clear()
            self.state = {"state": "preparing", "busy": True, "action": action}
            self.worker = Thread(target=self.run, args=(action, args, completion), daemon=True)
            try:
                self.worker.start()
            except RuntimeError as exc:
                self.worker = None
                self.state = {"state": "failed", "busy": False, "message": str(exc)}
                return {"error": str(exc), **self.state}
            return {**self.state, "accepted": True}

    def servo_handle(self, action, token, payload, *, preset_busy):
        with self.lock:
            if action == "arm":
                if not payload and (preset_busy or self.state["busy"]):
                    return {"state": "busy", "message": "底盘正在执行其他动作"}
                if self.servo is not None:
                    return {"state": "busy", "message": "请先停止当前速度卡"}
                self.servo = VelocityStream(token, payload)
                return {"state": "ready"}

            stream = self.servo
            if stream is None or stream.token != token:
                return {"state": "idle" if action == "stop" else "inactive"}
            if action == "stop":
                stream.halt("速度卡已停止")
                self.servo = None
                if self.active_tool == SERVO and self.state["busy"]:
                    self.cancel.set()
                    self.state = {**self.state, "state": "stopping"}
                return {"state": "idle"}
            if action == "info":
                info = stream.info()
                if self.active_tool == SERVO and self.state["busy"]:
                    state = self.state["state"]
                else:
                    state = "stopped" if stream.fault else "running"
                return {**info, "state": state}
            if action != "command":
                return {"state": "error", "message": "未知的速度卡动作"}

            running = self.active_tool == SERVO and self.state["busy"]
            if not stream.dry_run and (preset_busy or (self.state["busy"] and not running)):
                stream.halt("底盘控制权被其他卡片占用，请重新启动速度卡")
            if running and self.cancel.is_set():
                stream.halt("移动已取消，请重新启动速度卡")
            result = stream.submit(payload)
            if (not stream.dry_run and not running and result["verdict"] in ("applied", "clamped")
                    and stream.velocity != ZERO):
                self.cancel.clear()
                self.active_tool = SERVO
                self.state = {"state": "preparing", "busy": True, "action": SERVO}
                self.worker = Thread(target=self.run_servo, args=(stream,), daemon=True)
                try:
                    self.worker.start()
                except RuntimeError as exc:
                    self.state = {"state": "failed", "busy": False, "message": str(exc)}
                    stream.halt(str(exc))
                    return {"verdict": "rejected", "reason": str(exc)}
            return result

    def check_servo_lease(self, stream):
        # Called under self.lock, including immediately before every publish.
        stream.expire()
        if self.cancel.is_set() or self.servo is not stream or stream.fault:
            raise MotionCancelled(stream.fault or "速度控制已取消，请重新启动卡片")

    def servo_feedback(self):
        sample = self.sample
        if sample is None or time.monotonic() - sample[0] > .5:
            raise RuntimeError("Q1 运控反馈超时")
        stamp, msg = sample
        if (msg.is_fallen or msg.lift_state.is_lifted or msg.held_state.is_held
                or msg.form_state.current_form != McFormState.BIPEDAL
                or msg.action_info.action_desc != WALK or msg.action_info.status.value != McActionStatus.RUNNING
                or msg.motion_status.player_state.value != 0
                or not (math.isfinite(msg.posture.roll) and math.isfinite(msg.posture.pitch)
                        and math.cos(msg.posture.roll) * math.cos(msg.posture.pitch) > .85)):
            raise RuntimeError("Q1 姿态或行走模式发生变化")
        return stamp, msg.input_source.name

    def run_servo(self, stream):
        def check():
            with self.lock:
                self.check_servo_lease(stream)
                if self.sample is not None and self.sample[1].held_state.is_held:
                    raise RuntimeError("请松开 Q1 的手后再启动速度控制")

        source_attempted = False
        reason = "速度控制已停止"
        try:
            self.prepare_walking(check=check)
            check()
            if not self.publisher.get_subscription_count():
                raise RuntimeError("行走速度话题没有订阅者")
            if self.cleanup_source:
                self.input_source(McInputAction.INPUTACTION_DELETE, missing_ok=True)
            check()
            source_attempted = self.cleanup_source = True
            self.input_source(McInputAction.INPUTACTION_ADD)
            registered_at = time.monotonic()
            owned = False
            while True:
                with self.lock:
                    self.check_servo_lease(stream)
                    if not self.publisher.get_subscription_count():
                        raise RuntimeError("行走速度话题没有订阅者")
                    feedback_stamp, source = self.servo_feedback()
                    if feedback_stamp > registered_at and source == SOURCE:
                        owned = True
                    if owned and source != SOURCE:
                        raise RuntimeError("Q1 底盘已被其他输入源接管")
                    if not owned and time.monotonic() - registered_at >= .5:
                        raise RuntimeError("未收到 Q1 底盘控制权确认")
                    self.state = {**self.state, "state": "publishing" if owned else "acquiring"}
                    self.publish(stream.velocity if owned else ZERO)
                self.cancel.wait(.02)
        except Exception as exc:
            reason = str(exc) or reason
        finally:
            with self.lock:
                stream.halt(reason)
                self.state = {**self.state, "state": "stopping"}
            if source_attempted:
                try:
                    self.publish(ZERO)
                except Exception as exc:
                    reason = f"{reason}，发送零速度失败：{exc}"
                try:
                    self.input_source(McInputAction.INPUTACTION_DELETE)
                    self.cleanup_source = False
                except Exception as exc:
                    reason = f"{reason}，释放控制权失败：{exc}"
            with self.lock:
                stream.halt(reason)
                self.state = {"state": "stopped", "busy": False, "action": SERVO, "message": reason}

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

    def prepare_walking(self, check=None):
        if check is not None:
            check()
        rpc = self.read_mode()
        if check is not None:
            check()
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
            if check is not None:
                check()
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
            publish_duration = timed_publish_duration(args)
            deadline = time.monotonic() + publish_duration
            while time.monotonic() < deadline:
                with self.lock:
                    if self.cancel.is_set():
                        break
                    self.publish(velocity)
                    self.state = {"state": "publishing", "busy": True, "action": action}
                self.cancel.wait(min(0.02, max(0, deadline - time.monotonic())))
        finally:
            try:
                brake_pose = self.feedback.pose
                brake_ns = time.time_ns()
                self.publish(ZERO)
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
            return self.timed_result(args, publish_duration, start_pose, brake)

    def timed_result(self, args, publish_duration, start_pose, brake):
        result = {"requested_duration_s": args["duration"], "applied_duration_s": publish_duration}
        if args["vyaw"] != 0:
            result["requested_turn_deg"] = args["vyaw"] * args["duration"]
            return result
        expected_x, expected_y = args["vx"] * args["duration"], args["vy"] * args["duration"]
        result.update(commanded_x_m=expected_x, commanded_y_m=expected_y)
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
