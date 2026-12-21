"""Q1 SDK walking mode and velocity commands, on the vendor DDS participant."""
import math
import os
import time
from threading import Event, Lock, Thread, current_thread

from relative_motion import RelativeMotion, brake_sample, displacement, settled_sample
from servo_protocol import MAX_AGE_MS, validate_frame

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
SERVO_LEASE_S = MAX_AGE_MS / 1000
SERVO_REFRESH_S = 0.05
SERVO_SOURCE_RPC_TIMEOUT_S = 0.1
SERVO_TRANSITION_RETRY_S = 1.0


class MotionCancelled(Exception):
    """The driver stopped dispatching an active mode transition."""


class MotionController:
    def __init__(self):
        self.node = rclpy.create_node("primebot_q1_loco", start_parameter_services=False)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        # Service futures are spun from both the loco worker and the servo
        # WALK-handoff worker. A SingleThreadedExecutor cannot be entered
        # concurrently, so serialize all RPC spins.
        self.rpc_lock = Lock()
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
        self.cleanup_source = True
        self.servo_active = False
        self.servo_velocity = ZERO
        self.servo_deadline = 0.0
        self.servo_last_publish = 0.0
        self.servo_last_seq = -1
        self.servo_rearm_required = False
        self.servo_enabled = os.environ.get("Q1_ENABLE_LIVE_SERVO", "1").strip() == "1"
        self.servo_external_motion = False
        # A continuous command may arrive while Q1 is safely standing in a
        # non-WALK biped mode. Mode switching is asynchronous so the vendor
        # link never blocks past the servo frame deadline.
        self.servo_transitioning = False
        self.servo_transition_thread = None
        self.servo_transition_cancel = Event()
        self.servo_transition_generation = 0
        self.servo_transition_error = None
        self.servo_transition_retry_after = 0.0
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
                if getattr(self, "servo_transitioning", False):
                    self._cancel_servo_transition_locked()
                if self.active_tool == tool_name and self.state["busy"]:
                    self.cancel.set()
                    self.state = {**self.state, "state": "stopping"}
                return {"state": "idle"}
            if action == "stop_move":
                if getattr(self, "servo_transitioning", False):
                    self._cancel_servo_transition_locked()
                if self.servo_active:
                    self.servo_rearm_required = True
                    # A dead SDK publisher must not make the interrupt RPC
                    # take down the vendor link.
                    self._safe_stop_servo_locked("stop zero failed")
                if self.state["busy"]:
                    self.cancel.set()
                    self.state = {**self.state, "state": "stopping"}
                return dict(self.state)
            if tool_name in self.disabled_tools:
                return {"error": "移动卡已停用", "state": "idle"}
            if self.state["busy"]:
                return {"error": "上一条指令仍在执行", **self.state}
            if self.servo_external_motion:
                return {"error": "Q1 姿态动作正在执行，底盘暂不可用于移动", "state": "busy"}
            if getattr(self, "servo_transitioning", False):
                return {"error": "伺服正在切换 WALK 模式，请稍后再试", "state": "busy"}
            if self.servo_active:
                self._safe_stop_servo_locked("loco handoff stop failed")
            try:
                self.standing_mode()
            except ValueError as exc:
                self.state = {"state": "failed", "busy": False, "message": str(exc)}
                return {"error": str(exc), **self.state}
            self.active_tool = tool_name
            self.cancel.clear()
            self.state = {"state": "preparing", "busy": True, "action": action}
            if action == "move":
                self.state.update(requested_duration_s=args["duration"], applied_duration_s=args["publish_duration"])
            # Set the handoff guard before starting the worker. Very short actions
            # can finish before Thread.start() returns; setting it afterwards
            # would re-arm a completed action and block the next servo frame.
            self.servo_rearm_required = True
            self.worker = Thread(target=self.run, args=(action, args, completion), daemon=True)
            try:
                self.worker.start()
            except RuntimeError as exc:
                self.worker = None
                self.servo_rearm_required = False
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
            # move() publishes a zero velocity and releases the vendor input
            # source in its finally block. Once that handoff completed normally,
            # the next fresh Navi frame may reacquire the base directly. Keep the
            # guard after an abnormal cleanup so a failed zero/cleanup path still
            # requires an explicit zero frame before live servo control resumes.
            if outcome["state"] in {"completed", "stopped"}:
                self.servo_rearm_required = False
            self.state = {**self.state, **outcome, "action": action}
            final = {**self.state, "tool": self.active_tool}
        with completion:
            try:
                completion.send(final)
            except (BrokenPipeError, OSError) as exc:
                print(f"[loco] terminal {action}: {exc}", flush=True)

    def call(self, client, request, *, timeout_sec=None):
        # Servo RPCs run on the link loop and must not wait for discovery.
        # The loco worker and asynchronous servo WALK handoff can both call
        # this method; rclpy SingleThreadedExecutor is not re-entrant.
        with self.rpc_lock:
            ready = (client.wait_for_service(timeout_sec=1) if timeout_sec is None
                     else client.service_is_ready())
            if not ready:
                raise RuntimeError(f"服务不可用：{client.srv_name}")
            header = request.header if isinstance(request, SetMcAction.Request) else request.request.header
            header.stamp = self.node.get_clock().now().to_msg()
            future = client.call_async(request)
            self.executor.spin_until_future_complete(
                future, timeout_sec=2 if timeout_sec is None else timeout_sec)
            if not future.done():
                client.remove_pending_request(future)
                raise RuntimeError(f"服务超时：{client.srv_name}")
            return future.result()

    def read_mode(self):
        response = self.call(self.mode, GetMcAction.Request())
        if response.header.code:
            raise RuntimeError(f"GetMcAction 返回 {response.header.code}")
        return response.info

    def prepare_walking(self, cancel_event=None):
        stop_event = cancel_event or self.cancel
        rpc = self.read_mode()
        native = self.standing_mode()
        if (rpc.action_desc, rpc.status.value) != (native.action_desc, native.status.value):
            raise RuntimeError("运控模式正在变化，请等 Q1 站稳后重试")
        if native.action_desc == WALK:
            return
        if stop_event.is_set():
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
        while not stop_event.is_set():
            live = self.standing_mode(transitioning=True)
            if live.action_desc not in (native.action_desc, WALK):
                raise RuntimeError(f"机器人已切换到 {live.action_desc}，本次移动已终止")
            if live.action_desc == WALK and live.status.value == McActionStatus.RUNNING:
                rpc = self.read_mode()
                if rpc.action_desc == WALK and rpc.status.value == McActionStatus.RUNNING:
                    return
            if time.monotonic() >= deadline:
                raise RuntimeError("等待走跑模式就绪超时，请确认机器人状态后重试")
            stop_event.wait(.1)
        raise MotionCancelled()

    def _start_servo_transition_locked(self):
        """Start one bounded WALK transition without blocking the DDS link."""
        if getattr(self, "servo_transitioning", False):
            return
        self.servo_transition_generation += 1
        generation = self.servo_transition_generation
        self.servo_transition_cancel = Event()
        self.servo_transition_error = None
        self.servo_transition_retry_after = 0.0
        self.servo_transitioning = True
        worker = Thread(target=self._run_servo_transition,
                        args=(generation, self.servo_transition_cancel), daemon=True)
        self.servo_transition_thread = worker
        try:
            worker.start()
        except RuntimeError:
            self.servo_transitioning = False
            self.servo_transition_thread = None
            raise

    def _cancel_servo_transition_locked(self):
        self.servo_transition_generation += 1
        self.servo_transition_cancel.set()
        self.servo_transitioning = False
        self.servo_transition_thread = None
        self.servo_transition_error = None
        self.servo_transition_retry_after = 0.0

    def _run_servo_transition(self, generation, cancel_event):
        error = None
        try:
            self.prepare_walking(cancel_event=cancel_event)
        except MotionCancelled:
            error = "WALK 模式切换已取消"
        except Exception as exc:
            error = str(exc)
        with self.lock:
            if generation != self.servo_transition_generation:
                return
            self.servo_transitioning = False
            self.servo_transition_thread = None
            self.servo_transition_error = error
            if error:
                self.servo_transition_retry_after = time.monotonic() + SERVO_TRANSITION_RETRY_S
                print(f"[loco-servo] WALK mode transition failed: {error}", flush=True)

    def input_source(self, action, missing_ok=False, timeout_ms=1000, *, call_timeout_sec=None):
        req = SetMcInputSource.Request()
        req.action.value = action
        req.input_source.name = SOURCE
        if action == McInputAction.INPUTACTION_ADD:
            req.input_source.priority = 60
            req.input_source.timeout = timeout_ms
        response = self.call(self.source, req, timeout_sec=call_timeout_sec).response
        if not missing_ok and (response.header.code or response.state.value not in (CommonState.UNKNOWN, CommonState.SUCCESS)):
            raise RuntimeError(f"SetMcInputSource({action}) 返回 code={response.header.code}, state={response.state.value}")

    def _servo_ready(self):
        sample = self.sample
        if sample is None or time.monotonic() - sample[0] > .5:
            raise ValueError("运控状态过期，拒绝连续速度控制")
        msg = sample[1]
        if msg.is_fallen or msg.lift_state.is_lifted or msg.form_state.current_form != McFormState.BIPEDAL:
            raise ValueError("Q1 跌倒、被提起或不在双足形态，拒绝连续速度控制")
        roll, pitch = msg.posture.roll, msg.posture.pitch
        if not (math.isfinite(roll) and math.isfinite(pitch) and math.cos(roll) * math.cos(pitch) > .85):
            raise ValueError("Q1 机身未直立，拒绝连续速度控制")
        info = msg.action_info
        if info.action_desc != WALK or info.status.value != McActionStatus.RUNNING:
            raise ValueError("Q1 未处于已就绪的 WALK 模式；请先通过 loco 卡切换并站稳")

    def set_servo_velocity(self, frame):
        """Apply the vendor motion gate to a structurally valid Driver frame."""
        if not self.servo_enabled:
            return {"accepted": False, "reason": "Q1_ENABLE_LIVE_SERVO=1 未启用，实机速度入口保持关闭"}
        reason = validate_frame(frame)
        if reason:
            return {"accepted": False, "reason": reason}
        vx, vy, wz = frame["values"]
        seq = frame["seq"]

        with self.lock:
            if seq <= self.servo_last_seq:
                return {"accepted": False, "reason": "速度帧序号回退或重复"}
            # Consume every fresh sequence, including frames
            # refused by an ownership/readiness guard, so a captured frame
            # cannot be replayed after the other motion releases the base.
            self.servo_last_seq = seq
            if self.state["busy"]:
                return {"accepted": False, "reason": "loco 动作正在执行，底盘由 loco 卡占用"}
            if self.servo_external_motion:
                return {"accepted": False, "reason": "Q1 姿态动作正在执行，伺服速度暂不可用"}
            if not any((vx, vy, wz)):
                if getattr(self, "servo_transitioning", False):
                    self._cancel_servo_transition_locked()
                if self.servo_active:
                    self._safe_stop_servo_locked("zero command cleanup failed")
                self.servo_rearm_required = False
                return {"accepted": True, "stopped": True}
            if self.servo_rearm_required:
                return {"accepted": False, "reason": "底盘刚由 loco 卡控制；请先停止/重启导航并发送零速度帧"}
            try:
                # Do not synchronously call prepare_walking here: the mode RPC
                # can take longer than the 300 ms servo lease. Start it once,
                # keep output stopped until WALK is confirmed, and let the
                # next fresh command acquire the vendor input source.
                try:
                    self._servo_ready()
                except ValueError as exc:
                    info = self.standing_mode()
                    if info.action_desc != WALK:
                        if not getattr(self, "servo_transitioning", False):
                            if time.monotonic() >= getattr(self, "servo_transition_retry_after", 0.0):
                                self._start_servo_transition_locked()
                            elif self.servo_transition_error:
                                return {"accepted": False, "reason": self.servo_transition_error}
                        return {"accepted": False,
                                "reason": "Q1 正在切换到已就绪的 WALK 模式，请保持发送新鲜速度帧"}
                    raise exc
                if getattr(self, "servo_transitioning", False):
                    return {"accepted": False,
                            "reason": "Q1 正在切换到已就绪的 WALK 模式，请保持发送新鲜速度帧"}
                if not self.servo_active:
                    self.input_source(McInputAction.INPUTACTION_ADD, timeout_ms=int(SERVO_LEASE_S * 1000),
                                      call_timeout_sec=SERVO_SOURCE_RPC_TIMEOUT_S)
                    self.servo_active = True
                    # The parent link's deadline and ControlSink admission cover
                    # command freshness; do not duplicate that policy here.
                self.servo_velocity = (vx, vy, wz)
                self.servo_deadline = time.monotonic() + SERVO_LEASE_S
                self._publish_servo_locked()
                return {"accepted": True}
            except Exception as exc:
                if self.servo_active:
                    self._safe_stop_servo_locked("servo exception cleanup failed")
                return {"accepted": False, "reason": str(exc)}

    def begin_external_motion(self):
        """Pause velocity ownership before preset/posture actions use the chassis."""
        with self.lock:
            if self.state["busy"]:
                return {"accepted": False, "reason": "Q1 locomotion action is already active"}
            if self.servo_external_motion:
                return {"accepted": False, "reason": "another Q1 posture action already owns the base"}
            try:
                if getattr(self, "servo_transitioning", False):
                    self._cancel_servo_transition_locked()
                if self.servo_active:
                    self.servo_rearm_required = True
                    self._stop_servo_locked()
                self.servo_external_motion = True
                return {"accepted": True}
            except Exception as exc:
                self.servo_external_motion = False
                return {"accepted": False, "reason": f"could not stop velocity stream: {exc}"}

    def end_external_motion(self):
        with self.lock:
            self.servo_external_motion = False

    def _publish_servo_locked(self):
        self.publish(self.servo_velocity)
        self.servo_last_publish = time.monotonic()

    def _stop_servo_locked(self):
        was_active = self.servo_active
        self.servo_velocity = ZERO
        try:
            self.publish(ZERO)
        finally:
            self.servo_active = False
            self.servo_deadline = 0.0
            if was_active:
                try:
                    self.input_source(McInputAction.INPUTACTION_DELETE, missing_ok=True,
                                      call_timeout_sec=SERVO_SOURCE_RPC_TIMEOUT_S)
                except Exception as exc:
                    print(f"[loco-servo] source cleanup failed: {exc}", flush=True)

    def _safe_stop_servo_locked(self, message):
        try:
            self._stop_servo_locked()
        except Exception as exc:
            print(f"[loco-servo] {message}: {exc}", flush=True)

    def servo_tick(self):
        with self.lock:
            if not self.servo_active:
                return
            if time.monotonic() >= self.servo_deadline:
                self._safe_stop_servo_locked("lease expiry stop failed")
                return
            try:
                self._servo_ready()
                if time.monotonic() - self.servo_last_publish >= SERVO_REFRESH_S:
                    self._publish_servo_locked()
            except Exception as exc:
                print(f"[loco-servo] standing guard stopped velocity: {exc}", flush=True)
                self._safe_stop_servo_locked("standing guard stop failed")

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
        with self.lock:
            if getattr(self, "servo_transitioning", False):
                self._cancel_servo_transition_locked()
            transition = self.servo_transition_thread
        if transition and transition is not current_thread():
            transition.join(timeout=3)
        if self.worker:
            self.worker.join()
        with self.lock:
            if self.servo_active:
                try:
                    self._stop_servo_locked()
                except Exception as exc:
                    print(f"[loco-servo] shutdown stop failed: {exc}", flush=True)
        self.executor.shutdown()
        self.node.destroy_node()
