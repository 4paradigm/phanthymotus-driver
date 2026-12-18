"""Q1 teleop composition for the shared vendor connection."""
from collections import deque
from contextlib import nullcontext
import math
import threading
import time
from uuid import uuid4

from vendor_link import BMS_TOPIC, DISCOVERY_S, LinkSession, VendorLink, battery_state


def teleop_motion_controller(motion):
    """Extend the existing controller for the teleop child only."""
    WALK = motion.WALK

    class TeleopMotionController(motion.MotionController):
        def teleop_standing_mode(self, *, transitioning=False, target=WALK, following=False):
            sample = self.sample
            if sample is None or time.monotonic() - sample[0] > .5:
                raise ValueError("未收到新鲜的 Q1 运控状态，请检查连接并确认机器人已站稳")
            msg = sample[1]
            info = msg.action_info
            mode = info.action_desc
            if mode == "STORE_DEFAULT":
                raise ValueError("机器人已折叠，请先将 Q1 展开并站稳，再执行 move")
            if mode != WALK and mode not in motion.STANDING_MODES:
                raise ValueError(f"当前模式 {mode or '未知'} 无法移动，请先让 Q1 稳定站立")
            if msg.lift_state.is_lifted or msg.is_fallen or msg.form_state.current_form != motion.McFormState.BIPEDAL:
                raise ValueError("请将 Q1 双脚着地并站稳，待提起或跌倒状态解除后再移动")
            roll, pitch = msg.posture.roll, msg.posture.pitch
            if not (math.isfinite(roll) and math.isfinite(pitch) and math.cos(roll) * math.cos(pitch) > .85):
                raise ValueError("机身尚未直立，请先站稳再移动")
            if (msg.is_moving and not following) or msg.motion_status.player_state.value != 0:
                raise ValueError("机器人正在移动或执行姿态动作，请等动作结束并站稳后再试")
            if not transitioning and (info.status.value != motion.McActionStatus.RUNNING or
                                      (mode != target and not info.switch_ready)):
                raise ValueError("运控尚未就绪，请等机器人站稳且模式可切换后再试")
            return info

        def teleop_confirmed_mode(self, target):
            rpc = self.read_mode()
            native = self.teleop_standing_mode(target=target)
            if (rpc.action_desc, rpc.status.value) != (native.action_desc, native.status.value):
                raise RuntimeError("运控模式正在变化，请等 Q1 站稳后重试")
            return native

        def teleop_request_mode(self, source, mode, code):
            req = motion.SetMcAction.Request()
            req.source = source
            req.command.action_desc = mode
            req.command.action.value = code
            response = self.call(self.set_mode, req).response
            if response.header.code or response.state.value != motion.CommonState.SUCCESS:
                raise RuntimeError(f"切换 {mode} 被拒绝（code={response.header.code}, "
                                   f"state={response.state.value}, reason={response.state.reason}）")

        def teleop_input_source(self, action, missing_ok=False, *, source, timeout_ms=1000):
            req = motion.SetMcInputSource.Request()
            req.action.value = action
            req.input_source.name = source
            if action == motion.McInputAction.INPUTACTION_ADD:
                req.input_source.priority = 60
                req.input_source.timeout = timeout_ms
            response = self.call(self.source, req).response
            if not missing_ok and (response.header.code or response.state.value not in (motion.CommonState.UNKNOWN, motion.CommonState.SUCCESS)):
                raise RuntimeError(f"SetMcInputSource({action}) 返回 code={response.header.code}, state={response.state.value}")

    return TeleopMotionController


class TeleopLinkSession(LinkSession):
    def __init__(self, transport, send, motion=None, light=None, teleop=None):
        super().__init__(transport, send, motion, light)
        self.teleop = teleop

    def handle(self, kind, rid, payload, deadline):
        if kind == "teleop":
            action, args = payload
            if self.teleop is None:
                self.send(("reply", rid, {"ok": False, "error": "上肢遥操后端未启用"}))
                return
            if action == "availability":
                if self.teleop.cleanup_pending:
                    cleanup = self.teleop.release()
                    if not cleanup.get("ok"):
                        self.send(("reply", rid, {"available": False, "reason": cleanup["error"]}))
                        return
                if self.tracker is not None:
                    result = {"available": False, "reason": "出厂姿态动作正在执行"}
                elif self.motion is not None and self.motion.state.get("busy"):
                    result = {"available": False, "reason": "loco 显式移动指令正在执行"}
                else:
                    result = {"available": True}
            elif action == "acquire":
                if time.monotonic() >= deadline:
                    result = {"ok": False, "error": "遥操接管请求已超时"}
                elif self.tracker is not None:
                    result = {"ok": False, "error": "出厂姿态动作正在执行"}
                elif self.motion is not None and self.motion.state.get("busy"):
                    result = {"ok": False, "error": "loco 显式移动指令正在执行"}
                else:
                    result = self.teleop.acquire(timeout_ms=args.get("timeout_ms", 500), deadline=deadline)
            elif action == "release":
                result = self.teleop.release(restore_walk=args.get("restore_walk", True))
            elif action == "command":
                if time.monotonic() >= deadline:
                    result = {"ok": False, "error": "遥操关节指令请求已超时"}
                elif self.tracker is not None:
                    self.teleop.release(restore_walk=False)
                    result = {"ok": False, "error": "姿态动作正在执行，遥操已释放"}
                elif self.motion is not None and self.motion.state.get("busy"):
                    self.teleop.release(restore_walk=False)
                    result = {"ok": False, "error": "移动指令正在执行，遥操已释放"}
                else:
                    result = self.teleop.command(args)
            else:
                result = {"ok": False, "error": f"未知 teleop 操作：{action}"}
            self.send(("reply", rid, result))
            return
        if self.teleop is None or not self.teleop.active:
            return super().handle(kind, rid, payload, deadline)
        if kind == "reserve_teaching":
            self.send(("reply", rid, {"body_idle": False}))
            return
        if kind == "locomotion":
            _, args = payload
            completion = args.pop("_completion", None)
            if completion is None:
                return super().handle(kind, rid, payload, deadline)
            try:
                self.send(("reply", rid, {"error": "双臂遥操正在占用上肢，请先释放遥操控制权"}))
            finally:
                completion.close()
            return
        if kind in ("light", "status"):
            return super().handle(kind, rid, payload, deadline)
        if self.teleop is not None and self.teleop.active and kind == "stop_motion":
            release = self.teleop.release(restore_walk=True)
            self.send(("reply", rid, {
                "state": "accepted" if release.get("ok") else "error",
                "accepted": bool(release.get("ok")),
                "execution_confirmed": False,
                "message": release.get("error") or "已释放双臂遥操控制权",
            }))
            return
        self.send(("reply", rid, {"state": "busy", "accepted": False,
                                  "execution_confirmed": False,
                                  "message": "双臂遥操正在运行，请先释放遥操控制权"}))


def run_teleop_link(domain, conn, cancelled, *, loco_state_output=None, imu_output=None, locomotion=False):
    from common import logsafe
    logsafe.install(check_fd=False)
    motion = speech = None
    from sdk_network import vendor_node
    try:
        try:
            context = vendor_node("primebot_q1_link", domain)
            node = context.__enter__()
        except RuntimeError as exc:
            # No direct wired link (cable out, Q1 off, host not provisioned).
            conn.send(("unreachable", str(exc)))
            return
        teleop = None
        try:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            from aimdk_msgs.msg import Bms
            from led_robot import LedTransport
            from preset_robot import RobotTransport
            from tts import TtsSession

            node.create_subscription(
                Bms, BMS_TOPIC,
                lambda msg: conn.send(("battery", (time.monotonic(), battery_state(msg)))),
                qos_profile_sensor_data)
            if locomotion:
                import motion as q1_motion
                from nav_msgs.msg import Odometry

                motion = teleop_motion_controller(q1_motion)()
                node.create_subscription(Odometry, "/torso_imu_orientation", motion.feedback.observe_imu,
                                         qos_profile_sensor_data)
            if loco_state_output is not None:
                from aimdk_msgs.msg import McCommonState
                from loco_state import LocoStateReader

                state = LocoStateReader(node, loco_state_output, motion.feedback.observe if motion else None)

                def observe_motion(msg):
                    state.observe_motion(msg)
                    if motion is not None:
                        motion.observe(msg)

                node.create_subscription(McCommonState, "/aima/mc/common/state",
                                         observe_motion, qos_profile_sensor_data)
            transport = RobotTransport(node, cancelled, float("inf"))
            if motion is not None:
                from teleop_robot import UpperBodyTeleopBackend
                teleop = UpperBodyTeleopBackend(motion)
            session = TeleopLinkSession(transport, conn.send, motion, LedTransport(node, conn.send), teleop=teleop)
            speech = TtsSession(node, conn.send)
            inbox, closing = deque(), False

            def receive():
                nonlocal closing
                while not closing and conn.poll():
                    message = conn.recv()
                    if message is None:
                        closing = True
                        cancelled.set()
                    elif message[0] == "tts":
                        speech.handle(*message[1:])
                    elif message[0] == "cancel_tts":
                        speech.cancel(message[1])
                    else:
                        inbox.append(message)
                if not closing:
                    speech.tick()

            # Motion waits spin the same node, so TTS can receive an interrupt.
            node.create_timer(.02, receive)
            # Discovery and RPC endpoint matching happen before any request is
            # accepted, so a cold start never holds a motion for later.
            # Nothing but a close (None) can arrive before "initialized".
            # Keep publishing IMU even when no motion services are present.
            if imu_output is not None:
                from imu_source import PUBLISH_PERIOD_S, forward_imu

                node.create_timer(PUBLISH_PERIOD_S, lambda: forward_imu(transport.imu, imu_output))
            end = time.monotonic() + DISCOVERY_S
            while not all(transport.services().values()) and time.monotonic() < end and rclpy.ok():
                if closing:
                    return
                rclpy.spin_once(node, timeout_sec=.05)
            end = time.monotonic() + 1
            while time.monotonic() < end and rclpy.ok():
                if closing:
                    return
                rclpy.spin_once(node, timeout_sec=.05)
            conn.send(("initialized",))
            while rclpy.ok() and not closing:
                # Poll live commands independently of the 20 ms TTS/IPC timer.
                streaming = teleop is not None and teleop.active
                if streaming and conn.poll():
                    receive()
                    if closing:
                        break
                if inbox:
                    session.handle(*inbox.popleft())
                timeout = .02 if locomotion else .05
                rclpy.spin_once(node, timeout_sec=.005 if streaming else timeout)
                session.tick()
        finally:
            if speech is not None:
                speech.close()
            if teleop is not None and teleop.active:
                teleop.release(restore_walk=True)
            if motion is not None:
                motion.close()
            context.__exit__(None, None, None)
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        # rclpy turns SIGTERM/SIGINT into ExternalShutdownException: a normal stop.
        if type(exc).__name__ != "ExternalShutdownException":
            raise
    finally:
        conn.close()


class TeleopVendorLink(VendorLink):
    """Use the existing vendor channel and its body reservation for teleop RPCs."""

    def request(self, kind, payload, timeout, cancelled=None, *, send_guard=nullcontext):
        if kind != "teleop":
            return super().request(kind, payload, timeout, cancelled)
        deadline = time.monotonic() + timeout
        if not self._call.acquire(timeout=timeout):
            return {"ok": False, "error": "厂家连接正忙"}
        rid = None
        try:
            with self._lock:
                if payload[0] != "release" and self._teaching_id is not None:
                    return {"ok": False, "error": "示教正在占用运控"}
                if not self._ready or self._closing.is_set():
                    return {"ok": False, "error": "厂家连接未就绪"}
                rid = uuid4().hex
                slot = {"done": threading.Event(), "result": None, "progress": {}}
                self._pending[rid] = slot
                self._cancel.clear()
                try:
                    with send_guard() as refused:
                        if refused is not None:
                            return refused
                        self._conn.send((kind, rid, payload, deadline - 0.1 * timeout))
                except (BrokenPipeError, OSError):
                    return {"ok": False, "error": "厂家连接已断开"}
            if slot["done"].wait(max(0, deadline - time.monotonic())):
                return slot["result"]
            return {"ok": False, "error": "厂家请求超时，结果未知"}
        finally:
            if rid is not None:
                with self._lock:
                    self._pending.pop(rid, None)
            self._call.release()
