"""The single process that talks to the Q1 over its vendor Fast DDS network.

Fast DDS profiles are process-wide, so everything on the Q1's domain 0 lives in
one child process: the BMS and IMU subscriptions, the motion-control state, the SDK
service clients and the tracking of a running motion. The driver process keeps
only Core's domain 42. `VendorLink` is the driver-side handle; it restarts the
child when it dies and never replays a request.
"""
import multiprocessing
import threading
import time
from collections import deque
from uuid import uuid4

BMS_TOPIC = "/aima/hal/bms/state"
RESTART_DELAY_S = 5
DISCOVERY_S = 20


def battery_state(msg):
    return {
        "percentage": msg.remaining_capacity_percentage,
        "voltage_v": msg.voltage / 1000,
        "current_a": msg.current / 1000,
        "power_w": msg.power / 1000,
        "temperature_c": round(msg.temperature, 2),
        "remaining_capacity_mah": msg.remaining_capacity,
        "cycle_count": msg.cycle_count,
        "cycle_total_capacity_mah": msg.cycle_total_capacity,
        "status_bits": msg.status,
    }


class LinkSession:
    """Child-side command handling, separate from ROS so it can be tested with a fake transport."""

    def __init__(self, transport, send, motion=None, light=None, servo=None):
        from preset_postures import PresetController, MotionTracker
        self._controller, self._tracker_type = PresetController, MotionTracker
        self.transport, self.send = transport, send
        self.motion = motion
        self.servo = servo
        self.light = light
        self.tracker = self.tracker_id = self.outcome = None
        transport.on_common = self.observe

    def observe(self, common):
        if self.tracker is not None and self.outcome is None:
            self.outcome = self.tracker.update(common, time.monotonic())

    def handle(self, kind, rid, payload, deadline):
        if kind == "servo":
            token, action, data = payload
            if self.servo is None:
                result = {"ok": False, "message": "未授权实机伺服"}
            elif self.tracker is not None or self.motion.state.get("busy") is not False:
                if action == "open":
                    self.servo.record_refused_open(token)
                result = {"ok": False, "message": "移动、腰部或姿态动作正在执行"}
            else:
                result = self.servo.handle(token, action, data, deadline)
            self.send(("reply", rid, result))
            return
        reserved = self.servo is not None and self.servo.busy
        if kind == "reserve_teaching":
            # Covers locomotion workers and a preset whose reply missed its
            # caller's deadline (and therefore never entered _tracked).
            idle = (not reserved and self.tracker is None and self.motion is not None
                    and self.motion.state.get("busy") is False)
            self.send(("reply", rid, {"body_idle": idle}))
            return
        if kind == "light":
            if self.light is None:
                self.send(("reply", rid, {"state": "unavailable", "accepted": False,
                                          "command_sent": False, "execution_confirmed": False,
                                          "message": "灯带服务未启用"}))
            else:
                self.light.handle(rid, payload, deadline)
            return
        if kind == "locomotion":
            action, args = payload
            completion = args.pop("_completion", None)
            try:
                if reserved and action == "stop_move":
                    self.servo.stop("移动卡请求停车")
                    result = self.servo.status()
                elif reserved and action not in ("info", "status", "start", "stop"):
                    result = {"error": "伺服占用底盘或停车未确认", "accepted": False}
                elif time.monotonic() >= deadline:
                    result = {"error": "移动卡请求已超时"}
                elif completion is not None and self.tracker is not None:
                    result = {"error": "姿态动作仍在执行，请等机器人站稳"}
                else:
                    result = self.motion.handle(action, args, completion)
                    if result.get("accepted"):
                        # The motion worker owns the writer until completion.
                        completion = None
                self.send(("reply", rid, result))
            finally:
                if completion is not None:
                    completion.close()
            return
        if reserved:
            self.send(("reply", rid, {"state": "busy", "accepted": False, "execution_confirmed": False,
                                     "message": "伺服占用底盘或停车未确认"}))
            return
        if self.motion is not None and self.motion.state["busy"]:
            # A preset RPC must not occupy the link while stop_move is needed.
            held = self.motion.state.get("held")
            self.send(("reply", rid, {"state": "busy", "accepted": False,
                                     "execution_confirmed": False,
                                     "message": "腰部保持中，请先用 waist 的 center 回正" if held
                                     else "移动指令仍在执行，请先停止移动"}))
            return
        t = self.transport
        t.deadline = deadline
        controller = self._controller(t, lambda data: self.send(("progress", rid, data)))
        try:
            if kind == "status":
                result = controller.execute("info")
            elif kind == "stop_motion":
                # Mark first: the RPC spins the node, and the IDLE that the stop
                # causes can reach the tracker before the reply does.
                tracker = self.tracker
                if tracker is not None:
                    tracker.interrupted = True
                result = controller.execute("stop_motion")
                if tracker is not None and result.get("state") != "accepted" and self.outcome is None:
                    tracker.interrupted = False
            else:
                action, action_id = payload
                if self.tracker is not None:
                    result = {"state": "busy", "accepted": False, "execution_confirmed": False,
                              "message": "上一个动作还在执行，本次未发送"}
                else:
                    result = controller.execute(action)
                    if result.get("state") == "accepted":
                        original = (result.get("previous_action") or {}).get("value")
                        self.tracker = self._tracker_type(action, result, original, time.monotonic())
                        self.tracker_id, self.outcome = action_id, None
                        result = {**result, "tracking": action_id}
        finally:
            t.deadline = float("inf")
        self.send(("reply", rid, result))

    def close(self):
        pass

    @property
    def streaming(self):
        return False

    def tick(self, *, allow_publish=True):
        if self.servo is not None:
            self.servo.tick(allow_publish=allow_publish)
        if self.light is not None:
            self.light.tick()
        if self.tracker is None:
            return
        if self.outcome is None:
            self.outcome = self.tracker.update(None, time.monotonic())
        if self.outcome is not None:
            status, result = self.outcome
            self.send(("done", self.tracker_id, status, result))
            self.tracker = self.tracker_id = self.outcome = None


def run_link(domain, conn, cancelled, *, loco_state_output=None, imu_output=None, locomotion=False,
             servo_live=False, session_factory=LinkSession):
    from common import logsafe
    logsafe.install(check_fd=False)
    motion = speech = servo = session = None
    from sdk_network import vendor_node
    try:
        try:
            context = vendor_node("primebot_q1_link", domain)
            node = context.__enter__()
        except RuntimeError as exc:
            # No direct wired link (cable out, Q1 off, host not provisioned).
            conn.send(("unreachable", str(exc)))
            return
        try:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            from aimdk_msgs.msg import Bms
            from led_robot import LedTransport
            from preset_robot import RobotTransport
            from tts import TtsSession

            def observe_battery(msg):
                if servo is not None:
                    servo.observe_battery(msg)
                conn.send(("battery", (time.monotonic(), battery_state(msg))))

            node.create_subscription(Bms, BMS_TOPIC, observe_battery, qos_profile_sensor_data)
            if locomotion:
                from motion import MotionController
                from nav_msgs.msg import Odometry

                motion = MotionController()
                if servo_live is True:
                    from servo_motion import ServoMotion
                    servo = ServoMotion(motion, cancelled=cancelled)
                node.create_subscription(Odometry, "/torso_imu_orientation", motion.feedback.observe_imu,
                                         qos_profile_sensor_data)
            if loco_state_output is not None:
                from aimdk_msgs.msg import McCommonState
                from loco_state import LocoStateReader

                state = LocoStateReader(node, loco_state_output, motion.feedback.observe if motion else None,
                                        servo.observe_odom if servo else None)

                def observe_motion(msg):
                    state.observe_motion(msg)
                    if motion is not None:
                        motion.observe(msg)

                node.create_subscription(McCommonState, "/aima/mc/common/state",
                                         observe_motion, qos_profile_sensor_data)
            transport = RobotTransport(node, cancelled, float("inf"))
            session = session_factory(transport, conn.send, motion, LedTransport(node, conn.send), servo=servo)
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
                streaming = session.streaming
                if streaming and conn.poll():
                    receive()
                    if closing:
                        break
                if inbox:
                    session.handle(*inbox.popleft())
                timeout = .005 if streaming else (.02 if locomotion else .05)
                if servo is not None:
                    timeout = 0. if inbox else servo.poll_timeout(timeout)
                rclpy.spin_once(node, timeout_sec=timeout)
                # Drain queued interrupts and targets before repeating a command.
                session.tick(allow_publish=not inbox and not closing and rclpy.ok())
        finally:
            if servo is not None:
                servo.stop("厂家连接关闭")
            if speech is not None:
                speech.close()
            if session is not None:
                session.close()
            if motion is not None:
                # The MC state reaches the motion worker through this node: keep it spinning
                # while a waist turn eases back, or the turn stops on a stale state.
                motion.close(spin=lambda: rclpy.ok() and (rclpy.spin_once(node, timeout_sec=.02) or True))
            context.__exit__(None, None, None)
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        # rclpy turns SIGTERM/SIGINT into ExternalShutdownException: a normal stop.
        if type(exc).__name__ != "ExternalShutdownException":
            raise
    finally:
        conn.close()


class VendorLink:
    """Driver-side handle: events routed by a reader thread.

    One motion RPC at a time. Light and speech use separate pending replies.
    """

    def __init__(self, domain, target=run_link):
        self.domain, self.target = domain, target
        self.mp = multiprocessing.get_context("spawn")
        self._cancel = self.mp.Event()
        # Never wait for the pipe lock to interrupt a body request.
        self._cancel_lock = threading.Lock()
        self._cancel_epoch = 0
        self._servo_cancel_owner = None
        self._lock = threading.Lock()
        self._call = threading.Lock()
        self._closing = threading.Event()
        self._thread = None
        self._process = self._conn = None
        self._ready = False
        self._pending = {}
        self._tracked = set()
        self._teaching_id = None  # Owned here, survives vendor-link child restarts.
        # The child can lose the only remaining proof of a physical stop.
        # Keep the reservation in the parent until the same session releases it.
        self._servo_session = self._servo_fault = None
        self._servo_open_id = None
        self._servo_conn = None
        self._servo_closing = False
        self._servo_output_possible = False
        self._battery = None
        self._unreachable = None
        self.on_done = lambda action_id, status, result: None

    # -- lifecycle -------------------------------------------------------------

    def start(self):
        with self._lock:
            if self._closing.is_set() or (self._thread and self._thread.is_alive()):
                return
            self._thread = threading.Thread(target=self._run, name="q1_vendor_link", daemon=True)
            self._thread.start()

    def close(self):
        with self._lock:
            if self._closing.is_set():
                return
            self._closing.set()
            self.cancel()
            conn, process, thread = self._conn, self._process, self._thread
            if conn is not None:
                try:
                    conn.send(None)
                except (BrokenPipeError, OSError):
                    pass
        if process is not None:
            process.join(timeout=7)
            if process.is_alive():
                process.terminate()
                process.join(timeout=2)
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=3)

    def state(self):
        # Diagnostic snapshot only. Lifecycle and info calls must not wait for
        # process.start() under the link lock. request() checks readiness under lock.
        return "ready" if self._ready else "initializing" if self._process else "idle"

    def busy(self):
        return self._call.locked()

    def battery(self):
        return self._battery

    def cancel(self, *, servo_token=None):
        """Stop a request in progress from sending any further SDK command."""
        with self._cancel_lock:
            if servo_token is None:
                # A body interrupt takes precedence over the servo stop and
                # must survive its eventual close/standstill reply.
                self._servo_cancel_owner = None
            elif servo_token != self._servo_session:
                return
            elif not self._cancel.is_set():
                self._servo_cancel_owner = (servo_token, self._servo_open_id)
            self._cancel_epoch += 1
            self._cancel.set()

    # -- requests --------------------------------------------------------------

    def reserve_teaching(self, action_id):
        """Claim the idle body for recording or playback in the separate worker."""
        if not action_id or not self._lock.acquire(blocking=False):
            return False
        try:
            if (not self._ready or self._closing.is_set() or self._teaching_id is not None
                    or self._servo_session is not None or self._call.locked() or self._tracked):
                return False
            # Reserve before probing the child so a manual movement cannot
            # queue behind the probe. Roll back on any failed or lost probe.
            self._teaching_id = action_id
            conn = self._conn
        finally:
            self._lock.release()
        reserved = False
        try:
            reply = self.request("reserve_teaching", action_id, 1.0)
            with self._lock:
                reserved = (reply.get("body_idle") is True and self._conn is conn and self._ready
                            and not self._closing.is_set() and self._teaching_id == action_id)
            return reserved
        finally:
            if not reserved:
                self.release_teaching(action_id)

    def release_teaching(self, action_id):
        with self._lock:
            if self._teaching_id == action_id:
                self._teaching_id = None

    def request(self, kind, payload, timeout, cancelled=None):
        deadline = time.monotonic() + timeout
        opening = kind == "servo" and payload[1] == "open"
        if opening:
            with self._cancel_lock:
                open_epoch = self._cancel_epoch
        light = kind == "light"
        speech = kind == "tts"
        exclusive = not (light or speech)
        reserving = kind == "reserve_teaching"
        # stop_motion can issue DEFAULT_POS or a mode switch. No preset can
        # be active under a teaching reservation, so never reset the arms here.
        changes_pose = kind in ("motion", "stop_motion") or (kind == "servo" and payload[1] in ("open", "frame")) or (
            kind == "locomotion" and payload[0] not in ("info", "status", "start", "stop", "stop_move"))
        if exclusive:
            none_sent = {"mode_request_sent": False, "motion_request_sent": False, "execution_confirmed": False}
            if changes_pose:
                teaching_busy = {"state": "busy", "accepted": False, **none_sent,
                                 "message": "Recording or playback is using body control. "
                                            "No motion command was sent."}
                if not opening:
                    with self._lock:
                        if self._teaching_id is not None:
                            return teaching_busy
            # An open never queues behind another body request or link startup.
            # Teaching is checked below under both locks before reserving.
            if not self._call.acquire(timeout=0 if reserving or opening else timeout):
                return {"state": "busy", **none_sent, "message": "另一个请求仍在处理，本次未发送"}
        else:
            none_sent = {"accepted": False, "command_sent": False, "execution_confirmed": False}
        rid = None
        try:
            if not self._lock.acquire(blocking=not (light or reserving or opening)):
                return {"state": "busy", **none_sent, "message": "厂家连接正忙，本次未发送"}
            try:
                # A reservation may have started while we waited for _call.
                if changes_pose and self._teaching_id is not None:
                    return teaching_busy
                if self._servo_session is not None and (reserving or changes_pose and kind != "servo"):
                    return {"state": "busy", "accepted": False, **none_sent,
                            "message": self._servo_fault or "伺服占用底盘或停车未确认"}
                if cancelled is not None and cancelled.is_set():
                    return {"state": "cancelled", **none_sent, "message": "卡片已停止，本次未发送"}
                if not self._ready or self._closing.is_set():
                    return {"state": "initializing", **none_sent,
                            "message": "正在连接 Q1（网线、机身或厂家服务未就绪）；本次未发送或排队指令"}
                if light and self._call.locked():
                    # Checked while holding the link lock, which a motion request
                    # also takes before sending: the child reads one message at a
                    # time, so a light command posted behind a motion RPC would sit
                    # unread until it timed out as an unknown outcome. Refusing it
                    # here keeps the result honest. The reverse never happens — a
                    # light awaiting its reply holds neither lock.
                    return {"state": "busy", **none_sent,
                            "message": "厂家链路正在处理运控请求，本次未发送灯效"}
                if speech and payload[0] not in ("interrupt", "interrupt_all") and len(self._pending) >= 16:
                    return {"state": "busy", **none_sent, "message": "请求过多，本次未发送"}
                conn = self._conn
                slot = {"done": threading.Event(), "result": None, "progress": dict(none_sent)}
                if kind == "servo":
                    token, action, _ = payload
                    # A timeout can be resolved only by the same child after
                    # an explicit close. A replacement process has no proof.
                    recovery = action == "close" or (action == "info" and self._servo_closing)
                    if self._servo_fault and (not recovery or conn is not self._servo_conn):
                        return {"ok": False, "state": "error", "stop_fault": self._servo_fault,
                                "message": self._servo_fault}
                    if action == "open" and token and self._servo_session is None:
                        slot["open_epoch"] = open_epoch
                        self._servo_session = token
                        self._servo_conn, self._servo_closing = conn, False
                        self._servo_output_possible = False
                    elif action == "open" or not token or token != self._servo_session:
                        return {"ok": False, "state": "error", "message": "伺服会话不匹配或尚未释放"}
                    if action == "close":
                        self.cancel(servo_token=token)
                        self._servo_closing = True
                    elif self._servo_closing and action != "info":
                        return {"ok": False, "state": "error", "message": "伺服正在停车"}
                    elif action == "frame" and self._cancel.is_set():
                        return {"ok": False, "state": "cancelled", "message": "伺服已中断，本次未发送"}
                    slot["servo"] = token, action, deadline
                if light and payload is not None:
                    # On IPC failure we cannot tell whether call_async reached the controller.
                    slot["progress"].update(accepted=None, command_sent=None)
                rid = uuid4().hex
                if kind == "servo":
                    # Bind child evidence to this exact open, even if a caller
                    # reuses its token and the next open never reaches the pipe.
                    if action == "open":
                        self._servo_open_id = rid
                    payload = ((token, self._servo_open_id), action, payload[2])
                self._pending[rid] = slot
                if exclusive and not reserving and kind != "servo" and self._servo_session is None:
                    self._cancel.clear()
                try:
                    # Leave the child time to answer its own timeout through the pipe.
                    conn.send((kind, rid, payload, deadline - 0.1 * timeout))
                except (BrokenPipeError, OSError) as exc:
                    if kind == "servo":
                        self.cancel(servo_token=token)
                        self._servo_output_possible |= action == "frame"
                        self._servo_fault = "厂家通信中断，未确认停车"
                    return {"state": "unknown" if kind != "status" else "unavailable", **slot["progress"],
                            "message": f"厂家连接已断开：{exc}"}
            finally:
                self._lock.release()
            if speech:
                while time.monotonic() < deadline:
                    if slot["done"].wait(min(.05, max(0, deadline - time.monotonic()))):
                        return slot["result"]
                    if cancelled is not None and cancelled.is_set():
                        break
                with self._lock:
                    if self._conn is conn:
                        try:
                            conn.send(("cancel_tts", rid))
                        except (BrokenPipeError, OSError):
                            pass
            elif slot["done"].wait(max(0, deadline - time.monotonic())):
                return slot["result"]
            if kind == "status":
                return {"state": "unavailable", **none_sent, "message": "状态查询超时，机身状态暂不可用"}
            if kind == "servo":
                with self._lock:
                    # _route may have accepted the reply before its deadline
                    # and finished updating the reservation as wait expired.
                    # Return that exact decision or retire the slot atomically.
                    if slot["done"].is_set():
                        return slot["result"]
                    self._pending.pop(rid, None)
                    if self._servo_session == token:
                        self.cancel(servo_token=token)
                        self._servo_output_possible |= action == "frame"
                        self._servo_fault = "厂家伺服请求超时，未确认停车"
            return {"state": "unknown", **slot["progress"], "execution_confirmed": False,
                    "message": "请求超时，结果未知；不自动重试"}
        finally:
            if rid is not None:
                with self._lock:
                    self._pending.pop(rid, None)
            if exclusive:
                self._call.release()

    # -- reader thread ---------------------------------------------------------

    def _run(self):
        while not self._closing.is_set():
            with self._lock:
                if self._closing.is_set():
                    return
                conn, child = self.mp.Pipe()
                process = self.mp.Process(target=self.target, args=(self.domain, child, self._cancel),
                                          daemon=True)
                process.start()
                child.close()
                self._conn, self._process = conn, process
            try:
                while True:
                    if conn.poll(.2):
                        self._route(conn.recv())
                    elif not process.is_alive():
                        break
            except (EOFError, OSError):
                pass
            self._lost(process, conn)
            self._closing.wait(RESTART_DELAY_S)

    def _route(self, event):
        kind = event[0]
        if kind == "battery":
            self._battery = event[1]
        elif kind == "unreachable":
            if event[1] != self._unreachable:
                print(f"[q1] waiting for the Q1 link: {event[1]}", flush=True)
            self._unreachable = event[1]
        elif kind == "initialized":
            self._unreachable = None
            with self._lock:
                self._ready = True
            print("[q1] vendor link ready", flush=True)
        elif kind in ("reply", "progress"):
            with self._lock:
                slot = self._pending.get(event[1])
                if slot is None:
                    return  # a reply to a request that already timed out
                if kind == "progress":
                    slot["progress"].update(event[2])
                else:
                    if "servo" in slot:
                        token, action, deadline = slot["servo"]
                        if time.monotonic() >= deadline:
                            return  # Leave no late evidence or tracking record, even before slot cleanup.
                    if event[2].get("tracking"):
                        self._tracked.add(event[2]["tracking"])
                    slot["result"] = event[2]
                    if "servo" in slot:
                        result = event[2]
                        if token == self._servo_session and self._conn is self._servo_conn:
                            self._servo_fault = self._servo_fault or result.get("stop_fault")
                            self._servo_output_possible |= result.get("published") is not None
                            closing = (self._servo_closing and action in ("close", "info")
                                       and result.get("ok") is True and not result.get("stop_fault"))
                            unused = (action == "close" and not self._servo_output_possible
                                      and "published" in result and result["published"] is None
                                      and "standstill_confirmed" in result and result["standstill_confirmed"] is None)
                            if (closing and result.get("state") == "idle"
                                    and (result.get("standstill_confirmed") is True or unused)):
                                with self._cancel_lock:
                                    if self._servo_cancel_owner == (token, self._servo_open_id):
                                        self._cancel.clear()
                                        self._servo_cancel_owner = None
                                    self._servo_session = self._servo_fault = self._servo_conn = None
                                    self._servo_open_id = None
                                    self._servo_closing = False
                            elif closing and result.get("state") == "stopping":
                                pass  # Waiting for evidence. Do not unlock or obscure the in-progress reply.
                            elif self._servo_fault or closing:
                                self._servo_fault = self._servo_fault or "未收到本次会话停稳或未发令的完整证明"
                                slot["result"] = {**result, "ok": False, "state": "error",
                                                  "message": self._servo_fault, "stop_fault": self._servo_fault}
                            elif action == "open" and result.get("ok") is True:
                                # Clear only a pre-existing interrupt. An open interrupted during
                                # the probe still owns a child session that the caller must close.
                                with self._cancel_lock:
                                    if self._closing.is_set() or self._cancel_epoch != slot["open_epoch"]:
                                        slot["result"] = {**result, "ok": False, "state": "cancelled",
                                                          "close_required": True, "message": "伺服启动已被中断"}
                                    else:
                                        self._cancel.clear()
                            elif action == "open" and result.get("ok") is False:
                                self._servo_session = self._servo_conn = None  # No claim made.
                                self._servo_open_id = None
                    slot["done"].set()
        elif kind == "done":
            _, action_id, status, result = event
            with self._lock:
                self._tracked.discard(action_id)
            self.on_done(action_id, status, result)

    def _lost(self, process, conn):
        process.join(timeout=1)
        if process.is_alive():
            process.terminate()
            process.join(timeout=2)
        conn.close()
        with self._lock:
            self._ready = False
            if self._servo_session is not None:
                self._servo_fault = self._servo_fault or "厂家进程退出，未确认停车，底盘保持锁止"
            self._conn = self._process = None
            pending, self._pending = self._pending, {}
            tracked, self._tracked = self._tracked, set()
        if not self._closing.is_set() and self._unreachable is None:
            print(f"[q1] vendor link exited ({process.exitcode}); restarting in {RESTART_DELAY_S}s",
                  flush=True)
        for slot in pending.values():
            slot["result"] = {"state": "unknown", **slot["progress"], "execution_confirmed": False,
                              "message": "厂家连接进程退出，结果未知；不自动重试"}
            slot["done"].set()
        for action_id in tracked:
            self.on_done(action_id, "error", {"state": "failed", "execution_confirmed": False,
                                              "message": "厂家连接进程退出，无法确认动作是否结束"})
