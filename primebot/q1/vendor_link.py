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

from servo_protocol import MAX_AGE_MS, MAX_OBSERVATION_AGE_MS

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

    def __init__(self, transport, send, motion=None, light=None):
        from preset_postures import PresetController, MotionTracker
        self._controller, self._tracker_type = PresetController, MotionTracker
        self.transport, self.send = transport, send
        self.motion = motion
        self.light = light
        self.tracker = self.tracker_id = self.outcome = None
        transport.on_common = self.observe

    def observe(self, common):
        if self.tracker is not None and self.outcome is None:
            self.outcome = self.tracker.update(common, time.monotonic())

    def handle(self, kind, rid, payload, deadline):
        if kind == "velocity":
            try:
                if time.monotonic() >= deadline:
                    result = {"accepted": False, "reason": "速度帧在厂家进程中已过期"}
                else:
                    if self.motion is None:
                        result = {"accepted": False, "reason": "Q1 motion controller is unavailable"}
                    else:
                        result = self.motion.set_servo_velocity(payload, deadline=deadline)
            except Exception as exc:  # malformed frames must not kill the vendor link
                result = {"accepted": False, "reason": str(exc)}
            self.send(("velocity_ack", rid, result))
            return
        if kind == "reserve_teaching":
            # Covers locomotion workers and a preset whose reply missed its
            # caller's deadline (and therefore never entered _tracked).
            idle = (self.tracker is None and self.motion is not None
                    and not self.motion.servo_active and self.motion.state.get("busy") is False)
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
                if time.monotonic() >= deadline:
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
        if self.motion is not None and self.motion.state["busy"]:
            # A preset RPC must not occupy the link while stop_move is needed.
            held = self.motion.state.get("held")
            self.send(("reply", rid, {"state": "busy", "accepted": False,
                                     "execution_confirmed": False,
                                     "message": "腰部保持中，请先用 waist 的 center 回正" if held
                                     else "移动指令仍在执行，请先停止移动"}))
            return
        servo_guard = False
        if self.motion is not None and kind in ("motion", "stop_motion"):
            # A running preset already owns the guard. Reject a second preset
            # before touching it, and let stop_motion keep ownership until
            # tick() observes the original tracker finish.
            if kind == "motion" and self.tracker is not None:
                self.send(("reply", rid, {"state": "busy", "accepted": False,
                                          "execution_confirmed": False,
                                          "message": "上一个动作还在执行，本次未发送"}))
                return
            if not (kind == "stop_motion" and self.tracker is not None):
                guard = self.motion.begin_external_motion()
                if not guard.get("accepted"):
                    self.send(("reply", rid, {"state": "busy", "accepted": False,
                                              "execution_confirmed": False,
                                              "message": guard.get("reason", "Q1 base is busy")}))
                    return
                servo_guard = True
        t = self.transport
        controller = None
        try:
            t.deadline = deadline
            controller = self._controller(t, lambda data: self.send(("progress", rid, data)))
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
                if servo_guard and tracker is None:
                    self.motion.end_external_motion()
                    servo_guard = False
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
                        servo_guard = False  # held until tick() reports completion
                        result = {**result, "tracking": action_id}
        finally:
            t.deadline = float("inf")
            if servo_guard:
                self.motion.end_external_motion()
        self.send(("reply", rid, result))

    def close(self):
        pass

    @property
    def streaming(self):
        return False

    def tick(self):
        if self.motion is not None:
            self.motion.servo_tick()
        if self.light is not None:
            self.light.tick()
        if self.tracker is None:
            return
        if self.outcome is None:
            self.outcome = self.tracker.update(None, time.monotonic())
        if self.outcome is not None:
            status, result = self.outcome
            if self.motion is not None:
                self.motion.end_external_motion()
            self.send(("done", self.tracker_id, status, result))
            self.tracker = self.tracker_id = self.outcome = None


def run_link(domain, conn, cancelled, *, loco_state_output=None, imu_output=None, locomotion=False,
             session_factory=LinkSession):
    from common import logsafe
    logsafe.install(check_fd=False)
    motion = speech = session = None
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

            node.create_subscription(
                Bms, BMS_TOPIC,
                lambda msg: conn.send(("battery", (time.monotonic(), battery_state(msg)))),
                qos_profile_sensor_data)
            if locomotion:
                from motion import MotionController
                from nav_msgs.msg import Odometry

                motion = MotionController()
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
            session = session_factory(transport, conn.send, motion, LedTransport(node, conn.send))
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
                rclpy.spin_once(node, timeout_sec=.005 if streaming else (.02 if locomotion else .05))
                session.tick()
        finally:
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
        self._lock = threading.Lock()
        self._call = threading.Lock()
        self._closing = threading.Event()
        self._thread = None
        self._process = self._conn = None
        self._ready = False
        self._pending = {}
        self._tracked = set()
        self._teaching_id = None  # Owned here, survives vendor-link child restarts.
        self._battery = None
        self._unreachable = None
        self._velocity_latest = None
        self._velocity_seq = 0
        self._velocity_inflight = None
        self._velocity_ack = None
        self._velocity_rejections = 0
        self._velocity_dropped = 0
        self._velocity_drop_reasons = {}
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
            self._cancel.set()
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

    def velocity_status(self):
        with self._lock:
            return {"last_ack": dict(self._velocity_ack) if self._velocity_ack else None,
                    "rejected_count": self._velocity_rejections,
                    "dropped_count": self._velocity_dropped,
                    "dropped_reasons": dict(self._velocity_drop_reasons)}

    def offer_velocity(self, command):
        """Keep the newest frame and report whether the link accepted it."""
        with self._lock:
            if self._closing.is_set():
                reason = "closing"
            elif not self._ready:
                reason = "not_ready"
            elif self._teaching_id is not None:
                reason = "teaching_reserved"
            else:
                self._velocity_seq += 1
                self._velocity_latest = (self._velocity_seq, dict(command))
                return True
            self._velocity_dropped += 1
            self._velocity_drop_reasons[reason] = self._velocity_drop_reasons.get(reason, 0) + 1
            return False

    def cancel(self):
        """Stop a request in progress from sending any further SDK command."""
        self._cancel.set()

    # -- requests --------------------------------------------------------------

    def reserve_teaching(self, action_id):
        """Claim the idle body for recording or playback in the separate worker."""
        if not action_id or not self._lock.acquire(blocking=False):
            return False
        try:
            if (not self._ready or self._closing.is_set() or self._teaching_id is not None
                    or self._call.locked() or self._tracked):
                return False
            # Reserve before probing the child so a manual movement cannot
            # queue behind the probe. Roll back on any failed or lost probe.
            self._teaching_id = action_id
            self._velocity_latest = None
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
        light = kind == "light"
        speech = kind == "tts"
        exclusive = not (light or speech)
        reserving = kind == "reserve_teaching"
        # stop_motion can issue DEFAULT_POS or a mode switch. No preset can
        # be active under a teaching reservation, so never reset the arms here.
        changes_pose = kind in ("motion", "stop_motion") or (
            kind == "locomotion" and payload[0] not in ("info", "status", "start", "stop", "stop_move"))
        if exclusive:
            none_sent = {"mode_request_sent": False, "motion_request_sent": False, "execution_confirmed": False}
            if changes_pose:
                teaching_busy = {"state": "busy", "accepted": False, **none_sent,
                                 "message": "Recording or playback is using body control. "
                                            "No motion command was sent."}
                with self._lock:
                    if self._teaching_id is not None:
                        return teaching_busy
            if not self._call.acquire(timeout=0 if reserving else timeout):
                return {"state": "busy", **none_sent, "message": "另一个请求仍在处理，本次未发送"}
        else:
            none_sent = {"accepted": False, "command_sent": False, "execution_confirmed": False}
        rid = None
        try:
            # Light changes and new teaching sessions never wait for startup.
            if not self._lock.acquire(blocking=not (light or reserving)):
                return {"state": "busy", **none_sent, "message": "厂家连接正忙，本次未发送"}
            try:
                # A reservation may have started while we waited for _call.
                if changes_pose and self._teaching_id is not None:
                    return teaching_busy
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
                if light and payload is not None:
                    # On IPC failure we cannot tell whether call_async reached the controller.
                    slot["progress"].update(accepted=None, command_sent=None)
                rid = uuid4().hex
                self._pending[rid] = slot
                if exclusive and not reserving:
                    self._cancel.clear()
                try:
                    # Leave the child time to answer its own timeout through the pipe.
                    conn.send((kind, rid, payload, deadline - 0.1 * timeout))
                except (BrokenPipeError, OSError) as exc:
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
                    if conn.poll(.02):
                        self._route(conn.recv())
                    elif not process.is_alive():
                        break
                    self._send_latest_velocity(conn)
            except (EOFError, OSError):
                pass
            self._lost(process, conn)
            self._closing.wait(RESTART_DELAY_S)

    def _send_latest_velocity(self, conn):
        with self._lock:
            if self._closing.is_set() or self._velocity_inflight is not None or self._velocity_latest is None:
                return
            seq, command = self._velocity_latest
            self._velocity_latest = None
            self._velocity_inflight = (seq, command["seq"])
            expires_ms = command["stamp_ms"] + min(command["ttl_ms"], MAX_AGE_MS)
            if any(command["values"]) and command["obs_stamp_ms"] is not None:
                expires_ms = min(expires_ms, command["obs_stamp_ms"] + MAX_OBSERVATION_AGE_MS)
            remaining_ms = min(MAX_AGE_MS, expires_ms - time.time() * 1000)
            deadline = time.monotonic() + max(0.0, remaining_ms / 1000)
        # Keep the shared lock out of the potentially blocking pipe write. The
        # inflight marker prevents a newer frame from overtaking this one.
        try:
            conn.send(("velocity", seq, command, deadline))
        except (BrokenPipeError, OSError):
            with self._lock:
                if self._velocity_inflight is not None and self._velocity_inflight[0] == seq:
                    self._velocity_inflight = None
                    if self._velocity_latest is None and not self._closing.is_set():
                        self._velocity_latest = (seq, command)
            raise

    def _route(self, event):
        kind = event[0]
        if kind == "velocity_ack":
            _, rid, result = event
            with self._lock:
                if self._velocity_inflight is None or self._velocity_inflight[0] != rid:
                    return  # Late acknowledgements cannot change the current status.
                _, frame_seq = self._velocity_inflight
                self._velocity_inflight = None
                previous = self._velocity_ack
                accepted = result["accepted"]
                reason = result.get("reason")
                self._velocity_ack = {"seq": frame_seq, "accepted": accepted, "reason": reason}
                if not accepted:
                    self._velocity_rejections += 1
                count = self._velocity_rejections
            if not accepted and (previous is None or previous["accepted"]
                                 or previous["reason"] != reason or count % 100 == 0):
                print(f"[loco_servo] vendor rejected velocity frame (total {count}): {reason}", flush=True)
            return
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
                    if event[2].get("tracking"):
                        self._tracked.add(event[2]["tracking"])
                    slot["result"] = event[2]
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
            self._conn = self._process = None
            self._velocity_inflight = None
            self._velocity_latest = None
            self._velocity_ack = None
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
