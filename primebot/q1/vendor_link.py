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

    upper_publisher = None

    def __init__(self, transport, send, motion=None, light=None):
        from preset_postures import PresetController, MotionTracker
        self._controller, self._tracker_type = PresetController, MotionTracker
        self.transport, self.send = transport, send
        self.motion = motion
        self.replay = None
        self.light = light
        self.tracker = self.tracker_id = self.outcome = None
        transport.on_common = self.observe

    def observe(self, common):
        if self.tracker is not None and self.outcome is None:
            self.outcome = self.tracker.update(common, time.monotonic())

    def stop_replay(self, inbox):
        # A stop supersedes earlier replay requests still waiting for the main loop.
        for _ in range(len(inbox)):
            item = inbox.popleft()
            if item[0] == "replay":
                self.send(("reply", item[1], {"state": "cancelled", "accepted": False}))
            else:
                inbox.append(item)
        if self.replay is not None:
            return self.replay.handle("stop", {})
        return {"state": "idle"}

    def handle(self, kind, rid, payload, deadline):
        if kind == "replay":
            if self.replay is None or time.monotonic() >= deadline:
                result = {"error": "replay_unavailable"}
            elif payload[0] == "play" and (self.tracker is not None or (self.motion is not None and self.motion.state.get("busy"))):
                result = {"error": "motion_busy"}
            else:
                result = self.replay.handle(*payload)
            self.send(("reply", rid, result))
            return
        if kind == "replay_mode":
            if self.replay is not None and (self.replay.playing or self.replay.capture is not None):
                self.send(("reply", rid, {"state": "busy", "error": "upper_replay_busy",
                                          "accepted": False, "execution_confirmed": False,
                                          "message": "本地录制或回放正在进行，请先停止后再切换模式"}))
                return
            if self.tracker is not None or (self.motion is not None and self.motion.state.get("busy")):
                self.send(("reply", rid, {"state": "busy", "accepted": False,
                                          "execution_confirmed": False,
                                          "message": "其他运动指令仍在执行，请稍后再切换模式"}))
                return
            t = self.transport
            t.deadline = deadline
            controller = self._controller(t, lambda data: self.send(("progress", rid, data)))
            try:
                result = controller.switch_replay_mode(payload)
            finally:
                t.deadline = float("inf")
            self.send(("reply", rid, result))
            return
        # A preset status probe can wait on a vendor RPC and posture feedback.
        # Keep it out of the replay loop without blocking interrupts or cached info.
        if kind == "status" and self.replay is not None and self.replay.playing:
            self.send(("reply", rid, {"state": "busy", "code": "upper_replay_busy",
                                      "accepted": False, "execution_confirmed": False,
                                      "message": "双臂正在回放，请在回放结束后查询姿态"}))
            return
        if self.replay is not None and self.replay.playing and kind == "stop_motion":
            self.replay.handle("stop", {})
        if self.replay is not None and self.replay.playing and kind in ("motion", "locomotion"):
            if kind == "motion" or "_completion" in payload[1]:
                if kind == "locomotion":
                    payload[1]["_completion"].close()
                self.send(("reply", rid, {"error": "upper_replay_busy", "accepted": False}))
                return
        if kind == "reserve_teaching":
            # Covers locomotion workers and a preset whose reply missed its
            # caller's deadline (and therefore never entered _tracked). An
            # accepted replay keeps publishing until its command sequence ends.
            idle = (self.tracker is None and not (self.replay is not None and self.replay.playing)
                    and self.motion is not None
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

    def tick(self):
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
             replay_enabled=False, session_factory=LinkSession):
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
            if motion is not None:
                from upper_replay import DEFAULT_REPLAY_DIR, attach_replay
                session.replay = attach_replay(node, motion, replay_enabled, storage_dir=DEFAULT_REPLAY_DIR,
                                               shared_publisher=session.upper_publisher)
                # Only validated clips in the playback process are selectable.
                session.replay.on_catalog = lambda names: conn.send(("replay_catalog", names))
                session.replay.publish_catalog()
            speech = TtsSession(node, conn.send)
            inbox, closing = deque(), False

            def receive():
                nonlocal closing
                while not closing and conn.poll():
                    message = conn.recv()
                    if message is None:
                        closing = True
                        cancelled.set()
                        if session.replay is not None:
                            session.replay.handle("stop", {})
                    elif message[0] == "replay" and message[2][0] == "stop":
                        conn.send(("reply", message[1], session.stop_replay(inbox)))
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

    def __init__(self, domain, target=run_link, *, registration_refresh=None):
        self.domain, self.target = domain, target
        self.mp = multiprocessing.get_context("spawn")
        self._cancel = self.mp.Event()
        self._lock = threading.Lock()
        self._call = threading.Lock()
        self._replay_epoch = 0
        self.replay_names = ()
        self.registration_refresh = registration_refresh
        self._closing = threading.Event()
        self._thread = None
        self._process = self._conn = None
        self._ready = False
        self._pending = {}
        self._tracked = set()
        self._teaching_id = None  # Owned here, survives vendor-link child restarts.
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
        replay_stop = kind == "replay" and payload[0] == "stop"
        # Read-only polls have their own request IDs and cannot start motion.
        # Keep the stop channel available while status polling is in flight.
        replay_query = kind == "replay" and payload[0] in ("info", "list_clips")
        epoch = self._replay_epoch
        exclusive = not (light or speech or replay_stop or replay_query)
        reserving = kind == "reserve_teaching"
        # stop_motion can issue DEFAULT_POS or a mode switch. No preset can
        # be active under a teaching reservation, so never reset the arms here.
        changes_pose = kind in ("motion", "stop_motion", "replay_mode") or (
            kind == "locomotion" and payload[0] not in ("info", "status", "start", "stop", "stop_move"))
        replay_play = kind == "replay" and payload[0] == "play"
        if exclusive:
            none_sent = {"mode_request_sent": False, "motion_request_sent": False, "execution_confirmed": False}
            teaching_busy = {"state": "busy", "accepted": False, **none_sent,
                             "message": "Recording or playback is using body control. "
                                        "No motion command was sent."}
            if replay_play:
                teaching_busy = {"state": "busy", "error": "teaching_busy", "accepted": False,
                                 "command_sent": False, "execution_confirmed": False,
                                 "message": "Recording or playback is using body control. "
                                            "No replay command was sent."}
            if changes_pose or replay_play:
                with self._lock:
                    if self._teaching_id is not None:
                        return teaching_busy
            if not self._call.acquire(timeout=0 if (kind == "replay" or reserving) else timeout):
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
                if (changes_pose or replay_play) and self._teaching_id is not None:
                    return teaching_busy
                if cancelled is not None and cancelled.is_set():
                    return {"state": "cancelled", **none_sent, "message": "卡片已停止，本次未发送"}
                if not self._ready or self._closing.is_set():
                    return {"state": "initializing", **none_sent,
                            "message": "正在连接 Q1（网线、机身或厂家服务未就绪）；本次未发送或排队指令"}
                if replay_stop:
                    self._replay_epoch += 1
                elif kind == "replay" and epoch != self._replay_epoch:
                    return {"state": "cancelled", "accepted": False}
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
                if exclusive and not reserving and kind != "replay":
                    self._cancel.clear()
                try:
                    # Leave the child time to answer its own timeout through the pipe.
                    conn.send((kind, rid, payload, deadline - 0.1 * timeout))
                except (BrokenPipeError, OSError) as exc:
                    if replay_query:
                        return {"state": "busy", "error": "replay_status_busy", **slot["progress"],
                                "message": f"回放状态暂不可用，厂家连接已断开：{exc}"}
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
            if replay_query:
                return {"state": "busy", "error": "replay_status_busy", **none_sent,
                        "message": "回放状态查询超时，厂家链路正忙"}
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
        elif kind == "replay_catalog":
            if self.replay_names != event[1]:
                self.replay_names = event[1]
                if self.registration_refresh is not None:
                    self.registration_refresh.set()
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
