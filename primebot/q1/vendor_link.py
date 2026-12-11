"""The single process that talks to the Q1 over its vendor Fast DDS network.

Fast DDS profiles are process-wide, so everything on the Q1's domain 0 lives in
one child process: the BMS subscription, the motion-control state, the SDK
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

    def __init__(self, transport, send, motion=None):
        from preset_postures import PresetController, MotionTracker
        self._controller, self._tracker_type = PresetController, MotionTracker
        self.transport, self.send = transport, send
        self.motion = motion
        self.tracker = self.tracker_id = self.outcome = None
        transport.on_common = self.observe

    def observe(self, common):
        if self.tracker is not None and self.outcome is None:
            self.outcome = self.tracker.update(common, time.monotonic())

    def handle(self, kind, rid, payload, deadline):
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
            self.send(("reply", rid, {"state": "busy", "accepted": False,
                                     "execution_confirmed": False,
                                     "message": "移动指令仍在执行，请先停止移动"}))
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

    def tick(self):
        if self.tracker is None:
            return
        if self.outcome is None:
            self.outcome = self.tracker.update(None, time.monotonic())
        if self.outcome is not None:
            status, result = self.outcome
            self.send(("done", self.tracker_id, status, result))
            self.tracker = self.tracker_id = self.outcome = None


def run_link(domain, conn, cancelled, *, loco_state_output=None, locomotion=False):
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
        try:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            from aimdk_msgs.msg import Bms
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
            session = LinkSession(transport, conn.send, motion)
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
                if closing:
                    for rid in list(speech.pending):
                        speech.cancel(rid)
                    speech.close()
                else:
                    speech.tick()

            # Motion RPCs spin this same node while waiting. The timer keeps
            # speech/preemption and cancellation responsive during those waits.
            node.create_timer(.02, receive)
            # Discovery and RPC endpoint matching happen before any request is
            # accepted, so a cold start never holds a motion for later.
            # Nothing but a close (None) can arrive before "initialized".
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
                if inbox:
                    session.handle(*inbox.popleft())
                rclpy.spin_once(node, timeout_sec=.02 if locomotion else .05)
                session.tick()
        finally:
            if speech is not None:
                speech.close()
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


class VendorLink:
    """One motion RPC at a time; bounded, concurrent speech RPCs share its pipe."""

    def __init__(self, domain, target=run_link):
        self.domain, self.target = domain, target
        self.mp = multiprocessing.get_context("spawn")
        self._cancel = self.mp.Event()
        self._lock = threading.Lock()
        self._call = threading.Lock()
        self._send_lock = threading.Lock()
        self._closing = threading.Event()
        self._thread = None
        self._process = self._conn = None
        self._ready = False
        self._pending = {}
        self._tracked = set()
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
                    self._send(conn, None)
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
        with self._lock:
            return "ready" if self._ready else "initializing" if self._process else "idle"

    def busy(self):
        return self._call.locked()

    def battery(self):
        return self._battery

    def cancel(self):
        """Stop a request in progress from sending any further SDK command."""
        self._cancel.set()

    # -- requests --------------------------------------------------------------

    def _send(self, conn, message, cancelled=None):
        # Connection.send is not safe with multiple writers. Serialize only
        # the small IPC writes, never discovery, a ROS reply or a caller wait.
        with self._send_lock:
            if cancelled is not None and cancelled.is_set():
                return False
            conn.send(message)
            return True

    def request(self, kind, payload, timeout, cancelled=None):
        deadline = time.monotonic() + timeout
        none_sent = {"mode_request_sent": False, "motion_request_sent": False, "execution_confirmed": False}
        speech = kind == "tts"
        if not speech and not self._call.acquire(timeout=timeout):
            return {"state": "busy", **none_sent, "message": "另一个请求仍在处理，本次未发送"}
        rid = uuid4().hex
        try:
            with self._lock:
                if cancelled is not None and cancelled.is_set():
                    return {"state": "cancelled", **none_sent, "message": "卡片已停止，本次未发送"}
                if not self._ready or self._closing.is_set():
                    return {"state": "initializing", **none_sent,
                            "message": "正在连接 Q1（网线、机身或厂家服务未就绪）；本次未发送或排队任何动作"}
                if speech and payload[0] not in ("interrupt", "interrupt_all") and len(self._pending) >= 16:
                    return {"state": "busy", **none_sent, "message": "请求过多，本次未发送"}
                conn = self._conn
                slot = {"done": threading.Event(), "result": None, "progress": dict(none_sent)}
                self._pending[rid] = slot
                if not speech:
                    self._cancel.clear()
                try:
                    # Leave the child time to answer its own timeout through the pipe.
                    if not self._send(conn, (kind, rid, payload, deadline - 0.1 * timeout), cancelled):
                        return {"state": "cancelled", **none_sent, "message": "卡片已停止，本次未发送"}
                except (BrokenPipeError, OSError) as exc:
                    return {"state": "unknown" if kind != "status" else "unavailable", **slot["progress"],
                            "message": f"厂家连接已断开：{exc}"}
            while time.monotonic() < deadline:
                if slot["done"].wait(min(.05, max(0, deadline - time.monotonic()))):
                    return slot["result"]
                if cancelled is not None and cancelled.is_set():
                    break
            if speech:
                try:
                    self._send(conn, ("cancel_tts", rid))
                except (BrokenPipeError, OSError):
                    pass
            if kind == "status":
                return {"state": "unavailable", **none_sent, "message": "状态查询超时，机身状态暂不可用"}
            return {"state": "unknown", **slot["progress"], "execution_confirmed": False,
                    "message": "请求超时或等待已取消，结果未知；不自动重试"}
        finally:
            with self._lock:
                self._pending.pop(rid, None)
            if not speech:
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
                if event[2].get("tracking"):
                    with self._lock:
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
