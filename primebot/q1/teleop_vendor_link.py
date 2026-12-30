"""Q1 teleop composition for the shared vendor connection."""
from contextlib import nullcontext
from functools import partial
import threading
import time
from uuid import uuid4

from vendor_link import LinkSession, VendorLink, run_link


class TeleopLinkSession(LinkSession):
    def __init__(self, transport, send, motion=None, light=None, teleop=None, *, acquire_cancel=None):
        super().__init__(transport, send, motion, light)
        self.teleop = teleop
        self._acquire_cancel = acquire_cancel
        self._next_cleanup = 0.0
        self._owner = None

    def handle(self, kind, rid, payload, deadline):
        if kind == "teleop":
            action, args = payload
            if self.teleop is None:
                self.send(("reply", rid, {"ok": False, "error": "上肢遥操后端未启用"}))
                return
            owner = args.get("owner", "pico")
            if not self.teleop.active:
                self._owner = None
            if self._owner not in (None, owner):
                reason = "另一张卡正在占用上肢控制权"
                self.send(("reply", rid, {"ok": False, "available": False,
                                          "error": reason, "reason": reason}))
                return
            if action == "release" and owner != "pico" and self._owner != owner:
                self.send(("reply", rid, {"ok": True}))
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
                    options = {"timeout_ms": args.get("timeout_ms", 500), "deadline": deadline}
                    if owner == "joint_servo" and args.get("circle") is True:
                        options["circle"] = True
                    if self._acquire_cancel is not None:
                        options["cancelled"] = self._acquire_cancel
                    result = self.teleop.acquire(**options)
                    if result.get("ok") or self.teleop.active:
                        self._owner = owner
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
        if kind == "stop_motion":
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


    def tick(self):
        super().tick()
        now = time.monotonic()
        if now >= self._next_cleanup and self.teleop is not None and self.teleop.cleanup_pending:
            self._next_cleanup = now + 0.5
            self.teleop.release()

    @property
    def streaming(self):
        return self.teleop is not None and self.teleop.active

    def close(self):
        if self.streaming:
            self.teleop.release(restore_walk=True)


def _teleop_session(transport, send, motion, light, *, acquire_cancel):
    from teleop_robot import UpperBodyTeleopBackend

    # The shared node owns MC telemetry. MotionController's executor only
    # services its own node, so a synchronous teleop RPC must pump this one.
    def wait_for_state(delay):
        transport.rclpy.spin_once(transport.node, timeout_sec=delay)

    backend = UpperBodyTeleopBackend(motion, wait_for_state) if motion is not None else None
    return TeleopLinkSession(transport, send, motion, light, backend, acquire_cancel=acquire_cancel)


def run_teleop_link(domain, conn, cancelled, *, acquire_cancel, **kwargs):
    run_link(domain, conn, cancelled, session_factory=partial(
        _teleop_session, acquire_cancel=acquire_cancel), **kwargs)


class TeleopVendorLink(VendorLink):
    """Use the existing vendor channel and its body reservation for teleop RPCs."""

    def __init__(self, domain, target=run_teleop_link):
        super().__init__(domain)
        self._acquire_cancel = self.mp.Event()
        self.target = partial(target, acquire_cancel=self._acquire_cancel)

    def request(self, kind, payload, timeout, cancelled=None, *, send_guard=nullcontext):
        if kind != "teleop":
            return super().request(kind, payload, timeout, cancelled)
        deadline = time.monotonic() + timeout
        while True:
            if cancelled is not None and cancelled.is_set():
                return {"ok": False, "cancelled": True}
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return {"ok": False, "error": "厂家连接正忙"}
            if self._call.acquire(timeout=min(.05, remaining)):
                break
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
                if cancelled is not None and cancelled.is_set():
                    return {"ok": False, "cancelled": True}
                if payload[0] == "acquire":
                    self._acquire_cancel.clear()
                try:
                    with send_guard() as refused:
                        if refused is not None:
                            return refused
                        self._conn.send((kind, rid, payload, deadline - 0.1 * timeout))
                except (BrokenPipeError, OSError):
                    return {"ok": False, "error": "厂家连接已断开"}
            while time.monotonic() < deadline:
                if cancelled is not None and cancelled.is_set():
                    if payload[0] == "acquire":
                        self._acquire_cancel.set()
                    return {"ok": False, "cancelled": True}
                if slot["done"].wait(min(.05, max(0, deadline - time.monotonic()))):
                    return slot["result"]
            return {"ok": False, "error": "厂家请求超时，结果未知"}
        finally:
            if rid is not None:
                with self._lock:
                    self._pending.pop(rid, None)
            self._call.release()
