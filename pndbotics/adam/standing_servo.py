"""Standing Jetson endpoint. No SPPRO or LowCmd publishing on this host."""
from __future__ import annotations

import os
import threading
import time

from head_servo import HeadServoCore, error
from standing_live.link import Client, ZERO


class StandingHeadServo(HeadServoCore):
    backend = "standing_mpc"
    consent = None  # The operator issues follow after this session is ready.

    def __init__(self, executor, feedback, power, link_factory=None):
        super().__init__(executor, feedback, power, threading.Lock(), threading.RLock())
        self.link_factory = link_factory or (lambda: Client(os.environ.get("ADAM_TLS", "/run/adam-tls")))
        self.worker = None
        self.remote = {}
        self.op = "wait"
        self.grant = None

    def get_tool(self):
        tool = super().get_tool()
        tool["description"] = (
            "Adam Pro Traditional MPC Stand。启动后等待接入，执行 follow 后向真机发布上身目标。厂商进入接收会摆臂、张手，须空手并净空。"
            "现场确认姿态稳定后由操作员开始跟随。Navi 非零指令 300 ms 从收到检测起算，未验证相机采集时间。"
            "初期仅水平，相对起点 0 至 +5°。结束跟随不等于厂商交权。")
        tool["configSchema"]["properties"]["backend"]["enum"] = [self.backend]
        schema = tool["inputSchema"]
        actions = schema["x-action-params"]
        # canvas.js displays the action enum. Agent Core generates model tools
        # from x-action-params only. Keep initiation and resumption manual.
        actions.pop("resume")
        actions["tracking_status"] = {"params": [], "description": "查看接入和退出状态", "readOnly": True}
        actions["end_follow"] = {"params": [], "description": "停发，仍须现场退出厂商遥操"}
        schema["properties"]["action"]["enum"] = [
            "tracking_status", "follow", "pause", "resume", "end_follow",
            "start", "stop", "info", "config",
        ]
        return tool

    def _reserved(self):
        return self.session is not None

    def _lowcmd_active(self):
        return False

    def _info(self):
        reply = super()._info()
        for name in ("actual_deg", "target_deg", "writes", "feedback_age_ms", "emergency_stop"):
            if name in self.remote:
                reply[name] = self.remote[name]
        reply.update(standing=self.remote.copy(), requested=self.op, release_confirmed=None)
        reply["standing"].pop("grant", None)
        reply["tracking"] = self.session is not None and self.op == "follow" and (
            self.remote.get("phase") == "tracking")
        return reply

    def _connect(self, args):
        with self.lifecycle:
            check = self._check_start(args)
            if isinstance(check, dict):
                return check
            token = object()
            client = None
            try:
                self._monitor(True)
                client = self.link_factory()
                self.subscription = self._subscribe(check[1], token)
                with self.control_lock:
                    self.instance, self.topic = check
                    self.session, self.paused = token, False
                    self.reason = self.fault = ""
                    self.remote = {"phase": "connecting"}
                    self.op, self.grant, self.rate = "wait", None, ZERO
                    self._new_sink()
                    self.worker = threading.Thread(target=self._pump, args=(client, token), daemon=True)
                    self.worker.start()
                    return self._info()
            except Exception as exc:
                if client:
                    client.close()
                self._disconnect()
                return error(f"Standing startup failed: {exc}")

    def _packet(self, token):
        with self.control_lock:
            if token is not self.session:
                return dict(op="stop", rate=ZERO)
            self._tick()
            active = self.op == "follow" and self.remote.get("phase") == "tracking"
            return dict(op=self.op, grant=self.grant, rate=self.rate if active else ZERO,
                        until_ns=int(self.command_until_ms*1e6) if active else 0)

    def _pump(self, client, token):
        try:
            while True:
                response = client.exchange(lambda: self._packet(token))
                with self.control_lock:
                    if self.session is not token or response["sent_op"] == "stop":
                        return
                    if response.get("phase") == "tracking" and self.remote.get("phase") != "tracking":
                        self._new_sink()
                        self.rate = ZERO
                    self.remote = response
                    if response.get("phase") == "finished" and self.op != "stop":
                        self.op, self.rate = "finish", ZERO
                        self.fault = response.get("fault", "")
                time.sleep(.02)
        except Exception as exc:
            with self.control_lock:
                if self.session is token:
                    self.fault = str(exc) or "NUC link closed"
                    self.remote = dict(phase="disconnected", reason=self.fault)
                    self.op, self.rate, self.paused = "finish", ZERO, True
        finally:
            client.close()

    def receive(self, token, payload):
        with self.control_lock:
            if self.op == "follow" and self.remote.get("phase") == "tracking":
                super().receive(token, payload)

    def _dispatch(self, action, args):
        if action == "tracking_status":
            action = "info"
        if action not in ("follow", "end_follow", "pause", "resume"):
            return super()._dispatch(action, args)
        with self.lifecycle, self.control_lock:
            if not self.session or args.get("instance_id", self.instance) != self.instance:
                return error("需使用当前已启动的 Standing 实例")
            if action == "follow":
                if self.paused or self.op != "wait" or self.remote.get("phase") != "ready":
                    return error("尚未接入静稳或跟随已发起，请查看 tracking_status")
                self.grant = self.remote["grant"]
                self.op, self.paused = "follow", False
            elif action == "end_follow":
                self.op = "finish"
            elif self.op in ("follow", "pause"):
                self.paused = action == "pause"
                self.op = "pause" if self.paused else "follow"
            elif action == "pause":
                self.paused = True
            elif self.op == "wait":
                self.paused = False
            else:
                return error("会话已结束，请停止画布后重新接入")
            self.rate = ZERO
            self._new_sink()
            return self._info()

    def _disconnect(self):
        with self.control_lock:
            self.op, self.rate = "stop", ZERO
            sub, self.subscription = self.subscription, None
            worker, self.worker = self.worker, None
        # Let the I/O thread deliver stop before retiring its token.
        if worker and worker.is_alive():
            worker.join(.65)
        with self.control_lock:
            if self.remote.get("phase") not in ("finished", "disconnected"):
                self.remote = dict(phase="disconnected", reason="canvas stopped")
            self.session = self.instance = self.grant = None
            self.topic = ""
            self.paused = False
        if sub is not None:
            self.node.destroy_subscription(sub)
        if self.power and self.feedback:
            self._monitor(False)
        return self._info()
