"""Canvas adapter for the existing arm_control verbs in a Standing-only process."""
import math
import os
import threading
import time

from device import ArmControlPlugin, _arm_target_radians
from standing_live.link import ARM_PROTOCOL, ZERO, Client
from standing_live.arm import NAMES


class StandingArm:
    # Share the canvas schema, side-specific limits and argument parsing only.
    # No ArmControlPlugin instance, DDS publisher or arm writer is constructed.
    _GROUP_JOINTS = ArmControlPlugin._GROUP_JOINTS
    _GROUP_TITLES = ArmControlPlugin._GROUP_TITLES
    _group_targets = ArmControlPlugin._group_targets
    _preferred_span = ArmControlPlugin._preferred_span

    def __init__(self, factory=None):
        self.factory = factory or (lambda: Client(os.getenv("ADAM_TLS", "/run/adam-tls"),
                                                 protocol=ARM_PROTOCOL))
        self.lock = threading.RLock()
        self.lifecycle = threading.Lock()
        self.worker = self.instance = None
        self.remote = {"phase": "idle"}
        self.packet = {"op": "wait", "rate": ZERO}
        self.request = 0
        self.paused = False
        self.finished = threading.Event()

    def get_tool(self):
        tool = ArmControlPlugin.get_tool(self)
        tool["description"] = (
            "Adam Pro 站立手臂控制，Traditional MPC Stand，角度为绝对度。"
            "等待 waiting_retarget 后现场开启厂商接收，ready 后首次动作接入。"
            "接入时可能摆臂、张手，须双手空置、净空、防跌保护和急停监护。"
            "动作返回仅表示接收。查看手臂状态核对指令、实测和偏差。结束后现场退出遥操。")
        schema = tool["inputSchema"]
        action = schema["properties"]["action"]
        for name, title in (("get_state", "查看手臂状态"), ("hold", "停止插值，保持当前参考"),
                            ("end_control", "结束手臂控制并停发")):
            action["enum"].append(name)
            action["oneOf"].append(dict(const=name, title=title))
            schema["x-action-params"][name] = dict(params=[], description=title)
        schema["x-action-params"]["get_state"]["readOnly"] = True
        return tool

    def start(self):
        # Bundle startup registers the card. Only canvas start opens the link.
        pass

    def _status(self):
        phase = self.remote["phase"]
        state = ("error" if phase == "disconnected" or self.remote.get("fault") else
                 "idle" if phase in ("idle", "finished") else
                 "ready" if phase == "ready" else "running")
        reply = {k: v for k, v in self.remote.items() if k != "grant"}
        reply.update(state=state, backend="standing_mpc", lowcmd_active=False,
                     release_confirmed=None, requested_id=self.request, paused=self.paused)
        if phase in ("finished", "disconnected"):
            reply["ownership"] = "vendor release unconfirmed"
        else:
            reply["ownership"] = "SPPRO publishing" if reply.get("publishing") else "no arm output"
        if state == "error":
            reply["recovery"] = "先确认厂商已退出遥操和实际站姿，排除故障后停止并重新启动画布。"
        return reply

    def _snapshot(self):
        with self.lock:
            return self.packet.copy()

    def _pump(self, client):
        try:
            while True:
                result = client.exchange(self._snapshot)
                with self.lock:
                    if result["sent_op"] == "stop":
                        return
                    self.remote = result
                    if result["phase"] == "finished":
                        self.finished.set()
                        if self.packet["op"] != "stop":
                            self.packet = dict(op="finish", rate=ZERO)
                time.sleep(.02)
        except Exception as exc:
            with self.lock:
                self.remote = dict(phase="disconnected", fault=str(exc) or "NUC link lost", publishing=None)
                self.finished.set()
        finally:
            client.close()

    def _open(self, args):
        with self.lifecycle, self.lock:
            if self.worker:
                if args.get("instance_id") != self.instance:
                    return self._error("RESOURCE_BUSY", "已有手臂实例占用连接")
                return self._status()
            try:
                client = self.factory()
            except Exception as exc:
                return self._error("LINK_UNAVAILABLE", f"检查 NUC --arm 和 TLS 配置后重试。{exc}")
            self.remote = dict(phase="connecting", writes=0, publishing=False)
            self.packet = dict(op="wait", rate=ZERO)
            self.instance = args.get("instance_id")
            self.finished.clear()
            self.request = 0
            self.paused = False
            self.worker = threading.Thread(target=self._pump, args=(client,), daemon=True,
                                           name="standing_arm_link")
            self.worker.start()
            return dict(state="ready", backend="standing_mpc", phase="connecting")

    def stop(self, args=None):
        with self.lifecycle:
            with self.lock:
                if args and self.instance and args.get("instance_id", self.instance) != self.instance:
                    return self._error("RESOURCE_BUSY", "请使用当前画布实例")
                worker = self.worker
                if not worker:
                    return self._status()
                self.packet = dict(op="finish", rate=ZERO)
            # Finish gives the NUC time to acknowledge publisher removal.
            # A stop packet alone is acknowledged before its callback runs.
            self.finished.wait(.65)
            with self.lock:
                self.packet = dict(op="stop", rate=ZERO)
            worker.join(.65)
            with self.lock:
                if not worker.is_alive():
                    self.worker = self.instance = None
                if worker.is_alive() or self.remote["phase"] != "finished":
                    return self._error("STOP_UNCONFIRMED", self.remote.get("fault") or
                                       "未确认 NUC 停发，请现场核对接收状态，稍后重试停止")
                return self._status()

    def _error(self, code, message):
        return dict(self._status(), success=False, state="error", code=code, message=message)

    def dispatch(self, action, args):
        if action == "start":
            return self._open(args)
        if action == "stop":
            return self.stop(args)
        if action == "config":
            return {"state": "configured", "backend": "standing_mpc"}
        with self.lock:
            if action in ("info", "get_state"):
                return self._status()
            if self.instance and args.get("instance_id", self.instance) != self.instance:
                return self._error("RESOURCE_BUSY", "请使用当前画布实例")
            if action == "end_control":
                self.packet = dict(op="finish", rate=ZERO)
                return self._status()
            if action not in (*self._GROUP_JOINTS, "set_joints", "reset", "hold", "pause", "resume"):
                return None
            if (not self.worker or self.packet["op"] in ("finish", "stop") or
                    self.remote["phase"] in ("finished", "disconnected")):
                return self._error("NO_SESSION", "请启动新的站立手臂会话")
            if action == "resume":
                self.paused = False
                return self._status()
            if action == "pause":
                self.paused = True
                if self.packet["op"] == "wait":
                    return self._status()
                action = "hold"
            if self.paused and action != "hold":
                return self._error("PAUSED", "请先恢复画布，再发送新动作")
            if action == "hold" and self.packet["op"] == "wait":
                return self._status()
            if self.remote["phase"] not in ("ready", "tracking") and action != "hold":
                return self._error("NOT_READY", "等待接入完成，ready 后重新执行。本次未排队。")
            span, error = self._preferred_span(args)
            if error:
                return error
            request = dict(action=action, id=self.request+1)
            if span is not None:
                request["duration_s"] = span
            try:
                if action in self._GROUP_JOINTS or action == "set_joints":
                    if action == "set_joints":
                        raw = args.get("joints")
                        if not isinstance(raw, dict) or not raw:
                            raise ValueError("joints must be a non-empty mapping")
                        targets = dict(_arm_target_radians(k, v) for k, v in raw.items())
                    else:
                        targets = self._group_targets(action, args)
                    # The card has already validated the input in degrees.
                    # Round only the degree/radian roundtrip at exact limits.
                    request.update(action="move", targets={
                        NAMES[k]: round(math.degrees(v), 10) for k, v in targets.items()})
            except (ValueError, TypeError, OverflowError) as exc:
                return self._error("INVALID_ARGUMENT", str(exc))
            grant = self.packet.get("grant") or self.remote["grant"]
            self.request = request["id"]
            self.packet = dict(op="follow", grant=grant, arm=request, rate=ZERO)
            return dict(state="accepted", accepted=True, action=action, request_id=self.request,
                        backend="standing_mpc", message="已接收。用 get_state 核对 applied_id、实际角度和偏差。")
