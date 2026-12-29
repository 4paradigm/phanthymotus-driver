"""Standing Jetson endpoint. No SPPRO or LowCmd publishing on this host."""
from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
from collections import Counter

from head_servo import HeadServoCore, error
from standing_live.link import ZERO, Client


def snapshot(frame):
    """Only log numeric command fields. Invalid frames still go to ControlSink."""
    def number(x):
        if type(x) is int or (type(x) is float and math.isfinite(x)):
            return x
        return None

    now = time.time_ns()//1_000_000
    result = dict(rx_ms=now)
    if isinstance(frame, dict):
        for key in ("seq", "stamp_ms", "obs_stamp_ms", "ttl_ms"):
            result[key] = number(frame.get(key))
        for key, age in (("stamp_ms", "age_ms"), ("obs_stamp_ms", "obs_age_ms")):
            if result[key] is not None:
                result[age] = now-result[key]
        values = frame.get("values")
        if isinstance(values, list) and len(values) == 6:
            result.update(wy=number(values[4]), wz=number(values[5]))
    return result


def reject_group(reason):
    for prefix in ("expired", "observation ", "seq ", "ttl_ms", "command predates",
                   "schema", "mode", "dof", "values", "outranked", "waiting for"):
        if reason.startswith(prefix):
            return prefix.strip()
    if "in the future" in reason:
        return "future"
    return "other"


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
        self._reset_commands()

    def _reset_commands(self):
        self.counts = dict(received=0, ignored=0, accepted=0, nonzero=0, clamped=0, rejected=0)
        self.rejections = Counter()
        self.last_rx = self.last_accepted = self.last_nonzero_ms = self.last_rejected = None
        self.current_seq = None
        self.window = self.counts.copy()

    def _new_sink(self):
        super()._new_sink()
        self.current_seq = None
        self.window = self.counts.copy()
        self.reason = ""

    def get_tool(self):
        tool = super().get_tool()
        tool["description"] = (
            "Adam Pro Traditional MPC Stand。启动后等待接入，执行 follow 后向真机发布上身目标。厂商进入接收会摆臂、张手，须空手并净空。"
            "现场确认姿态稳定后由操作员开始跟随。Navi 非零指令 300 ms 从收到检测起算，未验证相机采集时间。"
            "运动范围和轴启用情况见 tracking_status。重启画布后需重新设置 Navi.rotate_to。结束跟随不等于厂商交权。")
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
        for name in ("actual_deg", "target_deg", "mpc_deg", "writes", "feedback_age_ms", "emergency_stop",
                     "profile", "range_deg", "limited", "pitch_enabled", "yaw_enabled", "publishing"):
            if name in self.remote:
                reply[name] = self.remote[name]
        reply.update(standing=self.remote.copy(), requested=self.op, release_confirmed=None)
        reply["standing"].pop("grant", None)
        reply["tracking"] = self.session is not None and self.op == "follow" and (
            self.remote.get("phase") == "tracking")
        now = int(time.time()*1000)
        delta = {k: v-self.window[k] for k, v in self.counts.items()}
        reply["navi"] = dict(**self.counts, since_resume=delta, rejections=dict(self.rejections),
                             last_received=self.last_rx, last_accepted=self.last_accepted,
                             last_rejected=self.last_rejected, last_nonzero_ms=self.last_nonzero_ms,
                             last_accepted_age_ms=now-self.last_accepted["rx_ms"] if self.last_accepted else None,
                             last_command_age_ms=now-self.last_accepted["stamp_ms"] if self.last_accepted else None)
        reply["phase"] = self.remote.get("phase", "idle")
        reply["ownership"] = dict(standing_reserved=reply["reserved"],
                                  sppro_publishing=self.remote.get("publishing"),
                                  vendor_event=self.remote.get("vendor_event"),
                                  lowcmd_writer=False, release_confirmed=None)
        if reply["phase"] in ("disconnected", "finished"):
            reply["feedback_age_ms"] = None  # only the historical snapshot remains
            reply["standing"]["snapshot_only"] = True
        if reply["phase"] == "ready" and self.op == "wait":
            if not self.last_rx:
                reply["hint"] = "尚未看到 head_cmd，请检查 Navi 连线和当前目标"
            elif not (self.last_rx.get("wy") or self.last_rx.get("wz")):
                reply["hint"] = "最近输入无非零速度，检查重启后是否重新执行 Navi.rotate_to"
        if reply["tracking"]:
            if not delta["received"]:
                reply["hint"] = "本次跟随尚无 head_cmd，请检查连线和 Navi.rotate_to"
            elif not delta["accepted"]:
                reply["hint"] = self.reason or "本轮指令未生效，查看 navi.last_rejected"
            elif self.last_rx["result"] == "rejected":
                reply["hint"] = self.last_rx["reason"]
            elif not delta["nonzero"]:
                reply["hint"] = "本轮仅接受零速，请检查目标是否居中、丢失，或重启后未重设 Navi.rotate_to"
            elif self.remote.get("hold"):
                reply["hint"] = "NUC 保持当前参考，原因 " + self.remote["hold"]
            elif any(self.remote.get("limited", {}).values()):
                reply["hint"] = "查看 limited 和 range_deg 了解限幅或禁用的轴"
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
                    self._reset_commands()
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
                        navi_seq=self.current_seq if active else None, counts=self.counts.copy(),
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
                    self.remote = dict(self.remote, phase="disconnected", reason=self.fault, publishing=None)
                    self.op, self.rate, self.paused = "finish", ZERO, True
        finally:
            client.close()

    def receive(self, token, payload):
        frame = self._decode(payload)
        record = snapshot(frame)
        with self.control_lock:
            if self.session is None or token is not self.session:
                return
            self.counts["received"] += 1
            self.last_rx = record
            phase = self.remote.get("phase")
            if self.op != "follow" or phase != "tracking" or self.paused:
                self.counts["ignored"] += 1
                record["result"] = "inactive"
            else:
                outcome = self._submit(frame)
                if not outcome or not outcome.applied:
                    self.counts["rejected"] += 1
                    self.rejections[reject_group(self.reason)] += 1
                    record.update(result="rejected", reason=self.reason[:256])
                    self.last_rejected = record
                else:
                    # A large reversal can still have the previous sign after
                    # the common slew clamp. Zero is immediate on this port.
                    safe = tuple(0. if v*w < 0 else v for v, w in zip(self.rate, frame["values"][4:]))
                    if safe != self.rate:
                        self.rate = safe
                        self.sink.rebase([0.]*4+list(safe))
                    self.counts["accepted"] += 1
                    self.counts["clamped"] += int(outcome.verdict.value == "clamped")
                    if any(self.rate):
                        self.counts["nonzero"] += 1
                        self.last_nonzero_ms = record["rx_ms"]
                    self.current_seq = record["seq"]
                    record.update(result=outcome.verdict.value, rate_rad_s=self.rate)
                    self.last_accepted = record
        print(json.dumps(dict(event="standing_head_cmd", phase=phase, **record), allow_nan=False), file=sys.stderr, flush=True)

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
                self.remote = dict(self.remote, phase="disconnected", reason="canvas stopped", publishing=None)
            self.session = self.instance = self.grant = None
            self.topic = ""
            self.paused = False
        if sub is not None:
            self.node.destroy_subscription(sub)
        if self.power and self.feedback:
            self._monitor(False)
        return self._info()
