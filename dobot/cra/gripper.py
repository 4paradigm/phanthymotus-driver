"""Single PGIA actuator on the shared CRA controller's RS-485 port."""
from __future__ import annotations

import os
import threading
import time
from contextlib import contextmanager
from urllib.parse import urlsplit
from uuid import uuid4

from common.vendor_runtime import action_schema, tool

if __package__:
    from .completion import CompletionDelivery
    from .feedback import connection_properties, endpoint, positive_number
    from .pgia import BAUDS, FORMATS, PGIA, PGIAError, PGIAWriteBlocked
else:
    from completion import CompletionDelivery
    from feedback import connection_properties, endpoint, positive_number
    from pgia import BAUDS, FORMATS, PGIA, PGIAError, PGIAWriteBlocked


STATES = {0: "moving", 1: "at_target_empty", 2: "gripped", 3: "dropped"}
LABELS = {"moving": "运动中", "at_target_empty": "到位未夹物", "gripped": "已夹住",
          "dropped": "物体掉落", "unknown": "夹持状态未知"}
DEFAULTS = {"station": 1, "baud": 115200, "format": "8N1"}
SETTINGS = {"force": (0x0101, 20), "speed": (0x0104, 1)}
POSITION = 0x0103


class _Ticket(str):
    # vendor_runtime passes the *original* marked object after writing the reply.
    response_mark = True


def _integer(value, key, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"{key} must be an integer in [{low}, {high}]")
    return value


def _configuration(args):
    if args.keys() - DEFAULTS.keys() - SETTINGS.keys():
        raise ValueError("unsupported gripper configuration field")
    cfg = {**DEFAULTS, **args}
    _integer(cfg["station"], "station", 1, 247)
    if type(cfg["baud"]) is not int or cfg["baud"] not in BAUDS or cfg["format"] not in FORMATS:
        raise ValueError("unsupported PGIA baud or format")
    for key, (_, low) in SETTINGS.items():
        if cfg.get(key) in (None, ""):
            cfg.pop(key, None)
        else:
            _integer(cfg[key], key, low, 100)
    return cfg


def _number(low, high, description):
    # The sidebar applies parseInt to 'integer', losing the fractional part
    # before validation. Preserve the value and check it on receipt.
    return {"type": "number", "minimum": low, "maximum": high, "multipleOf": 1,
            "scope": "tool", "description": description}


class GripperPlugin(CompletionDelivery):
    PREFIX = "gripper"
    response_timeout = 3
    poll_interval = 0.05
    stale_after = 1.0

    def __init__(self, control, config, transport=PGIA, notify=None):
        super().__init__("gripper", notify)
        self.control = control
        self.ownership = control.ownership
        self._transport = transport
        self._enabled = os.getenv("DOBOT_GRIPPER_MOTION_ENABLED") == "1"
        # Even read-only traffic allocates a master and configures the cabinet bus.
        self._read_enabled = self._enabled or os.getenv("DOBOT_GRIPPER_READ_ENABLED") == "1"
        settings = config.get("gripper", {})
        self.timeout = positive_number(settings.get("motion_timeout_s", 15), "gripper.motion_timeout_s")
        self.observation = positive_number(settings.get("observation_s", .3), "gripper.observation_s")
        if self.observation >= self.timeout:
            raise ValueError("invalid gripper observation time")
        self.contract_timeout = (self.timeout + self.response_timeout + control.connect_timeout
                                 + 3 * control.receive_timeout + 25)
        self._lock = threading.RLock()
        self._cfg = None
        self._active = None
        self._closed = False
        self._stop_error = None
        self._sample = None

    def get_tools(self):
        schema = action_schema({
            "set_position": (["position", "confirm_motion"], "设置夹爪目标位置，每次执行必须确认"),
            "info": ([], "读取夹爪状态与最近任务结果"),
        }, {
            "position": {"type": "integer", "minimum": 0, "maximum": 1000,
                         "description": "目标位置 0～1000‰，必填整数"},
            "confirm_motion": {"type": "boolean", "description": "本次运动须输入 true 确认"},
        })
        schema["x-completion"] = {"actions": ["set_position"], "timeout": self.contract_timeout}
        schema["x-resource"] = "arm"
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop", "params": {"interrupt_only": True}}}
        card = tool("gripper", "actuator", "越疆控制柜 RS485 控制大寰 PGIA-140-80-W，位置 0～1000‰。任务完成后请核对夹持反馈。", schema)
        card["configSchema"] = {"type": "object", "properties": {
            **connection_properties(),
            "speed": _number(1, 100, "速度 1～100%，整数，留空沿用设备设置"),
            "force": _number(20, 100, "夹持力 20～100%，整数，留空沿用设备设置"),
            "station": {**_number(1, 247, "Modbus 站号 1～247"), "default": 1},
            "baud": {"type": "number", "enum": list(BAUDS), "default": 115200, "scope": "tool",
                     "description": "波特率"},
            "format": {"type": "string", "enum": list(FORMATS), "default": "8N1", "scope": "tool",
                       "description": "控制柜 RS485 串口格式"},
        }}
        return [card]

    def start(self):
        # Tool discovery and startup never allocate a controller Modbus master.
        with self._lock:
            self._closed = False

    def stop(self):
        with self._lock:
            self._closed = True
            self._cancel()
            jobs = list(self._jobs.values())
        for job in jobs:
            job["thread"].join(timeout=self.contract_timeout)

    def _cancel(self, interrupt_only=False):
        if not interrupt_only:
            self._cfg = self._sample = None
        if self._active:
            self._active["cancel"].set()
            return {"state": "stopping", "physical_stop_confirmed": False}
        if self._stop_error:
            return {"state": "error", "error": self._stop_error, "physical_stop_confirmed": False}
        return {"state": "idle", "physical_stop_confirmed": False}

    def dispatch(self, action, args):
        args = {k: v for k, v in args.items() if k not in ("_tool_name", "instance_id", "_trace_id")}
        with self._lock:
            if action == "stop":
                return self._cancel(args.get("interrupt_only") is True)
            if self._closed:
                raise RuntimeError("gripper is shutting down")
            if action == "info":
                return self._info()
            if action in ("config", "start"):
                return self._configure(action, args)
            if action == "set_position":
                return self._submit(args)
            raise ValueError("unsupported gripper action")

    def _configured(self):
        client = self.control.feedback
        return (self._cfg is not None and bool(client.address)
                and self._cfg["endpoint"] == (client.address, client.port))

    @staticmethod
    def _device(cfg):
        return cfg["endpoint"][0], cfg["station"]

    def _configure(self, action, args):
        client = self.control.feedback
        address = args.pop("controller_ip", client.address)
        port = args.pop("feedback_port", client.port)
        try:
            # A config replay replaces tool fields. A lifecycle start without
            # tool fields must not clear settings just supplied by the canvas.
            address, port = endpoint(address, port)
            cfg = self._cfg
            if action == "config" or args:
                cfg = {**_configuration(args), "endpoint": (address, port)}
            if self._active and cfg != self._cfg:
                raise ValueError("gripper is busy, cannot reconfigure")
            if (address, port) != (client.address, client.port):
                self.control.reconfigure(address, port)
        except (ValueError, RuntimeError):
            if not self._active:
                self._cfg = self._sample = None
            raise
        if cfg != self._cfg:
            self._cfg, self._sample = cfg, None
        if action == "start":
            return {"state": "ready" if self._configured() else "unconfigured"}
        return {"state": "configured", "controller_configured": bool(client.address)}

    @contextmanager
    def _connection(self, cfg):
        link = self._transport(self.control, cfg["station"], cfg["baud"], cfg["format"])
        try:
            link.open()
            yield link
        except Exception:
            # Preserve the original fault, especially a dropped object.
            try:
                link.close()
            except PGIAError:
                pass
            raise
        else:
            link.close()

    def _read(self, link):
        started = time.monotonic()
        values = []
        for address in (0x0200, 0x0202, 0x0201, 0x0205):
            values.append(link.read(address))
            if time.monotonic() - started >= self.stale_after:
                raise PGIAError("stale PGIA feedback")
        init, position, code, alarm = values
        actual = position if 0 <= position <= 1000 else None
        valid = init == 1 and not alarm and (actual is not None or code == 3)
        sample = {"initialization": init, "actual_position": actual, "grip_code": code, "alarm": alarm,
                  "grip_state": STATES.get(code, "unknown") if valid else "unknown",
                  "timestamp_ms": int(time.time() * 1000)}
        with self._lock:
            self._sample = (started, sample)
        return sample

    def _info(self):
        active = self._active
        state = "idle"
        error = None
        sample = None
        if active:
            state = "stopping" if active["cancel"].is_set() else "running"
            if self._sample and time.monotonic() - self._sample[0] < self.stale_after:
                sample = self._sample[1]
        elif self._configured() and self._read_enabled:
            try:
                lease = self.control.reserve_gripper(self._cfg["endpoint"], verify=self._device(self._cfg))
                try:
                    with self._connection(self._cfg) as link:
                        sample = self._read(link)
                    if time.monotonic() - self._sample[0] >= self.stale_after:
                        raise PGIAError("stale PGIA feedback")
                    if sample["grip_state"] in ("at_target_empty", "gripped"):
                        self.ownership.set_gripper_verification(lease, None)
                        self._stop_error = None
                finally:
                    self.ownership.release(lease)
            except RuntimeError as exc:
                sample, error = None, str(exc)
        if self._stop_error and not active:
            state, error = "error", error or self._stop_error
        info = self.get_tools()[0]
        feedback = sample or {"grip_state": "unknown"}
        label = LABELS[feedback["grip_state"]]
        info["description"] += f" {'任务中缓存' if active else '只读反馈'}：{label}。"
        if sample:
            position = sample["actual_position"]
            display = "未知" if position is None else f"{position}‰"
            info["description"] += (f"位置 {display}，初始化 {sample['initialization']}，"
                                    f"报警 {sample['alarm']}。")
        if error:
            info["description"] += "请检查夹爪状态和通信。"
        if not self._read_enabled:
            info["description"] += "控制柜 RS485 读取未开放。"
        if not self._enabled:
            info["description"] += "运动未开放。"
        info.update(state=state, controller_configured=bool(self.control.feedback.address),
                    configured=self._configured(), transport="controller_rs485", motion_enabled=self._enabled,
                    read_enabled=self._read_enabled, verification_required=bool(self._stop_error),
                    active_action_id=str(active["id"]) if active else None, error=error,
                    feedback=feedback, last_completion=self.last_completion)
        return info

    def _submit(self, args):
        if args.keys() != {"position", "confirm_motion"} or args.get("confirm_motion") is not True:
            raise ValueError("set_position requires only position and confirm_motion=true")
        target = _integer(args["position"], "position", 0, 1000)
        if self._active:
            raise RuntimeError("gripper is busy")
        if not self._configured():
            raise RuntimeError("configure the shared controller IP and gripper settings first")
        if not self._enabled:
            raise RuntimeError("gripper motion disabled by DOBOT_GRIPPER_MOTION_ENABLED")
        context = None
        if self._notify is None:
            endpoint = urlsplit(os.environ.get("AGENT_CORE_URL", "https://localhost:15678"))
            if endpoint.scheme != "https" or not endpoint.hostname or endpoint.port == 0:
                raise RuntimeError("gripper completion requires an HTTPS Agent Core endpoint")
            context = self._callback_context()
        ticket = _Ticket(f"dobot_cra_gripper_{uuid4().hex}")
        job = {"id": ticket, "sent": threading.Event(), "cancel": threading.Event(),
               "cfg": self._cfg, "target": target}
        thread = threading.Thread(target=self._run, args=(job, context), daemon=True, name="pgia-position")
        job["thread"] = thread
        job["lease"] = self.control.reserve_gripper(self._cfg["endpoint"])
        self._jobs[ticket] = self._active = job
        self._sample = None
        try:
            thread.start()
        except Exception:
            self.ownership.release(job["lease"])
            self._active = None
            self._jobs.pop(ticket)
            raise
        return {"state": "running", "action_id": ticket}

    def response_sent(self, action_id):
        with self._lock:
            if self._active and action_id is self._active["id"]:
                self._active["sent"].set()

    def _run(self, job, context):
        result = {"target_position": job["target"], "applied": {}, "position_write": "not_sent",
                  "grip_state": "unknown"}
        status = "error"
        try:
            if not job["sent"].wait(self.response_timeout):
                raise PGIAError("MCP response marker timeout")
            job["deadline"] = time.monotonic() + self.timeout
            self._check(job)
            with self._connection(job["cfg"]) as link:
                self._execute(job, link, result)
            status = "completed"
        except Exception as exc:
            result["reason"] = str(exc) if isinstance(exc, PGIAError) else "PGIA operation failed"
            if result["grip_state"] != "dropped":
                result["grip_state"] = "unknown"
        finally:
            with self._lock:
                if status == "completed":
                    self._stop_error = None
                elif result["position_write"] != "not_sent":
                    self._stop_error = result["reason"]
                    self.ownership.set_gripper_verification(job["lease"], self._device(job["cfg"]))
                    result["verification_required"] = True
                if job["cancel"].is_set():
                    result.update(cancel_requested=True, physical_stop_confirmed=False)
                    if status == "completed" or result.get("reason") == "cancelled":
                        status = "cancelled"
                        result["reason"] = "software cancellation; no physical stop"
                self.ownership.release(job["lease"])
                self._active = None
            try:
                self._complete(str(job["id"]), status, result, context)
            finally:
                with self._lock:
                    self._jobs.pop(job["id"])

    @staticmethod
    def _check(job, *, monitoring=False):
        if not monitoring and job["cancel"].is_set():
            raise PGIAError("cancelled")
        if time.monotonic() >= job["deadline"]:
            raise PGIAError("PGIA feedback deadline exceeded")

    def _feedback(self, job, link, result, *, monitoring=False):
        self._check(job, monitoring=monitoring)
        sample = self._read(link)
        self._check(job, monitoring=monitoring)
        result["last_sample"] = sample
        if sample["alarm"]:
            raise PGIAError(f"PGIA alarm {sample['alarm']}")
        if sample["initialization"] != 1:
            raise PGIAError("PGIA not initialized")
        if sample["grip_state"] == "unknown":
            raise PGIAError("invalid PGIA feedback")
        if sample["grip_code"] == 3:
            result["grip_state"] = "dropped"
            raise PGIAError("物体掉落" if monitoring else "动作前已检测到物体掉落，未写入位置")
        if not monitoring and sample["grip_code"] == 0:
            raise PGIAError("PGIA already moving")
        return sample

    def _execute(self, job, link, result):
        baseline = self._feedback(job, link, result)
        for key, (address, _) in SETTINGS.items():
            if key not in job["cfg"]:
                continue
            value = job["cfg"][key]
            # Order each write with respect to stop. Once stop returns there
            # can be no new command, including a delayed position trigger.
            with self._lock:
                self._check(job)
                result["unverified_setting"] = key
                try:
                    link.write(address, value)
                except PGIAWriteBlocked:
                    del result["unverified_setting"]
                    raise
            if link.read(address) != value:
                raise PGIAError(f"PGIA {key} readback mismatch")
            result["applied"][key] = value
            del result["unverified_setting"]
        if result["applied"]:
            baseline = self._feedback(job, link, result)
        with self._lock:
            self._check(job)
            result["position_write"] = "uncertain"
            try:
                link.write(POSITION, job["target"])
            except PGIAWriteBlocked:
                result["position_write"] = "not_sent"
                raise
            result["position_write"] = "acknowledged"
        if link.read(POSITION) != job["target"]:
            raise PGIAError("PGIA target readback mismatch")
        # No command ID on RTU. An unchanged terminal code alone is insufficient.
        # After submission cancellation suppresses further writes but we continue
        # read-only monitoring under the arm lease until terminal state or timeout.
        moved = False
        candidate, since = None, None
        while True:
            sample = self._feedback(job, link, result, monitoring=True)
            code = sample["grip_code"]
            moved |= code == 0
            changed = code != baseline["grip_code"]
            at_target = code == 1 and sample["actual_position"] == job["target"]
            fresh_empty = at_target and (moved or changed or baseline["actual_position"] != job["target"])
            fresh_grip = code == 2 and (moved or changed)
            if fresh_empty or fresh_grip:
                now = time.monotonic()
                if candidate != code:
                    candidate, since = code, now
                elif now - since >= self.observation:
                    result.update(grip_state=STATES[code], reason=LABELS[STATES[code]])
                    return
            else:
                candidate = None
            time.sleep(self.poll_interval)
