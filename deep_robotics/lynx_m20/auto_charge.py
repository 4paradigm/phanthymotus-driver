"""M20 Pro direct docking. The robot controls motion and reports its progress."""
import json
import threading
import time

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.basic_server import request_charge

# Wire value, phase after acknowledgement, operator-facing action.
_COMMANDS = {"dock": (1, "docking", "进桩"), "cancel": (0, "cancelled_request", "退桩"),
             "reset": (2, "reset_request", "复位")}
_EXIT = ("cancelled_request", "exiting")
_CHARGING = ("charging", "evidence_lost")
_FRESH_S = 3


class AutoCharge:
    def __init__(self, nodes, config, namespace, clock=time.monotonic):
        self.nodes, self.clock = nodes, clock
        self.sign = config.get("current_sign")
        self.enabled = config.get("enabled") is True
        self.topic = f"/{namespace}/lynx_m20/auto_charge/state"
        self.lock = getattr(nodes, "_charge_controller_lock", None) or threading.RLock()
        self.done, self.estop = threading.Event(), threading.Event()
        self.ready = self.dock_observed = False
        self.phase, self.error = "idle", None
        self.submitted_at = None
        self.attempt = 0
        self.raw = {}
        self.sample = None, []
        self.worker = None

    @property
    def busy(self):
        return self.phase not in ("idle", "ended", "failed")

    def get_tool(self):
        return tool("auto_charge", "actuator", "M20 Pro reflector-relative direct docking",
                    action_schema({"dock": ([], "立即进桩，仅限桩前、通道清空且独占控制时使用"),
                                   "cancel": ([], "取消进桩或退出充电桩，包括遥控器发起的充电")}, {}),
                    topic_out=[{"topic": self.topic, "format": "data/json"}])

    def prepare_publisher(self):
        if self.enabled:
            from std_msgs.msg import String
            self.message = String
            self.publisher = self.nodes.core.create_publisher(String, self.topic, 10)

    def start(self):
        if self.enabled and not self.worker:
            self.nodes.battery.on_sample = self.observe
            self.nodes.battery.start()  # Idempotent. Do not arm if the BMS subscription failed.
            self.worker = threading.Thread(target=self.run, daemon=True)
            self.worker.start()
            self.ready = True

    def stop(self):
        self.done.set()
        with self.lock:
            self.ready = False
            if self.busy:
                self.phase, self.error = "unknown", "shutdown: check dock onsite"
        if self.worker:
            self.worker.join()

    def observe(self, battery):
        # The Battery card already decoded the BMS packet. Ignore padded slots.
        slots = battery.slots[:battery.reported_slot_count]
        valid = not battery.slot_count_issue and all(s["state"] in ("present", "placeholder") for s in slots)
        currents = [s["current_a"] for s in slots if s["state"] == "present"] if valid else []
        self.sample = battery.received_at_monotonic, currents

    def _report(self, cmd, field):
        stamp, payload = self.nodes.native.report(1002, cmd)
        if stamp is None or not 0 <= self.clock() - stamp <= _FRESH_S:
            raise RuntimeError(f"stale or missing push 1002/{cmd}")
        body = payload["PatrolDevice"]
        if (body["Type"], body["Command"]) != (1002, cmd):
            raise ValueError("invalid pushed report")
        self.raw[f"1002/{cmd}"] = stamp, body
        return body["Items"][field]

    def _feedback(self):
        nav = self._report(7, "NavStatus")["Status"]
        if type(nav) is not int or nav not in (0, 1, 2, 3, 4, 5, 255):
            raise ValueError("invalid navigation status")
        basic = self._report(6, "BasicStatus")
        if self.estop.is_set() or type(basic.get("HES")) is not int or basic["HES"] != 0:
            if self.busy:
                self.phase = "unknown"
            raise RuntimeError("direct docking requires inactive E-stop")
        charge = basic.get("Charge")
        if type(charge) is not int or charge not in range(6):
            raise ValueError(f"invalid Charge={charge}")
        return nav, basic, charge

    def _send(self, action):
        value, pending, label = _COMMANDS[action]
        if self.estop.is_set() or self.done.is_set():
            raise RuntimeError("stopped or E-stop active")
        # Claim the chassis before writing. No retry or release after a lost reply.
        self.phase, self.error, self.submitted_at = "unknown", None, self.clock()
        try:
            body = request_charge(self.nodes.native, value)["PatrolDevice"]
            self.raw["2/24"] = self.clock(), body
            if (body["Type"], body["Command"]) != (2, 24) or not isinstance(body["Items"], dict):
                raise ValueError("invalid response")
            codes = [part[k] for part in (body, body["Items"]) for k in ("ErrorCode", "ErrCode") if k in part]
            if not codes or any(type(code) is not int for code in codes):
                raise ValueError("missing or invalid acknowledgement")
        except Exception as exc:
            raise RuntimeError(f"{label}指令回执未确认，机器人可能已开始移动，请现场检查：{exc}") from exc
        if any(codes):
            if action == "dock":
                self.phase = "failed"
            raise RuntimeError(f"{label}指令被拒绝 (2/24: {codes})")
        self.phase = pending
        if action != "dock":
            # A pre-ack idle report cannot confirm an exit or reset.
            self.submitted_at = self.clock()

    def _execute(self, action):
        if self.nodes._motion_command or self.nodes._active_motion:
            raise RuntimeError("底盘有其他运动指令，请先停止运动")
        nav, basic, charge = self._feedback()
        if nav:
            raise RuntimeError(f"native navigation not idle (Status={nav})")
        if action == "dock":
            if (basic.get("Version") != "PRO" or basic.get("MotionState") != 17
                    or basic.get("Sleep") != 0 or basic.get("ControlUsageMode") not in (0, 1) or charge
                    or any(type(basic.get(k)) is not int for k in ("MotionState", "Sleep", "ControlUsageMode"))):
                raise RuntimeError("direct docking requires awake, standing, idle Pro in manual/navigation mode")
            self.attempt, self.dock_observed, self.sample = 1, False, (None, [])
        elif action == "cancel":
            # Handheld docking has no local submission time. Use the robot's report.
            if self.busy and self.raw["1002/6"][0] <= self.submitted_at:
                raise RuntimeError("尚未收到上一条指令之后的新状态，未发送退桩指令")
            if charge == 3:
                self.phase, self.error, self.submitted_at = "exiting", None, self.clock()
                return
            if charge not in (1, 2):
                raise RuntimeError(f"当前状态不允许退桩 (Charge={charge})，未发送指令")
        elif action == "reset" and self.phase in ("docking", "verifying"):
            raise RuntimeError("cancel active motion first")
        self._send(action)

    def _has_current(self, sample, now):
        stamp, currents = sample
        return (stamp is not None and stamp >= self.submitted_at and 0 <= now - stamp <= _FRESH_S
                and sum(currents) * self.sign > 0)

    def _next_phase(self):
        nav, basic, charge = self._feedback()
        if self.raw["1002/6"][0] <= self.submitted_at:
            return self.phase
        if self.phase == "reset_request":
            return "idle" if nav == charge == 0 else self.phase
        if nav or charge >= 4:
            raise RuntimeError(f"回充状态异常 (Status={nav}, Charge={charge})，请现场检查")
        if charge == 3:
            return "exiting"
        if self.phase in _EXIT:
            if charge and self.phase == "exiting":
                raise RuntimeError(f"退桩中断 (Charge={charge})，请现场检查")
            return self.phase if charge else "idle"
        if type(basic.get("ControlUsageMode")) is not int or basic["ControlUsageMode"] not in (0, 1):
            raise RuntimeError("control mode change during direct docking")
        if charge == 0:
            # An idle report can precede the first sign of motion.
            if not self.dock_observed:
                return self.phase
            if self.phase not in _CHARGING:
                self.error = "机器人已回到空闲，充电未确认"
            return "ended"
        self.dock_observed = True
        if charge == 1:
            if self.phase in _CHARGING:
                raise RuntimeError("充电状态异常 (Charge=1)，请现场检查")
            return "docking"
        if self._has_current(self.sample, self.clock()):
            return "charging"
        return "evidence_lost" if self.phase in _CHARGING else "verifying"

    def tick(self):
        with self.lock:
            if self.busy and self.phase != "unknown":
                try:
                    self.phase = self._next_phase()
                except Exception as exc:
                    self.phase, self.error = "unknown", str(exc)
            return self.status()

    def status(self):
        sample, now, phase = self.sample, self.clock(), self.phase
        stamp, currents = sample
        if phase == "charging" and (now - self.raw["1002/6"][0] > _FRESH_S or not self._has_current(sample, now)):
            phase = "evidence_lost"
        result = {}
        if phase == "docking" and not self.dock_observed:
            result["message"] = "进桩指令已受理，尚未确认进桩"
        elif phase == "exiting":
            result["message"] = "机器人正在退桩"
        elif phase == "cancelled_request":
            received, body = self.raw["1002/6"]
            charge = body["Items"]["BasicStatus"]["Charge"]
            result["message"] = ("退桩指令已受理，等待机器人上报新状态" if received <= self.submitted_at
                                 else f"等待退桩完成，机器人仍上报 Charge={charge}")
        return dict(result, phase=phase, mode="direct", busy=self.busy, ready=self.ready, attempt=self.attempt,
                    error=self.error, currents_a=currents, battery_age_s=None if stamp is None else now - stamp,
                    reports={k: dict(age_s=now-t, raw=v) for k, (t, v) in self.raw.items()})

    def run(self):
        while not self.done.wait(0.5):
            try:
                self.publisher.publish(self.message(data=json.dumps(self.tick())))
            except Exception as exc:
                self.error = f"publish: {exc}"

    def dispatch(self, action, args):
        with self.lock:
            # Lifecycle calls can contain saved form parameters. Never move on startup.
            if action in ("info", "start"):
                return {"state": "ready", **self.status()}
            if action == "stop":
                return {"state": "busy" if self.busy else "idle", **self.status()}
            if action == "status":
                return self.status()
            if action not in _COMMANDS:
                raise ValueError(action)
            if not self.ready or not self.enabled:
                raise RuntimeError("auto_charge disabled or unavailable")
            peer = vars(self.nodes).get("navigation_charge")
            if peer is not None and peer.busy:
                raise RuntimeError("navigation_charge owns chassis")
            if self.phase in _EXIT or self.phase == "reset_request":
                raise RuntimeError("正在退桩或复位，未重复发送指令")
            if action == "dock":
                if self.busy:
                    raise RuntimeError("chassis busy")
                if self.estop.is_set():
                    raise RuntimeError("soft E-stop latched")
                if type(self.sign) is not int or self.sign not in (-1, 1):
                    raise ValueError("calibrate current_sign first")
                if args.get("confirm_at_dock", True) is not True or args.keys() - {"_tool_name", "confirm_at_dock"}:
                    raise ValueError("dock requires onsite confirmation and accepts no other parameters")
                self.attempt, self.raw = 0, {}
            if action == "reset" and args.get("confirm", True) is not True:
                raise ValueError("confirm=true required")
            try:
                self._execute(action)
            except Exception as exc:
                if action == "dock" and not self.busy:
                    self.phase = "failed"
                self.error = str(exc)
                raise RuntimeError(self.error) from exc
            return self.status()
