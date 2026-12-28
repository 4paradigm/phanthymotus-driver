"""M20 Pro reflector-relative direct docking controller (no map goal)."""
import json
import threading
import time

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.battery import _decode_slot


class Rejected(RuntimeError):
    pass


class AutoCharge:
    def __init__(self, nodes, config, namespace, clock=time.monotonic):
        self.nodes, self.clock = nodes, clock
        self.sign = config.get("current_sign")
        self.enabled = config.get("enabled") is True
        self.topic = f"/{namespace}/lynx_m20/auto_charge/state"
        self.lock = getattr(nodes, "_charge_controller_lock", threading.RLock())
        self.done = threading.Event()
        self.estop = threading.Event()
        self.ready = self.busy = False
        self.phase = "idle"
        self.mode = "direct"
        self.submitted_at = None
        self.dock_observed = False
        self.error = None
        self.raw = {}
        self.sample = (None, [])
        self.attempt = 0
        self.worker = self.publisher = None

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
        if not self.enabled or self.worker:
            return
        from drdds.msg import BatteryData
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.subscription = self.nodes.robot.create_subscription(
            BatteryData, self.nodes.config["topics"].get("battery", "/BATTERY_DATA"),
            self.observe, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()
        self.ready = True

    def stop(self):
        self.done.set()
        with self.lock:
            self.ready = False
            if self.phase in ("docking", "verifying"):
                self.phase, self.error = "unknown", "shutdown: check dock onsite"
        if self.worker:
            self.worker.join()

    def observe(self, msg):
        slots = [_decode_slot(i, s) for i, s in enumerate(msg.data)]
        currents = [s["current_a"] for s in slots if s["state"] == "present"]
        if len(slots) > 2 or any(s["state"] not in ("present", "placeholder") for s in slots):
            currents = []
        self.sample = self.clock(), currents

    def read(self, typ, cmd, payload=None):
        reply = self.nodes.native.request(typ, cmd, payload)
        body = reply["PatrolDevice"]
        data = body["Items"]
        self.raw[f"{typ}/{cmd}"] = self.clock(), body
        if (body["Type"], body["Command"]) != (typ, cmd) or not isinstance(data, dict):
            raise ValueError("invalid response")
        codes = [part[key] for part in (body, data) for key in ("ErrorCode", "ErrCode") if key in part]
        if any(type(code) is not int for code in codes):
            raise ValueError("invalid result code")
        if any(codes):
            raise Rejected(f"{typ}/{cmd}: {codes}")
        if not codes:
            raise ValueError("missing acknowledgement")
        return data

    def pushed(self, typ, cmd):
        stamp, payload = self.nodes.native.report(typ, cmd)
        now = self.clock()
        if stamp is None or not 0 <= now - stamp <= 3:
            raise RuntimeError(f"stale or missing push {typ}/{cmd}")
        body = payload["PatrolDevice"]
        if (body["Type"], body["Command"]) != (typ, cmd) or not isinstance(body["Items"], dict):
            raise ValueError("invalid pushed report")
        self.raw[f"{typ}/{cmd}"] = stamp, body
        return body["Items"]

    def basic(self):
        return self.pushed(1002, 6)["BasicStatus"]

    @staticmethod
    def charge(basic):
        value = basic.get("Charge")
        if type(value) is not int or value not in range(6):
            raise ValueError("invalid Charge")
        return value

    def navigation(self):
        value = self.pushed(1002, 7)["NavStatus"]["Status"]
        if type(value) is not int or value not in (0, 1, 2, 3, 4, 5, 255):
            raise ValueError("invalid Status")
        return value

    def submit_direct(self):
        # Direct docking operates on the vendor reflector-relative docking controller,
        # not the map-localization pose. Never silently fall back between modes.
        if self.navigation() != 0:
            raise RuntimeError("native navigation not idle")
        basic = self.basic()
        if (basic.get("Version") != "PRO" or basic.get("MotionState") != 17
                or basic.get("HES") != 0 or basic.get("Sleep") != 0
                or basic.get("ControlUsageMode") not in (0, 1) or basic.get("Charge") != 0
                or any(type(basic.get(k)) is not int for k in
                       ("MotionState", "HES", "Sleep", "ControlUsageMode", "Charge"))):
            raise RuntimeError("direct docking requires awake, standing, idle Pro in manual/navigation mode without E-stop")
        if self.estop.is_set() or self.done.is_set():
            raise RuntimeError("stopped")
        self.attempt = 1
        self.dock_observed = False
        self.phase, self.busy, self.error = "docking", True, None
        self.sample = None, []
        self.submitted_at = self.clock()
        self.read(2, 24, {"Charge": 1})

    def cancel(self):
        # A handheld controller can start charging without a local dock request.
        # Only locally pending commands require a report newer than submission.
        if self.phase in ("cancelled_request", "exiting"):
            raise RuntimeError("已在等待退桩完成，未重复发送指令，请检查机器人状态")
        if self.phase == "reset_request":
            raise RuntimeError("充电控制器正在复位，未发送退桩指令")
        sent = False
        try:
            if self.nodes._motion_command or self.nodes._active_motion:
                raise RuntimeError("底盘有其他运动指令，请先停止运动")
            if self.navigation() != 0:
                raise RuntimeError("导航未空闲，无法退桩")
            basic = self.basic()
            if self.estop.is_set() or type(basic.get("HES")) is not int or basic["HES"] != 0:
                if self.busy:
                    self.phase = "unknown"
                raise RuntimeError("急停已触发或状态未知 (E-stop)")
            if self.done.is_set():
                raise RuntimeError("充电控制器已停止")
            charge = self.charge(basic)
            if self.busy and self.submitted_at is not None and self.raw["1002/6"][0] <= self.submitted_at:
                raise RuntimeError("尚未收到上一条指令之后的新状态，未发送退桩指令")
            if charge == 0:
                raise RuntimeError("机器人上报空闲 (Charge=0)，未发送退桩指令")
            if charge not in (1, 2, 3):
                raise RuntimeError(f"无法确认充电状态 (Charge={charge})，请现场检查")

            # Claim the chassis before writing. A lost reply cannot rule out motion.
            self.busy, self.phase, self.error = True, "unknown", None
            self.submitted_at = self.clock()
            if charge != 3:
                sent = True
                self.read(2, 24, {"Charge": 0})
                self.submitted_at = self.clock()
            self.phase = "exiting" if charge == 3 else "cancelled_request"
            return "机器人正在退桩，未重复发送指令" if charge == 3 else "退桩指令已受理，等待机器人上报空闲"
        except Exception as exc:
            if sent and not isinstance(exc, Rejected):
                self.error = f"退桩指令回执未确认，机器人可能已开始移动，请现场检查：{exc}"
            else:
                self.error = f"取消充电失败：{exc}"
            raise RuntimeError(self.error) from exc

    def tick(self):
        with self.lock:
            if self.estop.is_set() and self.busy:
                self.phase, self.error = "unknown", "soft_estop"
            if not self.busy or self.phase == "unknown":
                return
            try:
                nav = self.navigation()
                basic = self.basic()
                if type(basic.get("HES")) is not int or basic["HES"] != 0:
                    raise RuntimeError("急停已触发或状态未知 (E-stop)")
                charge = self.charge(basic)
                if self.raw["1002/6"][0] <= self.submitted_at:
                    return
                if self.phase == "reset_request":
                    if nav == 0 and charge == 0:
                        self.phase, self.busy = "idle", False
                    return
                if nav != 0 or charge >= 4:
                    raise RuntimeError(f"回充状态异常 (Status={nav}, Charge={charge})，请现场检查")
                # Exit can be initiated from the handheld controller in any phase.
                if charge == 3:
                    self.phase, self.error = "exiting", None
                    return
                if self.phase in ("cancelled_request", "exiting"):
                    if charge == 0:
                        self.phase, self.busy = "idle", False
                    elif self.phase == "exiting":
                        raise RuntimeError(f"退桩中断 (Charge={charge})，请现场检查")
                    return
                if (type(basic.get("ControlUsageMode")) is not int
                        or basic["ControlUsageMode"] not in (0, 1)):
                    raise RuntimeError("control mode change during direct docking")
                if charge == 0:
                    # Idle may precede the first sign of motion. Only a previously
                    # observed docking/charging cycle can have ended here.
                    if self.dock_observed:
                        if self.phase not in ("charging", "evidence_lost"):
                            self.error = "机器人已回到空闲，充电未确认"
                        self.phase, self.busy = "ended", False
                    return
                self.dock_observed = True
                stamp, currents = self.sample
                evidence = (stamp is not None and self.clock() - stamp <= 3
                            and currents and sum(currents) * self.sign > 0)
                if self.phase in ("charging", "evidence_lost"):
                    if charge != 2:
                        raise RuntimeError(f"充电状态异常 (Charge={charge})，请现场检查")
                    self.phase = "charging" if evidence else "evidence_lost"
                    return
                self.phase = "docking" if charge == 1 else ("charging" if evidence else "verifying")
            except Exception as exc:
                self.error = str(exc)
                self.phase = "unknown"

    def status(self, message=None):
        stamp, currents = self.sample
        now = self.clock()
        phase = self.phase
        if phase == "charging":
            report_time = self.raw["1002/6"][0]
            if (stamp is None or now - min(stamp, report_time) > 3
                    or not currents or sum(currents) * self.sign <= 0):
                phase = "evidence_lost"
        result = dict(phase=phase, mode=self.mode, busy=self.busy, ready=self.ready, attempt=self.attempt,
                      error=self.error, currents_a=currents,
                      battery_age_s=None if stamp is None else now - stamp,
                      reports={k: dict(age_s=now-t, raw=v) for k, (t, v) in self.raw.items()})
        if message is None and phase == "docking" and not self.dock_observed:
            message = "进桩指令已受理，尚未确认进桩"
        if message is None and phase == "exiting":
            message = "机器人正在退桩"
        if message is None and phase == "cancelled_request":
            charge = self.raw["1002/6"][1]["Items"]["BasicStatus"]["Charge"]
            message = f"等待退桩完成，机器人仍上报 Charge={charge}"
        return {"message": message, **result} if message else result

    def run(self):
        while not self.done.wait(0.5):
            self.tick()
            try:
                self.publisher.publish(self.message(data=json.dumps(self.dispatch("status", {}))))
            except Exception as exc:
                self.error = f"publish: {exc}"

    def dispatch(self, action, args):
        with self.lock:
            # Canvas lifecycle start may carry the saved action parameters. It
            # must only acknowledge readiness, never submit a docking command.
            if action in ("info", "start"):
                return {"state": "ready", **self.status()}
            if action == "stop":
                return {"state": "idle" if not self.busy else "busy", **self.status()}
            if action == "status":
                return self.status()
            if not self.ready or not self.enabled:
                raise RuntimeError("auto_charge disabled or unavailable")
            peer = vars(self.nodes).get("navigation_charge")
            if peer is not None and peer.busy:
                raise RuntimeError("navigation_charge owns chassis")
            if action == "cancel":
                message = self.cancel()
                return self.status(message)
            elif action == "reset":
                if args.get("confirm", True) is not True:
                    raise ValueError("confirm=true required")
                if (self.phase in ("docking", "verifying", "cancelled_request", "exiting")
                        or self.nodes._motion_command or self.nodes._active_motion
                        or self.navigation() != 0):
                    raise RuntimeError("cancel active motion first")
                if self.estop.is_set() or self.basic().get("HES") != 0:
                    raise RuntimeError("E-stop active")
                self.busy, self.phase = True, "unknown"
                self.read(2, 24, {"Charge": 2})
                self.submitted_at = self.clock()
                self.phase = "reset_request"
            elif action == "dock":
                if self.busy or self.nodes._motion_command or self.nodes._active_motion:
                    raise RuntimeError("chassis busy")
                if type(self.sign) is not int or self.sign not in (-1, 1):
                    raise ValueError("calibrate current_sign first")
                if args.get("confirm_at_dock", True) is not True:
                    raise ValueError("confirm_at_dock=true required from onsite operator")
                if args.keys() - {"_tool_name", "confirm_at_dock"}:
                    raise ValueError("dock does not accept timeout, coordinates or retries")
                if self.estop.is_set():
                    raise RuntimeError("soft E-stop latched")
                self.attempt, self.raw = 0, {}
                self.submitted_at = None
                try:
                    self.submit_direct()
                except Exception as exc:
                    # Only an explicit rejection rules out motion after submission.
                    if isinstance(exc, Rejected):
                        self.busy = False
                    self.phase = "unknown" if self.busy else "failed"
                    self.error = (f"进桩指令回执未确认，机器人可能已开始移动，请现场检查：{exc}"
                                  if self.busy else f"进桩失败：{exc}")
                    raise RuntimeError(self.error) from exc
                return self.status()
            else:
                raise ValueError(action)
            return self.status()
