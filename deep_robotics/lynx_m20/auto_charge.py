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
        self.error = None
        self.raw = {}
        self.sample = (None, [])
        self.attempt = 0
        self.worker = self.publisher = None

    def get_tool(self):
        return tool("auto_charge", "actuator", "M20 Pro reflector-relative direct docking",
                    action_schema({"dock": (["confirm_at_dock", "timeout"], "Direct dock: onsite operator confirms dock proximity, clear path and exclusive control"),
                                   "cancel": ([], "Exit direct dock if safe"),
                                   "reset": (["confirm"], "Force charging reset"),
                                   "status": ([], "Read phase and evidence ages")},
                                  {"timeout": {"type": "integer", "minimum": 5, "maximum": 1800},
                                   "confirm": {"type": "boolean"},
                                   "confirm_at_dock": {"type": "boolean"}}),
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

    def charge(self):
        value = self.basic()["Charge"]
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
        if self.estop.is_set() or self.done.is_set() or self.clock() >= self.deadline:
            raise RuntimeError("stopped or timeout")
        self.attempt = 1
        self.phase, self.busy, self.error = "docking", True, None
        self.sample = None, []
        self.submitted_at = self.clock()
        try:
            self.read(2, 24, {"Charge": 1})
        except Rejected as exc:
            self.phase, self.busy, self.error = "failed", False, str(exc)
        except Exception as exc:
            # An unacknowledged request may already have initiated motion. Do not retry,
            # issue a blind exit, or release the local chassis guard.
            self.phase, self.error = "unknown", str(exc)

    def cancel(self, reason):
        try:
            if self.estop.is_set() or self.navigation() != 0:
                raise RuntimeError("unsafe direct cancellation; check onsite")
            basic = self.basic()
            if type(basic.get("HES")) is not int or basic["HES"] != 0:
                raise RuntimeError("E-stop active or unknown")
            charge = basic.get("Charge")
            if type(charge) is not int or charge not in range(6):
                raise ValueError("invalid Charge")
            if self.submitted_at is None or self.raw["1002/6"][0] <= self.submitted_at:
                raise RuntimeError("no fresh post-start dock status")
            if charge == 0:
                raise RuntimeError("idle report cannot confirm pending direct start cancelled")
            if charge in (1, 2):
                self.read(2, 24, {"Charge": 0})
            elif charge != 3:
                raise RuntimeError("unknown dock condition")
            self.phase, self.busy = reason, True
            self.submitted_at = self.clock()
        except Exception as exc:
            self.phase, self.busy = "unknown", True
            self.error = f"{self.error or reason}: cancel failed: {exc}"

    def tick(self):
        with self.lock:
            if self.estop.is_set() and self.busy:
                self.phase, self.error = "unknown", "soft_estop"
            if not self.busy or self.phase == "unknown":
                return
            try:
                if self.phase in ("cancelled_request", "timeout", "reset_request", "failed", "shutdown"):
                    if self.navigation() == 0 and self.charge() == 0:
                        if self.raw["1002/6"][0] <= self.submitted_at:
                            return
                        self.busy = False
                        if self.phase in ("cancelled_request", "reset_request"):
                            self.phase = "idle"
                    return
                if self.phase not in ("charging", "ended", "evidence_lost") and self.clock() >= self.deadline:
                    self.cancel("timeout")
                    return
                nav = self.navigation()
                basic = self.basic()
                if (nav != 0 or type(basic.get("HES")) is not int or basic["HES"] != 0
                        or type(basic.get("ControlUsageMode")) is not int
                        or basic["ControlUsageMode"] not in (0, 1)):
                    raise RuntimeError("external navigation, mode change or E-stop during direct docking")
                charge = basic.get("Charge")
                if type(charge) is not int or charge not in range(6):
                    raise ValueError("invalid Charge")
                if self.raw["1002/6"][0] <= self.submitted_at:
                    return
                stamp, currents = self.sample
                evidence = (stamp is not None and self.clock() - stamp <= 3
                            and currents and sum(currents) * self.sign > 0)
                if self.phase in ("charging", "evidence_lost"):
                    self.phase = "charging" if evidence else "evidence_lost"
                    if charge != 2:
                        self.phase = "ended"
                        self.busy = charge != 0 or nav != 0
                    return
                if self.phase == "ended":
                    self.busy = charge != 0 or nav != 0
                    return
                if self.clock() >= self.deadline:
                    self.cancel("timeout")
                    return
                if charge >= 3:
                    raise RuntimeError(f"unexpected Status={nav}, Charge={charge}")
                self.phase = ("docking", "docking", "verifying")[charge]
                if charge == 2 and evidence:
                    self.phase = "charging"
            except Exception as exc:
                self.error = str(exc)
                self.phase = "unknown"

    def status(self):
        stamp, currents = self.sample
        now = self.clock()
        phase = self.phase
        if phase == "charging":
            report_time = self.raw["1002/6"][0]
            if (stamp is None or now - min(stamp, report_time) > 3
                    or not currents or sum(currents) * self.sign <= 0):
                phase = "evidence_lost"
        return dict(phase=phase, mode=self.mode, busy=self.busy, ready=self.ready, attempt=self.attempt,
                    error=self.error, currents_a=currents,
                    battery_age_s=None if stamp is None else now - stamp,
                    reports={k: dict(age_s=now-t, raw=v) for k, (t, v) in self.raw.items()})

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
                if self.busy:
                    self.cancel("cancelled_request")
            elif action == "reset":
                if args.get("confirm") is not True:
                    raise ValueError("confirm=true required")
                if (self.phase in ("docking", "verifying")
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
                if args.get("confirm_at_dock") is not True:
                    raise ValueError("confirm_at_dock=true required from onsite operator")
                if args.keys() - {"_tool_name", "confirm_at_dock", "timeout"}:
                    raise ValueError("dock does not accept coordinates or retries")
                timeout = args.get("timeout", 180)
                if type(timeout) is not int or not 5 <= timeout <= 1800:
                    raise ValueError("timeout")
                if self.estop.is_set():
                    raise RuntimeError("soft E-stop latched")
                self.deadline = self.clock() + timeout
                self.attempt, self.raw = 0, {}
                self.submitted_at = None
                try:
                    self.submit_direct()
                except Exception as exc:
                    self.error, self.phase = str(exc), "unknown" if self.busy else "failed"
            else:
                raise ValueError(action)
            return self.status()
