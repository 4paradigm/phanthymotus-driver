"""M20 Pro map-navigation charging controller. All native writes are serialized."""
import json
import math
import threading
import time

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.battery import _decode_slot


class Rejected(RuntimeError):
    pass


def parameters(args):
    def integer(key, default, low, high):
        value = args.get(key, default)
        if type(value) is not int or not low <= value <= high:
            raise ValueError(key)
        return value

    def coordinate(key, default=None):
        value = args.get(key, default)
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(key)
        return value

    gait = args.get("gait", "agile_flat")
    if gait not in ("agile_flat", "agile_stairs"):
        raise ValueError("gait")
    goal = dict(Value=0, PointInfo=3, MapID=integer("map_id", 0, 0, 2147483647),
                PosX=coordinate("x"), PosY=coordinate("y"), PosZ=coordinate("z", 0),
                AngleYaw=coordinate("yaw"), Speed=integer("speed", 0, 0, 2),
                Gait=0x3002 if gait == "agile_flat" else 0x3003,
                Manner=0, ObsMode=0, NavMode=1)
    return goal, integer("timeout", 180, 5, 1800), integer("retries", 0, 0, 3)


class NavigationCharge:
    def __init__(self, nodes, config, namespace, clock=time.monotonic):
        self.nodes, self.clock = nodes, clock
        self.sign = config.get("current_sign")
        self.enabled = config.get("enabled") is True
        self.topic = f"/{namespace}/lynx_m20/navigation_charge/state"
        self.lock = getattr(nodes, "_charge_controller_lock", threading.RLock())
        self.done = threading.Event()
        self.estop = threading.Event()
        self.ready = self.busy = False
        self.phase = "idle"
        self.submitted_at = None
        self.error = None
        self.raw = {}
        self.sample = (None, [])
        self.attempt = 0
        self.worker = self.publisher = None

    def get_tool(self):
        fields = {k: {"type": "number"} for k in ("x", "y", "z", "yaw")}
        fields.update(gait={"type": "string", "enum": ["agile_flat", "agile_stairs"]})
        for k, low, high in (("speed", 0, 2), ("map_id", 0, 2147483647),
                             ("timeout", 5, 1800), ("retries", 0, 3)):
            fields[k] = {"type": "integer", "minimum": low, "maximum": high}
        return tool("navigation_charge", "actuator", "M20 Pro autonomous docking",
                    action_schema({"status": ([], "Read phase and evidence ages"),
                                   "navigate_to_dock": (list(fields)+["confirm_navigation"], "Navigate to surveyed charge point with onsite confirmation"),
                                   "cancel": ([], "Cancel navigation then exit dock if needed"),
                                   "reset": (["confirm"], "Force charging reset")},
                                  {**fields, "confirm": {"type": "boolean"},
                                   "confirm_navigation": {"type": "boolean"}}),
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
            if self.phase in ("retry", "navigating", "docking", "verifying"):
                self.phase, self.error = "unknown", "shutdown: check robot onsite"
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

    def submit(self):
        items = self.pushed(1002, 7)
        loc = items.get("LocationStatus", {})
        basic = self.basic()
        if (items["NavStatus"].get("Status") != 0 or type(items["NavStatus"].get("Status")) is not int
                or type(loc.get("Location")) is not int or loc["Location"] != 0
                or any(type(loc.get(k)) not in (int, float) or not math.isfinite(loc[k]) for k in ("PosX", "PosY", "Yaw"))):
            raise RuntimeError("valid map localization and idle navigation required")
        if (basic.get("Version") != "PRO" or basic.get("MotionState") != 17
                or basic.get("HES") != 0 or basic.get("Sleep") != 0
                or basic.get("ControlUsageMode") != 1 or basic.get("Charge") != 0
                or any(type(basic.get(k)) is not int for k in
                       ("MotionState", "HES", "Sleep", "ControlUsageMode", "Charge"))):
            raise RuntimeError("awake standing Pro in navigation mode required")
        if self.clock() >= self.deadline:
            self.phase, self.busy = "timeout", False
            return
        if self.estop.is_set() or self.done.is_set():
            raise RuntimeError("stopped")
        self.attempt += 1
        self.phase, self.busy, self.error = "navigating", True, None
        self.sample = None, []
        self.submitted_at = self.clock()
        try:
            self.read(1003, 1, self.goal)
        except Rejected as exc:
            self.error = str(exc)
            self.busy = self.attempt <= self.retries
            self.phase = "retry" if self.busy else "failed"
        except Exception as exc:
            self.phase, self.error = "unknown", str(exc)

    def cancel(self, reason):
        if self.phase == "retry":
            self.phase, self.busy = reason, False
            return
        try:
            if self.estop.is_set() or self.basic().get("HES") != 0:
                raise RuntimeError("E-stop active")
            self.read(1004, 1)
            charge = self.charge()
            if charge in (1, 2):
                self.read(2, 24, {"Charge": 0})
            elif charge not in (0, 3):
                raise RuntimeError("unknown dock condition")
            self.phase = reason
            self.submitted_at = self.clock()
            self.busy = True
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
                if self.phase == "retry":
                    self.submit()
                    return
                nav = self.navigation()
                basic = self.basic()
                if basic.get("HES") != 0 or basic.get("ControlUsageMode") != 1:
                    raise RuntimeError("E-stop or external mode change")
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
                if nav == 255 or charge >= 3:
                    raise RuntimeError(f"unexpected Status={nav}, Charge={charge}")
                self.phase = ("navigating", "docking", "verifying")[charge]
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
        return dict(phase=phase, busy=self.busy, ready=self.ready, attempt=self.attempt,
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
            # Canvas lifecycle start may include stored business parameters.
            # It must never submit a navigation goal, even if confirmed.
            if action in ("info", "start"):
                return {"state": "ready", **self.status()}
            if action == "stop":
                return {"state": "idle" if not self.busy else "busy", **self.status()}
            if action == "status":
                return self.status()
            if not self.ready or not self.enabled:
                raise RuntimeError("navigation_charge disabled or unavailable")
            peer = vars(self.nodes).get("auto_charge")
            if peer is not None and peer.busy:
                raise RuntimeError("auto_charge owns chassis")
            if action == "cancel":
                if self.busy:
                    self.cancel("cancelled_request")
            elif action == "reset":
                if args.get("confirm") is not True:
                    raise ValueError("confirm=true required")
                if (self.phase in ("navigating", "docking", "verifying", "retry")
                        or self.nodes._motion_command or self.nodes._active_motion
                        or self.navigation() != 0):
                    raise RuntimeError("cancel navigation first")
                self.busy, self.phase = True, "unknown"
                self.read(2, 24, {"Charge": 2})
                self.estop.clear()
                self.submitted_at = self.clock()
                self.phase = "reset_request"
            elif action == "navigate_to_dock":
                if self.busy or self.nodes._motion_command or self.nodes._active_motion:
                    raise RuntimeError("chassis busy")
                if type(self.sign) is not int or self.sign not in (-1, 1):
                    raise ValueError("calibrate current_sign first")
                if args.get("confirm_navigation") is not True:
                    raise ValueError("confirm_navigation=true required from onsite operator")
                self.goal, timeout, self.retries = parameters(args)
                if self.estop.is_set():
                    raise RuntimeError("soft E-stop latched")
                self.deadline = self.clock() + timeout
                self.attempt, self.raw = 0, {}
                self.submitted_at = None
                try:
                    self.submit()
                except Exception as exc:
                    self.error = str(exc)
                    self.phase = "unknown" if self.busy else "failed"
            else:
                raise ValueError(action)
            return self.status()
