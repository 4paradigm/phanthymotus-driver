"""M20 Pro direct docking. The robot controls motion and reports its progress."""
import json
import threading
import time

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.basic_server import BasicServerClient, request_charge

# Wire value, phase after acknowledgement, operator-facing action.
_COMMANDS = {"dock": (1, "docking", "进桩"), "cancel": (0, "cancelled_request", "退桩"),
             "reset": (2, "reset_request", "复位")}
_EXIT = ("cancelled_request", "exiting")
_CHARGING = ("charging", "evidence_lost")
_FRESH_S = 3


def _ack_codes(body):
    items = body.get("Items")
    if not isinstance(items, dict):
        return []
    codes = [part[k] for part in (body, items) for k in ("ErrorCode", "ErrCode") if k in part]
    return codes if all(type(code) is int for code in codes) else []


class _ChargeRequest:
    """Use the native client's lock, connection and codec. Guard only this write."""

    def __init__(self, client, check):
        self.client, self.check, self.write_started = client, check, False

    def __getattr__(self, name):
        return getattr(self.client, name)

    def request(self, *args):
        if getattr(self.client, "enabled", True) is False:
            raise RuntimeError("basic_server disabled")
        if getattr(self.client.request, "__func__", None) is BasicServerClient.request:
            return BasicServerClient.request(self, *args)
        return self._send(self.client.request, *args)

    @property
    def _tcp(self):
        return self  # Never swap out the shared client's socket.

    def recv(self, size):
        return self.client._tcp.recv(size)

    def sendall(self, frame):
        self._send(self.client._tcp.sendall, frame)

    def _send(self, write, *args):
        self.check()
        self.write_started = True
        return write(*args)


class AutoCharge:
    def __init__(self, nodes, config, namespace, clock=time.monotonic):
        self.nodes, self.clock = nodes, clock
        sign = config.get("current_sign")
        self.sign = sign if type(sign) is int and sign in (-1, 1) else 0
        self.enabled = config.get("enabled") is True
        native = getattr(nodes, "native", None)
        self._client = native if self.enabled and isinstance(native, BasicServerClient) else None
        self.topic = f"/{namespace}/lynx_m20/auto_charge/state"
        self.lock = getattr(nodes, "_charge_controller_lock", None) or threading.RLock()
        self._lifecycle = threading.Lock()
        self.done, self.estop = threading.Event(), threading.Event()
        self.ready = self.dock_observed = False
        self.phase, self.error = "idle", None
        self.submitted_at = None
        self.attempt = 0
        self.raw = {}
        self.sample = None, []
        self._timer = None
        self._publish_error = None

    @property
    def _tracking(self):
        return self.phase not in ("idle", "ended", "failed")

    def _pending(self, command, stamp):
        # Native responses share the push cache. A prior idle push cannot
        # confirm the outcome of a newer command from another card.
        if self._client is None:
            return False
        ack, payload = self._client.report(*command)
        return (ack is not None and (stamp is None or stamp <= ack)
                and not any(_ack_codes(payload["PatrolDevice"])))

    def _external_charge(self):
        if self._client is None or self._tracking:
            return None
        stamp, payload = self._client.report(1002, 6)
        if self._pending((2, 24), stamp):
            return "pending"
        if not payload:
            return None
        try:
            charge = payload["PatrolDevice"]["Items"]["BasicStatus"]["Charge"]
        except (KeyError, TypeError):
            return None
        return "active" if type(charge) is int and charge in (1, 2, 3) else None

    @property
    def busy(self):
        return self._tracking or self._external_charge() is not None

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
        with self._lifecycle:
            if not self.enabled or self._timer is not None or self.done.is_set():
                return
            try:
                from rclpy.clock import Clock, ClockType

                # DriverBundle owns the battery plugin and starts it before this card.
                if self.nodes.battery._subscription is None:
                    raise RuntimeError("no BMS subscription")
                self._timer = self.nodes.robot.create_timer(
                    0.5, self._publish, clock=Clock(clock_type=ClockType.STEADY_TIME))
            except Exception as exc:
                self.error = f"回充卡启动失败：{exc}"
                raise
            self.ready, self.error = True, None

    def stop(self):
        # A pending TCP request holds the chassis lock. Signal it without waiting.
        with self._lifecycle:
            self.done.set()
            self.ready = False
            if self._timer is not None:
                self.nodes.robot.destroy_timer(self._timer)
                self._timer = None
        self._snapshot()  # Mark outstanding motion unknown if the chassis lock is available.

    def _battery_sample(self):
        # Read the existing BMS cache without registering or replacing a callback.
        if self._timer is None or not self.ready:
            return self.sample
        now = self.clock()
        data = self.nodes.battery.dispatch("query", {})
        if data["age_s"] is None:
            return None, []
        slots = data["slots"][:data["reported_slot_count"]]
        valid = not data["slot_count_issue"] and all(s["state"] in ("present", "placeholder") for s in slots)
        currents = [s["current_a"] for s in slots if s["state"] == "present"] if valid else []
        return now - data["age_s"], currents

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
            if self._tracking:
                self.phase = "unknown"
            raise RuntimeError("direct docking requires inactive E-stop")
        charge = basic.get("Charge")
        if type(charge) is not int or charge not in range(6):
            raise ValueError(f"invalid Charge={charge}")
        return nav, basic, charge

    def _check(self, action):
        peer = vars(self.nodes).get("navigation_charge")
        if peer is not None and peer.busy:
            raise RuntimeError("navigation_charge owns chassis")
        if self.nodes._motion_command or self.nodes._active_motion:
            raise RuntimeError("底盘有其他运动指令，请先停止运动")
        nav, basic, charge = self._feedback()
        if nav:
            raise RuntimeError(f"native navigation not idle (Status={nav})")
        if self._pending((1003, 1), self.raw["1002/7"][0]):
            raise RuntimeError("等待导航指令后的新状态，未发送回充指令")
        received = self.raw["1002/6"][0]
        if self._pending((2, 24), received) or (
                self._tracking and self.submitted_at is not None and received <= self.submitted_at):
            raise RuntimeError("尚未收到上一条指令之后的新状态，未发送回充指令")
        if action == "dock":
            if (basic.get("Version") != "PRO" or basic.get("MotionState") != 17
                    or basic.get("Sleep") != 0 or basic.get("ControlUsageMode") not in (0, 1) or charge
                    or any(type(basic.get(k)) is not int for k in ("MotionState", "Sleep", "ControlUsageMode"))):
                raise RuntimeError("direct docking requires awake, standing, idle Pro in manual/navigation mode")
        elif action == "cancel":
            if charge not in (1, 2, 3):
                raise RuntimeError(f"当前状态不允许退桩 (Charge={charge})，未发送指令")
        elif charge or (self._tracking and self.phase != "unknown"):
            raise RuntimeError("cancel active motion first")
        if self.estop.is_set() or self.done.is_set():
            raise RuntimeError("stopped or E-stop active")
        return charge

    def _begin(self, action):
        if self._check(action) == 3:
            raise RuntimeError("机器人正在退桩，未重复发送指令")
        # Once the write starts, a lost response means motion is possible.
        if action == "dock":
            self.attempt, self.dock_observed, self.sample = 1, False, (None, [])
        self.phase, self.error, self.submitted_at = "unknown", None, self.clock()

    def _execute(self, action):
        value, pending, label = _COMMANDS[action]
        # Reject unsafe calls before connecting, then recheck at the actual write.
        if self._check(action) == 3:
            self.phase, self.error, self.submitted_at = "exiting", None, None
            return
        request = _ChargeRequest(self.nodes.native, lambda: self._begin(action))
        try:
            body = request_charge(request, value)["PatrolDevice"]
            self.raw["2/24"] = self.clock(), body
            codes = _ack_codes(body)
            if (body["Type"], body["Command"]) != (2, 24) or not codes:
                raise ValueError("missing or invalid acknowledgement")
            if self.done.is_set() or self.estop.is_set():
                raise RuntimeError("stopped or E-stop active")
        except Exception as exc:
            if not request.write_started:
                raise
            raise RuntimeError(f"{label}指令回执未确认，机器人可能已开始移动，请现场检查：{exc}") from exc
        if any(codes):
            if action == "dock":
                self.phase = "failed"
            raise RuntimeError(f"{label}指令被拒绝 (2/24: {codes})")
        self.phase = pending
        if action != "dock":
            self.submitted_at = self.clock()  # Only a post-ack idle push confirms exit/reset.

    def _has_current(self, now):
        stamp, currents = self.sample
        return (stamp is not None and (self.submitted_at is None or stamp >= self.submitted_at)
                and 0 <= now - stamp <= _FRESH_S and sum(currents) * self.sign > 0)

    def _next_phase(self):
        nav, basic, charge = self._feedback()
        if self.submitted_at is not None and self.raw["1002/6"][0] <= self.submitted_at:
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
        if self.submitted_at is None and not charge:
            return "idle"
        if self.submitted_at is not None and (
                type(basic.get("ControlUsageMode")) is not int or basic["ControlUsageMode"] not in (0, 1)):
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
        if self._has_current(self.clock()):
            return "charging"
        return "evidence_lost" if self.phase in _CHARGING else "verifying"

    def tick(self):
        return self.status(advance=True)

    def status(self, *, advance=False):
        # Read BMS outside the chassis lock. Telemetry errors belong to status,
        # never to the reply of a successfully acknowledged command.
        try:
            sample, error = self._battery_sample(), None
        except Exception as exc:
            sample, error = (None, []), f"BMS: {exc}"
        result = self._snapshot(sample, advance=advance)
        if result is not None and not result["error"]:
            result["error"] = error or self._publish_error
        return result

    def _advance(self, external):
        if not self._tracking and external != "active":
            return
        # A gap in passive telemetry may recover. An uncertain write must stay guarded.
        if self.phase == "unknown" and self.submitted_at is not None:
            return
        if external == "active":
            self.raw.clear()
        if external == "active" or self.phase == "unknown":
            self.submitted_at, self.attempt, self.error = None, 0, None
        try:
            self.phase = self._next_phase()
        except Exception as exc:
            self.phase, self.error = "unknown", str(exc)

    def _snapshot(self, sample=None, *, advance=False):
        # Never wait for an outstanding TCP request in the ROS executor or Canvas lifecycle.
        if not self.lock.acquire(blocking=False):
            return None if advance else dict(ready=self.ready, busy=True, phase=self.phase, error=self.error)
        try:
            if sample is not None:
                self.sample = sample
            external = self._external_charge()
            if self.done.is_set():
                if self._tracking or external:
                    self.phase, self.error = "unknown", self.error or "shutdown: check dock onsite"
            elif advance:
                self._advance(external)
            return self._state(external)
        finally:
            self.lock.release()

    def _state(self, external=None):
        now, phase = self.clock(), self.phase
        stamp, currents = self.sample
        if phase == "charging" and (now - self.raw["1002/6"][0] > _FRESH_S or not self._has_current(now)):
            phase = "evidence_lost"
        result = {}
        if external == "pending":
            result["message"] = "已收到回充指令回执，等待机器人上报新状态"
        elif phase == "docking" and not self.dock_observed:
            result["message"] = "进桩指令已受理，尚未确认进桩"
        elif phase == "exiting":
            result["message"] = "机器人正在退桩"
        elif phase == "cancelled_request":
            received, body = self.raw["1002/6"]
            charge = body["Items"]["BasicStatus"]["Charge"]
            result["message"] = ("退桩指令已受理，等待机器人上报新状态" if received <= self.submitted_at
                                 else f"等待退桩完成，机器人仍上报 Charge={charge}")
        return dict(result, phase=phase, mode="direct", busy=self._tracking or external is not None,
                    ready=self.ready, attempt=self.attempt, error=self.error,
                    currents_a=currents, battery_age_s=None if stamp is None else now - stamp,
                    reports={k: dict(age_s=now-t, raw=v) for k, (t, v) in self.raw.items()})

    def _publish(self):
        if not self.ready:
            return
        try:
            state = self.tick()
            if state is not None and not self.done.is_set():
                self.publisher.publish(self.message(data=json.dumps(state)))
                self._publish_error = None
        except Exception as exc:
            self._publish_error = f"publish: {exc}"

    def dispatch(self, action, args):
        # Canvas lifecycle calls never move the robot or wait on TCP.
        if action in ("info", "start", "stop"):
            state = "idle" if action == "stop" or self.done.is_set() else "ready"
            if state == "ready" and not self.ready and self.error:
                state = "error"
            return {"state": state, **self._snapshot()}
        if action == "status":
            return self.status()
        with self.lock:
            if action not in _COMMANDS:
                raise ValueError(action)
            if not self.ready or not self.enabled:
                raise RuntimeError("auto_charge disabled or unavailable")
            if self.phase in _EXIT or self.phase == "reset_request":
                raise RuntimeError("正在退桩或复位，未重复发送指令")
            if action == "dock":
                if self._tracking:
                    raise RuntimeError("chassis busy")
                if not self.sign:
                    raise ValueError("calibrate current_sign first")
                if args.get("confirm_at_dock", True) is not True or args.keys() - {"_tool_name", "confirm_at_dock"}:
                    raise ValueError("dock requires onsite confirmation and accepts no other parameters")
                self.attempt, self.raw = 0, {}
            if action == "reset" and args.get("confirm", True) is not True:
                raise ValueError("confirm=true required")
            try:
                self._execute(action)
            except Exception as exc:
                if action == "dock" and not self._tracking:
                    self.phase = "failed"
                self.error = str(exc)
                raise RuntimeError(self.error) from exc
            return self._state()
