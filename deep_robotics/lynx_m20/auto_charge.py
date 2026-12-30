"""M20 Pro direct docking. The robot controls motion and reports its progress."""
import json
import threading
import time
from concurrent.futures import Future, InvalidStateError, TimeoutError
from uuid import uuid4

from common.snapshot_archive import acp_notify
from common.vendor_runtime import action_schema, tool

# Wire value, phase after acknowledgement, operator-facing action.
_COMMANDS = {"dock": (1, "docking", "进桩"), "cancel": (0, "cancelled_request", "退桩"),
             "reset": (2, "reset_request", "复位")}
_EXIT = ("cancelled_request", "exiting")
_CHARGING = ("charging", "evidence_lost")
_IDLE = ("idle", "ended", "failed")
_CONTROLLER_FRESH_S = 3
_DOCK_START_TIMEOUT_S = 60
_EXIT_TIMEOUT_S = 60
_STOP_NOTICE = "画布 stop 不会停止底盘运动。需退桩时请先确认后方净空，再调用 cancel。"
_NAV_INACTIVE = (0, 4)  # M20 NavStatus: idle or navigation completed.
_ESTOP_ERROR = "stopped or E-stop active"


# Notification budget only. Leave time for HTTP delivery before Core's fallback.
_NOTIFY_WAIT_S = 180


class _DockId(str):
    """The runtime passes this exact marked string back after writing the receipt."""
    response_mark = "m20_dock"

    def __new__(cls):
        key = super().__new__(cls, "m20_dock_" + uuid4().hex)
        key.outcome = Future()
        return key

    def finish(self, status, phase, message):
        try:
            self.outcome.set_result((status, {"phase": phase, "message": message}))
        except InvalidStateError:
            pass  # A concurrent shutdown or terminal sample already won.

    def notify(self):
        try:
            status, result = self.outcome.result(timeout=_NOTIFY_WAIT_S)
        except TimeoutError:
            status, result = "error", {"message": "等待充电确认超时，请核查状态流。未发送停车或退桩指令。"}
        acp_notify(str(self), status, result, "auto_charge")


class FeedbackGap(RuntimeError):
    """A controller report has expired or is missing after disconnect."""


def _ack_codes(body):
    items = body.get("Items")
    if not isinstance(items, dict):
        return []
    codes = [part[k] for part in (body, items) for k in ("ErrorCode", "ErrCode") if k in part]
    return codes if all(type(code) is int for code in codes) else []


class ChargingController:
    """Shared Pro command checks, feedback and chassis interlock. No tool registration."""

    def __init__(self, nodes, config, clock=time.monotonic, *, battery=None):
        self._dock_id = None
        self.battery = battery
        self.nodes, self.clock = nodes, clock
        # Older deployments may explicitly disable both cards.
        self.direct_allowed = config.get("enabled", True) is True
        self.enabled = config.get("enabled", config.get("legacy_enabled")) is True and nodes.native.enabled
        sign = config.get("current_sign")
        self.sign = sign if type(sign) is int and sign in (-1, 1) else 0
        self.native = nodes.native
        self.lock = nodes.chassis_command_lock
        self.done, self.estop = threading.Event(), threading.Event()
        self._stop_lock = threading.Lock()
        self._stopped_at = None
        self.ready = self.dock_observed = False
        self.phase, self.attempt, self.raw = "idle", 0, {}
        self._recover_at = None
        self._logged_phase = "idle"
        self._logged_charging = False
        self.sample = None, []
        self._baseline = None
        self._capacity = ()
        self.monitoring = False
        self.start_error = self.publish_error = None
        self.submitted_at = self.error = None
        self._resume_phase = None

    def start_monitoring(self):
        # A missing BMS subscription must not disable guarded exit.
        self.ready = self.battery is not None and self.battery.subscribed
        self.monitoring = True
        self.done.clear()
        self.start_error = None if self.ready else "无 BMS 订阅，仅允许退桩"

    def stop_monitoring(self):
        self.done.set()
        pending = self._dock_id
        if pending is not None:
            pending.finish("error", "unknown", "充电监控已停止，未确认充电")
        self.monitoring = self.ready = False

    def _pending(self, command, stamp):
        # A newer acknowledgement invalidates idle reports from before that command.
        ack, reply = self.native.report(*command)
        return (ack is not None and (stamp is None or stamp <= ack)
                and not any(_ack_codes(reply["PatrolDevice"])))

    def _activity(self):
        if self.phase not in _IDLE:
            return self.phase
        # External docking is visible even before this unit is calibrated for dock commands.
        if not self.native.enabled:
            return None
        stamp, push = self.native.report(1002, 6)
        if self._pending((2, 24), stamp):
            return "pending"
        if push is None:
            return None
        try:
            charge = push["PatrolDevice"]["Items"]["BasicStatus"]["Charge"]
        except (KeyError, TypeError):
            return None
        if type(charge) is not int or charge not in (1, 2, 3):
            return None
        # Never interpret lost contact during external docking as permission to move.
        if stamp is None or not 0 <= self.clock() - stamp <= _CONTROLLER_FRESH_S:
            return "stale_external"
        return "external"

    @property
    def busy(self):
        return self._activity() is not None

    def _battery_sample(self):
        data = self.battery.snapshot()
        if data["age_s"] is None:
            return None, []
        count = data["reported_slot_count"]
        if data["slot_count_issue"] or type(count) is not int or count <= 0:
            return data["received_at_monotonic"], []
        slots = data["slots"][:count]
        valid = len(slots) == count and all(s["state"] in ("present", "placeholder") for s in slots)
        currents = [s["current_a"] for s in slots if s["state"] == "present"] if valid else []
        stamp = data["received_at_monotonic"]
        capacity = tuple(slot.get("remaining_capacity_ah") if slot["state"] == "present" else None for slot in slots)
        return stamp, currents, capacity

    def _observe_current(self, capacity):
        stamp, currents = self.sample
        if self.sign:
            return
        if not currents or stamp is None or not 0 <= self.clock() - stamp <= self.battery.stale_after_s:
            self._baseline = None
            return
        if self.submitted_at is not None and stamp <= self.submitted_at:
            return
        values = [v for v in capacity if v is not None]
        if len(values) != len(currents) or not all(currents) or not (all(i > 0 for i in currents) or all(i < 0 for i in currents)):
            self._baseline = None
            return
        direction = 1 if currents[0] > 0 else -1
        previous = self._baseline
        self._baseline = stamp, capacity, direction
        if previous and 0 < stamp - previous[0] <= self.battery.stale_after_s and previous[2] == direction:
            old = previous[1]
            if (len(old) == len(capacity) and all((a is None) == (b is None) for a, b in zip(old, capacity))
                    and all(b >= a for a, b in zip(old, capacity) if a is not None) and capacity != old):
                self.sign = direction

    def _report(self, cmd, field):
        stamp, data = self.native.report(1002, cmd)
        if stamp is None or not 0 <= self.clock() - stamp <= _CONTROLLER_FRESH_S:
            raise FeedbackGap(
                f"stale or missing push 1002/{cmd}：basic_server 在最近 {_CONTROLLER_FRESH_S} 秒内"
                "未提供有效反馈，暂时无法退桩或复位。请检查连接，等待推送恢复后现场核实底盘状态。"
            )
        body = data["PatrolDevice"]
        if (body["Type"], body["Command"]) != (1002, cmd):
            raise ValueError("invalid pushed report")
        self.raw[f"1002/{cmd}"] = stamp, body
        return body["Items"][field]

    def latch_estop(self):
        if not self.native.enabled:
            return
        with self._stop_lock:
            self._stopped_at = self.clock()
            self.estop.set()

    @staticmethod
    def _dock_blockers(basic, charge):
        blockers = []
        if basic.get("Version") != "PRO":
            blockers.append(f"Version={basic.get('Version')}（需要 PRO）")
        if charge:
            blockers.append(f"Charge={charge}（需要 0）")
        mode = basic.get("ControlUsageMode")
        if type(mode) is not int or mode not in (0, 1):
            blockers.append(f"ControlUsageMode={mode}（需要手动或导航模式 0/1）")
        state = basic.get("MotionState")
        if type(state) is not int or state != 17:
            blockers.append(f"MotionState={state}（需现场确认安全并恢复站立，等待反馈 17）")
        return blockers

    def _rearm_feedback(self):
        latched = self.estop.is_set()
        nav = self._report(7, "NavStatus")["Status"]
        basic = self._report(6, "BasicStatus")
        hes = basic.get("HES")
        if type(hes) is not int or hes != 0:
            raise RuntimeError(f"E-stop: HES={hes}，未确认硬件急停解除，请在现场解除硬件急停")
        stamp = min(self.raw[key][0] for key in ("1002/6", "1002/7"))
        if latched and (self._stopped_at is None or stamp <= self._stopped_at):
            raise RuntimeError("E-stop: 等待急停后的新底盘与导航反馈")
        if (self.nodes.motion_active() or type(nav) is not int or nav not in _NAV_INACTIVE
                or type(basic.get("Charge")) is not int or basic["Charge"] not in range(4)):
            raise RuntimeError("verify E-stop release and fresh chassis feedback")
        return latched, basic

    def _feedback(self):
        nav = self._report(7, "NavStatus")["Status"]
        basic = self._report(6, "BasicStatus")
        charge = basic.get("Charge")
        if self.estop.is_set() or type(basic.get("HES")) is not int or basic["HES"] != 0:
            if self.phase not in _IDLE:
                self.phase = "unknown"
            raise RuntimeError(_ESTOP_ERROR)
        if type(nav) is not int or nav not in (0, 1, 2, 3, 4, 5, 255):
            raise ValueError("invalid navigation status")
        if type(charge) is not int or charge not in range(6):
            raise ValueError(f"invalid Charge={charge}")
        return nav, basic, charge

    def _awaiting_feedback(self):
        return self.submitted_at is not None and self.raw["1002/6"][0] <= self.submitted_at

    def _check(self, action):
        if self.nodes.motion_active():
            raise RuntimeError("底盘有其他运动指令，请先停止运动")
        nav, basic, charge = self._feedback()
        if nav not in _NAV_INACTIVE or self._pending((1003, 1), self.raw["1002/7"][0]):
            raise RuntimeError("导航尚未确认空闲，未发送回充指令")
        if self._pending((2, 24), self.raw["1002/6"][0]) or self._awaiting_feedback():
            raise RuntimeError("尚未收到上一条指令之后的新状态，未发送回充指令")
        if action != "reset" and (type(basic.get("Sleep")) is not int or basic["Sleep"] != 0):
            raise RuntimeError("docking and exit require fresh awake feedback")
        if action == "recover":
            if (charge != 0 or basic.get("Version") != "PRO"
                    or type(basic.get("ControlUsageMode")) is not int or basic["ControlUsageMode"] not in (0, 1)
                    or self._pending((2, 22), self.raw["1002/6"][0])):
                raise RuntimeError("未确认底盘空闲，保持互锁")
        if action == "dock":
            blockers = self._dock_blockers(basic, charge)
            if blockers:
                raise RuntimeError("未发进桩指令：" + "，".join(blockers))
        elif action == "cancel" and charge not in (1, 2, 3):
            raise RuntimeError(f"当前状态不允许退桩 (Charge={charge})，未发送指令")
        elif action == "reset" and (charge or self.phase not in (*_IDLE, "unknown")):
            raise RuntimeError("cancel active motion first")
        if self.estop.is_set() or self.done.is_set():
            raise RuntimeError(_ESTOP_ERROR)
        return charge

    def _execute(self, action, transport):
        value, pending, label = _COMMANDS[action]
        if self._check(action) == 3:
            self._resume_phase = self._recover_at = None
            self.phase, self.error, self.submitted_at = "exiting", None, self.clock()
            return
        sent = False

        def begin():
            nonlocal sent
            if self._check(action) == 3:
                raise RuntimeError("机器人正在退桩，未重复发送指令")
            if action == "dock":
                self.attempt, self.dock_observed, self.sample = 1, False, (None, [])
                self._baseline = None
            # An ambiguous new write must never inherit a recoverable read gap.
            self._resume_phase = self._recover_at = None
            self.phase, self.error, self.submitted_at = "unknown", None, self.clock()
            sent = True

        try:
            reply = self.nodes.send_charge(value, transport, before_send=begin,
                                           write_lock=self._stop_lock)
            if not sent:
                raise RuntimeError("basic_server disabled")
            if self.done.is_set() or self.estop.is_set():
                raise RuntimeError(_ESTOP_ERROR)
            if transport == "ros2":
                self.phase = pending
                return reply
            body = reply["PatrolDevice"]
            self.raw["2/24"] = self.clock(), body
            codes = _ack_codes(body)
            if not codes or (body["Type"], body["Command"]) != (2, 24):
                raise ValueError("invalid acknowledgement")
        except Exception as exc:
            if not sent:
                raise
            raise RuntimeError(f"{label}指令回执未确认，机器人可能已开始移动，请现场检查：{exc}") from exc
        if any(codes):
            if action == "dock":
                self.phase, self.submitted_at = "failed", None
            raise RuntimeError(f"{label}指令被拒绝 (2/24: {codes})")
        self.phase = pending
        if action != "dock":
            self.submitted_at = self.raw["2/24"][0]
        return reply

    def _has_current(self, now):
        stamp, currents = self.sample
        return (stamp is not None and (self.submitted_at is None or stamp >= self.submitted_at)
                and 0 <= now - stamp <= self.battery.stale_after_s
                and sum(currents) * self.sign > 0)

    def _next_phase(self, activity):
        if activity == "recovering":
            with self._stop_lock:
                self._check("recover")
                if min(self.raw[k][0] for k in ("1002/6", "1002/7")) <= self._recover_at:
                    return "recovering"
                self._recover_at = self.error = None
                return "idle"
        # External docking may have no local write timestamp. A failed recovery
        # still needs a new confirmed cancel, even when both reports return.
        if activity == "unknown" and self._recover_at is not None:
            return "unknown"
        if activity == "unknown" and self._resume_phase is not None:
            # Re-run the original phase checks under the chassis lock. Never resend.
            self.phase, self._resume_phase, self.error = self._resume_phase, None, None
            activity = self.phase
        elif activity == "unknown" and self.submitted_at is not None:
            return "unknown"  # Unconfirmed writes and safety faults stay locked.
        if activity == "external":
            self.raw.clear()
        if activity in ("external", "unknown"):
            self.attempt, self.error = 0, None
        nav, basic, charge = self._feedback()
        if self._awaiting_feedback():
            return self.phase
        if self.phase == "reset_request":
            return "idle" if nav in _NAV_INACTIVE and charge == 0 else self.phase
        if nav not in _NAV_INACTIVE or charge >= 4:
            raise RuntimeError(f"回充状态异常 (Status={nav}, Charge={charge})，请现场检查")
        if charge != 2:
            self._baseline = None
        if charge and self.phase in _EXIT:
            if self.raw["1002/6"][0] - self.submitted_at >= _EXIT_TIMEOUT_S:
                raise RuntimeError(f"退桩超时（{_EXIT_TIMEOUT_S} 秒），保持互锁，不自动重发。请现场核实后确认 cancel")
        if charge == 3:
            if self.phase not in _EXIT:
                # External exit has no local acknowledgement. Start at its first report.
                self.submitted_at = self.raw["1002/6"][0]
            return "exiting"
        if self.phase in _EXIT:
            if charge and self.phase == "exiting":
                raise RuntimeError(f"退桩中断 (Charge={charge})，请现场检查")
            return self.phase if charge else "idle"
        mode = basic.get("ControlUsageMode")
        if self.submitted_at is not None and (type(mode) is not int or mode not in (0, 1)):
            raise RuntimeError("control mode change during direct docking")
        if not charge:
            if self.submitted_at is None:
                return "idle"
            if not self.dock_observed:
                # Require a fresh idle report at or beyond the deadline, not just a timer tick.
                if self.raw["1002/6"][0] - self.submitted_at >= _DOCK_START_TIMEOUT_S:
                    raise RuntimeError(
                        f"{_DOCK_START_TIMEOUT_S} 秒内未观察到进桩，保持互锁。"
                        "请现场核实后确认 cancel，空闲时仅复核互锁，在桩时请求退桩")
                return self.phase
            if self.phase not in _CHARGING:
                self.error = "机器人已回到空闲，充电未确认"
            return "ended"
        self.dock_observed = True
        if charge == 1:
            if self.phase in _CHARGING:
                raise RuntimeError("充电状态异常 (Charge=1)，请现场检查")
            return "docking"
        self._observe_current(self._capacity)
        if self._has_current(self.clock()):
            return "charging"
        return "evidence_lost" if self.phase in _CHARGING else "verifying"

    def tick(self):
        return self.status(advance=True)

    def status(self, *, advance=False, cached=False):
        # Only the timer advances the phase. Never wait for TCP in the ROS executor.
        sample = None
        issue = None if cached else self.publish_error
        if not cached and self.ready and self.monitoring:
            try:
                sample = self._battery_sample()
            except Exception as exc:
                sample, issue = (None, []), f"BMS: {exc}"
        if not self.lock.acquire(blocking=False):
            if advance:
                return None
            # Do not read mutable report buffers while a command owns the lock.
            return dict(ready=self.ready, busy=True, phase="unknown",
                        soft_estop_latched=self.estop.is_set(), attempt=self.attempt,
                        error=self.error or self.start_error, current_sign=self.sign, currents_a=[],
                        battery_age_s=None, reports={})
        try:
            if sample is not None:
                self.sample = sample[:2]
                self._capacity = sample[2] if len(sample) == 3 else ()
            activity = self._activity()
            if self.done.is_set() and activity:
                self._resume_phase = None
                self.phase, self.error = "unknown", self.error or "shutdown: check dock onsite"
            elif advance and activity not in (None, "pending", "stale_external"):
                try:
                    self.phase = self._next_phase(activity)
                    if self.phase in _IDLE:
                        self.submitted_at, activity = None, self._activity()
                except FeedbackGap as exc:
                    if self.phase in ("docking", "verifying", *_CHARGING, *_EXIT, "reset_request"):
                        self._resume_phase = self.phase
                    self.phase, self.error = "unknown", str(exc)
                except Exception as exc:
                    self.phase, self.error = "unknown", str(exc)
            state = self._state(activity, issue)
            pending = self._dock_id
            if advance and pending is not None and not pending.outcome.done():
                phase = state["phase"]
                if phase == "charging" and not state["soft_estop_latched"]:
                    pending.finish("completed", phase, "已确认充电")
                elif phase in _EXIT:
                    pending.finish("cancelled", phase, "进桩已取消，退桩结果请查看状态流")
                elif phase in (*_IDLE, "unknown", "recovering") or state["soft_estop_latched"]:
                    pending.finish("error", phase, state["error"] or "未确认充电，请核查状态流")
            return state
        finally:
            self.lock.release()

    def _state(self, activity, issue=None):
        now, phase = self.clock(), self.phase
        stamp, currents = self.sample
        report = self.raw.get("1002/6")
        if phase == "charging" and (not report or not 0 <= now - report[0] <= _CONTROLLER_FRESH_S
                                    or not self._has_current(now)):
            phase = "evidence_lost"
        result = {}
        if phase == "verifying" and not self.sign:
            result["message"] = "等待充电电流方向和剩余容量增长证据"
        if activity == "stale_external":
            issue = "stale charge feedback; chassis locked until fresh status"
            phase = "unknown"
        if phase == "recovering":
            result["message"] = "未发送运动指令，等待确认后的新底盘及导航空闲反馈"
        if activity == "pending":
            result["message"] = "已收到回充指令回执，等待机器人上报新状态"
        elif phase == "docking" and not self.dock_observed:
            result["message"] = "进桩指令已受理，尚未确认进桩"
        elif phase == "exiting":
            result["message"] = "机器人正在退桩"
        elif phase == "unknown" and self._recover_at is not None:
            result["message"] = "空闲复核中断，保持互锁。请现场核实底盘状态和后方净空后重新确认 cancel"
        elif phase == "unknown" and self._resume_phase is not None:
            result["message"] = "底盘反馈中断，保持互锁，等待新反馈后重新核验"
        elif phase == "cancelled_request":
            result["message"] = "退桩指令已受理，等待机器人上报新状态"
            if report and not self._awaiting_feedback():
                charge = report[1].get("Items", {}).get("BasicStatus", {}).get("Charge")
                if type(charge) is int:
                    result["message"] = f"等待退桩完成，机器人仍上报 Charge={charge}"
        self._log_transition(phase)
        return dict(result, phase=phase, soft_estop_latched=self.estop.is_set(), busy=activity is not None,
                    ready=self.ready, attempt=self.attempt, error=self.error or self.start_error or issue,
                    current_sign=self.sign, currents_a=currents, battery_age_s=None if stamp is None else now - stamp,
                    reports={k: dict(age_s=now-t, raw=v) for k, (t, v) in self.raw.items()})

    def _log_transition(self, phase):
        previous = self._logged_phase
        if phase == previous:
            return
        self._logged_phase = phase
        if phase in _IDLE or previous in _IDLE:
            self._logged_charging = False
        if phase == "charging":
            if self._logged_charging:
                return
            self._logged_charging = True
        elif phase == "evidence_lost" and previous == "charging":
            return
        try:
            print(f"[auto_charge] {previous} -> {phase}", flush=True)
        except OSError:
            pass  # Output failure must not change the outcome of a physical command.

    def command(self, action, args):
        if action not in ("dock", "cancel"):
            raise ValueError(action)
        if args.get("confirm") is not True or args.keys() - {"confirm", "_tool_name"}:
            raise ValueError("现场确认后传入布尔值 confirm=true")
        return self.nodes.run_motion(self._command, action, args, allow_while_charging=True)

    def legacy_command(self, action, transport, args):
        """Legacy Pro entry point, retaining both transports and their reply format."""
        params = {k: v for k, v in args.items() if k != "transport"}
        if transport not in ("native", "ros2"):
            raise ValueError(f"Unsupported charging transport: {transport}")
        return self.nodes.run_motion(self._command, action, params, transport,
                                     allow_while_charging=action == "reset",
                                     allow_while_asleep=action == "reset")

    def cancel(self, transport):
        """Use the legacy card's transport and retain its response envelope."""
        if transport not in ("native", "ros2"):
            raise ValueError(f"Unsupported charging transport: {transport}")
        if not self.enabled and not self.monitoring:
            return self.nodes.run_motion(self._external_exit, transport, allow_while_charging=True)
        return self.nodes.run_motion(self._command, "cancel", {}, transport, allow_while_charging=True)

    def _external_exit(self, transport):
        # No phase timer in read-only mode. Keep the interlock driven by native pushes.
        def check():
            if self._check("cancel") == 3:
                raise RuntimeError("机器人正在退桩，未重复发送指令")

        def begin():
            check()
            # ROS 2 has no native acknowledgement to invalidate the pre-exit report.
            self.submitted_at = self.clock()

        check()
        return self.nodes.send_charge(0, transport, before_send=begin, write_lock=self._stop_lock)

    def _command(self, action, args, legacy_transport=None):
        if not self.native.enabled or self.done.is_set() or (legacy_transport and not self.enabled and action != "cancel"):
            raise RuntimeError("charging disabled or unavailable")
        if not legacy_transport and not self.direct_allowed:
            raise RuntimeError("auto_charge disabled by deployment")
        if not self.ready and (action == "dock" or not self.monitoring):
            raise RuntimeError(self.start_error or "auto_charge unavailable")
        if action == "reset" and args.get("confirm") is not True:
            raise ValueError("confirm=true required")
        if self.phase == "recovering":
            raise RuntimeError("正在核验底盘空闲，未发送指令")
        if self._recover_at is not None and action != "cancel":
            raise RuntimeError("空闲复核中断，请现场检查后重新确认 cancel")
        if not legacy_transport and self.estop.is_set():
            with self._stop_lock:
                if self.phase not in (*_IDLE, "unknown"):
                    self.phase, self.error = "unknown", _ESTOP_ERROR
                _, basic = self._rearm_feedback()
                if action == "dock" and self._dock_blockers(basic, basic["Charge"]):
                    raise RuntimeError("请现场解除急停并手动起立，等待站立反馈")
                if action == "cancel" and not basic["Charge"] and self.phase != "unknown":
                    raise RuntimeError("未检测到进桩或充电")
                if action == "dock" and (self.submitted_at is not None or self._resume_phase is not None):
                    raise RuntimeError("上一条底盘指令未确认，请现场检查")
                self.estop.clear()
                try:
                    self._check("recover" if action == "cancel" and not basic["Charge"] else action)
                except Exception:
                    self.estop.set()
                    raise
                self._stopped_at = None
                if (action == "dock" and self.phase == "unknown" and self.error == _ESTOP_ERROR
                        and self.submitted_at is None and self._resume_phase is None and not basic["Charge"]):
                    self.phase, self.error = "idle", None
        if action == "cancel" and not legacy_transport and self.phase == "unknown":
            with self._stop_lock:
                if self._report(6, "BasicStatus").get("Charge") == 0:
                    self._check("recover")
                    if self._resume_phase is not None:
                        raise RuntimeError("反馈刚恢复，请等待状态流核验原指令")
                    self.error = None
                    self.phase, self._recover_at = "recovering", self.clock()
                    return self._state(self.phase)
        if self.phase in _EXIT or self.phase == "reset_request":
            raise RuntimeError("正在退桩或复位，未重复发送指令")
        if action == "dock":
            if self.phase not in _IDLE:
                raise RuntimeError("chassis busy")
            if legacy_transport and not self.sign:
                raise ValueError("calibrate current_sign first")
            if legacy_transport and (args.get("confirm_at_dock") is not True or args.keys() - {"_tool_name", "confirm_at_dock"}):
                raise ValueError("dock requires onsite confirmation and accepts no other parameters")
            self.attempt, self.raw = 0, {}
        try:
            reply = self._execute(action, legacy_transport or "native")
        except Exception as exc:
            if action == "dock" and self.phase in _IDLE:
                self.phase = "failed"
            self.error = str(exc)
            raise RuntimeError(self.error) from exc
        if action == "cancel" and self._dock_id is not None and not self._dock_id.outcome.done():
            self._dock_id.finish("cancelled", self.phase, "已受理退桩请求，尚未确认离桩")
        if legacy_transport is not None and reply is not None:
            return reply
        result = self._state(self._activity())
        if action == "dock" and not legacy_transport:
            self._dock_id = _DockId()
            result["action_id"] = self._dock_id
            if self.done.is_set():
                self._dock_id.finish("error", "unknown", "充电监控已停止，未确认充电")
        return result


class AutoCharge:
    """Canvas lifecycle, tool schema and ROS state publication for direct docking."""

    def __init__(self, controller, namespace):
        self.controller = controller
        self.topic = f"/{namespace}/lynx_m20/auto_charge/state"
        self._lifecycle = threading.Lock()
        self._timer = None

    def response_sent(self, action_id):
        if isinstance(action_id, _DockId):
            threading.Thread(target=action_id.notify, name="m20-dock-acp", daemon=True).start()

    def get_tool(self):
        schema = action_schema({
            "dock": (["confirm"], "桩前进桩。先手动起立，确认通道净空。受理后查看状态流。"),
            "cancel": (["confirm"], "取消进桩或退桩。异常且已空闲时仅复核互锁。请先确认底盘状态和后方净空。"),
        }, {"confirm": {"type": "boolean", "default": False,
                        "description": "确认现场有人监护、底盘无其他任务、急停已解除且运动区域安全"}})
        for entry in schema["x-action-params"].values():
            entry["required"] = ["confirm"]
        schema["x-is-dangerous"] = True
        schema["x-completion"] = {"actions": ["dock"], "timeout": _NOTIFY_WAIT_S + 15}
        schema["x-resource"] = "base"
        return tool("auto_charge", "actuator", "M20 Pro 桩前直充。仅状态流 charging 确认充电。" + _STOP_NOTICE,
                    schema, topic_out=[{"topic": self.topic, "format": "data/json"}])

    def prepare_publisher(self):
        if self.controller.native.enabled:
            from std_msgs.msg import String
            self.message = String
            self.publisher = self.controller.nodes.core.create_publisher(String, self.topic, 10)

    def start(self):
        with self._lifecycle:
            if not self.controller.native.enabled:
                return
            try:
                from rclpy.clock import Clock, ClockType
                if self._timer is None:
                    self._timer = self.controller.nodes.robot.create_timer(
                        0.5, self._publish, clock=Clock(clock_type=ClockType.STEADY_TIME))
            except Exception as exc:
                self.controller.start_error = f"回充卡启动失败：{exc}"
                raise
            self.controller.start_monitoring()

    def stop(self):
        with self._lifecycle:
            self.controller.stop_monitoring()
            if self._timer is not None:
                self.controller.nodes.robot.destroy_timer(self._timer)
                self._timer = None
        self.controller.status(cached=True)

    def _publish(self):
        if self.controller.done.is_set():
            return
        try:
            state = self.controller.tick()
            if state is not None and not self.controller.done.is_set():
                state.pop("reports", None)
                stamp, push = self.controller.native.report(1002, 6)
                try:
                    state["charge"] = push["PatrolDevice"]["Items"]["BasicStatus"]["Charge"]
                except (KeyError, TypeError):
                    state["charge"] = None
                state["feedback_age_s"] = None if stamp is None else self.controller.clock() - stamp
                self.publisher.publish(self.message(data=json.dumps(state)))
                self.controller.publish_error = None
        except Exception as exc:
            self.controller.publish_error = f"publish: {exc}"

    def dispatch(self, action, args):
        if (not self.controller.native.enabled or not self.controller.direct_allowed) and action in ("info", "start", "stop"):
            return {"state": "idle" if action == "stop" else "ready", "ready": False,
                    "message": "请检查 basic_server.enabled 和部署配置 auto_charge.enabled"}
        if action in ("info", "start", "stop"):
            # Bundle lifetime owns the monitor and chassis interlock. Canvas stop
            # must not release either while a physical charging action is pending.
            state = "idle" if action == "stop" or self.controller.done.is_set() else "ready"
            if state == "ready" and (self.controller.start_error or not self.controller.ready):
                state = "error"
            result = {"state": state, **self.controller.status(cached=True)}
            if action == "stop":
                result["message"] = _STOP_NOTICE + result.get("message", "")
            return result
        return self.controller.command(action, args)
