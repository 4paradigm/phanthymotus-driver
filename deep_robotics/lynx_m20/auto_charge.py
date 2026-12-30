"""M20 Pro direct docking. The robot controls motion and reports its progress."""
import json
import threading
import time

from common.vendor_runtime import action_schema, tool

# Wire value, phase after acknowledgement, operator-facing action.
_COMMANDS = {"dock": (1, "docking", "进桩"), "cancel": (0, "cancelled_request", "退桩"),
             "reset": (2, "reset_request", "复位")}
_EXIT = ("cancelled_request", "exiting")
_CHARGING = ("charging", "evidence_lost")
_IDLE = ("idle", "ended", "failed")
_CONTROLLER_FRESH_S = 3
_DOCK_START_TIMEOUT_S = 60
_STOP_NOTICE = "画布 stop 不会停止底盘运动。需退桩时请先确认后方净空，再调用 cancel。"
_NAV_INACTIVE = (0, 4)  # M20 NavStatus: idle or navigation completed.
_ESTOP_ERROR = "stopped or E-stop active"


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
        self.battery = battery
        self.nodes, self.clock = nodes, clock
        self.enabled = config.get("enabled") is True and nodes.native.enabled
        sign = config.get("current_sign")
        self.sign = sign if type(sign) is int and sign in (-1, 1) else 0
        self.native = nodes.native
        self.lock = nodes.chassis_command_lock
        self.done, self.estop = threading.Event(), threading.Event()
        self._stop_lock = threading.Lock()
        self._stopped_at = None
        self.ready = self.dock_observed = False
        self.phase, self.attempt, self.raw = "idle", 0, {}
        self._logged_phase = "idle"
        self._logged_charging = False
        self.sample = None, []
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
        now = self.clock()
        data = self.battery.snapshot()
        if data["age_s"] is None:
            return None, []
        count = data["reported_slot_count"]
        if data["slot_count_issue"] or type(count) is not int or count <= 0:
            return now - data["age_s"], []
        slots = data["slots"][:count]
        valid = len(slots) == count and all(s["state"] in ("present", "placeholder") for s in slots)
        currents = [s["current_a"] for s in slots if s["state"] == "present"] if valid else []
        return now - data["age_s"], currents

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
        # Disabled charging has no guarded motion to latch. The motion card
        # still sends the vendor soft E-stop independently.
        if not self.enabled:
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
            raise RuntimeError(f"E-stop: HES={hes}，未确认硬件急停解除，rearm 无法解除硬件急停")
        stamp = min(self.raw[key][0] for key in ("1002/6", "1002/7"))
        if latched and (self._stopped_at is None or stamp <= self._stopped_at):
            raise RuntimeError("E-stop: 等待急停后的新底盘与导航反馈")
        if (self.nodes.motion_active() or type(nav) is not int or nav not in _NAV_INACTIVE
                or type(basic.get("Charge")) is not int or basic["Charge"] not in range(4)):
            raise RuntimeError("verify E-stop release and fresh chassis feedback")
        return latched, basic

    def _stand_check(self, basic):
        if self.done.is_set() or self.phase not in _IDLE or self.submitted_at is not None:
            raise RuntimeError("底盘任务未结束，禁止起立")
        if (self._pending((1003, 1), self.raw["1002/7"][0])
                or any(self._pending(cmd, self.raw["1002/6"][0]) for cmd in ((2, 24), (2, 22)))):
            raise RuntimeError("请等待上一条底盘指令后的状态反馈")
        state = basic.get("MotionState")
        if (basic.get("Version") != "PRO" or basic["Charge"] != 0
                or type(basic.get("Sleep")) is not int or basic["Sleep"] != 0
                or type(basic.get("ControlUsageMode")) is not int
                or basic["ControlUsageMode"] not in (0, 1)
                or type(state) is not int or state not in (0, 3, 4, 17)):
            raise RuntimeError(f"禁止起立：MotionState={state}，请核对急停、充电状态、睡眠和控制模式")
        return state

    def _request_stand(self, initial):
        def begin():
            # The transport holds both TCP and stop locks through sendall.
            latched, basic = self._rearm_feedback()
            if latched or self._stand_check(basic) != initial:
                raise RuntimeError("起立前状态已改变，未发送指令")
            self.phase, self.submitted_at, self.error = "standing_up", self.clock(), None
        try:
            reply = self.native.request(2, 22, {"MotionParam": 1},
                                        before_send=begin, write_lock=self._stop_lock)
            body = reply.get("PatrolDevice", {})
            codes = _ack_codes(body)
            if (body.get("Type"), body.get("Command")) != (2, 22) or not codes:
                raise RuntimeError("起立回执不明")
            if any(codes):
                self.phase, self.submitted_at = "failed", None
                raise RuntimeError(f"起立被拒绝：{codes}")
            if self.estop.is_set() or self.done.is_set():
                raise RuntimeError("起立期间收到停止信号")
        except Exception as exc:
            if self.phase == "standing_up":
                self.phase = "unknown"
            self.error = str(exc)
            raise RuntimeError(f"起立未确认，请现场检查：{exc}") from exc

    def _rearm(self, stand):
        if type(stand) is not bool:
            raise ValueError("stand must be boolean")
        with self._stop_lock:
            latched, basic = self._rearm_feedback()
            state = self._stand_check(basic) if stand else None
            if latched:
                self.estop.clear()
                self._stopped_at = None
        if stand:
            if state != 17:
                self._request_stand(state)
            return dict(self._state(self._activity()), rearmed=latched, stand_requested=state != 17,
                        message="已站立，无需重复起立" if state == 17 else "起立请求已受理，等待新反馈 MotionState=17")
        # Reconcile external feedback only. Never clear an uncertain command on rearm.
        if self.phase == "unknown" and self.error == _ESTOP_ERROR and not self.done.is_set():
            if self.submitted_at is not None or self._resume_phase is not None:
                self.error = "急停前的指令结果未确认，保持互锁，请现场检查"
            else:
                try:
                    self.phase = self._next_phase("unknown") if basic["Charge"] else "idle"
                    self.error = None
                except Exception as exc:
                    self.phase, self.error = "unknown", str(exc)
        result = self._state(self._activity())
        message = "已清除本驱动软急停标记" if latched else "本驱动没有软急停标记，无需重复 rearm"
        message += "。rearm 不执行起立或进桩。"
        blockers = self._dock_blockers(basic, basic["Charge"])
        if blockers:
            message += "进桩条件未满足：" + "，".join(blockers)
        return dict(result, rearmed=latched, message=message)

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
            self._resume_phase = None
            self.phase, self.error, self.submitted_at = "exiting", None, None
            return
        sent = False

        def begin():
            nonlocal sent
            if self._check(action) == 3:
                raise RuntimeError("机器人正在退桩，未重复发送指令")
            if action == "dock":
                self.attempt, self.dock_observed, self.sample = 1, False, (None, [])
            # An ambiguous new write must never inherit a recoverable read gap.
            self._resume_phase = None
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
        if self.phase == "standing_up":
            state = basic.get("MotionState")
            if (nav not in _NAV_INACTIVE or charge or basic.get("Version") != "PRO"
                    or type(basic.get("Sleep")) is not int or basic["Sleep"] != 0
                    or type(basic.get("ControlUsageMode")) is not int
                    or basic["ControlUsageMode"] not in (0, 1)
                    or type(state) is not int or state not in (0, 1, 3, 4, 17)):
                raise RuntimeError("起立期间底盘状态异常，请现场检查")
            if state == 17:
                return "idle"
            if self.clock() - self.submitted_at >= 10:
                raise RuntimeError("10 秒内未确认起立，请现场检查，禁止自动重试")
            return self.phase
        if self.phase == "reset_request":
            return "idle" if nav in _NAV_INACTIVE and charge == 0 else self.phase
        if nav not in _NAV_INACTIVE or charge >= 4:
            raise RuntimeError(f"回充状态异常 (Status={nav}, Charge={charge})，请现场检查")
        if charge == 3:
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
                        "请现场确认底盘空闲后使用 reset(confirm=true)，若已进桩请检查后使用 cancel")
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
                        error=self.error or self.start_error, currents_a=[],
                        battery_age_s=None, reports={})
        try:
            if sample is not None:
                self.sample = sample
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
            return self._state(activity, issue)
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
        if activity == "stale_external":
            issue = "stale charge feedback; chassis locked until fresh status"
            phase = "unknown"
        if activity == "pending":
            result["message"] = "已收到回充指令回执，等待机器人上报新状态"
        elif phase == "docking" and not self.dock_observed:
            result["message"] = "进桩指令已受理，尚未确认进桩"
        elif phase == "exiting":
            result["message"] = "机器人正在退桩"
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
                    currents_a=currents, battery_age_s=None if stamp is None else now - stamp,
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

    def configure(self, args):
        enabled = args.get("enabled")
        sign = args.get("current_sign", 0)
        if type(enabled) is not bool or args.get("confirm") is not True:
            raise ValueError("请明确选择启用或停用并传 confirm=true")
        if type(sign) is not int or sign not in (-1, 0, 1) or (enabled and not sign):
            raise ValueError("启用前须按本机实测选择 current_sign 为 1 或 -1")
        if not self.lock.acquire(blocking=False):
            raise RuntimeError("底盘指令执行中，无法修改配置")
        try:
            with self._stop_lock:
                if not self.native.enabled or self.done.is_set():
                    raise RuntimeError("basic_server 或驱动不可用")
                if self.busy or self.estop.is_set() or self.nodes.motion_active():
                    raise RuntimeError("请先确认底盘空闲、退桩完成且急停已解除")
                if enabled and not self.ready:
                    raise RuntimeError(self.start_error or "BMS 或监控未就绪")
                self.sign = sign if enabled else 0
                self.enabled = enabled
                return {"enabled": enabled, "current_sign": self.sign,
                        "message": "已应用至本次驱动运行，未发送运动指令。重启后恢复部署配置。"}
        finally:
            self.lock.release()

    def command(self, action, args):
        return self.nodes.run_motion(self._command, action, args, allow_while_charging=True,
                                     allow_while_asleep=action == "reset")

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
        if not self.enabled:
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
        if action not in _COMMANDS and action != "rearm":
            raise ValueError(action)
        if not self.enabled or self.done.is_set():
            raise RuntimeError("auto_charge disabled or unavailable")
        if not self.ready and (action not in ("cancel", "rearm", "reset") or not self.monitoring):
            raise RuntimeError(self.start_error or "auto_charge unavailable")
        if action in ("reset", "rearm") and args.get("confirm") is not True:
            raise ValueError("confirm=true required")
        if action == "rearm":
            return self._rearm(args.get("stand", False))
        if self.phase in _EXIT or self.phase == "reset_request":
            raise RuntimeError("正在退桩或复位，未重复发送指令")
        if action == "dock":
            if self.phase not in _IDLE:
                raise RuntimeError("chassis busy")
            if not self.sign:
                raise ValueError("calibrate current_sign first")
            if args.get("confirm_at_dock") is not True or args.keys() - {"_tool_name", "confirm_at_dock"}:
                raise ValueError("dock requires onsite confirmation and accepts no other parameters")
            self.attempt, self.raw = 0, {}
        try:
            reply = self._execute(action, legacy_transport or "native")
        except Exception as exc:
            if action == "dock" and self.phase in _IDLE:
                self.phase = "failed"
            self.error = str(exc)
            raise RuntimeError(self.error) from exc
        if legacy_transport is not None and reply is not None:
            return reply
        return self._state(self._activity())


class AutoCharge:
    """Canvas lifecycle, tool schema and ROS state publication for direct docking."""

    def __init__(self, controller, namespace):
        self.controller = controller
        self.topic = f"/{namespace}/lynx_m20/auto_charge/state"
        self._lifecycle = threading.Lock()
        self._timer = None

    def _disabled_message(self):
        if not self.controller.native.enabled:
            return "M20 Pro 自主充电已停用，请检查 basic_server.enabled 和 auto_charge.enabled。"
        return "auto_charge.enabled=false。请在 configure 中按本机实测选择电流方向，确认安全后启用。"

    def get_tool(self):
        if not self.controller.native.enabled:
            schema = action_schema({"status": ([], "查看停用原因和启用方法")}, {})
            schema["x-resource"] = "base"
            schema["x-is-dangerous"] = False
            return tool("auto_charge", "actuator", self._disabled_message(), schema)
        schema = action_schema({
            "status": ([], "查询进桩阶段及电流证据，仅 charging 确认充电"),
            "configure": (["enabled", "current_sign", "confirm"], "本次运行配置。逐台核实电流方向、现场监护及控制独占后确认，不触发运动"),
            "dock": (["confirm_at_dock"], "现场确认安全后传 confirm_at_dock=true，随后轮询 status"),
            "cancel": ([], "取消进桩或退出充电桩，包括遥控器发起的充电"),
            "reset": (["confirm"], "确认空闲后传 confirm=true 复位控制器"),
            "rearm": (["confirm"], "现场解除急停并确认周围安全后传 confirm=true，勾选 stand=true 同时请求起立"),
        }, {"confirm_at_dock": {"type": "boolean"}, "confirm": {"type": "boolean"}})
        schema["properties"].update({
            "enabled": {"type": "boolean", "default": False, "description": "启用本机桩前直充"},
            "current_sign": {"type": "integer", "enum": [0, 1, -1], "default": 0,
                             "description": "实测充电电流方向：0 未标定，1 正向，-1 负向"},
        })
        schema["x-action-params"]["configure"]["required"] = ["enabled", "confirm"]
        for action in ("dock", "reset", "rearm"):
            entry = schema["x-action-params"][action]
            entry["required"] = list(entry["params"])
        schema["properties"]["stand"] = {"type": "boolean", "default": False,
                                         "description": "同时起立（会移动机器人，须现场确认已解除急停、姿态正常且周围净空）"}
        schema["x-action-params"]["rearm"]["params"].append("stand")
        schema["x-is-dangerous"] = True
        schema["x-resource"] = "base"
        return tool("auto_charge", "actuator", "M20 Pro 反光柱桩前直充。先查 status，停用时用 configure 标定启用。dock 回执仅为受理，须轮询 status 至 charging。" + _STOP_NOTICE, schema,
                    topic_out=[{"topic": self.topic, "format": "data/json"}])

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
        if not self.controller.enabled or self.controller.done.is_set():
            return
        try:
            state = self.controller.tick()
            if state is not None and not self.controller.done.is_set():
                state.pop("reports", None)  # Raw controller frames are available via status.
                self.publisher.publish(self.message(data=json.dumps(state)))
                self.controller.publish_error = None
        except Exception as exc:
            self.controller.publish_error = f"publish: {exc}"

    def dispatch(self, action, args):
        if action == "configure":
            return self.controller.configure(args)
        # Canvas lifecycle calls never move the robot or wait on TCP.
        if not self.controller.enabled:
            if action == "stop":
                return {"state": "idle", "ready": False}
            if action in ("info", "start", "status"):
                return {"state": "disabled" if action == "status" else "ready", "ready": False,
                        "enabled": False, "current_sign": self.controller.sign, "message": self._disabled_message()}
            raise RuntimeError("auto_charge disabled")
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
        if action == "status":
            return dict(self.controller.status(), enabled=True, current_sign=self.controller.sign)
        return self.controller.command(action, args)
