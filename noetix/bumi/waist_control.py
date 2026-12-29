"""Bumi waist diagnostics, optional previews and verified recording playback."""
from __future__ import annotations

import math
import sys
import threading
import time
from uuid import uuid4


CARD = "waist_control"

# Right-positive absolute targets. Only the simulation consumes these plans.
LOOKS = {
    "look_left": ("向左看", "“往左边看看”“转头看向左边”时用，向机器人自身左侧看", (-30.,)),
    "look_right": ("向右看", "“往右边看看”“转头看向右边”时用，向机器人自身右侧看", (30.,)),
    "look_around": ("环视周围", "“环视周围”“左右看看”时调用一次，依次左看、右看、回正", (-30., 30., 0.)),
    "look_forward": ("看向前方", "“看向正前方”“把头转回来”时用，朝前看", (0.,)),
}


def preview_angles(action, args):
    if action in LOOKS:
        return LOOKS[action][2]
    return (target_angle(action, args.get("angle_deg")),)


def target_angle(mode, value):
    if mode == "reset":
        return 0.0
    if mode != "run":
        raise ValueError("action must be run or reset")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("angle_deg must be a number")
    angle = float(value)
    if not math.isfinite(angle) or not -90 <= angle <= 90:
        raise ValueError("angle_deg must be finite and within [-90, 90]")
    return angle


class _AdmissionID(str):
    """Ask the bundle to acknowledge only the original queued reply."""
    response_mark = True


class WaistControlPlugin:
    PREFIX = CARD

    def __init__(self, plugin_config, namespace, executor, high_ctrl=None,
                 *, chassis_busy=None, loco=None):
        self._chassis_busy = chassis_busy
        self._backend = plugin_config.get("backend", "read_only")
        self._preview_owner = None
        self._high = high_ctrl
        self._lock = threading.RLock()
        self._pending_replies = {}
        self._busy = False
        self._action_id = None
        self._state = "idle"
        self._last = None
        self._check_cancel = None
        self._preview_active = False
        self._last_check = None
        self._slots = {}
        self._disarm_pending = False
        self._playback = None
        self._real_active = False
        if high_ctrl is not None and loco is not None and callable(getattr(loco, "waist_event", None)):
            from waist_playback import Playback
            self._playback = Playback(loco, high_ctrl, self._lock)

    def get_tool(self):
        with self._lock:
            preview = self._backend == "simulation"
            slots = dict(self._slots)
        title = "Bumi 转腰（只读测角）"
        unavailable = "未绑定示教" if self._playback else "缺高层控制器或 loco"
        description = (f"Bumi 转腰当前只读，{unavailable}。可填目标角度并用 check 测量实际腰角和差值。"
                       "本机示教只能按已验证的编号回放，不能直接控制任意腰角。")
        actions = {
            "check": ("测腰角，不动作", "仅读取关节与 IMU，约 4 秒。可选填角度，核对目标和实测值之差"),
            "info": ("状态", "查看腰部反馈和上次检查。用户要求双脚不动只转腰时，查询能力并如实说明，不能报告已经转动。"),
            "start": ("准备", "准备卡片，不执行动作"),
            "stop": ("停止", "取消当前检查或模拟"),
        }
        completion = ["check"]
        # Canvas hides every field absent from the selected action's params.
        # Keep the angle on the first, non-actuating view, even with no SDK.
        properties = {"angle_deg": {
            "type": "number", "minimum": -90, "maximum": 90,
            "description": f"−90° 至 90°，右正左负。{unavailable}，只测角",
        }}
        actions["run"] = (f"转腰（{unavailable}）", f"{unavailable}，无法执行转腰。请先查询 info")
        actions["reset"] = ("退出示教（未启用）", "未启用示教，不会执行回正")
        if slots:
            title = "Bumi 转腰（真机示教）"
            available = "、".join(f"{a:g}°" for a in sorted(slots))
            description = (f"真机转腰，已绑定 {available}，右正左负。run 播放本机示教，reset 退出本卡播放并核验回正。"
                           "需现场核实示教内容、站稳、独占和双脚位置。不支持任意角度直接写入。")
            actions["run"] = ("真机转腰", "仅播放现场确认的已绑定示教。请核对角度、编号及周围安全")
            actions["reset"] = ("退出并核对回正", "只退出本卡播放，忽略角度。现场确认站稳和双脚位置")
            actions["stop"] = ("中断", "阻止尚未发出的动作，已下发时须现场确认并用 reset 退出")
            properties["angle_deg"]["description"] = f"右正左负。run 仅可选 {available}，check 可留空"
            # Canvas retains values across actions and stale tabs. Bind the
            # confirmation to both the angle and this robot's recording ID.
            choices = {"no": "未确认", **{f"{a:g}={i}": f"确认转腰 {a:g}°（示教 {i}）"
                                          for a, i in sorted(slots.items())},
                       "reset": "确认退出并核对回正"}
            properties["confirm"] = {
                "type": "string", "enum": list(choices), "default": "no",
                "oneOf": [{"const": k, "title": v} for k, v in choices.items()],
                "description": "已核对本机动作、站姿和场地，按本次动作确认",
            }
            completion.extend(["run", "reset"])
        if preview:
            title = "Bumi 转腰（只读检查与模拟看向）"
            description = ("Bumi 转腰卡比较腰角读数与看向目标，完成仅指比较结束。当前仅模拟，不驱动真机、不采集画面。"
                           "只有明确要求模拟时才预览。真机转腰请求请查询能力，不用于走动或整机转向。"
                           "每次动作自动检查静止站姿。说明未执行的原因，不改用底盘或自动起身。")
            properties["angle_deg"]["description"] = "绝对腰角 −90° 至 90°，右转为正。仅模拟"
            actions["run"] = ("模拟转腰", "仅模拟指定的绝对腰角，右正左负，不驱动真机")
            actions["reset"] = ("模拟回正", "仅模拟回正到 0°，不驱动真机")
            for name, (label, hint, _) in LOOKS.items():
                actions[name] = (f"模拟{label}", f"仅模拟，须静止站立。{hint}。不驱动真机，不报告已转头或看到画面。")
            completion.extend(["run", "reset", *LOOKS])
        properties["action"] = {
            "type": "string", "enum": list(actions),
            "oneOf": [{"const": name, "title": f"{name} · {label}"}
                      for name, (label, _) in actions.items()],
        }
        params = {k: {"params": [], "description": hint} for k, (_, hint) in actions.items()}
        params["check"]["params"] = ["angle_deg"]
        params["run"].update(params=["angle_deg"], required=["angle_deg"])
        if slots:
            for name in ("run", "reset"):
                fields = (["angle_deg"] if name == "run" else []) + ["confirm"]
                params[name].update(params=fields, required=fields)
        binding = {}
        if self._playback:
            binding["teach_slots"] = {
                "type": "string", "scope": "instance", "default": "",
                "title": "真机转腰示教（角度=编号，留空关闭）",
                "description": "只填这台机器已核实的转腰动作，右正左负，多组用逗号分隔。模拟选 No。保存后刷新。",
            }
        return {
            "name": self.PREFIX, "title": title, "type": "actuator",
            "multiInstance": False, "topic_in": [], "topic_out": [], "description": description,
            "configSchema": {
                "type": "object",
                "properties": {
                    "simulation": {
                        # Shared fields would require a saved config before dropping the card.
                        "type": "boolean", "scope": "instance", "default": False,
                        "title": "开启转腰模拟（不驱动真机）",
                        "description": "默认只读。开启后可比较腰角与模拟目标。保存后刷新工具列表。",
                    },
                    **binding,
                },
            },
            "inputSchema": {
                "type": "object", "required": ["action"], "properties": properties,
                "x-action-params": params, "x-completion": {"actions": completion, "timeout": 25 if slots else 15},
                "x-resource": ["waist_control", "base"] if slots else ["waist_control"],
                **({"x-is-dangerous": True} if slots else {}),
                "x-hooks": {"on_interrupt_all": {"action": "stop"},
                            "on_interrupt_motion": {"action": "stop"}},
            },
        }

    def start(self):
        with self._lock:
            if self._state == "idle":
                self._state = "ready"
            return self._status()

    def _status(self):
        return {"state": self._state, "backend": self._backend,
                "bound_recordings": dict(self._slots), "reset_required": self._held(),
                "teach_enabled": bool(self._slots) and not self._disarm_pending,
                "arbitrary_angle_supported": False,
                "control_scope": self._backend, "standing_waist_supported": False,
                "hardware_command": False, "last_result": self._last,
                "active_action_id": self._action_id, "topic_in": [], "topic_out": []}

    def _held(self):
        return self._playback is not None and self._playback.previous is not None

    def _disarm(self):
        # During removal keep only the original exit path until released.
        if self._real_active or self._held():
            self._disarm_pending = True
            if self._real_active:
                self._check_cancel.set()
        else:
            self._disarm_pending = False
            self._slots.clear()
            self._preview_owner = None
            self._backend = "read_only"
            if self._playback:
                self._playback.loco.bind_waist_slots(())

    def _configure(self, args):
        # Config is a separate Canvas call, never an argument of a split action.
        simulation = args.get("simulation", False if "teach_slots" in args else None)
        owner = args.get("instance_id")
        if not isinstance(simulation, bool) or not isinstance(owner, str) or not owner.strip():
            with self._lock:
                if self._slots:
                    self._disarm()
            return {"state": "error", "hardware_command": False,
                    "error": "请在画布卡片中选择模拟开关，需要实例编号和布尔值。"}
        with self._lock:
            if self._real_active or self._held():
                self._disarm()
                return self._refuse("本卡仍有实机任务，请先核对现场并退出播放")
            slots = {}
            raw = args.get("teach_slots", "")
            if raw != "":
                try:
                    from waist_playback import bindings
                    slots = bindings(raw)
                    if slots and (simulation or not self._playback):
                        raise ValueError("请关闭模拟并确认高层控制器与 loco 已启用")
                except ValueError as exc:
                    self._disarm()
                    return self._refuse(str(exc))
            if self._playback:
                try:
                    self._playback.loco.bind_waist_slots(tuple(slots.values()))
                except ValueError as exc:
                    self._disarm()
                    return self._refuse(str(exc))
            if self._backend == "simulation" and (not simulation or self._preview_owner != owner):
                if self._preview_active:
                    self._check_cancel.set()
                self._last = None
                if self._state == "previewed":
                    self._state = "ready"
            if self._slots != slots:
                self._last = None
            self._slots = slots
            self._backend = "teach" if slots else ("simulation" if simulation else "read_only")
            self._preview_owner = owner if simulation or slots else None
            return {"state": "configured", "backend": self._backend, "hardware_command": False}

    def _waist_feedback(self):
        """Read only the existing HighController buffer. Never infer freshness or balance."""
        data = {"position_verified": False, "standing_waist_supported": False}
        if self._high is None:
            return {**data, "available": False, "reason": "未连接高层控制器，无法读取实际腰角。"}
        try:
            mode = self._high.get_mode()
            if type(mode) is int:
                data["workmode"] = mode
            states = list(self._high.get_joint_state())
            if len(states) != 21 or {s.motor_id for s in states} != set(range(21)):
                raise ValueError("incomplete joint IDs")
            waist = next(s for s in states if s.motor_id == 20)
            data["raw_error"] = int(waist.error)
            if data["raw_error"] != 0:
                return {**data, "available": False,
                        "reason": f"腰关节状态码 {data['raw_error']}，未采用角度读数。"}
            raw = float(waist.pos)
            if not math.isfinite(raw) or abs(raw) > 1.58:
                raise ValueError("invalid waist feedback")
            return {**data, "available": True, "raw_joint_rad": raw,
                    "right_positive_deg": -math.degrees(raw), "timestamp_available": False,
                    "message": "20 号腰关节缓存读数，时效和方向待核实。无法直接指定地面站立腰角。"}
        except Exception:
            return {**data, "available": False, "reason": "无法读取有效的 21 关节反馈。"}

    def _detail(self, feedback, last, check):
        # Canvas displays info.description but not arbitrary structured fields.
        parts = [self.get_tool()["description"]]
        if check:
            parts.insert(0, f"上次检查（{check['state']}）" + check["message"])
        # Display one capture at a time. A later check must not inherit an
        # earlier preview's angle when the new source is unavailable.
        if check and last and check["action_id"] != last["action_id"]:
            return " ".join(parts)
        if last and last.get("state") == "previewed":
            path = " → ".join(f"{v:.2f}°" for v in last["sequence_deg"])
            deltas = "、".join(f"{v:+.2f}°" for v in last["delta_from_sample_deg"])
            parts.append(f"上次模拟目标 {path}（{last['action']}），相对该次腰角读数"
                         f"{last['sample_deg']:.2f}° 的差值为 {deltas}。未驱动真机。")
        elif last and last.get("error"):
            parts.append(f"上次请求未执行：{last['error']}")
        if check:
            return " ".join(parts)
        if "workmode" in feedback:
            parts.append(f"读取时控制模式 {feedback['workmode']}。")
        if feedback["available"]:
            parts.append(f"腰部缓存角度（右正）{feedback['right_positive_deg']:.2f}°。")
            parts.append(feedback["message"])
        else:
            parts.append(feedback["reason"])
        return " ".join(parts)

    def stop(self):
        with self._lock:
            if self._check_cancel is not None:
                self._check_cancel.set()
            if self._real_active or self._held():
                return {"state": "idle", "control_released": False, "stop_unconfirmed": True,
                        "message": "已中断本卡核验。已发出的示教可能继续，请现场确认并用 reset 退出。"}
            self._state = "idle"
        return {"state": "idle", "hardware_command": False,
                "control_released": True, "position_verified": False}

    @staticmethod
    def _notify(*args, **kwargs):
        # Local simulations do not need the bundle's ACP library.
        from common.snapshot_archive import acp_notify
        return acp_notify(*args, **kwargs)

    def response_sent(self, action_id):
        with self._lock:
            event = self._pending_replies.get(action_id)
            if event is not None:
                event.set()

    def _complete(self, action_id, status, result):
        # Keep distinct replies even when a second capture finishes quickly.
        with self._lock:
            event = self._pending_replies[action_id]
        sent = event.wait(timeout=8)
        with self._lock:
            del self._pending_replies[action_id]
        if not sent:
            print(f"[{CARD}] MCP reply timeout for {action_id}", file=sys.stderr, flush=True)
            return
        try:
            self._notify(action_id, status, result, CARD)
        except Exception as exc:
            print(f"[{CARD}] ACP callback failed for {action_id}: {exc}", file=sys.stderr, flush=True)

    def _conflict(self):
        # External state can veto, never authorise, a preview. No mode changes.
        try:
            if self._chassis_busy is not None and self._chassis_busy() is not False:
                return "底盘或身体动作占用中"
            if self._high is not None:
                mode = self._high.get_mode()
                if type(mode) is not int or mode != 2:
                    return "高层控制器未处于模式 2"
        except Exception:
            return "无法核对底盘状态"
        return None

    def _capture_for(self, action, angles, *, reference=None):
        # The diagnostic and every Canvas/DecisionCore preview share one slot.
        # No previous check, controller cache or caller-supplied posture is trusted.
        flags = {"action": action, "hardware_command": False,
                 "position_verified": False, "standing_waist_supported": False}
        if action == "check" and reference is not None:
            try:
                flags["reference_deg"] = target_angle("run", reference)
            except (ValueError, OverflowError):
                # A diagnostic must remain usable after switching from a
                # different action with an invalid residual input.
                flags["reference_ignored"] = True
        with self._lock:
            if self._busy:
                return {"state": "busy", "message": "卡片正在执行。", **flags}
            self._busy = True
            self._preview_active = bool(angles)
            self._check_cancel = cancel = threading.Event()
            self._state = "running"
            if angles:
                self._last = None
                flags["backend"] = "simulation"
                flags["preview_only"] = True
            prefix = "waist_preview_only_no_motion" if angles else "waist"
            self._action_id = action_id = f"{prefix}_{action}_{uuid4().hex}"
            self._pending_replies[action_id] = threading.Event()
            try:
                threading.Thread(target=self._read_status,
                                 args=(action_id, cancel, flags, angles),
                                 name=action_id, daemon=False).start()
            except Exception:
                del self._pending_replies[action_id]
                self._check_cancel = self._action_id = None
                self._preview_active = False
                self._busy = False
                self._state = "error"
                return {"state": "error", "error": "无法启动只读检查。未下发动作。", **flags}
            message = ("仅检查站姿并比较本次腰角与模拟目标。完成仅指读数比较。不会驱动机器人或获取画面。"
                       if angles else "正在只读检查，不发动作。")
            return {"message": message + "约 4 秒后点卡片右上角详情查看结果。",
                    "state": "queued", "action_id": _AdmissionID(action_id), **flags}

    def _preview(self, report, angles, cancel):
        screen = report.get("standing_screen") or {}

        def refuse(reason, detail):
            return {"state": "error", "reason": reason,
                    "error": f"{detail.rstrip('。')}。未完成模拟，未驱动真机。"}

        if report.get("state") != "sampled":
            return {"state": "error", "reason": report.get("reason", "STANDING_REQUIRED"),
                    "error": report.get("message") or "反馈质量不合格，未驱动真机。"}
        if screen.get("passed") is not True:
            return refuse("STANDING_REQUIRED", screen.get("reason") or "无法确认站姿")
        received = screen.get("last_arrival_ns")
        if cancel.is_set():
            return {"state": "cancelled"}
        conflict = self._conflict()
        if conflict:
            return refuse("MOTION_CONFLICT", conflict)
        # The Linux reader and Python share CLOCK_MONOTONIC. Compare the
        # whole plan against a single observation, never a prior target.
        if type(received) is not int or not 0 <= time.monotonic_ns() - received <= 500_000_000:
            return refuse("STALE_STATUS", "站姿读数过期或时钟异常")
        sample = report["last_waist_deg_right_positive"]
        return {"state": "previewed", "reason": "PREVIEW_ONLY",
                "message": "已比较本次腰角读数与目标。未向机器人发送指令，未转头、未采集画面。",
                "sample_deg": sample, "sequence_deg": list(angles),
                "delta_from_sample_deg": [round(angle - sample, 2) for angle in angles]}

    def _read_status(self, action_id, cancel, flags, angles):
        try:
            from waist_check import capture
            conflict = self._conflict() if angles else None
            if conflict:
                report = {"state": "unavailable", "reason": "MOTION_CONFLICT",
                          "message": f"{conflict}，未采集。"}
            else:
                report = capture(cancel)
        except Exception:
            report = {"state": "unavailable", "reason": "CHECK_FAILED",
                      "message": "只读检查失败。未下发动作，请核对采集组件。"}
        if flags["action"] == "check" and report.get("state") == "sampled":
            sample = report.get("last_waist_deg_right_positive")
            if "reference_deg" in flags and sample is not None:
                target = flags["reference_deg"]
                delta = round(target - sample, 2)
                report = {**report, "delta_from_sample_deg": delta,
                          "message": (f"只读测角。目标 {target:g}°，实测 {sample:.2f}°，"
                                      f"目标减实测 {delta:+.2f}°。未执行转腰。" + report["message"])}
            elif flags.get("reference_ignored"):
                report = {**report, "message": "目标角度无效，仅检查反馈。" + report["message"]}
        if angles:
            try:
                preview = self._preview(report, angles, cancel)
            except Exception:
                preview = {"state": "error", "reason": "SIMULATION_FAILED",
                           "error": "站姿检查或模拟异常，未驱动真机。"}
        with self._lock:
            self._check_cancel = self._action_id = None
            self._preview_active = False
            self._busy = False
            if cancel.is_set():
                if self._state == "running":
                    self._state = "ready"
                status = "cancelled"
                result = {"state": "cancelled", "message": "已取消，未驱动真机。",
                          "action_id": action_id, **flags}
            else:
                self._last_check = result = {**report, **flags, "action_id": action_id}
                if angles:
                    self._last = result = {**preview, **flags, "action_id": action_id}
                    status = "completed" if result["state"] == "previewed" else "error"
                    self._state = result["state"]
                else:
                    status = "completed" if report["state"] in ("sampled", "attention") else "error"
                    self._state = "ready"
        self._complete(action_id, status, result)

    def _refuse(self, reason):
        return {"state": "error", "hardware_command": False, "position_verified": False,
                "error": reason, "message": f"未发动作。{reason}。"}

    def _admit_real(self, action, args):
        if self._busy:
            return self._refuse("任务进行中，请勿重复点击")
        if args.get("instance_id", self._preview_owner) != self._preview_owner:
            return self._refuse("该实例没有绑定示教")
        if self._disarm_pending and action != "reset":
            return self._refuse("绑定已撤销，请核对现场并退出上次播放")
        if set(args) - {"_tool_name", "instance_id", "confirm", "angle_deg"}:
            return self._refuse("真机示教请在画布手动执行，不附加其他参数")
        if (action == "reset") != self._held():
            return self._refuse("本卡未持有播放" if action == "reset" else "请先 reset 退出上次示教")
        try:
            target = target_angle(action, args.get("angle_deg"))
        except (ValueError, OverflowError):
            return self._refuse("请填写已绑定的腰角，右正左负")
        if action == "run" and target not in self._slots:
            return self._refuse("该角度没有绑定示教，不能就近选取或改用整机转向")
        slot = self._slots.get(target, 0)
        if args.get("confirm") != ("reset" if action == "reset" else f"{target:g}={slot}"):
            return self._refuse("请核对本机示教、场地、独占控制和站姿，选择本次动作对应的确认项")
        aid = f"waist_teach_{action}_{uuid4().hex}"
        self._busy = self._real_active = True
        self._check_cancel = cancel = threading.Event()
        self._action_id = aid
        self._state = "running"
        self._pending_replies[aid] = gate = threading.Event()
        try:
            threading.Thread(target=self._real_worker, name=aid, daemon=False,
                             args=(aid, action, target, slot, gate, cancel)).start()
        except Exception:
            self._busy = self._real_active = False
            self._action_id = self._check_cancel = None
            self._state = "error"
            del self._pending_replies[aid]
            return self._refuse("无法启动示教核验")
        return {"state": "queued", "action_id": _AdmissionID(aid), "backend": "teach",
                "message": "正在核验真机，请勿重复执行。点 ⓘ 查腰角和结果。"}

    def _real_worker(self, aid, action, target, slot, gate, cancel):
        result = {"action_id": aid, "action": action, "target_deg": target,
                  "backend": "teach", "hardware_command": False, "angle_verified": False,
                  "position_verified": False, "feet_verified": False}
        if action == "run":
            result["recording_id"] = slot
        sent = gate.wait(3.)
        try:
            if not sent or cancel.is_set():
                raise ValueError("受理回执未写出或请求已取消")
            self._playback.execute(action, target, slot, cancel, result)
            result.update(state="completed",
                          message=f"目标 {target:g}°，实测腰角 {result['measured_deg']:.2f}°。请现场确认双脚位置。")
        except Exception as exc:
            note = str(exc) if isinstance(exc, ValueError) else "原厂通信或状态采集异常"
            result.update(state="error", message=note + "。")
        with self._lock:
            if cancel.is_set():
                result.update(state="cancelled", message="已中断核验，不代表已停止。")
            if self._held() and not self._playback.entered:
                result["message"] += " 未确认播放归属或回正。请按原厂流程现场核对，恢复模式 2 并回正后用 reset 复核解除占用。"
            elif self._held():
                result["message"] += " 请现场确认播放情况，用 reset 退出并核验回正。"
            elif not result["hardware_command"] and result["state"] != "completed":
                result["message"] += " 未下发动作。"
            result["reset_required"] = self._held()
            self._last = result
            self._busy = self._real_active = False
            self._check_cancel = self._action_id = None
            self._state = result["state"]
            if self._disarm_pending and not self._held():
                self._disarm()
            self._pending_replies.pop(aid, None)
        if sent:
            try:
                self._notify(aid, result["state"], result, CARD)
            except Exception as exc:
                print(f"[{CARD}] ACP callback failed: {exc}", file=sys.stderr, flush=True)

    def dispatch(self, action, args):
        if not isinstance(args, dict):
            raise ValueError("waist arguments must be an object")
        if action == "config":
            return self._configure(args)
        if action == "start":
            with self._lock:
                owner = args.get("instance_id")
                if owner and self._preview_owner and self._preview_owner != owner:
                    self._configure({"simulation": False, "instance_id": self._preview_owner})
                return self.start()
        if action == "stop":
            with self._lock:
                # Canvas also sends stop(instance_id) when removing a card.
                if self._slots or (self._preview_owner and args.get("instance_id") == self._preview_owner):
                    self._configure({"simulation": False, "instance_id": self._preview_owner})
                return self.stop()
        if action == "check":
            return self._capture_for(action, (), reference=args.get("angle_deg"))
        if action == "info":
            with self._lock:
                status = self._status()
                check = self._last_check
                sampling = self._check_cancel is not None
            # Never substitute a controller cache for a missing, ambiguous or flagged DDS sample.
            if check or sampling:
                feedback = {"available": False, "position_verified": False,
                            "standing_waist_supported": False,
                            "reason": "正在只读采集，请稍后查看结果。" if sampling else "本次以只读检查结果为准。"}
            else:
                feedback = self._waist_feedback()
            description = feedback["reason"] if sampling else self._detail(feedback, status["last_result"], check)
            if status["backend"] == "teach":
                last = status["last_result"] or {}
                description = self.get_tool()["description"]
                if sampling:
                    description = "正在执行，请勿重复点击。" + description
                elif last.get("message"):
                    description = last["message"] + " " + description
                if check:
                    description += " 上次检查：" + check["message"]
            return {"description": description,
                    "last_check": check,
                    "waist_feedback": feedback, **status}
        if action not in ("run", "reset", *LOOKS):
            return None
        with self._lock:
            if self._slots and action in ("run", "reset"):
                return self._admit_real(action, args)
            if self._backend == "read_only" and action in ("run", "reset"):
                try:
                    target = target_angle(action, args.get("angle_deg"))
                except (ValueError, OverflowError):
                    return self._refuse("请填写 −90° 到 90° 的数字，右正左负")
                if not self._playback:
                    reason = "高层控制器或 loco 不可用，当前只能测角"
                elif action == "reset":
                    reason = "本卡没有持有播放，不能通过退出示教回正"
                else:
                    reason = "未绑定本机已验证的示教。当前 SDK 无独立腰角直控，请勿猜编号"
                return {**self._refuse(reason), "target_deg": target, "backend": "read_only"}
            # DecisionCore includes a card id. The single-instance actuator's
            # manual Execute button sends only the visible action arguments.
            if self._backend != "simulation" or (
                    self._preview_owner and args.get("instance_id", self._preview_owner) != self._preview_owner):
                return {"state": "error", "hardware_command": False, "position_verified": False,
                        "backend": self._backend, "error": "未启用该动作。请核对示教绑定或模拟开关。"}
            return self._capture_for(action, preview_angles(action, args))
