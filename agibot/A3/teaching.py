"""A3 双臂示教工作台。录制、停止和回放均由 teleop_control 执行。"""

import math
import re
import secrets
import time

from common.skill_workbench import TeachingPlugin
from .teleop_replay import COMPLETION_TIMEOUT, MAX_SPEED_SCALE, MIN_SPEED_SCALE, validate_speed_scale


def _degrees(values):
    return [math.degrees(q) for q in values]


class A3TeachingAdapter:
    title = "智元 A3 Ultra · 双臂"
    resources = ["arm_l", "arm_r"]
    completion_timeout = COMPLETION_TIMEOUT
    trial_speed_range = MIN_SPEED_SCALE, MAX_SPEED_SCALE
    validate_trial_speed = staticmethod(validate_speed_scale)
    tool_description = ("A3 双臂示教技能。回放前在 preview 和 run 中指定相同的 speed_scale，默认 1 倍。"
                        "实际倍速受轨迹限速约束，回放开始后保持不变。")
    presentation = {
        "session_start": "controller",
        "joint_groups": [{"label": "左臂", "count": 7}, {"label": "右臂", "count": 7}],
        "grippers": False,
        "manage_recordings": True,
        "trial_speed": True,
        "recording_label": "双臂 · 14 关节",
        "prepare_hint": "先连接 PICO 与 teleop_control 并启动画布项目，再检查本体反馈和运控状态。",
        "next_hint": "松开双握把，长按 X+A 一秒确认基准，松键后开始录制。",
        "record_hint": "松握暂停，双松后可长按 X+A 重新标定。松键再双握续录。单段 10 分钟，暂停不计时。",
        "trial_hint": "双臂先低速移至起点，再按预设倍速回放。请确认全程路径畅通。",
        "conditions_placeholder": "例如：物体位置与示教时一致，双臂移至起点和回放的路径畅通。",
    }
    replay_instruction = ("先在画布启动 A3 遥操。执行时双臂先低速移动到录制起点，再回放轨迹。"
                          "preview 和 run 传入相同的 speed_scale，默认 1 倍，范围 0.5 到 2 倍。"
                          "实际倍速受轨迹限速约束，回放开始后保持不变。"
                          "本次接管确认须覆盖移到起点和回放的完整路径。起点差值仅供显示。")
    checks = (
        ("feedback", "双臂与腰部反馈", "请检查本体连接及关节反馈。"),
        ("model", "机型与标定", "请检查 A3 Ultra 双臂模型和关节配置。"),
        ("control", "控制状态", "请检查运控状态与双臂控制权。"),
        ("transport", "VR 通道", "请连接 PICO 和 teleop_control，并启动实机画布项目。"),
    )

    def __init__(self, control):
        self.control, self.store = control, control.store
        self.preview = self.capture = None

    def _call(self, action, session_id, **args):
        result = self.control.teaching(action, session_id, **args)
        if result.get("state") == "error":
            raise ValueError(result.get("error") or "teaching_request_failed")
        return result

    def info(self):
        value = self.control.info()
        session = value.get("session") or {}
        live = value["state"] == "ready" and value["mode"] == "live"
        capture = value.get("recording") or {}
        last = value.get("last_recording") or {}
        saved = last if self.capture and last.get("filename") == self.capture[2] else {}
        recording = bool(capture.get("active"))
        replay = (value.get("replay") or {}).get("active") or (value.get("last_action") or {}).get("status") == "running"
        busy = bool(replay or capture or session.get("offline_engaged") or value.get("output_active")
                    or (value.get("reference_executor") or {}).get("local_lease_held"))
        mapped = bool(live and session.get("mapped"))
        ready = bool(live and value.get("feedback_fresh") and value.get("control_ready")
                     and not value.get("output_fault"))
        fresh = bool(value.get("input_fresh"))
        if saved.get("complete"):
            hint = "上次录制已自动保存，请点「结束录制」查看轨迹。"
        elif capture.get("reason") == "recording_limit":
            hint = "已达到单段录制上限，请点击「结束录制」保存。"
        elif capture and not recording:
            hint = "本段采样已结束，请点击结束录制保存。"
        elif not live:
            hint = "请连接 teleop_device 与 teleop_control，在画布启动实机遥操。"
        elif not ready:
            hint = "等待双臂反馈与运控就绪，请检查控制卡状态。"
        elif not fresh:
            hint = "等待 PICO 实时输入，请检查头显和左右手柄跟踪。"
        elif not mapped:
            hint = self.presentation["next_hint"]
        else:
            hint = "可以开始录制。按住双握把示范，松握暂停。"
        return {
            "state": "teleop" if live else value["state"], "reason": value.get("error") or session.get("reason"),
            "busy": busy, "can_prepare": not busy, "session_id": value.get("session_id"),
            "mapping_epoch": session.get("mapping_epoch"), "mapped": mapped, "input_fresh": fresh,
            "can_record": bool(ready and mapped and fresh and value.get("session_id")
                               and not capture and not replay and not saved.get("complete")),
            "recording": {**(capture or saved), "recording": recording,
                          "complete": bool(capture and not recording or saved.get("complete"))},
            "teleop_hint": hint, "last_action": value.get("last_action"),
            "checks": [{"id": k, "label": label, "ok": None} for k, label, _ in self.checks],
            "recordings": [{"filename": f, "name": self.store.title(f), "complete": True} for f in self.store.names()],
        }

    def check(self):
        status = self.control.info()
        live = status["state"] == "ready" and status["mode"] == "live"
        try:
            model = bool(self.compatibility())
        except (ValueError, KeyError, OSError):
            model = False
        results = {"feedback": bool(status.get("feedback_fresh")), "model": model,
                   "control": bool(status.get("control_ready") and not status.get("output_fault")),
                   "transport": live}
        checks = [{"id": key, "label": label, "ok": results[key], "help": help_text}
                  for key, label, help_text in self.checks]
        return {"ready": all(item["ok"] for item in checks), "checks": checks}

    def begin(self, args):
        raise ValueError("请在画布启动 teleop_control")

    def reset_draft(self):
        self.capture = None

    def record_draft(self, draft):
        if draft.get("recording") or draft.get("saved"):
            raise ValueError("已有录制，请点「重新录制」创建新草稿。")
        result = self.record()
        draft["teleop_id"] = self.capture[0]
        return result

    def record(self):
        status = self.info()
        if status["recording"]["complete"]:
            raise ValueError("请先点「结束录制」查看上一次录制。")
        if not status["can_record"]:
            raise ValueError("live_mapped_teleop_required")
        session, mapping = status["session_id"], status["mapping_epoch"]
        result = self._call("record_start", session, expected_mapping=mapping)
        self.capture = session, mapping, result["recording"]["filename"]
        return result

    def edit_recording(self, filename, identity, clip, *, delete=False, name=None, replace=None):
        control, store = self.control, self.store
        renaming = not delete
        # Serialize the final file operation with direct Control play requests.
        # Keep the large checksum read outside the controller's lock.
        with control.lock:
            if (control.last_action or {}).get("status") == "running":
                raise ValueError("robot_busy_wait_for_completion")
            if renaming:
                if replace:
                    new = store.overwrite(filename, replace["target"], identity, replace["identity"])
                else:
                    new = store.rename(filename, name, identity)
            else:
                store.delete(filename, identity)
            latest = (control.last_recording or {}).get("filename")
            if latest == filename:
                control.last_recording = dict(control.last_recording, filename=new) if renaming else None
            elif renaming and replace and latest == new:
                # 保存的轨迹只包含合并后的帧，无法还原原始发送和过渡帧各自的数量。
                control.last_recording = {"filename": new, "complete": True, "active": False, "paused": False,
                                          "reason": "recording_overwritten", "frames": clip["frames"],
                                          "duration_s": clip["duration_s"]}
        self.preview = None
        return new if renaming else None

    def finish(self):
        if self.capture is None:
            raise ValueError("no_teaching_recording")
        session, mapping, filename = self.capture
        last = self.control.info().get("last_recording") or {}
        if last.get("filename") == filename:
            result = last
        else:
            result = self._call("finish", session, expected_mapping=mapping, filename=filename)
        if not result.get("complete"):
            return {**result, "error": result.get("reason") or "recording_incomplete"}
        self.capture = None
        return result

    def stop(self):
        self.preview = None
        return self.control.stop_teaching()

    def compatibility(self):
        return self.store.compatibility()

    def export_recording(self, recording):
        return self.store.export_recording(recording)

    def import_recording(self, manifest, data):
        return self.inspect(self.store.import_recording(manifest, data))

    def inspect(self, filename):
        recording = self.store.inspect(filename)
        return {**recording, "name": self.store.title(filename), "preview": [
            {"t": frame["t"], "joints": _degrees(frame["target_q"])} for frame in recording["preview"]]}

    def start_difference(self, filename):
        status = self.control.info()
        try:
            result = self._call("start_difference", status.get("session_id"), filename=filename)
        except ValueError as exc:
            error = str(exc)
            message = "请先启动画布遥操并检查双臂反馈。"
            if "arm_stop_unconfirmed" in (error, status.get("error")):
                message = "尚未确认双臂已停止并交还控制权，请先按现场规程核实。"
            elif status.get("error") == "arm_command_write_failed: arm_command_expired":
                message = "上次双臂指令过期，遥操已中断。请先确认停稳和交权，再重新启动画布遥操。"
            elif error == "teaching_session_changed":
                message = "遥操会话已更换，请重新检查设备和录制状态。"
            return {"ready": False, "can_trial": False, "error": error, "message": message}
        return {"ready": result["ready"], "can_trial": True, "mode": "move_to_start",
                "target_joints_deg": _degrees(result["target_q"]),
                "joint_delta_deg": _degrees(result["joint_delta_rad"]),
                "message": "将先低速移动到录制起点，请确认移动路径畅通。"}

    def play(self, filename, args):
        requested = validate_speed_scale(args.get("speed_scale", 1.))
        status = self.info()
        session, mapping = status["session_id"], status["mapping_epoch"]
        recording = args["_validated_recording"]
        minimum, maximum = recording["min_speed_scale"], recording["max_speed_scale"]
        speed = {"requested_speed_scale": requested, "speed_scale": max(minimum, min(requested, maximum)),
                 "min_speed_scale": minimum, "max_speed_scale": maximum}
        signature = (filename, session, mapping, recording["sha256"], args.get("asset_id"), args.get("draft_id"),
                     requested)
        if status["busy"]:
            raise ValueError("robot_busy_wait_for_completion")
        if args.get("execute") is not True:
            self._call("start_difference", session, filename=filename, expected_checksum=recording["sha256"])
            token = secrets.token_hex(16)
            self.preview = token, time.monotonic() + 60, signature
            return {**speed, "preview_id": token, "executed": False, "duration_seconds": recording["duration_seconds"],
                    "binding": recording["binding"], "binding_label": self.title,
                    "description": self.presentation["trial_hint"]}
        if args.get("workspace_clear") is not True or args.get("take_control") is not True:
            raise ValueError("user_confirmation_required")
        preview = self.preview
        if preview and preview[0] != args.get("preview_id"):
            # A delayed confirmation from another page must not invalidate the newer preview.
            raise ValueError("teaching_preview_mismatch")
        if not preview or time.monotonic() >= preview[1] or preview[2] != signature:
            self.preview = None
            raise ValueError("teaching_preview_expired")
        self.preview = None
        options = {"speed_scale": requested} if "speed_scale" in args else {}
        result = self._call("play", session, filename=filename, execute=True, expected_mapping=mapping,
                            expected_checksum=recording["sha256"], **options)
        return {**speed, **result}

    def wait(self, action_id):
        # Only the motion owner sends ACP. A stale observer cannot stop a later session.
        deadline = time.monotonic() + self.completion_timeout
        while time.monotonic() < deadline:
            action = self.control.dispatch("action_status", {"action_id": action_id})
            if action.get("action_id") != action_id:
                return {"action_id": action_id, "status": "cancelled", "result": {"reason": "action_replaced"}}
            if action["status"] != "running":
                return action
            time.sleep(.05)
        return {"action_id": action_id, "status": "error", "result": {"reason": "completion_timeout"}}


class A3TeachingPlugin(TeachingPlugin):
    """Offer saved skills by name in the canvas's existing enum picker."""

    _choices = ()

    def start(self):
        super().start()
        self._refresh_choices()

    def _save(self, draft, args):
        result = super()._save(draft, args)
        self._refresh_choices()
        return result

    def _refresh_choices(self):
        # DriverBundle calls get_tools even for stop. Keep filesystem work out
        # of dispatch and leave trajectory and binding validation to _read_asset.
        choices = []
        try:
            recordings = set(self.adapter.store.names())
            for path in self.directory.glob("*.json"):
                try:
                    asset = self._asset_metadata(path.stem)
                    name = asset["metadata"]["name"]
                    clip = asset["recording"]
                    if (not isinstance(name, str) or not name.strip() or len(name) > 100
                            or asset["effect_confirmed"] is not True or asset["trial"]["status"] != "completed"
                            or clip["filename"] not in recordings or not isinstance(clip["binding"], dict)
                            or not re.fullmatch(r"[a-f0-9]{64}", clip["sha256"])):
                        continue
                    name.encode("utf-8")
                    choices.append((" ".join(name.split()), path.stem))
                except (OSError, ValueError, KeyError, TypeError):
                    continue
        except OSError:
            # A directory error must not turn a successful save into a failure.
            return
        self._choices = tuple(sorted(choices))

    def get_tools(self):
        tools = super().get_tools()
        field = tools[0]["inputSchema"]["properties"]["asset_id"]
        choices = self._choices
        # A blank option prevents the canvas from choosing the first motion.
        items = [("", "请选择已保存技能" if choices else "暂无已保存技能")]
        items.extend((ident, f"{name} · {ident[:8]}") for name, ident in choices)
        field.update(enum=[ident for ident, _ in items],
                     oneOf=[{"const": ident, "title": label} for ident, label in items],
                     description="按技能名选择。预览和运行请使用同一个技能。")
        return tools


def teaching_plugin(control):
    return A3TeachingPlugin(A3TeachingAdapter(control), control.store.directory.parent / "skills", "a3_teaching")
