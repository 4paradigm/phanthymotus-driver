"""A3 双臂示教工作台。录制、停止和回放均由 teleop_control 执行。"""

import json
import math
import os
import re
import secrets
import stat
import threading
import time

from common.skill_workbench import TeachingPlugin
from common.skill_workbench.service import ASSET_SCHEMA
from .teleop_replay import COMPLETION_TIMEOUT, MAX_SPEED_SCALE, MIN_SPEED_SCALE, validate_speed_scale


_MANIFEST_ID = re.compile(r"[a-f0-9]{32}")


class _RecordingInUse(ValueError):
    pass


def _degrees(values):
    return [math.degrees(q) for q in values]


class A3TeachingAdapter:
    title = "智元 A3 Ultra · 双臂"
    resources = ["arm_l", "arm_r"]
    completion_timeout = COMPLETION_TIMEOUT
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
        "trial_running_hint": "回放期间暂停手柄控制和头显遥操状态更新。请观察真机，必要时停止动作。",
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
        elif value.get("mode") == "preview":
            hint = "当前为只读预览。录制和回放需要在已授权的实机部署中启用 live。"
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
    """Shared asset lifecycle with A3 recording edits and per-run confirmation."""

    _edits = ("name_recording", "delete_recording")

    def __init__(self, adapter, directory, name):
        super().__init__(adapter, directory, name)
        self._choices = ()
        self.delete_preview = self.overwrite_preview = None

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
                            or clip["filename"] not in recordings):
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
        tools[0]["description"] = ("A3 双臂示教技能。回放前在 preview 和 run 中指定相同的 speed_scale，默认 1 倍。"
                                   "实际倍速受轨迹限速约束，回放开始后保持不变。")
        schema = tools[0]["inputSchema"]
        fields = schema["properties"]
        fields["speed_scale"] = {"type": "number", "minimum": MIN_SPEED_SCALE, "maximum": MAX_SPEED_SCALE,
                                 "default": 1., "description": "本次回放倍速，0.5 到 2 倍。更改初始倍速后请重新预览。"}
        params = schema["x-action-params"]
        for action in ("preview", "run"):
            params[action]["params"].append("speed_scale")
        params["preview"]["description"] = "只读预览技能，返回本次执行所需的预览编号和确认参数"
        params["run"]["description"] = "执行已保存技能。先预览并确认本次路径与双臂接管。running 表示已提交。"
        # Editing is available inside the workbench, not as canvas actions.
        fields["action"]["enum"].extend(self._edits)
        fields["action"]["oneOf"].extend({"const": name, "title": name} for name in self._edits)
        schema["x-workbench"]["actions"].extend(self._edits)
        field = fields["asset_id"]
        choices = self._choices
        # A blank option prevents the canvas from choosing the first motion.
        items = [("", "请选择已保存技能" if choices else "暂无已保存技能")]
        items.extend((ident, f"{name} · {ident[:8]}") for name, ident in choices)
        field.update(enum=[ident for ident, _ in items],
                     oneOf=[{"const": ident, "title": label} for ident, label in items],
                     description="按技能名选择。预览和运行请使用同一个技能。")
        return tools

    def _validate(self, action, args):
        super()._validate(action, args)
        if "speed_scale" in args:
            validate_speed_scale(args["speed_scale"])

    def _validate_recording_ref(self, manifest):
        # Check the small stored reference without opening the trajectory.
        clip = manifest.get("recording")
        if (not isinstance(clip, dict) or not isinstance(clip.get("binding"), dict)
                or not isinstance(clip.get("sha256"), str) or not re.fullmatch(r"[a-f0-9]{64}", clip["sha256"])):
            raise ValueError("invalid_recording_reference")
        self.adapter.store.title(clip.get("filename"))

    def _load_draft(self, ident):
        # Invalid files must be skipped in draft_list and block destructive edits.
        try:
            draft = super()._load_draft(ident)
            imported = draft["imported"]
            if (not isinstance(imported.get("metadata"), dict)
                    or not isinstance(imported.get("compatibility"), dict)):
                raise ValueError("invalid_import_draft")
            self._validate_recording_ref(draft)
            return draft
        except (TypeError, AttributeError, RecursionError) as exc:
            raise ValueError("invalid_import_draft") from exc

    def _asset_metadata(self, asset_id):
        # The picker and edit guards need only the manifest, never the full recording.
        if not isinstance(asset_id, str) or not _MANIFEST_ID.fullmatch(asset_id):
            raise ValueError("invalid_teaching_asset_id")
        fd = os.open(self.directory / (asset_id + ".json"), os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        with os.fdopen(fd, "r", encoding="utf-8") as stream:
            info = os.fstat(stream.fileno())
            if not stat.S_ISREG(info.st_mode) or info.st_size > 32768:
                raise ValueError("invalid_teaching_asset")
            try:
                asset = json.load(stream)
            except RecursionError as exc:
                raise ValueError("invalid_teaching_asset") from exc
        if not isinstance(asset, dict):
            raise ValueError("invalid_teaching_asset")
        if asset.get("schema") != ASSET_SCHEMA or asset.get("id") != asset_id or asset.get("adapter") != self.name:
            raise ValueError("incompatible_teaching_asset")
        self._validate_recording_ref(asset)
        return asset

    def _read_asset(self, asset_id):
        asset = self._asset_metadata(asset_id)
        if not isinstance(asset.get("trial"), dict):
            raise ValueError("invalid_teaching_asset")
        recording = self.adapter.inspect(asset["recording"]["filename"])
        if (recording["sha256"] != asset["recording"]["sha256"] or
                recording["binding"] != asset["recording"]["binding"]):
            raise ValueError("skill_recording_or_binding_changed")
        return asset, recording

    def _play(self, recording, args, purpose, draft_id=None):
        if self.pending:
            raise RuntimeError("robot_busy_wait_for_completion")
        # 交给控制器的校验和必须来自刚验证过的同一份录制。
        result = self.adapter.play(recording["filename"], dict(args, _validated_recording=recording))
        if result.get("state") == "running":
            # Only the play reply may carry the completion gate's response mark.
            # Concurrent info calls include the draft and must never release it.
            action_id = str(result["action_id"])
            self.pending = {"action_id": action_id, "purpose": purpose}
            if purpose == "trial":
                self.draft["trial"] = {"status": "running", "action_id": action_id}
            self.observer = threading.Thread(target=self._observe,
                args=(action_id, purpose, draft_id), name="teaching-completion", daemon=True)
            self.observer.start()
        return result

    def _run(self, args):
        result = super()._run(args)
        if result.get("executed") is False:
            # A3 has no execution_binding capability. Each run requires manual consent.
            result["next_step"] = "询问用户本次活动空间、使用条件及双臂接管，得到确认后再执行"
            if "speed_scale" in args:
                result["execution_arguments"]["speed_scale"] = args["speed_scale"]
        return result

    def _skill_definition(self, asset_id, metadata):
        skill = super()._skill_definition(asset_id, metadata)
        skill["instruction"] = (
            f"这是 {self.adapter.title} 的已示教录制技能，资产 ID：{asset_id}。\n"
            f"用户描述：{metadata['description']}\n使用条件：{metadata['conditions']}\n"
            f"1. 调用当前设备的 {self.name}.preview，参数：" + json.dumps({"asset_id": asset_id}) + "。\n"
            "2. 预览成功没有执行动作。每次执行都需要用户明确确认本次使用条件、移动路径、活动空间和双臂接管。"
            "同一次尚未执行的请求中，用户已明确确认的条件无需重复询问。缺少确认时只询问缺少的条件并等待答复。"
            "用户只说技能名称或‘抬手’不等于已确认环境与接管。未取得确认不得填写 true，已明确确认时应据实填写 true，不得原样照抄预览中的 false。未执行不得播报动作已完成。\n"
            f"3. 取得确认后调用 {self.name}.run，必须一次传齐以下参数 " + json.dumps({"asset_id": asset_id,
                "execute": True, "preview_id": "替换为本次预览返回的完整 preview_id", "workspace_clear": True,
                "take_control": True}, ensure_ascii=False) + "。每次都带 asset_id，不能只传 preview_id。\n"
            "4. 缺少参数只补齐该参数，不得换动作或猜测起点；等待用户答复导致预览过期时重新预览。重新预览不会抹掉用户对同一次尚未执行请求的明确确认。"
            "若动作已执行、停止/重启、模式/标定/环境改变或授权被撤销，不得复用此前确认。user_confirmation_required 表示当前调用参数未确认；先核对用户答复和实际参数，不要重复发送两个 false。\n"
            "预览不通过时报告原因，不得改录制或绕过检查。"
            + self.adapter.replay_instruction +
            "设备/标定绑定由驱动强制检查。running 只表示已提交，等待 ACP 完成或通过 info 核对相同 action_id 的终态。"
            "若 trajectory_completed=true 且 stop_error 存在，录制轨迹已结束，但停止交权当时未确认；"
            "调用 info 核对同一 action_id 和 stop.operation_id 对应的 release，按实际状态报告，不得自动重放。"
            "只报告回执给出的错误原因，不得猜测碰撞、遮挡或障碍物；交权未确认不等于轨迹没有执行。"
            "停止使用 stop 并等待完成结果。动作完成不等于任务效果成功，按需让用户确认。"
            "本技能保持录制时环境和物体布置，不具有视觉泛化或物体定位能力。"
        )
        return skill

    def _check_references(self, filename):
        if self.adapter.capture and self.adapter.capture[2] == filename:
            raise _RecordingInUse("请先点击「结束录制」取回这段轨迹。")
        # Read only the small manifests, never deserialize every referenced trajectory.
        for directory, read in ((self.directory, self._asset_metadata),
                                (self.directory / "drafts", self._load_draft)):
            # glob can hide directory read errors. Only missing directories are empty.
            try:
                names = os.listdir(directory)
            except FileNotFoundError:
                continue
            except OSError as exc:
                raise ValueError(f"无法核对录制引用，请检查目录 {directory.name}。") from exc
            for name in names:
                ident, extension = os.path.splitext(name)
                if extension != ".json" or not _MANIFEST_ID.fullmatch(ident):
                    continue
                try:
                    reference = read(ident)["recording"]["filename"]
                except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
                    raise ValueError(f"无法核对录制引用，请检查 {directory.name}/{name}。") from exc
                if reference == filename:
                    raise _RecordingInUse("录制已被保存的技能或待验证动作引用，不能改名、覆盖或删除。")

    def _name_conflict(self, args, clip, identity):
        """Bind explicit overwrite consent to the exact source, destination and draft."""
        store = self.adapter.store
        name = args.get("name")
        matches = store.conflicts(clip["filename"], name)
        if store.title(clip["filename"]) == name.strip():
            matches = []
        confirming = args.get("execute") is True
        expired = "覆盖确认已失效，请重新输入录制名称。"
        if confirming:
            preview = self.overwrite_preview
            if not preview or args.get("preview_id") != preview[0]:
                raise ValueError(expired)
        self.overwrite_preview = None
        if confirming and len(matches) != 1:
            raise ValueError(expired)
        if not matches:
            return None
        conflict = {"conflict": True, "name": name.strip(), "executed": False}
        if len(matches) != 1:
            return {**conflict, "reason": "已有多段同名录制，无法确定要覆盖的文件，请更改名字。"}
        target, = matches
        try:
            self._check_references(target)
        except _RecordingInUse as exc:
            if confirming:
                raise
            return {**conflict, "reason": str(exc)}
        target_identity = store.identity(target)
        original = store.inspect(target)
        signature = (args["draft_id"], name, clip["filename"], identity, clip["sha256"],
                     target, target_identity, original["sha256"])
        if not confirming:
            token = secrets.token_hex(16)
            self.overwrite_preview = token, time.monotonic() + 60, signature
            return {**conflict, "filename": target, "preview_id": token,
                    "duration_seconds": original["duration_seconds"], "frames": original["frames"]}
        if time.monotonic() >= preview[1] or signature != preview[2]:
            raise ValueError(expired)
        return {"target": target, "identity": target_identity}

    def _manage_recording(self, action, args):
        self._idle()
        store, control = self.adapter.store, self.adapter.control
        renaming = action == "name_recording"
        draft = self._current(args) if renaming else self.draft or {}
        current = draft.get("recording") or {}
        filename = current.get("filename") if renaming else args.get("filename")
        if not filename:
            raise ValueError("complete_recording_required")
        selected = current.get("filename") == filename
        if selected and (draft.get("saved") or draft.get("imported")):
            raise ValueError("录制已被技能或导入动作引用。")
        identity = store.identity(filename)
        self._check_references(filename)
        clip = store.inspect(filename)
        if selected and current["sha256"] != clip["sha256"]:
            raise ValueError("recording_changed_record_again")
        if renaming:
            replace = self._name_conflict(args, clip, identity)
            if replace and replace.get("conflict"):
                return replace
        else:
            signature = (filename, identity, clip["sha256"], draft.get("id"))
            if args.get("execute") is not True:
                token = secrets.token_hex(16)
                self.delete_preview = token, time.monotonic() + 60, signature
                return {"filename": filename, "name": store.title(filename), "preview_id": token,
                        "duration_seconds": clip["duration_seconds"], "frames": clip["frames"], "executed": False}
            preview, self.delete_preview = self.delete_preview, None
            if (not preview or args.get("preview_id") != preview[0] or time.monotonic() >= preview[1]
                    or signature != preview[2]):
                raise ValueError("删除确认已失效，请重新选择录制。")
        # Serialize the final file operation with direct Control play requests.
        # Keep the large checksum read outside the controller's lock.
        with control.lock:
            if (control.last_action or {}).get("status") == "running":
                raise ValueError("robot_busy_wait_for_completion")
            if renaming:
                if replace:
                    new = store.overwrite(filename, replace["target"], identity, replace["identity"])
                else:
                    new = store.rename(filename, args.get("name"), identity)
                current.update(filename=new, name=store.title(new))
            else:
                store.delete(filename, identity)
                if selected:
                    self.draft = self.record_started = None
            latest = (control.last_recording or {}).get("filename")
            if latest == filename:
                control.last_recording = dict(control.last_recording, filename=new) if renaming else None
            elif renaming and replace and latest == new:
                # 保存的轨迹只包含合并后的帧，无法还原原始发送和过渡帧各自的数量。
                control.last_recording = {"filename": new, "complete": True, "active": False, "paused": False,
                                          "reason": "recording_overwritten", "frames": clip["frames"],
                                          "duration_s": clip["duration_s"]}
        self.adapter.preview = self.delete_preview = self.overwrite_preview = None
        if renaming:
            return {"filename": new, "name": current["name"], "overwritten": bool(replace)}
        return {"filename": filename, "deleted": True}

    def dispatch(self, action, args):
        # 画布切换动作后可能仍带有隐藏的倍速字段。
        if "speed_scale" in args and action not in ("preview", "run", "trial"):
            args = {key: value for key, value in args.items() if key != "speed_scale"}
        if action in ("new", "draft_open", "import"):
            with self.lock:
                if action == "new" and "draft_id" in args:
                    self._current(args)
                result = super().dispatch(action, args)
                # 只有切换成功才清除原草稿的自动落盘记录和待确认操作。
                self.adapter.capture = None
                self.delete_preview = self.overwrite_preview = None
                return result
        if action not in self._edits and action != "record":
            # In particular, stop must remain reachable during file validation.
            return super().dispatch(action, args)
        with self.lock:
            self._validate(action, args)
            if self.closed:
                raise RuntimeError("teaching_service_closed")
            if action in self._edits:
                return self._manage_recording(action, args)
            draft = self._current(args)
            if draft.get("recording") or draft.get("saved"):
                raise ValueError("已有录制，请点「重新录制」创建新草稿。")
            # 空草稿绑定实际接受录制请求的会话，允许遥操重启后继续录制。
            result = self.adapter.record()
            draft["teleop_id"] = self.adapter.capture[0]
            self.record_started = time.monotonic()
            return result


def teaching_plugin(control):
    return A3TeachingPlugin(A3TeachingAdapter(control), control.store.directory.parent / "skills", "a3_teaching")
