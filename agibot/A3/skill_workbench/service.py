"""A3 teaching orchestration. Publishing a verified recording never authorizes future runs."""
import copy
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import stat
import tempfile
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from agibot.A3.teleop_replay import MAX_SPEED_SCALE, MIN_SPEED_SCALE, validate_speed_scale
from .package import pack, read_package, SCHEMA as PACKAGE_SCHEMA, SKILL_FIELDS

PROTOCOL = "motus.workbench/1"
ASSET_SCHEMA = "motus.teaching.asset/1"
_MANIFEST_ID = re.compile(r"[a-f0-9]{32}")


class _RecordingInUse(ValueError):
    pass


@contextmanager
def _atomic_output(path, prefix, mode="w", encoding=None):
    fd, temp = tempfile.mkstemp(prefix=prefix, dir=path.parent)
    try:
        with os.fdopen(fd, mode, encoding=encoding) as stream:
            yield stream
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp, path)
    finally:
        Path(temp).unlink(missing_ok=True)


def _read_manifest(path, error, encoding=None):
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, "r", encoding=encoding) as stream:
        info = os.fstat(stream.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_size > 32768:
            raise ValueError(error)
        try:
            manifest = json.load(stream)
        except RecursionError as exc:
            raise ValueError(error) from exc
        if not isinstance(manifest, dict):
            raise ValueError(error)
        return manifest


class TeachingPlugin:
    def __init__(self, adapter, directory, name):
        self.adapter, self.directory, self.name = adapter, Path(directory), name
        self.lock = threading.RLock()
        self.draft = None
        self.pending = None
        self.last_run = None
        self.closed = False
        self.observer = None
        self.record_started = None
        self.delete_preview = self.overwrite_preview = None
        self.boot_id = uuid4().hex
        # Keep validation independent of the mutable schema handed to the canvas.
        self._fields = self.get_tools()[0]["inputSchema"]["properties"]

    def start(self):
        self.closed = False

    def stop(self):
        self.closed = True
        self.adapter.stop()
        if self.observer:
            self.observer.join(4)

    def get_tools(self):
        fields = {
            "instance_id": {"type": "string", "x-ui-hidden": True},
            "_trace_id": {"type": "string", "x-ui-hidden": True},
            "draft_id": {"type": "string", "description": "当前示教草稿 ID"},
            "filename": {"type": "string", "description": "已有完整录制文件"},
            "asset_id": {"type": "string", "description": "技能指令中的资产 ID；预览和正式执行都必须传同一个 ID"},
            "execute": {"type": "boolean", "default": False, "description": "正式执行必须为 true；先 preview，按 confirmation_required 判断是否需要人工确认"},
            "preview_id": {"type": "string", "description": "本次 preview 返回的完整编号，正式执行必填；不得省略或自行编造"},
            "workspace_clear": {"type": "boolean", "description": "用户确认本次活动空间已清空"},
            "take_control": {"type": "boolean", "description": "用户确认本次接管机器人"},
            "effect_confirmed": {"type": "boolean", "description": "用户已观察并确认本次试运行的效果"},
            "package": {"type": "string", "format": "file", "accept": ".motus-skill,.zip",
                        "uploadTo": "mcp", "description": "选择动作包，上传至当前设备后导入；不会执行动作"},
            **{key: {"type": "string"} for key in SKILL_FIELDS},
            "speed_scale": {"type": "number", "minimum": MIN_SPEED_SCALE, "maximum": MAX_SPEED_SCALE, "default": 1.,
                            "description": "本次回放倍速，0.5 到 2 倍。更改初始倍速后请重新预览。"},
        }
        # 工作台使用完整动作列表，画布参数表只公开以下七项。
        actions = ["start", "info", "ui", "new", "check", "begin", "record", "finish", "inspect", "trial",
                   "save", "run", "preview", "stop", "package_definition", "export", "import", "draft_list",
                   "draft_open", "name_recording", "delete_recording"]
        schema = action_schema({
            "start": ([], "准备示教扩展，不连接或移动机器人"),
            "info": ([], "读取示教进度和运行完成结果"),
            "preview": (["asset_id", "speed_scale"], "只读预览技能，返回本次执行所需的预览编号和确认参数"),
            "run": (["asset_id", "execute", "preview_id", "workspace_clear", "take_control", "speed_scale"],
                    "执行已保存技能。先预览并确认本次路径与双臂接管。running 表示已提交。"),
            "stop": ([], "请求原控制器停止，读取 info 确认完成结果"),
            "import": (["package"], "检查上传的动作包并创建待验证草稿；随后打开录制技能继续试运行"),
            "export": (["asset_id"], "在设备保存完整动作包并返回文件路径，不执行动作"),
        }, fields)
        schema["properties"]["action"]["enum"] = actions
        schema["additionalProperties"] = False
        schema["x-resource"] = self.adapter.resources
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop"}}
        schema["x-stop"] = {"pending_flags": {"busy": True, "authority_released": False}}
        schema["x-completion"] = {"actions": ["run"], "timeout": self.adapter.completion_timeout}
        schema["x-workbench"] = {"protocol": PROTOCOL, "kind": "skill-authoring",
                                 "title": "录制技能 · " + self.adapter.title, "entry": "ui", "actions": list(actions)}
        schema["x-skill-package"] = {"schema": PACKAGE_SCHEMA, "persistent_execution": False}
        schema["properties"]["action"]["oneOf"] = [
            {"const": a, "title": {"ui": "录制技能", "run": "运行技能", "import": "导入动作包",
                                    "export": "导出动作包"}.get(a, a)} for a in actions]
        schema["x-action-params"]["preview"]["required"] = ["asset_id"]
        schema["x-action-params"]["run"]["required"] = ["asset_id", "execute", "preview_id"]
        schema["x-action-params"]["import"]["required"] = ["package"]
        schema["x-action-params"]["export"]["required"] = ["asset_id"]
        description = ("A3 双臂示教技能。回放前在 preview 和 run 中指定相同的 speed_scale，默认 1 倍。"
                       "实际倍速受轨迹限速约束，回放开始后保持不变。")
        return [tool(self.name, "actuator", description, schema)]

    def _validate(self, action, args):
        if action not in self._fields["action"]["enum"]:
            raise ValueError("unknown_teaching_action")
        for key, value in args.items():
            if key == "_tool_name":
                continue
            prop = self._fields.get(key)
            if prop is None or (prop["type"] == "boolean" and type(value) is not bool) or (
                    prop["type"] == "string" and (not isinstance(value, str) or len(value) > 4000)):
                raise ValueError("invalid_teaching_argument_" + key)
        if "speed_scale" in args:
            validate_speed_scale(args["speed_scale"])

    def _current(self, args):
        if not self.draft or args.get("draft_id") != self.draft["id"]:
            raise ValueError("teaching_draft_changed_reload")
        return self.draft

    def _idle(self):
        if self.pending or self.adapter.info()["busy"]:
            raise RuntimeError("robot_busy_wait_for_completion")

    def _persist_draft(self):
        if not self.draft or not self.draft.get('imported'):
            return
        directory = self.directory / 'drafts'
        directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        path = directory / (self.draft['id']+'.json')
        if self.draft.get('saved'):
            path.unlink(missing_ok=True)
            return
        # Only persist the binding. Rebuild the trajectory preview when reopening the draft.
        recording = {k: self.draft['recording'][k] for k in ('filename', 'sha256', 'binding')}
        value = dict(self.draft, recording=recording, boot_id=self.boot_id)
        with _atomic_output(path, ".draft-") as stream:
            json.dump(value, stream, ensure_ascii=False, allow_nan=False)

    def _load_draft(self, ident):
        if not isinstance(ident, str) or not _MANIFEST_ID.fullmatch(ident):
            raise ValueError('invalid_draft_id')
        path = self.directory / 'drafts' / (ident+'.json')
        draft = _read_manifest(path, "invalid_import_draft")
        if draft.get('id') != ident or not draft.get('imported'):
            raise ValueError('invalid_import_draft')
        if draft.get('boot_id') != self.boot_id or (draft.get('trial') or {}).get('status') == 'running':
            draft['trial'] = None
        return draft

    def _validated_package(self, manifest, data):
        # Only a locally confirmed receipt can skip a new trial.
        for path in self.directory.glob('*.json'):
            try:
                asset, recording = self._read_asset(path.stem)
                if (asset.get('effect_confirmed') and asset.get('trial', {}).get('status') == 'completed'
                        and asset['metadata'] == manifest['skill']
                        and self.adapter.export_recording(recording) == data
                        and all(manifest['compatibility'].get(k) == v
                                for k, v in self.adapter.compatibility().items()
                                if k not in ('driver_version', 'labels'))):
                    return {'skill': self._skill_definition(asset['id'], asset['metadata']),
                            'asset_id': asset['id'], 'reused': True, 'requires_local_trial': False}
            except (ValueError, OSError, KeyError):
                continue

    def _recording(self, draft):
        if not draft.get("recording"):
            raise ValueError("complete_recording_required")
        recording = self.adapter.inspect(draft["recording"]["filename"])
        if recording["sha256"] != draft["recording"]["sha256"]:
            raise ValueError("recording_changed_record_again")
        return recording

    def _observe(self, action_id, purpose, draft_id):
        # Completion comes from the underlying controller, never elapsed duration.
        try:
            outcome = self.adapter.wait(action_id)
            if outcome.get("action_id") != action_id or outcome.get("status") not in {"completed", "cancelled", "error"}:
                raise RuntimeError("invalid_motion_completion")
        except Exception as exc:
            outcome = {"action_id": action_id, "status": "error", "result": {"reason": str(exc)}}
            try:
                self.adapter.stop()
            except Exception:
                pass
        with self.lock:
            if purpose == "trial" and self.draft and self.draft["id"] == draft_id:
                self.draft["trial"] = outcome
                try:
                    self._persist_draft()
                except OSError as exc:
                    self.draft['trial'] = {'action_id': action_id, 'status': 'error',
                                           'result': {'reason': 'draft_persistence_failed: '+str(exc)}}
            elif purpose == "run":
                self.last_run = outcome
            self.pending = None
        # The adapter's motion owner delivers ACP for this same action_id. Do
        # not send a second event; Core correlates by ID, not by card name.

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
        if not args.get("asset_id"):
            raise ValueError("missing_asset_id: 预览和正式执行均须传技能指令中的 asset_id；没有执行动作")
        _, recording = self._read_asset(args["asset_id"])
        if args.get("execute") is True:
            if not args.get("preview_id"):
                raise ValueError("missing_preview_id: 请保留 asset_id 并补齐本次预览的 preview_id；没有执行动作")
            if args.get("workspace_clear") is not True or args.get("take_control") is not True:
                raise ValueError("user_confirmation_required: 请先询问用户本次路径、环境和双臂接管；不得自行将确认字段设为 true")
        result = self._play(recording, args, "run")
        if result.get("executed") is False:
            result.update(
                asset_id=args["asset_id"], confirmation_required=True,
                execution_policy={"enabled": False, "source": "manual", "binding_changed": False, "supported": False},
                next_step="询问用户本次活动空间、使用条件及双臂接管，得到确认后再执行",
                execution_arguments={"asset_id": args["asset_id"], "execute": True,
                                     "preview_id": result["preview_id"], "workspace_clear": False, "take_control": False},
            )
            if "speed_scale" in args:
                result["execution_arguments"]["speed_scale"] = args["speed_scale"]
        return result

    def _asset_metadata(self, asset_id):
        if not isinstance(asset_id, str) or not _MANIFEST_ID.fullmatch(asset_id):
            raise ValueError("invalid_teaching_asset_id")
        asset = _read_manifest(self.directory / (asset_id + ".json"), "invalid_teaching_asset", encoding="utf-8")
        if asset.get("schema") != ASSET_SCHEMA or asset.get("id") != asset_id or asset.get("adapter") != self.name:
            raise ValueError("incompatible_teaching_asset")
        return asset

    def _read_asset(self, asset_id):
        asset = self._asset_metadata(asset_id)
        recording = self.adapter.inspect(asset["recording"]["filename"])
        if (recording["sha256"] != asset["recording"]["sha256"] or
                recording["binding"] != asset["recording"]["binding"]):
            raise ValueError("skill_recording_or_binding_changed")
        return asset, recording

    def _save(self, draft, args):
        self._idle()
        recording = self._recording(draft)
        if not draft.get("trial") or draft["trial"].get("status") != "completed":
            raise ValueError("successful_trial_required")
        if args.get("effect_confirmed") is not True:
            raise ValueError("user_effect_confirmation_required")
        metadata = {}
        for key, limit in SKILL_FIELDS.items():
            value = args.get(key, "").strip()
            if key in ("description", "phrase") and not value:
                value = metadata["name"]
            if not value or len(value) > limit:
                raise ValueError("required_skill_field_" + key)
            metadata[key] = value
        if draft.get("saved"):
            if draft["saved"]["metadata"] != metadata:
                raise ValueError("skill_already_saved_create_new_draft")
            return {"skill": draft["saved"]["skill"], "asset_id": draft["id"]}
        asset_id = draft["id"]
        skill = self._skill_definition(asset_id, metadata)
        asset = {"schema": ASSET_SCHEMA, "id": asset_id, "adapter": self.name,
                 "recording": {k: recording[k] for k in ("filename", "sha256", "binding")},
                 "metadata": metadata, "trial": draft["trial"], "effect_confirmed": True,
                 "created_at": time.time(), "skill": skill}
        self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        with _atomic_output(self.directory / (asset_id + ".json"), ".asset-", encoding="utf-8") as stream:
            json.dump(asset, stream, ensure_ascii=False, allow_nan=False)
        draft["saved"] = asset
        self._persist_draft()
        return {"skill": skill, "asset_id": asset_id}

    def _skill_definition(self, asset_id, metadata):
        return {
            "slug": "taught-" + asset_id, "name": metadata["name"],
            "oneLiner": metadata["phrase"], "description": metadata["description"],
            "category": "robotics", "version": "1.0.0", "requiredTools": [self.name],
            "instruction": (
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
            ),
            "compatibility": self.adapter.compatibility(),
            "attachment": {"schema": PACKAGE_SCHEMA, "tool": self.name, "asset_id": asset_id},
        }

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
                    self.adapter.store.title(reference)  # Validate the filename without reading the trajectory.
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

    def _switch_draft(self, action, args):
        if action == "new":
            if self.closed:
                raise RuntimeError("teaching_service_closed")
            if "draft_id" in args:
                self._current(args)
            if args.get("filename"):
                self._idle()
            else:
                status = self.adapter.info()
                if self.pending or not status.get("can_prepare", not status["busy"]):
                    raise RuntimeError("robot_busy_wait_for_completion")
            recording = self.adapter.inspect(args["filename"]) if args.get("filename") else None
            self._persist_draft()
            self.draft = {"id": uuid4().hex, "recording": recording, "trial": None}
            self.record_started = None
            return copy.deepcopy(self.draft)

        self._idle()
        if self.draft and self.draft.get("recording") and not self.draft.get("saved") and not self.draft.get("imported"):
            raise ValueError("finish_or_discard_current_draft_before_import")
        if action == "draft_open":
            self._persist_draft()
            draft = self._load_draft(args.get('draft_id'))
            draft['recording'] = self._recording(draft)
            self.draft = draft
            return {'draft': copy.deepcopy(draft)}

        manifest, data = read_package(args.get("package"))
        reused = self._validated_package(manifest, data)
        if reused:
            asset, recording = self._read_asset(reused['asset_id'])
            self._persist_draft()
            self.draft = {'id': asset['id'], 'recording': recording, 'trial': asset['trial'],
                          'saved': asset}
            return {**reused, 'executed': False,
                    'next_step': '已复用本机验证记录。选择「录制技能」打开工作台，保存到当前技能库。'}
        self._persist_draft()
        recording = self.adapter.import_recording(manifest, data)
        self.draft = {"id": uuid4().hex, "recording": recording, "trial": None,
                      "imported": {"metadata": manifest["skill"], "compatibility": manifest["compatibility"]}}
        self.record_started = None
        self._persist_draft()
        return {"draft": copy.deepcopy(self.draft), "requires_local_trial": True, "installed": False,
                "executed": False, "next_step": "选择「录制技能」打开工作台，检查并试运行；导入尚未执行动作。"}

    def dispatch(self, action, args):
        # 画布切换动作后可能仍带有隐藏的倍速字段。
        if "speed_scale" in args and action not in ("preview", "run", "trial"):
            args = {key: value for key, value in args.items() if key != "speed_scale"}
        switch_draft = action in ("new", "draft_open", "import")
        edit_recording = action in ("name_recording", "delete_recording")
        validate_locked = switch_draft or edit_recording or action == "record"
        if not validate_locked:
            self._validate(action, args)
        # Stop must remain reachable while file validation or a slow read is in progress.
        if action == "stop":
            return self.adapter.stop()
        if action == "ui":
            return {"protocol": PROTOCOL, "html": Path(__file__).with_name("workbench.html").read_text(encoding="utf-8")}
        with self.lock:
            if validate_locked:
                self._validate(action, args)
            if switch_draft:
                result = self._switch_draft(action, args)
                # 只有切换成功才清除原草稿的自动落盘记录和待确认操作。
                self.adapter.capture = None
                self.delete_preview = self.overwrite_preview = None
                return result
            if action == 'draft_list':
                drafts = []
                for path in (self.directory / 'drafts').glob('*.json'):
                    try:
                        draft = self._load_draft(path.stem)
                        drafts.append({'id': draft['id'], 'name': draft['imported']['metadata']['name'],
                                       'compatibility': draft['imported']['compatibility']})
                    except (ValueError, KeyError, OSError, TypeError, AttributeError):
                        continue
                return {'drafts': drafts}
            if action in ("package_definition", "export"):
                asset, recording = self._read_asset(args.get("asset_id"))
                if action == "package_definition":
                    return {"skill": self._skill_definition(asset["id"], asset["metadata"])}
                compatibility = self.adapter.compatibility()
                manifest, data = pack(asset["metadata"], compatibility,
                                      self.adapter.export_recording(recording), compatibility["recording_schema"])
                directory = self.directory / 'exports'
                directory.mkdir(parents=True, exist_ok=True, mode=0o700)
                path = directory / (asset['id'] + '.motus-skill')
                with _atomic_output(path, ".package-", "wb") as stream:
                    stream.write(data)
                return {'path': str(path.resolve()), 'bytes': len(data), 'sha256': hashlib.sha256(data).hexdigest(),
                        'manifest': manifest, 'executed': False,
                        'message': '动作包已保存在设备。此路径属于设备容器，网页不会自动下载或上传技能广场。'}
            if action == "info":
                status = self.adapter.info()
                try:
                    compatibility = self.adapter.compatibility()
                except (ValueError, KeyError):
                    # Keep the check page usable until the model is available.
                    compatibility = None
                if (status.get("recording") or {}).get("recording") and self.record_started is not None:
                    status["recording"]["elapsed_seconds"] = max(0, time.monotonic() - self.record_started)
                return {**status, "title": self.adapter.title,
                        "execution_policy": {"supported": False},
                        "presentation": copy.deepcopy(self.adapter.presentation),
                        "compatibility": compatibility,
                        "busy": bool(self.pending) or status["busy"],
                        "draft": copy.deepcopy({k: v for k, v in (self.draft or {}).items() if k != "saved"}),
                        "saved": copy.deepcopy((self.draft or {}).get("saved", {}).get("metadata")),
                        "last_run": copy.deepcopy(self.last_run)}
            if self.closed:
                raise RuntimeError("teaching_service_closed")
            if action == "start":
                return {"state": "ready", "executed": False}
            if action == "check":
                return self.adapter.check()
            if action in ("preview", "run"):
                return self._run(dict(args, execute=False) if action == "preview" else args)
            if edit_recording:
                return self._manage_recording(action, args)
            draft = self._current(args)
            if action == "record":
                if draft.get("recording") or draft.get("saved"):
                    raise ValueError("已有录制，请点「重新录制」创建新草稿。")
                # 空草稿绑定实际接受录制请求的会话，允许遥操重启后继续录制。
                result = self.adapter.record()
                draft["teleop_id"] = self.adapter.capture[0]
                self.record_started = time.monotonic()
                return result
            if action == "save":
                return self._save(draft, args)
            if action == "inspect":
                return {"recording": self._recording(draft), "start": self.adapter.start_difference(draft["recording"]["filename"])}
            if draft.get("saved"):
                raise ValueError("skill_already_saved_create_new_draft")
            if action == "begin":
                if draft.get("recording"):
                    raise ValueError("create_new_draft_to_record_again")
                return self.adapter.begin(args)
            if action == "finish":
                result = self.adapter.finish()
                if result.get("complete"):
                    draft["recording"] = self.adapter.inspect(result["filename"])
                    draft["trial"] = None
                return result
            if action == "trial":
                recording = self._recording(draft)
                return self._play(recording, args, "trial", draft["id"])
        raise ValueError("unknown_teaching_action")
