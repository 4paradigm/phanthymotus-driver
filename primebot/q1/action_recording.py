"""Core controls for the Q1 factory upper-body teaching library."""
from __future__ import annotations

from dataclasses import dataclass, replace
from threading import Lock

from common.vendor_runtime import action_schema, tool
from recording_robot import DEFAULT_KEY, RecordingRobot


@dataclass(frozen=True)
class Session:
    kind: str
    owner: str
    key: str = ""
    uncertain: bool = False
    recording_name: str = ""
    baseline: frozenset | None = None


class ActionRecordingCard:
    PREFIX = "action_recording"

    def __init__(self, domain, *, robot=None):
        self.robot = RecordingRobot(domain) if robot is None else robot
        self._lock = Lock()
        self._operation = Lock()
        self._session = None
        self._selected = {}
        self._options = []
        self._targets = {}

    def get_tool(self):
        with self._lock:
            options = list(self._options)
            targets = [{"const": name, "title": name} for name in self._targets]
        actions = {
            "start": ([], "启用卡片"),
            "stop": ([], "停用卡片"),
            "config": (["resource_key"], "保存选中的回放动作"),
            "info": ([], "查看本卡发起的录制或回放请求"),
            "list_recordings": ([], "从机身刷新已录动作及回放选项"),
            "start_recording": (["recording_name"], "开始上肢示教录制，可指定保存时使用的动作名称"),
            "finish_and_save_recording": ([], "结束本卡发起的录制并请求厂家保存"),
            "play_recording": (["resource_key"], "回放指定的机身动作；留空时使用卡片设置中的选择"),
            "stop_playback": ([], "请求停止本卡发起的回放"),
            "rename_recording": (["target_recording", "recording_name"], "给指定的机身示教动作改名"),
            "delete_recording": (["target_recording", "confirm_delete"], "永久删除指定的一条机身示教动作"),
            "confirm_session_ended": ([], "已在现场确认录制或回放结束后，清除本卡的会话记录"),
        }
        key_schema = {"type": "string", "description": "机身动作库返回的资源标识"}
        if options:
            # The canvas preselects the first enum entry. It must not play an arbitrary motion.
            input_choices = [{"const": "", "title": "使用卡片设置中的选择"}, *options]
            key_schema.update(enum=[item["const"] for item in input_choices], oneOf=input_choices)
        target_schema = {"type": "string", "title": "指定动作",
                         "description": "先检测动作库，选择或填写列表中的完整文件名（含时间戳和 .csv）"}
        if targets:
            choices = [{"const": "", "title": "请选择要操作的动作"}, *targets]
            target_schema.update(enum=[item["const"] for item in choices], oneOf=choices)
        schema = action_schema(actions, {
            "resource_key": key_schema,
            "recording_name": {"type": "string", "title": "动作名称", "maxLength": 32,
                               "description": "1 至 32 个汉字、字母、数字或短横线。开始录制时可留空。"},
            "target_recording": target_schema,
            "confirm_delete": {"type": "boolean", "title": "确认永久删除",
                               "description": "确认从机身动作库永久删除所选动作，无法撤销。"},
        })
        schema["x-is-dangerous"] = True
        schema["x-action-params"]["start_recording"]["required"] = []
        for action in ("delete_recording", "rename_recording"):
            schema["x-action-params"][action]["required"] = actions[action][0]
        schema["allOf"] = [
            {"if": {"properties": {"action": {"const": "delete_recording"}}},
             "then": {"required": ["target_recording", "confirm_delete"],
                      "properties": {"confirm_delete": {"const": True}, "target_recording": {"minLength": 1}}}},
            {"if": {"properties": {"action": {"const": "rename_recording"}}},
             "then": {"required": ["target_recording", "recording_name"],
                      "properties": {"recording_name": {"minLength": 1}, "target_recording": {"minLength": 1}}}},
        ]
        definition = tool(self.PREFIX, "actuator", "Q1 上肢示教录制、命名、回放及指定动作删除", schema)
        definition["configSchema"] = {"type": "object", "properties": {"resource_key": {
            "type": "string", "title": "回放动作", "scope": "shared", "x-sensitive": True,
            "description": "点击检测读取这台 Q1 保存的动作，选择后保存。",
            "oneOf": options, "x-options-action": "list_recordings",
        }}}
        return definition

    def start(self):
        pass

    def stop(self):
        self.robot.close()

    def _list(self):
        try:
            recordings = self.robot.list_recordings()
        except Exception as exc:
            self._invalidate()
            error = f"无法读取机身动作库：{exc}"
            return {"state": "unavailable", "error": error, "help": {"resource_key": error}}
        options = []
        for recording in recordings:
            key = recording["resource_key"]
            name = recording.get("name")
            title = f"{name}（{key}）" if name and name != key else key
            options.append({"const": key, "title": title})
        with self._lock:
            self._options = options
            self._targets = {r["name"]: dict(r) for r in recordings}
        help_text = f"机身共有 {len(options)} 个可选示教动作。" if options else "动作库为空。结束并保存录制后，再次点击检测。"
        return {"state": "ready", "recordings": recordings, "count": len(options),
                "options": {"resource_key": options,
                            "target_recording": [{"const": r["name"], "title": r["name"]} for r in recordings]},
                "help": {"resource_key": help_text}}

    @staticmethod
    def _reject(message):
        return {"state": "rejected", "accepted": False, "message": message}

    def _invalidate(self, key=None):
        with self._lock:
            self._options = []
            self._targets = {}
            if key:
                self._selected = {owner: selected for owner, selected in self._selected.items()
                                  if selected != key}

    def _edit(self, action, args, name):
        target = args.get("target_recording")
        if action == "delete_recording" and args.get("confirm_delete") is not True:
            return self._reject("永久删除必须明确确认 confirm_delete=true")
        with self._lock:
            if self._session:
                return self._reject("请先结束当前录制或回放，再修改动作库")
            recording = self._targets.get(target) if isinstance(target, str) else None
        if not recording:
            return self._reject("请先检测动作库，并单独选择要操作的动作")
        try:
            result = (self.robot.delete_recording(recording) if action == "delete_recording"
                      else self.robot.rename_recording(recording, name))
        except Exception as exc:
            result = {"accepted": None, "message": str(exc)}
        self._invalidate(recording["resource_key"] if result.get("accepted") is not False else None)
        if result.get("catalog_confirmed"):
            state = "deleted" if action == "delete_recording" else "renamed"
        else:
            state = "rejected" if result.get("accepted") is False else "unknown"
        return {**result, "state": state}

    def _command(self, action, owner, key, name):
        with self._lock:
            session = self._session
        if action == "confirm_session_ended":
            if session and session.owner != owner:
                return self._reject("请在发起操作的卡片中确认结束。")
            with self._lock:
                self._session = None
            return {"state": "idle", "message": "本卡会话记录已清除。"}

        starting = action in ("start_recording", "play_recording")
        kind = "recording" if action in ("start_recording", "finish_and_save_recording") else "playback"
        if starting:
            if session:
                return self._reject("本卡已有录制或回放请求。请先结束该操作；如已自然结束，请现场确认后清除会话。")
            if kind == "playback" and not key:
                return self._reject("请在卡片设置中检测并选择一个已录动作，或传入该动作的资源标识。")
            session = Session(kind, owner, key if kind == "playback" else "", recording_name=name)
        elif not session or session.kind != kind or session.owner != owner:
            return self._reject("当前卡片没有对应的录制或回放会话。")
        elif session.uncertain:
            return self._reject("上次请求结果未知。请在厂家 App 或现场确认操作已结束，再清除本卡会话。")

        try:
            if action == "start_recording":
                result = self.robot.start_recording(name) if name else self.robot.start_recording()
                session = replace(session, baseline=result.pop("_baseline", None))
            elif action == "finish_and_save_recording":
                result = self.robot.finish_recording()
            elif action == "play_recording":
                # The transport resolves this exact key against a fresh device catalog.
                result = self.robot.play_recording(session.key)
            else:
                result = self.robot.stop_playback(session.key)
        except Exception as exc:
            result = {"accepted": None, "message": f"厂家请求结果未知：{exc}"}
        accepted = result.get("accepted")
        if action == "finish_and_save_recording" and accepted is True:
            self._invalidate(DEFAULT_KEY)
            if session.recording_name:
                # The save and the rename are separate vendor requests. Losing
                # the rename reply must never cause a second stop/save command.
                try:
                    if session.baseline is None:
                        raise ValueError("缺少录制前的动作库快照")
                    naming = self.robot.rename_saved(session.recording_name, session.baseline)
                except Exception as exc:
                    naming = {"accepted": None, "message": str(exc)}
                result["naming"] = naming
                if naming.get("catalog_confirmed"):
                    result["recording_name"] = session.recording_name
                    result["message"] = f"已保存并命名为“{session.recording_name}”"
                else:
                    result["message"] = "保存请求已受理，命名未确认，请检测动作库后按需改名。"
        with self._lock:
            if accepted is True:
                self._session = session if starting else None
            elif accepted is not False:
                self._session = replace(session, uncertain=True)
        if accepted is True:
            state = "accepted"
        elif accepted is False:
            state = "rejected"
        else:
            state = "unknown"
        return {**result, "state": state, "execution_confirmed": False}

    def dispatch(self, action, args):
        owner = args.get("instance_id", "")
        if not isinstance(owner, str):
            return self._reject("卡片实例标识无效。")
        if action in ("start", "stop"):
            return {"state": "ready" if action == "start" else "idle"}
        if action == "config":
            key = args.get("resource_key", "")
            if not isinstance(key, str):
                return {"state": "error", "adapter_ok": False, "error": "动作标识必须为字符串。"}
            with self._lock:
                if key:
                    self._selected[owner] = key
                else:
                    self._selected.pop(owner, None)
            return {"state": "ready", "adapter_ok": True}
        if action in ("info", self.PREFIX):
            with self._lock:
                session = self._session
                return {"state": "ready", "selected_resource_key": self._selected.get(owner, self._selected.get("")),
                        "session": session.kind if session else None,
                        "recording_name": session.recording_name if session else None,
                        "session_resource_key": session.key if session and session.key else None,
                        "result_unknown": bool(session and session.uncertain)}
        if action not in ("list_recordings", "start_recording", "finish_and_save_recording", "play_recording",
                          "stop_playback", "confirm_session_ended", "rename_recording", "delete_recording"):
            return None
        if not self._operation.acquire(blocking=False):
            return self._reject("上一项操作正在处理。")
        try:
            if action == "list_recordings":
                return self._list()
            name = ""
            if action in ("start_recording", "rename_recording"):
                value = args.get("recording_name", "")
                if not isinstance(value, str):
                    return self._reject("动作名称必须为字符串")
                name = value.strip()
                if ((not name and (value or action == "rename_recording"))
                        or len(name) > 32 or name.casefold() == DEFAULT_KEY
                        or any(not (c.isalnum() or c == "-") for c in name)):
                    return self._reject("请填写 1 至 32 个汉字、字母、数字或短横线，不能使用保留名 unnamed")
            if action in ("rename_recording", "delete_recording"):
                return self._edit(action, args, name)
            key = args.get("resource_key", "")
            if not isinstance(key, str):
                return self._reject("动作标识必须为字符串。")
            with self._lock:
                key = key or self._selected.get(owner, self._selected.get("", ""))
            return self._command(action, owner, key, name)
        finally:
            self._operation.release()
