"""Core controls for the Q1 factory upper-body teaching library."""
from dataclasses import dataclass
from threading import Lock

from common.vendor_runtime import action_schema, tool


@dataclass(frozen=True)
class Session:
    kind: str
    owner: str
    key: str = ""
    uncertain: bool = False


class ActionRecordingCard:
    PREFIX = "action_recording"

    def __init__(self, domain, *, robot=None):
        if robot is None:
            from recording_robot import RecordingRobot
            robot = RecordingRobot(domain)
        self.robot = robot
        self._lock = Lock()
        self._operation = Lock()
        self._session = None
        self._selected = {}
        self._options = []

    def get_tool(self):
        with self._lock:
            options = list(self._options)
        actions = {
            "start": ([], "启用卡片"),
            "stop": ([], "停用卡片"),
            "config": (["resource_key"], "保存选中的回放动作"),
            "info": ([], "查看本卡发起的录制或回放请求"),
            "list_recordings": ([], "从机身刷新已录动作及回放选项"),
            "start_recording": ([], "开始上肢示教录制。机身稳定后，现场人员可轻柔引导上肢。"),
            "finish_and_save_recording": ([], "结束本卡发起的录制并请求厂家保存"),
            "play_recording": (["resource_key"], "回放指定的机身动作；留空时使用卡片设置中的选择"),
            "stop_playback": ([], "请求停止本卡发起的回放"),
            "confirm_session_ended": ([], "已在现场确认录制或回放结束后，清除本卡的会话记录"),
        }
        key_schema = {"type": "string", "description": "机身动作库返回的资源标识"}
        if options:
            # The canvas preselects the first enum entry. It must not play an arbitrary motion.
            input_choices = [{"const": "", "title": "使用卡片设置中的选择"}, *options]
            key_schema.update(enum=[item["const"] for item in input_choices], oneOf=input_choices)
        definition = tool(self.PREFIX, "actuator", "Q1 上肢动作示教录制、保存和选择回放", action_schema(actions, {
            "resource_key": key_schema,
        }))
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
        help_text = f"机身共有 {len(options)} 个可选示教动作。" if options else "动作库为空。结束并保存录制后，再次点击检测。"
        return {"state": "ready", "recordings": recordings, "count": len(options),
                "options": {"resource_key": options},
                "help": {"resource_key": help_text}}

    @staticmethod
    def _reject(message):
        return {"state": "rejected", "accepted": False, "message": message}

    def _command(self, action, owner, key):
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
            session = Session(kind, owner, key if kind == "playback" else "")
        elif not session or session.kind != kind or session.owner != owner:
            return self._reject("当前卡片没有对应的录制或回放会话。")
        elif session.uncertain:
            return self._reject("上次请求结果未知。请在厂家 App 或现场确认操作已结束，再清除本卡会话。")

        try:
            if action == "start_recording":
                result = self.robot.start_recording()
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
        with self._lock:
            if accepted is True:
                self._session = session if starting else None
            elif accepted is not False:
                self._session = Session(session.kind, session.owner, session.key, uncertain=True)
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
                        "session_resource_key": session.key if session and session.key else None,
                        "result_unknown": bool(session and session.uncertain)}
        if action == "list_recordings":
            return self._list()
        if action not in ("start_recording", "finish_and_save_recording", "play_recording",
                          "stop_playback", "confirm_session_ended"):
            return None
        if not self._operation.acquire(blocking=False):
            return self._reject("上一项操作正在处理。")
        try:
            key = args.get("resource_key", "")
            if not isinstance(key, str):
                return self._reject("动作标识必须为字符串。")
            with self._lock:
                key = key or self._selected.get(owner, self._selected.get("", ""))
            return self._command(action, owner, key)
        finally:
            self._operation.release()
