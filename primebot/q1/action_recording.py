"""Core controls for the Q1 factory upper-body teaching library."""
from __future__ import annotations

import time
from dataclasses import dataclass, replace
from threading import Event, Lock, Thread
from uuid import uuid4

from common.snapshot_archive import acp_notify
from common.vendor_runtime import action_schema, tool
from preset_postures import BODY
from recording_robot import DEFAULT_KEY, RecordingRobot


RECORDING_TIMEOUT = 315  # Firmware limit of 300 s plus time for saving.
PLAYBACK_TIMEOUT = 330
PLAYBACK_POLL = 0.3
NATURAL_END = 4  # Q1 task engine's MC playback-ended result
SESSION_START_ACTIONS = ("start_recording", "play_recording")


def _target_choices(recordings):
    # Keep the versioned value so a stale selection cannot edit a new recording
    # that happens to have the same user-given name.
    return [{"const": row["name"], "title": row["resource_key"]} for row in recordings]


class PlaybackAction(str):
    response_mark = "q1_recording_playback"


class TeachingAction(str):
    """Carry the terminal event even if save races the start response."""
    response_mark = "q1_teaching"

    def __init__(self, action_id):
        self.watching = False
        self.finished = Event()
        self.outcome = None

    def finish(self, status, result):
        if not self.finished.is_set():
            self.outcome = status, result
            self.finished.set()


@dataclass(frozen=True)
class Session:
    kind: str
    owner: str
    key: str = ""
    uncertain: bool = False
    recording_name: str = ""
    baseline: frozenset | None = None
    action_id: str = ""
    after_ms: int = 0
    stop_requested: bool = False


class ActionRecordingCard:
    PREFIX = "action_recording"
    _notify = staticmethod(acp_notify)

    def __init__(self, domain, *, motion_link, robot=None, tools_changed=None):
        self.robot = RecordingRobot(domain) if robot is None else robot
        self._motion_link = motion_link
        self._tools_changed = tools_changed
        self._lock = Lock()
        self._operation = Lock()
        self._shutdown = Event()
        self._watching = None
        self._last_playback = None
        self._session = None
        self._selected = {}
        # Distinguish an unknown library from a verified empty one.
        self._options = None
        self._targets = None

    def get_tool(self):
        with self._lock:
            options = list(self._options) if self._options is not None else None
            targets = _target_choices(self._targets.values()) if self._targets is not None else None
        actions = {
            "start": ([], "启用卡片"),
            "stop": ([], "停用卡片"),
            "config": (["resource_key"], "保存选中的回放动作"),
            "info": ([], "查看本卡发起的录制或回放请求"),
            "list_recordings": ([], "从机身刷新已录动作及回放选项"),
            "start_recording": (["recording_name", "confirm"], "开始上肢示教录制，占用机身动作资源。请在原画布卡片结束并保存。"),
            "finish_and_save_recording": ([], "结束本卡发起的录制并请求厂家保存"),
            "play_recording": (["resource_key", "confirm"], "回放选定的动作，机身报告结束后自动解除本次会话"),
            "stop_playback": ([], "请求停止本卡发起的回放"),
            "rename_recording": (["target_recording", "recording_name"], "给指定的机身示教动作改名"),
            "delete_recording": (["target_recording", "confirm_delete"], "永久删除指定的一条机身示教动作"),
            "confirm_session_ended": ([], "仅供异常恢复：结果未知时，在现场确认已停止后清除会话"),
        }
        key_schema = {"type": "string", "title": "回放动作", "description": "在卡片设置中点检测刷新动作库"}
        if options is not None:
            # Core selects the first entry, so leave the first value empty.
            choices = [{"const": "", "title": "使用卡片设置中的选择" if options else "暂无已录动作"}, *options]
            key_schema.update(enum=[item["const"] for item in choices], oneOf=choices)
        target_schema = {"type": "string", "title": "指定动作",
                         "description": "先检测动作库，再按名称选择要删除或改名的动作。"}
        if targets is not None:
            choices = [{"const": "", "title": "请选择要操作的动作" if targets else "暂无已录动作"}, *targets]
            target_schema.update(enum=[item["const"] for item in choices], oneOf=choices)
        schema = action_schema(actions, {
            "resource_key": key_schema,
            "recording_name": {"type": "string", "title": "动作名称", "maxLength": 32,
                               "description": "1 至 32 个汉字、字母、数字或短横线。开始录制时可留空。"},
            "confirm": {"type": "boolean", "title": "确认本次录制或回放",
                        "description": "请确认机器人站立稳定、上肢活动范围无障碍且可随时急停，再勾选确认。"},
            "target_recording": target_schema,
            "confirm_delete": {"type": "boolean", "title": "确认永久删除",
                               "description": "确认从机身动作库永久删除所选动作，无法撤销。"},
        })
        schema["x-is-dangerous"] = True
        schema["x-completion"] = {"actions": list(SESSION_START_ACTIONS),
                                  "timeout": max(RECORDING_TIMEOUT, PLAYBACK_TIMEOUT) + 15}
        schema["x-resource"] = BODY
        for action in SESSION_START_ACTIONS:
            schema["x-action-params"][action]["required"] = ["confirm"]
        for action in ("delete_recording", "rename_recording"):
            schema["x-action-params"][action]["required"] = actions[action][0]
        schema["allOf"] = [
            {"if": {"properties": {"action": {"enum": list(SESSION_START_ACTIONS)}}, "required": ["action"]},
             "then": {"required": ["confirm"], "properties": {"confirm": {"const": True}}}},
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
            "oneOf": options or [], "x-options-action": "list_recordings",
        }}}
        return definition

    def start(self):
        # Warm the playback dropdown without holding up registration of the bundle.
        Thread(target=self._load_choices, name="q1-teaching-catalog", daemon=True).start()

    def _load_choices(self):
        if not self._operation.acquire(blocking=False):
            return
        try:
            # A user query may have populated both selectors before this
            # background thread got the operation lock.
            if not self._shutdown.is_set() and not self._session and self._options is None:
                self._list(playback_only=True)
        finally:
            self._operation.release()

    def stop(self):
        self._shutdown.set()
        self.robot.close()

    def _list(self, *, playback_only=False):
        try:
            recordings = self.robot.list_recordings()
        except Exception as exc:
            self._update_catalog(None)
            error = f"无法读取机身动作库：{exc}"
            return {"state": "unavailable", "error": error, "help": {"resource_key": error}}
        options = self._update_catalog(recordings, playback_only=playback_only)
        help_text = f"机身共有 {len(options)} 个可选示教动作。" if options else "动作库为空。结束并保存录制后，再次点击检测。"
        return {"state": "ready", "recordings": recordings, "count": len(options),
                "options": {"resource_key": options, "target_recording": _target_choices(recordings)},
                "help": {"resource_key": help_text}}

    @staticmethod
    def _reject(message):
        return {"state": "rejected", "accepted": False, "message": message}

    def _update_catalog(self, recordings, *, playback_only=False, forget=None):
        # Publish both selectors from the same read. Only the versioned file
        # name can identify an edit target, never the playback selection.
        options = targets = None
        if recordings is not None:
            options = [{"const": r["resource_key"], "title": r["resource_key"]} for r in recordings]
            if not playback_only:
                targets = {r["name"]: dict(r) for r in recordings}
        keys = {item["const"] for item in options} if options is not None else None
        with self._lock:
            changed = self._options != options or self._targets != targets
            self._options, self._targets = options, targets
            self._selected = {owner: key for owner, key in self._selected.items()
                              if key != forget and (keys is None or key in keys)}
        if changed and self._tools_changed is not None:
            self._tools_changed.set()
        return options

    def _edit(self, action, args, name):
        target = args.get("target_recording")
        if action == "delete_recording" and args.get("confirm_delete") is not True:
            return self._reject("永久删除必须明确确认 confirm_delete=true")
        with self._lock:
            if self._session:
                return self._reject("请先结束当前录制或回放，再修改动作库")
            recording = (self._targets or {}).get(target) if isinstance(target, str) else None
        if not recording:
            return self._reject("请先检测动作库，并单独选择要操作的动作")
        try:
            result = (self.robot.delete_recording(recording) if action == "delete_recording"
                      else self.robot.rename_recording(recording, name))
        except Exception as exc:
            result = {"accepted": None, "message": str(exc)}
        rows = result.pop("_catalog", None)
        self._update_catalog(rows if result.get("catalog_confirmed") else None,
                             forget=recording["resource_key"] if result.get("accepted") is not False else None)
        if result.get("catalog_confirmed"):
            state = "deleted" if action == "delete_recording" else "renamed"
        else:
            state = "rejected" if result.get("accepted") is False else "unknown"
        return {**result, "state": state}

    def response_sent(self, action_id):
        """Deliver terminal results only after Core receives the original action ID."""
        if isinstance(action_id, TeachingAction):
            with self._lock:
                if action_id.watching:
                    return
                action_id.watching = True
            try:
                Thread(target=self._watch_teaching, args=(action_id,), name="q1-teaching", daemon=True).start()
            except RuntimeError:
                # The response is already written. This HTTP worker can wait
                # while a separate request still finishes the recording.
                self._watch_teaching(action_id)
            return
        if not isinstance(action_id, PlaybackAction):
            return
        with self._lock:
            session = self._session
            if not session or session.action_id != action_id or self._watching is not None:
                return
            self._watching = session.action_id
        try:
            Thread(target=self._watch_playback, args=(session,), name="q1-playback", daemon=True).start()
        except RuntimeError:
            self._finish_playback(session, None)

    def _watch_teaching(self, action_id):
        if not action_id.finished.wait(RECORDING_TIMEOUT):
            with self._operation, self._lock:
                current = self._session
                if current and current.action_id == action_id:
                    # A timeout ends the ACP wait, but cannot prove the robot
                    # left teaching mode. Keep the local motion guard engaged.
                    self._session = replace(current, uncertain=True)
                    action_id.finish("error", {"state": "unknown", "execution_confirmed": False,
                                               "message": "录制结束未确认，请现场核对后再恢复。"})
        if action_id.outcome:
            status, result = action_id.outcome
            self._notify(str(action_id), status, result, self.PREFIX, retries=2, verify_ack=True)

    def _end_teaching(self, session, status, result):
        # Only the owner can get here, under the command lock. An operator
        # recovery after a timeout releases the local guard without a second ACP.
        with self._lock:
            self._session = None
        self._motion_link.release_teaching(str(session.action_id))
        session.action_id.finish(status, result)

    def _watch_playback(self, session):
        # GetTaskInfo consumes the last finish record. Only this reader polls
        # during playback. An empty/idle reply is not a completion event.
        deadline = time.monotonic() + PLAYBACK_TIMEOUT
        started = None
        terminal = None
        while not self._shutdown.is_set() and time.monotonic() < deadline:
            try:
                sample = self.robot.playback_info()
            except Exception:
                sample = None
            if sample and sample.get("resource_name") == session.key:
                start = sample.get("start_time_ms", 0)
                end = sample.get("finish_time_ms", 0)
                if start > session.after_ms and (started is None or start == started):
                    if sample["is_playing"]:
                        started = start
                    elif sample.get("task_type") == 4 and end > start and sample["finish_reason"] > 0:
                        terminal = sample
                        break
            self._shutdown.wait(PLAYBACK_POLL)
        self._finish_playback(session, terminal)

    def _finish_playback(self, session, terminal):
        # A concurrent stop can be accepted while the final sample is on its
        # way. Serialize the transition with commands and never clear a new run.
        with self._operation, self._lock:
            current = self._session
            if not current or current.action_id != session.action_id:
                return
            self._watching = None
            result = {"resource_key": session.key, "source": "GetTaskInfo", "execution_confirmed": False}
            if terminal is None or (not current.stop_requested and terminal["finish_reason"] not in (3, NATURAL_END)):
                status = "error"
                self._session = replace(current, uncertain=True)
                result.update(state="unknown", message="未收到本次回放结束结果，请现场核对后再恢复")
            else:
                self._session = None
                result.update({k: terminal[k] for k in ("start_time_ms", "finish_time_ms", "finish_reason")})
                if current.stop_requested:
                    status = "cancelled"
                    result.update(state="stopped")
                elif terminal["finish_reason"] == NATURAL_END:
                    status = "completed"
                    result.update(state="finished", execution_confirmed=True)
                else:
                    status = "error"
                    result.update(state="failed", message="机身报告回放异常结束")
            self._last_playback = {**result, "action_id": session.action_id}
        self._notify(session.action_id, status, result, self.PREFIX, retries=2, verify_ack=True)

    def _command(self, action, owner, key, name):
        with self._lock:
            session = self._session
        if action == "confirm_session_ended":
            if session and session.owner != owner:
                return self._reject("请在发起操作的卡片中确认结束。")
            if session and session.kind == "recording" and not session.uncertain:
                return self._reject("录制尚未结束，请使用 finish_and_save_recording 保存")
            if session and (not session.uncertain or self._watching):
                return self._reject("当前操作尚未结束，回放会自动确认。需要中断时请使用 stop_playback")
            if session and session.kind == "recording":
                self._end_teaching(session, "cancelled", {"state": "manually_cleared", "execution_confirmed": False})
            else:
                with self._lock:
                    self._session = None
            return {"state": "idle", "message": "本卡会话记录已清除。"}

        starting = action in SESSION_START_ACTIONS
        kind = "recording" if action in ("start_recording", "finish_and_save_recording") else "playback"
        if starting:
            if session:
                if session.uncertain and not self._watching:
                    return self._reject("上次结果未知，请现场确认已停止后用 confirm_session_ended 恢复")
                if session.kind == "playback":
                    return self._reject("正在等待机身报告回放结束，结束后自动解锁。可用 stop_playback 中断")
                return self._reject("正在录制，请先结束并保存录制")
            if kind == "playback" and not key:
                return self._reject("请在卡片设置中检测并选择一个已录动作，或传入该动作的资源标识。")
            session = Session(kind, owner, key if kind == "playback" else "", recording_name=name)
        elif not session or session.kind != kind or session.owner != owner:
            return self._reject("当前卡片没有对应的录制或回放会话。")
        elif session.uncertain and self._watching:
            return self._reject("停止请求结果未知，正在等待机身报告回放结束")
        elif session.uncertain:
            return self._reject("上次请求结果未知。请在厂家 App 或现场确认操作已结束，再清除本卡会话。")
        elif session.stop_requested:
            return self._reject("已请求停止，正在等待机身报告回放结束")

        if action == "start_recording":
            action_id = TeachingAction(f"q1_record_{uuid4().hex}")
            if not self._motion_link.reserve_teaching(str(action_id)):
                return self._reject("机身动作资源忙或状态未知，未开始录制。")
            session = replace(session, action_id=action_id)
        try:
            if action == "start_recording":
                result = self.robot.start_recording(name) if name else self.robot.start_recording()
                session = replace(session, baseline=result.pop("_baseline", None))
            elif action == "finish_and_save_recording":
                result = self.robot.finish_recording(session.baseline)
            elif action == "play_recording":
                # The transport resolves this exact key against a fresh device catalog.
                result = self.robot.play_recording(session.key)
            else:
                result = self.robot.stop_playback(session.key)
        except Exception as exc:
            result = {"accepted": None, "message": f"厂家请求结果未知：{exc}"}
        accepted = result.get("accepted")
        if action == "start_recording":
            if accepted is False:
                self._motion_link.release_teaching(str(session.action_id))
            else:
                # A lost reply after dispatch may also mean teaching started.
                result["action_id"] = session.action_id
        if action == "play_recording":
            after_ms = result.pop("_playback_after_ms", 0)
            if accepted is True:
                # Most preflight queries are empty: this card already consumed
                # the previous result. Retain that robot-side clock boundary.
                if self._last_playback:
                    after_ms = max(after_ms, self._last_playback.get("finish_time_ms", 0))
                session = replace(session, action_id=f"q1_play_{uuid4().hex}", after_ms=after_ms)
                result["action_id"] = PlaybackAction(session.action_id)
        if action == "stop_playback" and accepted is True:
            session = replace(session, stop_requested=True)
        if action == "finish_and_save_recording" and accepted is None:
            self._update_catalog(None, forget=DEFAULT_KEY)
        if action == "finish_and_save_recording" and accepted is True:
            rows = result.pop("_catalog", None)
            if result.get("save_confirmed") is not True:
                self._update_catalog(None, forget=DEFAULT_KEY)
                with self._lock:
                    self._session = replace(session, uncertain=True)
                return {**result, "state": "unknown", "execution_confirmed": False,
                        "message": result.get("message") or "尚未确认本次录制已保存。请现场核对，勿重复提交。"}
            if session.recording_name:
                # The save and the rename are separate vendor requests. Losing
                # the rename reply must never cause a second stop/save command.
                try:
                    if session.baseline is None:
                        raise ValueError("缺少录制前的动作库快照")
                    naming = self.robot.rename_saved(session.recording_name, session.baseline)
                except Exception as exc:
                    naming = {"accepted": None, "message": str(exc)}
                # The temporary unnamed row may already be gone. Publish only
                # the verified final snapshot, never the intermediate selection.
                rows = naming.pop("_catalog", None)
                result["naming"] = naming
                if naming.get("catalog_confirmed"):
                    result["recording_name"] = session.recording_name
                    result["message"] = f"已保存并命名为“{session.recording_name}”"
                else:
                    rows = None
                    result["message"] = "已保存，命名未确认，请检测动作库后按需改名。"
            self._update_catalog(rows, forget=DEFAULT_KEY)
            saved = {**result, "state": "saved", "execution_confirmed": True}
            self._end_teaching(session, "completed", saved)
            return saved
        with self._lock:
            if accepted is True:
                self._session = session if starting or session.stop_requested else None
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
        if action in SESSION_START_ACTIONS and (not isinstance(args, dict) or args.get("confirm") is not True):
            return {**self._reject("开始录制或回放前，请确认现场安全并显式传入布尔值 confirm=true。"),
                    "code": "CONFIRM_REQUIRED", "action": action, "execution_confirmed": False}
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
                # Core can replay a saved setting after deletion or rename.
                if key and (self._options is None or any(item["const"] == key for item in self._options)):
                    self._selected[owner] = key
                else:
                    self._selected.pop(owner, None)
            return {"state": "ready", "adapter_ok": True}
        if action in ("info", self.PREFIX):
            with self._lock:
                session = self._session
                running = self._watching
                if session and session.kind == "recording" and not session.action_id.finished.is_set():
                    running = str(session.action_id)
                return {"state": "ready", "selected_resource_key": self._selected.get(owner, self._selected.get("")),
                        "session": session.kind if session else None,
                        "recording_name": session.recording_name if session else None,
                        "session_resource_key": session.key if session and session.key else None,
                        "running_action_id": running,
                        "last_playback": self._last_playback,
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
