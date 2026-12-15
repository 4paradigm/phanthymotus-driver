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
            "start": ([], "Enable this card."),
            "stop": ([], "Disable this card."),
            "config": (["resource_key"], "Save the playback selection."),
            "info": ([], "Check the recording or playback status for this card."),
            "list_recordings": ([], "Refresh the list of recordings stored on the Q1."),
            "start_recording": (["recording_name", "confirm"],
                                "Record an upper-body motion. This reserves body control. Finish and save on this card."),
            "finish_and_save_recording": ([], "End this recording and ask the Q1 to save it."),
            "play_recording": (["resource_key", "confirm"],
                               "Play the selected recording. The session closes when the Q1 reports completion."),
            "stop_playback": ([], "Ask the Q1 to stop playback started by this card."),
            "rename_recording": (["target_recording", "recording_name"], "Rename the selected recording on the Q1."),
            "delete_recording": (["target_recording", "confirm_delete"],
                                 "Permanently delete the selected recording from the Q1."),
            "confirm_session_ended": ([], "For recovery only. If the outcome is unknown, verify on site that the "
                                          "operation has stopped before clearing the session."),
        }
        key_schema = {"type": "string", "title": "Recording to play",
                      "description": "Refresh the recording list in the card settings."}
        if options is not None:
            # Core selects the first entry, so leave the first value empty.
            choices = [{"const": "", "title": "Use card settings" if options else "No recordings yet"}, *options]
            key_schema.update(enum=[item["const"] for item in choices], oneOf=choices)
        target_schema = {"type": "string", "title": "Recording to edit",
                         "description": "Refresh the list, then select a recording by name to rename or delete it."}
        if targets is not None:
            choices = [{"const": "", "title": "Select a recording" if targets else "No recordings yet"}, *targets]
            target_schema.update(enum=[item["const"] for item in choices], oneOf=choices)
        schema = action_schema(actions, {
            "resource_key": key_schema,
            "recording_name": {"type": "string", "title": "Recording name", "maxLength": 32,
                               "description": "Use 1 to 32 letters, Chinese characters, digits or hyphens. "
                                              "You can leave this blank when starting a recording."},
            "confirm": {"type": "boolean", "title": "Confirm recording or playback",
                        "description": "Confirm that the Q1 is standing steadily, its arms can move freely "
                                       "and you can reach the emergency stop."},
            "target_recording": target_schema,
            "confirm_delete": {"type": "boolean", "title": "Confirm permanent deletion",
                               "description": "Delete the selected recording from the Q1. This cannot be undone."},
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
        definition = tool(self.PREFIX, "actuator",
                          "Record and play back upper-body motions on the Q1. List, rename or delete recordings.", schema)
        definition["configSchema"] = {"type": "object", "properties": {"resource_key": {
            "type": "string", "title": "Recording to play", "scope": "shared", "x-sensitive": True,
            "description": "Load recordings from this Q1, select one and save your choice.",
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
            error = f"Could not load recordings from the Q1. {exc}"
            return {"state": "unavailable", "error": error, "help": {"resource_key": error}}
        options = self._update_catalog(recordings, playback_only=playback_only)
        if options:
            help_text = "1 recording available." if len(options) == 1 else f"{len(options)} recordings available."
        else:
            help_text = "No recordings yet. Save a recording, then refresh the list."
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
            return self._reject("Set confirm_delete=true to permanently delete this recording.")
        with self._lock:
            if self._session:
                return self._reject("End the current recording or playback session before editing the library.")
            recording = (self._targets or {}).get(target) if isinstance(target, str) else None
        if not recording:
            return self._reject("Refresh the list and select a recording to rename or delete.")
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
                                               "message": "Recording may still be active. Verify on site that it "
                                                          "has stopped before clearing the session."})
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
                result.update(state="unknown", message="The Q1 did not confirm the end of playback. "
                                                       "Verify on site that it has stopped before clearing the session.")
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
                    result.update(state="failed", message="The Q1 reported a playback failure.")
            self._last_playback = {**result, "action_id": session.action_id}
        self._notify(session.action_id, status, result, self.PREFIX, retries=2, verify_ack=True)

    def _command(self, action, owner, key, name):
        with self._lock:
            session = self._session
        if action == "confirm_session_ended":
            if session and session.owner != owner:
                return self._reject("Confirm the end of the session on the card that started it.")
            if session and session.kind == "recording" and not session.uncertain:
                return self._reject("Recording is still active. Use finish_and_save_recording to save it.")
            if session and (not session.uncertain or self._watching):
                return self._reject("Playback is still active. Wait for it to finish or use stop_playback.")
            if session and session.kind == "recording":
                self._end_teaching(session, "cancelled", {"state": "manually_cleared", "execution_confirmed": False})
            else:
                with self._lock:
                    self._session = None
            return {"state": "idle", "message": "Cleared the session on this card."}

        starting = action in SESSION_START_ACTIONS
        kind = "recording" if action in ("start_recording", "finish_and_save_recording") else "playback"
        if starting:
            if session:
                if session.uncertain and not self._watching:
                    return self._reject("The previous outcome is unknown. Verify on site that the operation has "
                                        "stopped, then use confirm_session_ended.")
                if session.kind == "playback":
                    return self._reject("The session will close when the Q1 confirms playback has ended. "
                                        "Use stop_playback to interrupt it.")
                return self._reject("Recording is in progress. Finish and save it first.")
            if kind == "playback" and not key:
                return self._reject("Select a recording in the card settings or provide its resource_key.")
            session = Session(kind, owner, key if kind == "playback" else "", recording_name=name)
        elif not session or session.kind != kind or session.owner != owner:
            return self._reject("This card has no matching recording or playback session.")
        elif session.uncertain and self._watching:
            return self._reject("The stop request is unconfirmed. Waiting for the Q1 to report the end of playback.")
        elif session.uncertain:
            return self._reject("The previous outcome is unknown. Check the Q1 app or verify on site that the "
                                "operation has ended before clearing this session.")
        elif session.stop_requested:
            return self._reject("Stop requested. Waiting for the Q1 to report the end of playback.")

        if action == "start_recording":
            action_id = TeachingAction(f"q1_record_{uuid4().hex}")
            if not self._motion_link.reserve_teaching(str(action_id)):
                return self._reject("Recording did not start. Body control is busy or its status is unknown.")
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
            result = {"accepted": None, "message": f"The outcome of the Q1 request is unknown. {exc}"}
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
                        "message": result.get("message") or "Save unconfirmed. Check the Q1 before proceeding. "
                                                            "Do not submit the request again."}
            if session.recording_name:
                # The save and the rename are separate vendor requests. Losing
                # the rename reply must never cause a second stop/save command.
                try:
                    if session.baseline is None:
                        raise ValueError("The library snapshot from before recording is missing.")
                    naming = self.robot.rename_saved(session.recording_name, session.baseline)
                except Exception as exc:
                    naming = {"accepted": None, "message": str(exc)}
                # The temporary unnamed row may already be gone. Publish only
                # the verified final snapshot, never the intermediate selection.
                rows = naming.pop("_catalog", None)
                result["naming"] = naming
                if naming.get("catalog_confirmed"):
                    result["recording_name"] = session.recording_name
                    result["message"] = f"Saved the recording as '{session.recording_name}'."
                else:
                    rows = None
                    result["message"] = ("Recording saved, but the name is unconfirmed. "
                                         "Refresh the list and rename the recording if needed.")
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
            return {**self._reject("Check that the area is safe, then pass confirm=true as a boolean "
                                   "to start recording or playback."),
                    "code": "CONFIRM_REQUIRED", "action": action, "execution_confirmed": False}
        owner = args.get("instance_id", "")
        if not isinstance(owner, str):
            return self._reject("Invalid card instance ID.")
        if action in ("start", "stop"):
            return {"state": "ready" if action == "start" else "idle"}
        if action == "config":
            key = args.get("resource_key", "")
            if not isinstance(key, str):
                return {"state": "error", "adapter_ok": False, "error": "resource_key must be a string."}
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
            return self._reject("The previous operation is still in progress.")
        try:
            if action == "list_recordings":
                return self._list()
            name = ""
            if action in ("start_recording", "rename_recording"):
                value = args.get("recording_name", "")
                if not isinstance(value, str):
                    return self._reject("recording_name must be a string.")
                name = value.strip()
                if ((not name and (value or action == "rename_recording"))
                        or len(name) > 32 or name.casefold() == DEFAULT_KEY
                        or any(not (c.isalnum() or c == "-") for c in name)):
                    return self._reject("Use 1 to 32 letters, Chinese characters, digits or hyphens. "
                                        "The name 'unnamed' is reserved.")
            if action in ("rename_recording", "delete_recording"):
                return self._edit(action, args, name)
            key = args.get("resource_key", "")
            if not isinstance(key, str):
                return self._reject("resource_key must be a string.")
            with self._lock:
                key = key or self._selected.get(owner, self._selected.get("", ""))
            return self._command(action, owner, key, name)
        finally:
            self._operation.release()
