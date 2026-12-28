"""Core controls for the Q1 factory upper-body teaching library."""
from __future__ import annotations

import time
from dataclasses import dataclass, replace
from threading import Event, Lock, Thread
from uuid import uuid4

from upper_replay import CAPTURE_SECONDS, valid_clip_name
from common.snapshot_archive import acp_notify
from common.vendor_runtime import action_schema, tool
from replay_controller import UpperReplayAction
from preset_postures import BODY, MODE_BY_NAME
from recording_robot import DEFAULT_KEY, RecordingRobot


RECORDING_TIMEOUT = 315  # Firmware limit of 300 s plus time for saving.
PLAYBACK_TIMEOUT = 330
PLAYBACK_POLL = 0.3
STOPPED_END = 2
FAILED_END = 3
NATURAL_END = 4  # Q1 task engine's MC playback-ended result
SESSION_START_ACTIONS = ("start_recording", "play_recording", "play_replay")
CONFIRM_ACTIONS = (*SESSION_START_ACTIONS, "start_replay", "switch_replay_mode")
REPLAY_MODES = {"custom_upper": MODE_BY_NAME["BIPED_CUSTOM_UPPER"],
                "walk_run": MODE_BY_NAME["BIPED_WALK_RUN"]}
REPLAY_ACTIONS = ("start_replay", "finish_and_save_replay", "play_replay", "delete_replay")
REPLAY_BUSY_STATES = ("capturing", "playing", "unknown")


def _valid_key(key):
    # Never turn a filename, path or mistyped name into a different recording.
    return (isinstance(key, str) and bool(key) and key == key.strip() and key.isprintable()
            and key not in (".", "..") and "/" not in key and "\\" not in key
            and not key.lower().endswith(".csv"))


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

    def stop_pending(self, watching):
        # A lost stop reply is pending only while this exact playback is tracked.
        return self.stop_requested and (not self.uncertain or watching == self.action_id)


class ActionRecordingCard:
    PREFIX = "action_recording"
    _notify = staticmethod(acp_notify)

    def __init__(self, domain, *, motion_link, robot=None, replay=None):
        self.robot = RecordingRobot(domain) if robot is None else robot
        self._motion_link = motion_link
        self._replay = replay
        if self._replay is not None:
            self._replay.set_notifier(lambda *args, **kwargs: self._notify(*args, **kwargs))
        self._lock = Lock()
        self._operation = Lock()
        self._shutdown = Event()
        self._capture_poll = 0.2
        self._capture_ended = None
        self._watching = None
        self._last_playback = None
        self._session = None
        self._selected = {}
        self._recordings = {}  # Last observed versions for edit checks, never UI options.

    def get_tool(self):
        actions = {
            "start": ([], "Enable this card."),
            "stop": ([], "Request a playback stop (library or local replay). Finish and save an active recording separately."),
            "config": (["resource_key"], "Save a default recording name for playback."),
            "info": ([], "Check the recording, library playback, or local replay status."),
            "rename_recording": (["target_recording", "recording_name"], "Enter the current and new recording names."),
            "confirm_session_ended": ([], "For recovery only. If the outcome is unknown, verify on site that the "
                                          "operation has stopped before clearing the session."),
            "list_recordings": ([], "List recordings on the Q1. Use resource_key as the recording name."),
            "list_replays": ([], "List saved local replay clips."),
            "start_recording": (["recording_name", "confirm"],
                                "Record an upper-body motion. This reserves body control. Finish and save on this card."),
            "start_replay": (["clip_name", "confirm"],
                               "Start recording a custom replay clip from steady standing for up to 30 s. "
                               "Finish exits teaching via abort without saving a library entry."),
            "finish_and_save_recording": ([], "End this recording and ask the Q1 to save it."),
            "finish_and_save_replay": (["clip_name"],
                                      "Validate the newly captured local clip. Provide clip_name here or in start_replay "
                                      "to persist it to disk for Arm Gesture; without a name it stays in memory only (saved=false)."),
            "play_recording": (["resource_key", "confirm"],
                               "Play a recording by name. Body control stays reserved until the Q1 confirms the end."),
            "play_replay": (["clip_name", "confirm"],
                            "Play a local clip at nominal speed. Choose Arm Gesture to set a whole-clip speed."),
            "delete_recording": (["target_recording", "confirm_delete"],
                                 "Permanently delete one recording by name from the Q1."),
            "delete_replay": (["clip_name", "confirm_delete"],
                              "Delete one saved local replay clip by name."),
            "stop_playback": ([], "Ask the Q1 to stop this driver's current playback or local replay."),
            "stop_replay": ([], "Stop the local capture or replay (does not act as hardware emergency stop)."),
            "status": ([], "Read local replay progress, tracking diagnostics and last error."),
            "switch_replay_mode": (["replay_mode", "confirm"],
                                   "Switch between BIPED_CUSTOM_UPPER (custom_upper) for replay "
                                   "and BIPED_WALK_RUN (walk_run) for normal standing/walking. Requires confirm=true."),
        }
        schema = action_schema(actions, {
            "resource_key": {"type": "string", "title": "Recording to play",
                             "description": "Enter the exact name from list_recordings, e.g. Wave. "
                                            "Leave blank to use the default in card settings."},
            "recording_name": {"type": "string", "title": "Recording name", "maxLength": 32,
                               "description": "Use 1 to 32 letters, Chinese characters, digits or hyphens. "
                                              "You can leave this blank when starting a recording."},
            "confirm": {"type": "boolean", "title": "Confirm recording or playback",
                        "enum": [False, True],
                        "description": "Confirm that the Q1 is standing steadily, its arms can move freely "
                                       "and you can reach the emergency stop."},
            "replay_mode": {"type": "string", "title": "Target motion mode",
                            "enum": ["custom_upper", "walk_run"], "default": "custom_upper",
                            "description": "Choose custom_upper (BIPED_CUSTOM_UPPER) before play_replay, "
                                           "or walk_run (BIPED_WALK_RUN) to return to normal standing/walking."},
            "clip_name": {"type": "string", "title": "Replay clip name", "maxLength": 32,
                          "description": "Name (1 to 32 letters, digits, underscores or hyphens). Required in start_replay or finish_and_save_replay "
                                         "to persist a clip to disk for Arm Gesture (saved=false without one). Leave blank on play_replay to use the latest clip."},
            "target_recording": {"type": "string", "title": "Current recording name",
                                 "description": "Enter the exact resource_key from list_recordings, e.g. Wave. "
                                                "Omit the timestamp and .csv suffix."},
            "confirm_delete": {"type": "boolean", "title": "Confirm permanent deletion",
                               "enum": [False, True],
                               "description": "Delete the named recording from the Q1. This cannot be undone."},
        })
        schema["x-is-dangerous"] = True
        schema["x-completion"] = {"actions": list(SESSION_START_ACTIONS),
                                  "timeout": max(RECORDING_TIMEOUT, PLAYBACK_TIMEOUT) + 15}
        schema["x-resource"] = BODY
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop_playback"},
                             "on_interrupt_all": {"action": "stop_playback"}}
        # Core sends stop once and polls info. A refusal or a lost reply
        # must not count as a successful project stop.
        schema["x-stop"] = {"failed_states": ["rejected", "unknown"],
                            "pending_flags": {"body_control_reserved": True}}
        for action in (*SESSION_START_ACTIONS, "start_replay"):
            schema["x-action-params"][action]["required"] = ["confirm"]
        schema["x-action-params"]["switch_replay_mode"]["required"] = ["replay_mode", "confirm"]
        for action in ("delete_recording", "rename_recording", "delete_replay"):
            schema["x-action-params"][action]["required"] = actions[action][0]
        schema["allOf"] = [
            {"if": {"properties": {"action": {"enum": list(CONFIRM_ACTIONS)}}, "required": ["action"]},
             "then": {"required": ["confirm"], "properties": {"confirm": {"const": True}}}},
            {"if": {"properties": {"action": {"const": "switch_replay_mode"}}, "required": ["action"]},
             "then": {"required": ["replay_mode", "confirm"],
                      "properties": {"replay_mode": {"enum": ["custom_upper", "walk_run"]},
                                     "confirm": {"const": True}}}},
            {"if": {"properties": {"action": {"const": "delete_recording"}}},
             "then": {"required": ["target_recording", "confirm_delete"],
                      "properties": {"confirm_delete": {"const": True}, "target_recording": {"minLength": 1}}}},
            {"if": {"properties": {"action": {"const": "delete_replay"}}},
             "then": {"required": ["clip_name", "confirm_delete"],
                      "properties": {"confirm_delete": {"const": True}, "clip_name": {"minLength": 1}}}},
            {"if": {"properties": {"action": {"const": "rename_recording"}}},
             "then": {"required": ["target_recording", "recording_name"],
                      "properties": {"recording_name": {"minLength": 1}, "target_recording": {"minLength": 1}}}},
        ]
        definition = tool(self.PREFIX, "actuator",
                          "Teach and manage Q1 library recordings and local replay clips. "
                          "Use Arm Gesture for fixed-speed local playback.", schema)
        definition["configSchema"] = {"type": "object", "properties": {"resource_key": {
            "type": "string", "title": "Default recording name", "scope": "shared",
            "description": "Enter a recording name for playback, e.g. Wave. Leave blank to clear the default.",
        }}}
        return definition

    def start(self):
        # The recording worker starts on demand. Registration needs no device query.
        pass

    def stop(self):
        self._shutdown.set()
        with self._operation:
            with self._lock:
                session = self._session
            if session and session.kind == "capture" and not session.uncertain:
                self._signal_capture_exit(session)
                self._exit_capture(session, self._stop_replay())
        if self._replay is not None:
            self._replay.stop()
        self.robot.close()

    def _replay_info(self):
        if self._replay is None:
            return None
        try:
            info = self._replay.dispatch("info", {})
        except Exception:
            return {"state": "busy", "error": "replay_status_busy", "execution_confirmed": False}
        if not isinstance(info, dict):
            return {"state": "busy", "error": "replay_status_busy", "execution_confirmed": False}
        return info

    def _replay_busy(self):
        if self._replay is None:
            return False
        if self._replay.is_pending():
            return True
        info = self._replay_info()
        return info.get("state") in REPLAY_BUSY_STATES

    def _stop_replay(self):
        if self._replay is None:
            return {"state": "error", "error": "replay_unavailable", "accepted": False,
                    "execution_confirmed": False}
        try:
            result = self._replay.stop()
            return {**result, "scope": "replay"}
        except Exception:
            return {"state": "unknown", "error": "stop_unconfirmed", "scope": "replay",
                    "execution_confirmed": False}

    def _sample(self, op, args):
        try:
            reply = self._replay.dispatch(op, args)
            if isinstance(reply, dict):
                return reply
        except Exception:
            pass
        return {"state": "unknown", "error": "capture_link_unavailable", "accepted": False}

    def _start_capture(self, owner, args):
        name = args.get("clip_name")
        if name not in (None, "") and (not isinstance(name, str) or not valid_clip_name(name.strip())):
            return {"error": "invalid_clip_name", "accepted": False}
        if self._shutdown.is_set() or self._replay.is_pending():
            return self._reject("The replay worker is stopping or busy.")
        info = self._replay_info()
        if info.get("output_enabled") is False:
            return self._reject("Hardware upper-body replay output is disabled. "
                                "Enable upper_replay_enabled before starting teaching capture.")
        if info.get("state") not in ("idle", "ready", "stopped", "commands_sent", "error"):
            return self._reject("Local capture or replay is active or unavailable.")
        session = Session("capture", owner, action_id=f"q1_capture_{uuid4().hex}")
        if not self._motion_link.reserve_teaching(session.action_id):
            return self._reject("Body control is busy or unavailable.")
        ended = Event()
        with self._lock:
            self._session = session
            self._capture_ended = ended
        try:
            start = self.robot.start_recording()
        except Exception as exc:
            start = {"accepted": None, "message": str(exc)}
        start.pop("_baseline", None)
        if start.get("accepted") is False:
            with self._lock:
                self._clear_session_locked(session)
            return {**start, "state": "rejected"}
        if start.get("accepted") is not True or ("status" in start and start.get("status") not in (1, 200, 300, 400)):
            return self._capture_unknown(session, start)
        result = self._sample("capture", args)
        if result.get("state") != "capturing":
            return self._exit_capture(session, result)
        try:
            Thread(target=self._watch_capture, args=(session, ended), daemon=True, name="q1-capture").start()
        except RuntimeError:
            return self._exit_capture(session, {"state": "error", "error": "capture_monitor_unavailable"})
        return {**result, "teaching": "vendor_upper"}

    def _signal_capture_exit(self, session):
        with self._lock:
            if self._session is session and self._capture_ended is not None:
                self._capture_ended.set()

    def _watch_capture(self, session, ended):
        # Sample time can stall. Bound the vendor session independently of ROS time.
        deadline = time.monotonic() + CAPTURE_SECONDS + 1
        while not self._shutdown.is_set() and not ended.wait(self._capture_poll):
            with self._lock:
                if self._session is not session:
                    return
            # A read-only poll must not reject a concurrent manual finish.
            info = self._replay_info()
            if self._shutdown.is_set() or ended.is_set():
                return
            if info.get("state") == "capturing" and time.monotonic() < deadline:
                continue
            # Never queue behind a foreground finish/stop/play operation; if one
            # already holds _operation, re-check after it finishes.
            if not self._operation.acquire(blocking=False):
                continue
            try:
                with self._lock:
                    if self._session is not session or ended.is_set():
                        return
                self._exit_capture(session, info)
                return
            finally:
                self._operation.release()

    def _cancel_capture(self, session, owner, *, allow_project_stop=False):
        if session.uncertain or (owner and owner != session.owner and not (allow_project_stop and not session.owner)):
            return self._reject("Verify teaching status on the original card.")
        with self._operation:
            with self._lock:
                if self._session is not session or self._session.uncertain:
                    return self._reject("Verify teaching status on the original card.")
            self._signal_capture_exit(session)
            return self._exit_capture(session, self._stop_replay())

    def _capture_unknown(self, session, reply):
        with self._lock:
            if self._capture_ended is not None:
                self._capture_ended.set()
                self._capture_ended = None
            self._session = replace(session, uncertain=True)
        return {"state": "unknown", "accepted": None, "execution_confirmed": False,
                "error": "upper_teaching_unconfirmed", "vendor": reply,
                "message": "Check Q1 teaching on site. Only after it ends, use confirm_session_ended."}

    def _exit_capture(self, session, result):
        # Serialized with start/finish/interrupt. Never retry an ambiguous vendor write.
        local_unknown = False
        if result.get("state") not in ("ready", "idle", "stopped"):
            stopped = result if result.get("scope") == "replay" else self._stop_replay()
            local_unknown = stopped.get("state") != "idle"
        try:
            exit_reply = self.robot.abort_capture()
        except Exception as exc:
            exit_reply = {"accepted": None, "message": str(exc)}
        if exit_reply.get("accepted") is not True or exit_reply.get("code") != 0 or exit_reply.get("status") != 1:
            return {**self._capture_unknown(session, exit_reply), "local_capture": result}
        if local_unknown:
            return self._capture_unknown(session, exit_reply)
        with self._lock:
            self._clear_session_locked(session)
        outcome = {**result, "teaching": "ended", "body_control_reserved": False}
        if outcome.get("state") in (None, "unknown", "capturing"):
            outcome["state"] = "error"
            outcome.setdefault("execution_confirmed", False)
        return outcome

    def _list(self):
        try:
            recordings = self.robot.list_recordings()
        except Exception as exc:
            return {"state": "unavailable", "error": f"Could not load recordings from the Q1. {exc}"}
        self._update_catalog(recordings)
        return {"state": "ready", "recordings": recordings, "count": len(recordings)}

    @staticmethod
    def _reject(message):
        return {"state": "rejected", "accepted": False, "message": message}

    def _update_catalog(self, recordings, *, forget=None, renamed_to=None):
        with self._lock:
            if recordings is not None:
                self._recordings = {row["resource_key"]: dict(row) for row in recordings}
            for owner, key in self._selected.items():
                if key and key == forget:
                    self._selected[owner] = renamed_to
                elif recordings is not None and key not in self._recordings:
                    # A lost instance default must not silently play the shared default.
                    self._selected[owner] = None

    def _edit(self, action, args, name):
        target = args.get("target_recording")
        if action == "delete_recording" and args.get("confirm_delete") is not True:
            return self._reject("Set confirm_delete=true to permanently delete this recording.")
        if not _valid_key(target):
            return self._reject("Enter the exact recording name from list_recordings in target_recording.")
        with self._lock:
            if self._session:
                return self._reject("End the current recording or playback session before editing the library.")
            expected = self._recordings.get(target)
        if self._replay_busy():
            return self._reject("Local capture or replay is active or unconfirmed. Call stop_replay first.")
        try:
            result = (self.robot.delete_recording(target, expected=expected) if action == "delete_recording"
                      else self.robot.rename_recording(target, name, expected=expected))
        except Exception as exc:
            result = {"accepted": None, "message": str(exc)}
        rows = result.pop("_catalog", None)
        if result.get("catalog_confirmed"):
            state = "deleted" if action == "delete_recording" else "renamed"
            self._update_catalog(rows, forget=target, renamed_to=name if state == "renamed" else None)
        else:
            state = "rejected" if result.get("accepted") is False else "unknown"
            if state == "unknown":
                self._update_catalog(None, forget=target)
        return {**result, "state": state}

    def response_sent(self, action_id):
        """Deliver terminal results only after Core receives the original action ID."""
        if isinstance(action_id, UpperReplayAction):
            if self._replay is not None:
                self._replay.response_sent(action_id)
            return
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

    def _clear_session_locked(self, session):
        # Serialize the release with the session transition. Only its own token
        # can release the reservation on the shared motion link.
        if session.kind == "capture" and self._capture_ended is not None:
            self._capture_ended.set()
            self._capture_ended = None
        self._motion_link.release_teaching(str(session.action_id))
        self._session = None

    def _end_teaching(self, session, status, result):
        # Only the owner can get here, under the command lock. An operator
        # recovery after a timeout releases the local guard without a second ACP.
        with self._lock:
            self._clear_session_locked(session)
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
            reason = terminal["finish_reason"] if terminal else None
            if reason not in (STOPPED_END, FAILED_END, NATURAL_END):
                status = "error"
                self._session = replace(current, uncertain=True)
                result.update(state="unknown", message="The Q1 did not confirm the end of playback. "
                                                       "Verify on site that it has stopped before clearing the session.")
            else:
                self._clear_session_locked(current)
                result.update({k: terminal[k] for k in ("start_time_ms", "finish_time_ms", "finish_reason")})
                if reason == FAILED_END:
                    status = "error"
                    result.update(state="failed", message="The Q1 reported a playback failure.")
                elif reason == STOPPED_END or (current.stop_requested and not current.uncertain):
                    # GetTaskInfo also reports stops initiated outside this driver.
                    status = "cancelled"
                    result.update(state="stopped")
                else:
                    status = "completed"
                    result.update(state="finished", execution_confirmed=True)
            self._last_playback = {**result, "action_id": session.action_id}
        self._notify(session.action_id, status, result, self.PREFIX, retries=2, verify_ack=True)

    def _request_stop(self, action, owner):
        with self._lock:
            session = self._session
        if not session:
            if self._replay is not None:
                if self._replay.is_pending() or self._replay_info().get("state") in REPLAY_BUSY_STATES:
                    return self._stop_replay()
            if self._operation.locked():
                return self._reject("A recording card operation is still in progress.")
            if action == "stop":
                return {"state": "idle"}
            return self._reject("No playback is active on this driver.")
        if session.kind == "capture":
            return self._cancel_capture(session, owner, allow_project_stop=(action == "stop"))
        if session.kind == "recording":
            if session.uncertain:
                return self._reject("Recording status is unknown. Verify on site before clearing the session.")
            return self._reject("Recording is active. Use finish_and_save_recording on the original card.")
        # Core interrupt hooks have no instance ID. They may only stop this
        # driver's own playback, never select a target or clear a reservation.
        # A manual canvas play can omit the ID while project stop supplies it.
        if owner and owner != session.owner and not (action == "stop" and not session.owner):
            return self._reject("This card has no matching playback session.")
        # An interrupt may race the play reply or a catalog read. Bind it to
        # the original action ID so it can never stop a subsequent playback.
        with self._operation:
            with self._lock:
                if not self._session or self._session.action_id != session.action_id:
                    return self._reject("The original playback session has ended.")
                if action == "stop" and self._session.stop_pending(self._watching):
                    return {"state": "stopping", "accepted": None if self._session.uncertain else True,
                            "execution_confirmed": False}
            result = self._command("stop_playback", session.owner, "", "")
            if action == "stop":
                with self._lock:
                    if self._session.stop_pending(self._watching):
                        result["state"] = "stopping"
            return result

    def _command(self, action, owner, key, name):
        with self._lock:
            session = self._session
        if action == "confirm_session_ended":
            if session and session.owner != owner:
                return self._reject("Confirm the end of the session on the card that started it.")
            if session and session.kind == "capture" and not session.uncertain:
                return self._reject("Capture is still active. Use finish_and_save_replay or stop_replay.")
            if session and session.kind == "recording" and not session.uncertain:
                return self._reject("Recording is still active. Use finish_and_save_recording to save it.")
            if session and (not session.uncertain or self._watching):
                return self._reject("Playback is still active. Wait for it to finish or use stop_playback.")
            if session and session.kind == "recording":
                self._end_teaching(session, "cancelled", {"state": "manually_cleared", "execution_confirmed": False})
            elif session:
                with self._lock:
                    self._clear_session_locked(session)
            return {"state": "idle", "message": "Cleared the session on this card."}

        starting = action in SESSION_START_ACTIONS
        kind = "recording" if action in ("start_recording", "finish_and_save_recording") else "playback"
        if starting:
            if self._replay_busy():
                return self._reject("Local capture or replay is active or unconfirmed. "
                                    "Call stop_replay first.")
            if session:
                if session.uncertain and not self._watching:
                    return self._reject("The previous outcome is unknown. Verify on site that the operation has "
                                        "stopped, then use confirm_session_ended.")
                if session.kind == "playback":
                    return self._reject("The session will close when the Q1 confirms playback has ended. "
                                        "Use stop_playback to interrupt it.")
                if session.kind == "capture":
                    return self._reject("Capture is in progress. Use finish_and_save_replay or stop_replay first.")
                return self._reject("Recording is in progress. Finish and save it first.")
            if kind == "playback" and not key:
                return self._reject("Enter a recording name in resource_key or set a default in the card settings.")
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

        if starting:
            # Reserve before either worker call. Even if the start reply is
            # lost we need the owner token for explicit recovery.
            action_id = (TeachingAction(f"q1_record_{uuid4().hex}") if kind == "recording"
                         else f"q1_play_{uuid4().hex}")
            if not self._motion_link.reserve_teaching(str(action_id)):
                return self._reject("Body control is busy or its status is unknown. No command was sent.")
            session = replace(session, action_id=action_id)
            with self._lock:
                self._session = session
        try:
            if action == "start_recording":
                result = self.robot.start_recording(name)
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
        if starting and accepted is False:
            with self._lock:
                self._clear_session_locked(session)
        elif action == "start_recording":
            # A lost reply after dispatch may also mean teaching started.
            result["action_id"] = session.action_id
        if action == "play_recording":
            after_ms = result.pop("_playback_after_ms", 0)
            if accepted is True:
                # Most preflight queries are empty: this card already consumed
                # the previous result. Retain that robot-side clock boundary.
                if self._last_playback:
                    after_ms = max(after_ms, self._last_playback.get("finish_time_ms", 0))
                session = replace(session, after_ms=after_ms)
                result["action_id"] = PlaybackAction(session.action_id)
        if action == "stop_playback" and accepted is not False:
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
                # Only the final verified snapshot can identify the newly named recording.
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
        if action == "play_replay" and isinstance(args, dict):
            if "speed_scale" in args or "cycles" in args:
                return self._reject("Set speed_scale and cycles on Arm Gesture.")
            args = {k: args[k] for k in ("confirm", "clip_name", "instance_id") if k in args}
        return self._dispatch(action, args)

    def play_gesture(self, clip_name, speed_scale, cycles, confirm):
        return self._dispatch("play_replay", {"clip_name": clip_name, "confirm": confirm,
                              "speed_scale": speed_scale, "cycles": cycles, "_uniform": True},
                              prefix="arm_gesture")

    def list_replays(self):
        if self._replay is None:
            return {"state": "error", "error": "replay_unavailable", "accepted": False,
                    "execution_confirmed": False}
        return self._replay.dispatch("list_clips", {})

    def stop_gesture(self):
        if self._replay is None:
            return {"state": "error", "error": "replay_unavailable", "accepted": False,
                    "execution_confirmed": False}
        return self._replay.stop(prefix="arm_gesture")

    def gesture_status(self):
        if self._replay is None:
            return {"state": "error", "error": "replay_unavailable", "accepted": False,
                    "execution_confirmed": False, "body_control_reserved": False}
        info = self._replay_info()
        return {**info, "body_control_reserved": self._replay.owns("arm_gesture")}

    def _dispatch(self, action, args, *, prefix=None):
        if action in CONFIRM_ACTIONS and (not isinstance(args, dict) or args.get("confirm") is not True):
            return {**self._reject("Check that the area is safe, then pass confirm=true as a boolean "
                                   "to start recording, playback or mode switching."),
                    "code": "CONFIRM_REQUIRED", "action": action, "execution_confirmed": False}
        if not isinstance(args, dict):
            return self._reject("Card arguments must be a JSON object.")
        owner = args.get("instance_id", "")
        if not isinstance(owner, str):
            return self._reject("Invalid card instance ID.")
        if action == "start":
            return {"state": "ready"}
        if action == "stop_replay":
            with self._lock:
                session = self._session
            if session and session.kind == "capture":
                return self._cancel_capture(session, owner)
            return self._stop_replay()
        if action in ("stop", "stop_playback"):
            return self._request_stop(action, owner)
        if action == "config":
            key = args.get("resource_key", "")
            if key != "" and not _valid_key(key):
                return {"state": "error", "adapter_ok": False, "error": "Enter a recording name or leave it blank."}
            with self._lock:
                if key:
                    self._selected[owner] = key
                else:
                    self._selected.pop(owner, None)
            return {"state": "ready", "adapter_ok": True}
        if action == "status":
            with self._lock:
                if self._session and self._session.kind == "capture" and self._session.uncertain:
                    return {"state": "unknown", "error": "upper_teaching_unconfirmed",
                            "body_control_reserved": True, "execution_confirmed": False,
                            "message": "Check Q1 teaching on site. Only after it ends, use confirm_session_ended."}
            return self._replay_info() or {"state": "error", "error": "replay_unavailable"}
        if action in ("info", self.PREFIX):
            replay_info = self._replay_info()
            replay_pending = self._replay.is_pending() if self._replay is not None else False
            replay_unconfirmed = self._replay.is_unconfirmed() if self._replay is not None else False
            with self._lock:
                session = self._session
                running = self._watching
                if session and session.kind == "recording" and not session.action_id.finished.is_set():
                    running = str(session.action_id)
                replay_unknown = replay_unconfirmed or (replay_info is not None and replay_info.get("state") == "unknown")
                replay_active = replay_unknown or replay_pending or (replay_info is not None and replay_info.get("state") in ("capturing", "playing"))
                if session is None and replay_unknown:
                    state = "unknown"
                else:
                    state = "unknown" if session and session.uncertain else "ready"
                if session and session.stop_pending(self._watching):
                    state = "stopping"
                if running is None and replay_info and replay_info.get("action_id"):
                    running = replay_info["action_id"]
                info = {"state": state, "result_unknown": bool((session and session.uncertain) or replay_unknown),
                        "body_control_reserved": session is not None or replay_active}
                if state == "unknown" and session and session.uncertain:
                    info["message"] = ("Body control is still reserved. Verify on site that the operation has "
                                       "stopped, then use confirm_session_ended on the original card.")
                elif state == "unknown" and replay_unknown:
                    info["message"] = ("Local replay status is unconfirmed. Verify on site "
                                       "that the robot is stopped, then call stop_replay.")
                elif state == "stopping" and session.uncertain:
                    info["message"] = ("Stop reply missing. Waiting for the Q1 to confirm playback has ended. "
                                       "Body control is still reserved.")
                payload = {**info, "selected_resource_key": self._selected.get(owner, self._selected.get("")),
                           "session": session.kind if session else None,
                           "recording_name": session.recording_name if session else None,
                           "session_resource_key": session.key if session and session.key else None,
                           "stop_requested": bool(session and session.stop_requested),
                           "running_action_id": running,
                           "last_playback": self._last_playback}
                if replay_info is not None:
                    payload["replay"] = replay_info
                return payload
        if action == "list_replays":
            return self.list_replays()
        if action in REPLAY_ACTIONS:
            if self._replay is None:
                return {"state": "error", "error": "replay_unavailable", "accepted": False,
                        "execution_confirmed": False}
            if action == "delete_replay" and args.get("confirm_delete") is not True:
                return self._reject("Set confirm_delete=true to delete this local replay clip.")
            if not self._operation.acquire(blocking=False):
                return self._reject("The previous operation is still in progress.")
            try:
                with self._lock:
                    session = self._session
                if session and session.kind == "capture" and action == "finish_and_save_replay":
                    if session.owner != owner or session.uncertain:
                        return self._reject("Check the teaching session on the original card.")
                    raw_name = args.get("clip_name")
                    if raw_name not in (None, "") and (not isinstance(raw_name, str) or not valid_clip_name(raw_name.strip())):
                        return {"error": "invalid_clip_name", "accepted": False}
                    self._signal_capture_exit(session)
                    return self._exit_capture(session, self._sample("finish", args))
                if session is not None:
                    return self._reject("A library recording or playback session is active or unconfirmed. "
                                        "End it before using replay.")
                if action == "start_replay":
                    return self._start_capture(owner, args)
                mapped = {"finish_and_save_replay": "finish",
                          "play_replay": "play",
                          "delete_replay": "delete_clip"}[action]
                if mapped == "play":
                    if self._shutdown.is_set():
                        return self._reject("The replay worker is stopping.")
                    return self._replay.dispatch(mapped, args, prefix=prefix)
                return self._replay.dispatch(mapped, args)
            finally:
                self._operation.release()
        if action == "switch_replay_mode":
            mode_key = args.get("replay_mode")
            if not isinstance(mode_key, str) or mode_key not in REPLAY_MODES:
                return self._reject("Select replay_mode as custom_upper or walk_run.")
            if not self._operation.acquire(blocking=False):
                return self._reject("The previous operation is still in progress.")
            try:
                with self._lock:
                    if self._session is not None:
                        return self._reject("A library recording or playback session is active or unconfirmed. "
                                            "End it before switching motion modes.")
                if self._replay_busy():
                    return self._reject("Local capture or replay is active or unconfirmed. "
                                        "Call stop_replay before switching motion modes.")
                return self._motion_link.request("replay_mode", REPLAY_MODES[mode_key], 18.0)
            finally:
                self._operation.release()
        if action not in ("list_recordings", "start_recording", "finish_and_save_recording", "play_recording",
                          "confirm_session_ended", "rename_recording", "delete_recording"):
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
            key = ""
            if action == "play_recording":
                key = args.get("resource_key", "")
                if key == "":
                    with self._lock:
                        key = self._selected.get(owner, self._selected.get(""))
                elif not _valid_key(key):
                    return self._reject("Enter the exact recording name from list_recordings in resource_key.")
            return self._command(action, owner, key, name)
        finally:
            self._operation.release()
