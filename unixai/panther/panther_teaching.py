"""Panther skill authoring over the existing teleoperation owner (G1 workbench protocol)."""
import copy
import json
import math
import os
from pathlib import Path
import re
import secrets
import stat
import tempfile
import threading
import time

from common.vendor_runtime import action_schema, tool


class PantherTeaching:
    PREFIX = "panther_teaching"
    PROTOCOL = "motus.workbench/1"
    HINT = "Check that both arms and grippers have a clear path. The robot will move slowly to the start pose before replaying the trajectory."
    CHECKS = (("feedback", "Arm feedback"), ("model", "Joint model and limits"),
              ("control", "Live teleoperation"), ("transport", "PICO input"))

    def __init__(self, control):
        self.control = control
        self.directory = control._recording_dir.parent / "skills"
        self.lock = threading.RLock()
        self.draft = {}
        self.preview = None
        self.last_run = None
        self.recorder = None

    def start(self):
        pass

    def stop(self):
        return self.control.stop()

    def get_tool(self):
        confirm = ["execute", "preview_id", "workspace_clear", "take_control"]
        actions = {
            "start": ([], "Prepare workbench"), "info": ([], "Read teaching and execution status"),
            "ui": ([], "Open teaching workbench"), "check": ([], "Check devices without moving the robot"),
            "new": (["filename"], "Create a draft or load a recording"),
            "record": (["draft_id"], "Start recording"), "finish": (["draft_id"], "Finish recording and release control"),
            "inspect": (["draft_id"], "Inspect trajectory and start pose"),
            "trial": (["draft_id", *confirm], "Preview first, then confirm this trial"),
            "save": (["draft_id", "name", "conditions", "effect_confirmed"], "Save skill after verifying the result"),
            "preview": (["asset_id"], "Preview skill without moving the robot"),
            "run": (["asset_id", *confirm], "Run only after the operator confirms clearance and control transfer for this run"),
            "stop": ([], "Stop teleoperation or replay"),
        }
        fields = {k: {"type": "string"} for k in (
            "filename", "draft_id", "name", "conditions", "asset_id", "preview_id")}
        for key in ("execute", "workspace_clear", "take_control", "effect_confirmed"):
            fields[key] = {"type": "boolean", "enum": [False, True], "default": False}
        schema = action_schema(actions, fields)
        schema["x-is-dangerous"] = True
        schema["x-resource"] = ["arm_l", "arm_r", "hand_l", "hand_r"]
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stop"}}
        schema["x-stop"] = {"pending_flags": {"busy": True, "authority_released": False}}
        schema["x-completion"] = {"actions": ["trial", "run"], "timeout": 750}
        schema["x-workbench"] = {"protocol": self.PROTOCOL, "kind": "skill-authoring",
                                 "title": "Record skill · Panther Pro", "entry": "ui", "actions": list(actions)}
        titles = {"ui": "Record skill", "preview": "Preview skill", "run": "Run skill"}
        schema["properties"]["action"]["oneOf"] = [
            {"const": a, "title": titles.get(a, a)} for a in actions]
        # A new draft needs no filename. A trial starts with a draft-only
        # preview; the execution path validates the one-use confirmation.
        for action in ("record", "finish", "inspect", "save", "preview", "run"):
            schema["x-action-params"][action]["required"] = actions[action][0]
        schema["x-action-params"]["trial"]["required"] = ["draft_id"]
        return tool(self.PREFIX, "actuator", "Teach, test and save Panther dual-arm skills with PICO. Each run requires confirmation.", schema)

    def _call(self, action, **args):
        result = self.control.dispatch(action, args)
        if result.get("state") == "error":
            raise ValueError(result.get("code", "teleop_error"))
        return result

    def _check(self):
        c = self.control
        tests = (
            (lambda: c.device.arm_joint_positions(max_age_s=0.2) is not None, "Check feedback from both arms"),
            (lambda: c._build_kinematics() is not None, "Check the joint model and hardware limits"),
            (lambda: c.live and self._info()["can_prepare"], "Select live mode and finish any other actions"),
            (lambda: c.input_status()["state"] == "fresh", "Check the PICO connection and start teleoperation"),
        )
        checks = []
        for (key, label), (test, hint) in zip(self.CHECKS, tests):
            try:
                ok = test()
            except (ValueError, RuntimeError, OSError, KeyError):
                ok = False
            checks.append({"id": key, "label": label, "ok": ok, "help": hint, "reason": "" if ok else hint})
        return {"checks": checks, "ready": all(item["ok"] for item in checks)}

    def _sync(self):
        for pending in (self.draft.get("trial"), self.last_run):
            if pending and pending["status"] == "running":
                result = self.control.dispatch("action_status", {"action_id": pending["action_id"]})
                if result.get("action_id") != pending["action_id"]:
                    pending.update(status="error", result={"reason": "completion_unavailable"})
                else:
                    pending.update(result)

    def _info(self):
        value = self.control.info()
        rec = value["recording"] or {}
        if rec.get("recording"):
            rec["elapsed_seconds"] = max(0, (self.control._clock() - rec["started_monotonic_ns"]) / 1e9)
        prepare = not (rec.get("recording") or rec.get("stopping") or value["replay_active"])
        return {
            "authority_released": not self.control._authority_reserved,
            "title": "Panther Pro · Dual arm", "presentation": {
                "session_start": "controller", "recording_label": "Both arms · 16 joints",
                "joint_groups": [{"label": label, "count": 8} for label in ("Left arm", "Right arm")],
                "prepare_hint": "Check joint feedback, limits and the PICO connection.",
                "next_hint": "Start teleop_control in live mode. Release both grips and hold X+A for one second to calibrate.",
                "trial_hint": self.HINT, "conditions_placeholder": "Keep objects in their recorded positions and clear both arm paths.",
            },
            "state": "teleop" if value["binding"] else value["state"],
            "can_prepare": prepare, "busy": not prepare or value["mapped"],
            "can_record": value["can_record"], "mapped": value["mapped"],
            "input_fresh": value["input_fresh"], "recording": rec,
            "teleop_hint": value["input_status"]["hint"] or (
                "Ready to record" if value["can_record"] else "Release both grips and hold X+A for one second to calibrate"),
            "checks": [{"id": k, "label": v, "ok": None} for k, v in self.CHECKS],
            "recordings": self._call("recordings")["recordings"],
            "draft": copy.deepcopy(self.draft), "saved": self.draft.get("saved"),
            "last_run": copy.deepcopy(self.last_run),
        }

    def _inspect(self, filename, expected=None):
        clip = self._call("inspect", filename=filename)
        if expected and clip["sha256"] != expected:
            raise ValueError("recording_changed_record_again")
        for frame in clip["preview"]:
            frame["joints"] = list(map(math.degrees, frame.pop("target_q")))
            frame.pop("feedback_q")
        return clip

    def _difference(self, clip):
        value = self._call("start_difference", filename=clip["filename"])
        return {"can_trial": value["ready"] and self.control.live, "ready": value["ready"],
                "mode": "move_to_start", "message": self.HINT if self.control.live else "Preview only in shadow mode",
                "target_joints_deg": list(map(math.degrees, value["target_q"])),
                "joint_delta_deg": list(map(math.degrees, value["joint_delta_rad"]))}

    def _motion(self, action, args, clip, generation):
        c = self.control
        trial = action == "trial"
        ident = self.draft["id"] if trial else args["asset_id"]
        signature = (trial, ident, clip["filename"], clip["sha256"], generation)
        with c._lock:
            c._check_replay_idle()
            if c._generation != generation:
                raise ValueError("replay_cancelled")
        if action == "preview" or (trial and args.get("execute", False) is False):
            if not self._difference(clip)["can_trial"]:
                raise ValueError("replay_start_unavailable")
            token = secrets.token_hex(16)
            self.preview = (token, signature, time.monotonic() + 60)
            return {"preview_id": token, "executed": False, "confirmation_required": True,
                    "binding_label": "Panther · " + clip["sha256"][:12], "description": self.HINT,
                    "duration_seconds": clip["duration_seconds"], "filename": clip["filename"],
                    "execution_arguments": {"asset_id": ident, "preview_id": token, "execute": True,
                                            "workspace_clear": False, "take_control": False}}
        if any(args.get(k) is not True for k in ("execute", "workspace_clear", "take_control")):
            raise ValueError("user_confirmation_required")
        preview, self.preview = self.preview, None
        if (not preview or preview[0] != args.get("preview_id") or preview[1] != signature
                or time.monotonic() >= preview[2]):
            raise ValueError("teaching_preview_expired")
        result = c._play({"filename": clip["filename"], "confirm": True},
                         expected_generation=generation, expected_sha256=clip["sha256"],
                         expires_at=preview[2])
        receipt = {"action_id": str(result["action_id"]), "status": "running"}
        if trial:
            self.draft["trial"] = receipt
        else:
            self.last_run = receipt
        return {**result, "state": "running", "executed": True}

    def _save(self, args, clip):
        trial = self.draft.get("trial") or {}
        if (trial.get("status") != "completed" or trial.get("result", {}).get("sha256") != clip["sha256"]
                or trial["result"].get("authority_released") is not True):
            raise ValueError("successful_trial_required")
        if args.get("effect_confirmed") is not True:
            raise ValueError("user_effect_confirmation_required")
        meta = {}
        for key, limit in (("name", 100), ("conditions", 1000)):
            value = args.get(key)
            if not isinstance(value, str) or not 0 < len(value.strip()) <= limit:
                raise ValueError("required_skill_field_" + key)
            meta[key] = value.strip()
        ident = self.draft["id"]
        if self.draft.get("saved") and self.draft["saved"] != meta:
            raise ValueError("skill_already_saved_create_new_draft")
        asset = {"id": ident, "tool": self.PREFIX, "filename": clip["filename"],
                 "sha256": clip["sha256"], "metadata": meta, "trial": trial}
        self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        fd, path = tempfile.mkstemp(dir=self.directory)
        try:
            with os.fdopen(fd, "w") as stream:
                json.dump(asset, stream, ensure_ascii=False, allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(path, self.directory / (ident + ".json"))
        finally:
            Path(path).unlink(missing_ok=True)
        self.draft["saved"] = meta
        skill = {"name": meta["name"], "slug": "taught-" + ident, "category": "robotics",
                 "oneLiner": meta["name"], "description": meta["conditions"], "version": "1.0.0",
                 "requiredTools": [self.PREFIX],
                 "instruction": (
                     f"Fixed Panther trajectory. Operating conditions: {meta['conditions']}. This skill cannot adapt to changes in object position. "
                     f"First call panther_teaching.preview with asset_id={ident}. Preview does not move the robot. "
                     "Obtain explicit user confirmation of the conditions, clearance for both arms and grippers, and control transfer for this run. Never confirm on behalf of the user. "
                     "Then call panther_teaching.run with the same asset_id, the current preview_id, "
                     "execute=true, workspace_clear=true and take_control=true. After expiry or a stop, preview again and obtain fresh confirmation. "
                     "A running response only acknowledges submission. Wait for the matching action_id to finish or query info.last_run. "
                     "Use stop to cancel. Never retry automatically on failure. Completion only confirms trajectory dispatch. Verify the physical outcome on site.")}
        return {"asset_id": ident, "skill": skill}

    def _asset(self, ident):
        if not isinstance(ident, str) or not re.fullmatch("[a-f0-9]{32}", ident):
            raise ValueError("invalid_teaching_asset_id")
        fd = os.open(self.directory / (ident + ".json"), os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        with os.fdopen(fd) as stream:
            info = os.fstat(fd)
            if not stat.S_ISREG(info.st_mode) or info.st_size > 32768:
                raise ValueError("invalid_teaching_asset")
            asset = json.load(stream)
        if (asset["tool"] != self.PREFIX or asset["id"] != ident or asset["trial"]["status"] != "completed"
                or asset["trial"]["result"]["sha256"] != asset["sha256"] or not asset["sha256"]):
            raise ValueError("invalid_teaching_asset")
        return self._inspect(asset["filename"], asset["sha256"])

    def dispatch(self, action, args):
        c = self.control
        if action == "stop":
            return self.stop()
        if action == "start":
            return {"state": "ready", "executed": False}
        if action == "ui":
            return {"protocol": self.PROTOCOL,
                    "html": Path(__file__).with_name("panther_workbench.html").read_text(encoding="utf-8")}
        if action in ("trial", "run", "preview") and "execute" in args and type(args["execute"]) is not bool:
            raise ValueError("invalid_execution_flag")
        with c._lock:
            generation = c._generation
        with self.lock:
            self._sync()
            if action == "info":
                return self._info()
            if action == "check":
                return self._check()
            if action in ("run", "preview"):
                return self._motion(action, args, self._asset(args.get("asset_id")), generation)
            if action == "new":
                status = self._info()
                if not status["can_prepare"] or (args.get("filename") and status["busy"]):
                    raise ValueError("robot_busy_wait_for_completion")
                clip = self._inspect(args["filename"]) if args.get("filename") else None
                self.draft = {"id": secrets.token_hex(16), "recording": clip, "trial": None}
                self.preview = self.recorder = None
                return copy.deepcopy(self.draft)
            if not self.draft or self.draft["id"] != args.get("draft_id"):
                raise ValueError("teaching_draft_changed_reload")
            if self.draft.get("saved") and action not in ("save", "inspect"):
                raise ValueError("skill_already_saved_create_new_draft")
            if action == "record":
                with c._lock:
                    if self.draft.get("recording") or generation != c._generation:
                        raise ValueError("create_new_draft_to_record_again")
                    result = self._call("record_start")
                    self.recorder = c._recorder
                    self.draft["teleop_id"] = c._operator_session_id
                    return result
            if action == "finish":
                with c._lifecycle_lock:
                    with c._lock:
                        if (not self.recorder or c._recorder is not self.recorder
                                or c._operator_session_id not in (None, self.draft["teleop_id"])):
                            raise ValueError("teaching_session_changed")
                        self.recorder.finish()
                        # Hand back the lease before waiting on disk. Keep the
                        # input bridge available for a fresh X+A calibration.
                        if c._operator_session_id is not None:
                            c._reset_session()
                    result = self.recorder.wait()
                    if result.get("complete"):
                        self.draft["recording"] = self._inspect(result["filename"])
                        self.recorder = None
                    return result
            clip = self.draft.get("recording")
            if not clip:
                raise ValueError("complete_recording_required")
            clip = self._inspect(clip["filename"], clip["sha256"])
            if action == "inspect":
                return {"recording": clip, "start": self._difference(clip)}
            if action == "trial":
                return self._motion(action, args, clip, generation)
            if action == "save":
                if self._info()["busy"]:
                    raise ValueError("robot_busy_wait_for_completion")
                return self._save(args, clip)
            raise ValueError("unknown_teaching_action")
