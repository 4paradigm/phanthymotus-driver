"""Panther adapter for the shared teaching workbench."""
import math
import secrets
import time

from common.skill_workbench import TeachingPlugin
from common.vendor_runtime import action_schema, tool


class PantherTeachingAdapter:
    language = "en"
    title = "Panther Pro · Dual arm"
    HINT = "Check that both arms and grippers have a clear path. The robot will move slowly to the start pose before replaying the trajectory."
    CHECKS = (("feedback", "Arm feedback"), ("model", "Joint model and limits"),
              ("control", "Live teleoperation"), ("transport", "PICO input"))

    presentation = {
        "normalized_grippers": True,
        "session_start": "controller",
        "recording_label": "Both arms · 16 joints",
        "joint_groups": [{"label": label, "count": 8} for label in ("Left arm", "Right arm")],
        "prepare_hint": "Check joint feedback, limits and the PICO connection.",
        "next_hint": "Start teleop_control in live mode. Release both grips and hold X+A for one second to calibrate.",
        "trial_hint": HINT,
        "conditions_placeholder": "Keep objects in their recorded positions and clear both arm paths.",
    }

    def __init__(self, control):
        self.control = control
        self.ticket = None
        self.generation = None

    def stop(self):
        return self.control.stop()

    def record_session(self, session_id):
        result, self.ticket = self.control.begin_teaching_recording(self.generation, session_id)
        return result

    def finish(self):
        result = self.control.finish_teaching_recording(self.ticket)
        if result.get("complete"):
            self.ticket = None
        return result

    def _call(self, action, **args):
        result = self.control.dispatch(action, args)
        if result.get("state") == "error":
            raise ValueError(result.get("code", "teleop_error"))
        return result

    def check(self):
        c = self.control
        tests = (
            (lambda: c.device.arm_joint_positions(max_age_s=0.2) is not None, "Check feedback from both arms"),
            (lambda: c.teaching_model_ready(), "Check the joint model and hardware limits"),
            (lambda: c.live and self.info()["can_prepare"], "Select live mode and finish any other actions"),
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

    def info(self):
        value = self.control.info()
        rec = value["recording"] or {}
        prepare = not (rec.get("recording") or rec.get("stopping") or value["replay_active"]
                       or value["controller_switch_pending"])
        return {
            "authority_released": value["authority_released"],
            "session_id": value["operator_session_id"],
            "state": "teleop" if value["binding"] else value["state"],
            "can_prepare": prepare, "busy": not prepare or value["mapped"],
            "can_record": value["can_record"], "mapped": value["mapped"],
            "input_fresh": value["input_fresh"], "recording": rec,
            "teleop_hint": value["input_status"]["hint"] or (
                "Ready to record" if value["can_record"] else "Release both grips and hold X+A for one second to calibrate"),
            "checks": [{"id": k, "label": v, "ok": None} for k, v in self.CHECKS],
            "recordings": self._call("recordings")["recordings"],
        }

    def inspect(self, filename, expected=None):
        clip = self._call("inspect", filename=filename)
        if expected and clip["sha256"] != expected:
            raise ValueError("recording_changed_record_again")
        for frame in clip["preview"]:
            frame["joints"] = list(map(math.degrees, frame.pop("target_q")))
            frame.pop("feedback_q")
        return clip

    def start_difference(self, filename):
        value = self._call("start_difference", filename=filename)
        return {"can_trial": value["ready"] and self.control.live, "ready": value["ready"],
                "mode": "move_to_start", "message": self.HINT if self.control.live else "Preview only in shadow mode",
                "target_joints_deg": list(map(math.degrees, value["target_q"])),
                "joint_delta_deg": list(map(math.degrees, value["joint_delta_rad"]))}

    def legacy_recording(self, asset, ident):
        # Read locally saved clips from the original Panther workbench.
        if (asset["tool"] != PantherTeaching.PREFIX or asset["id"] != ident or asset["trial"]["status"] != "completed"
                or asset["trial"]["result"]["sha256"] != asset["sha256"] or not asset["sha256"]):
            raise ValueError("invalid_teaching_asset")
        return self.inspect(asset["filename"], asset["sha256"])

class PantherTeaching(TeachingPlugin):
    PREFIX = "panther_teaching"
    PROTOCOL = "motus.workbench/1"

    def __init__(self, control):
        super().__init__(PantherTeachingAdapter(control), control.teaching_directory, self.PREFIX)
        self.control = control
        self.preview = None

    def stop(self):
        return self.adapter.stop()

    def get_tools(self):
        return [self.get_tool()]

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
        schema["x-workbench"]["action_params"] = schema["x-action-params"]
        schema["x-action-params"] = {key: schema["x-action-params"][key]
                                     for key in ("start", "info", "preview", "run", "stop")}
        return tool(self.PREFIX, "actuator", "Teach, test and save Panther dual-arm skills with PICO. Each run requires confirmation.", schema)

    def _sync(self):
        for pending in ((self.draft or {}).get("trial"), self.last_run):
            if pending and pending["status"] == "running":
                result = self.control.dispatch("action_status", {"action_id": pending["action_id"]})
                if result.get("action_id") != pending["action_id"]:
                    pending.update(status="error", result={"reason": "completion_unavailable"})
                else:
                    pending.update(result)

    def _run(self, args):
        _, clip = self._read_asset(args.get("asset_id"))
        return self._play(clip, args, "run")

    def _play(self, clip, args, purpose, draft_id=None):
        generation = self.adapter.generation
        trial = purpose == "trial"
        ident = draft_id if trial else args["asset_id"]
        signature = (trial, ident, clip["filename"], clip["sha256"], generation)
        self.control.check_teaching_replay(generation)
        if args.get("execute", False) is False:
            if not self.adapter.start_difference(clip["filename"])["can_trial"]:
                raise ValueError("replay_start_unavailable")
            token = secrets.token_hex(16)
            self.preview = (token, signature, time.monotonic() + 60)
            return {"preview_id": token, "executed": False, "confirmation_required": True,
                    "binding_label": "Panther · " + clip["sha256"][:12], "description": self.adapter.HINT,
                    "duration_seconds": clip["duration_seconds"], "filename": clip["filename"],
                    "execution_arguments": {"asset_id": ident, "preview_id": token, "execute": True,
                                            "workspace_clear": False, "take_control": False}}
        if any(args.get(k) is not True for k in ("execute", "workspace_clear", "take_control")):
            raise ValueError("user_confirmation_required")
        preview, self.preview = self.preview, None
        if (not preview or preview[0] != args.get("preview_id") or preview[1] != signature
                or time.monotonic() >= preview[2]):
            raise ValueError("teaching_preview_expired")
        result = self.control.play_teaching(clip, generation, preview[2])
        receipt = {"action_id": str(result["action_id"]), "status": "running"}
        if trial:
            self.draft["trial"] = receipt
        else:
            self.last_run = receipt
        return {**result, "state": "running", "executed": True}

    def _save(self, draft, args):
        trial = draft.get("trial") or {}
        clip = draft.get("recording") or {}
        if (trial.get("status") != "completed" or trial.get("result", {}).get("sha256") != clip.get("sha256")
                or trial["result"].get("authority_released") is not True):
            raise ValueError("successful_trial_required")
        return super()._save(draft, args)

    def _skill_definition(self, ident, meta):
        return {"name": meta["name"], "slug": "taught-" + ident, "category": "robotics",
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

    def _validate(self, action, args):
        if action in ("trial", "run") and any(
            key in args and type(args[key]) is not bool for key in ("workspace_clear", "take_control")
        ):
            raise ValueError("user_confirmation_required")
        super()._validate(action, args)

    def dispatch(self, action, args):
        if action in ("stop", "ui"):
            return super().dispatch(action, args)
        generation = self.control.teaching_generation()
        with self.lock:
            self.adapter.generation = generation
            self._sync()
            if action == "record" and self._current(args).get("recording"):
                raise ValueError("create_new_draft_to_record_again")
            result = super().dispatch(action, args)
            if action == "new":
                self.preview = self.adapter.ticket = None
            return result
