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
    HINT = "确认双臂和夹爪活动范围已清空。先低速移动到录制起点，再按录制轨迹执行。"
    CHECKS = (("feedback", "双臂反馈"), ("model", "关节模型与限位"),
              ("control", "实时遥操模式"), ("transport", "PICO 输入"))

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
            "start": ([], "准备工作台"), "info": ([], "读取示教及执行状态"),
            "ui": ([], "打开示教工作台"), "check": ([], "检查设备，不执行动作"),
            "new": (["filename"], "新建草稿或选择已有轨迹"),
            "record": (["draft_id"], "开始录制"), "finish": (["draft_id"], "结束录制并交权"),
            "inspect": (["draft_id"], "查看轨迹与起点差异"),
            "trial": (["draft_id", *confirm], "先预览，经本次确认后试运行"),
            "save": (["draft_id", "name", "conditions", "effect_confirmed"], "确认效果后保存技能"),
            "preview": (["asset_id"], "预览技能，不执行动作"),
            "run": (["asset_id", *confirm], "仅在用户明确确认本次活动空间和接管后执行"),
            "stop": ([], "停止双臂遥操或回放"),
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
        schema["x-completion"] = {"actions": ["run"], "timeout": 750}
        schema["x-workbench"] = {"protocol": self.PROTOCOL, "kind": "skill-authoring",
                                 "title": "录制技能 · Panther Pro", "entry": "ui", "actions": list(actions)}
        titles = {"ui": "录制技能", "preview": "预览技能", "run": "运行技能"}
        schema["properties"]["action"]["oneOf"] = [
            {"const": a, "title": titles.get(a, a)} for a in actions]
        schema["x-action-params"] = {a: schema["x-action-params"][a]
                                     for a in ("start", "info", "stop", "preview", "run")}
        for a in ("preview", "run"):
            schema["x-action-params"][a]["required"] = actions[a][0]
        return tool(self.PREFIX, "actuator", "Panther PICO 双臂示教、试运行与技能保存。每次执行须确认。", schema)

    def _call(self, action, **args):
        result = self.control.dispatch(action, args)
        if result.get("state") == "error":
            raise ValueError(result.get("code", "teleop_error"))
        return result

    def _check(self):
        c = self.control
        tests = (
            (lambda: c.device.arm_joint_positions(max_age_s=0.2) is not None, "检查双臂关节反馈"),
            (lambda: c._build_kinematics() is not None, "检查实机关节限位和模型"),
            (lambda: c.live and self._info()["can_prepare"], "请在 live 模式下结束其他动作"),
            (lambda: c.input_status()["state"] == "fresh", "请检查 PICO 连接并启动遥操"),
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
            "title": "Panther Pro · 双臂", "presentation": {
                "session_start": "controller", "recording_label": "双臂 · 16 关节",
                "joint_groups": [{"label": label, "count": 8} for label in ("左臂", "右臂")],
                "prepare_hint": "检查关节反馈、限位和 PICO 连接。",
                "next_hint": "在遥操卡启动 live，松开双握把，长按 X+A 一秒建立基准。",
                "trial_hint": self.HINT, "conditions_placeholder": "物体保持录制时的位置，双臂路径畅通。",
            },
            "state": "teleop" if value["binding"] else value["state"],
            "can_prepare": prepare, "busy": not prepare or value["mapped"],
            "can_record": value["can_record"], "mapped": value["mapped"],
            "input_fresh": value["input_fresh"], "recording": rec,
            "teleop_hint": value["input_status"]["hint"] or (
                "可以开始录制" if value["can_record"] else "松开握把，长按 X+A 一秒建立基准"),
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
                "mode": "move_to_start", "message": self.HINT if self.control.live else "shadow 仅预览",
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
                     f"Panther 固定轨迹，使用条件：{meta['conditions']}。不自动适应物体位置变化。"
                     f"先调用 panther_teaching.preview，asset_id={ident}。预览不会执行动作。"
                     "须取得用户对本次使用条件、双臂与夹爪路径及接管的明确确认，不能自行确认。"
                     "确认后调用 panther_teaching.run，传相同 asset_id、本次 preview_id、"
                     "execute=true、workspace_clear=true、take_control=true。过期或停止后须重新预览确认。"
                     "running 仅表示已提交，等待相同 action_id 完成或查询 info.last_run。"
                     "使用 stop 停止。失败时不得自动重放。完成仅表示轨迹发送完成，效果由现场确认。")}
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
