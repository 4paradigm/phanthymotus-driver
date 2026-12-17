"""Panther adapter for the shared teaching workbench."""
import hashlib
import math
import os
import secrets
import tempfile
import time
from pathlib import Path

from common.skill_workbench import TeachingPlugin
from common.skill_workbench.package import SCHEMA as PACKAGE_SCHEMA
from teleop_trajectory import JOINT_NAMES, MAX_BYTES, SCHEMA as RECORDING_SCHEMA, read_recording


class PantherTeachingAdapter:
    title = "Panther Pro · 双臂"
    HINT = "请确认双臂和夹爪的运动路径无障碍。机器人会先缓慢移动到起点，再回放录制动作。"
    CHECKS = (("feedback", "双臂反馈"), ("model", "关节模型与限位"),
              ("control", "真机遥操"), ("transport", "PICO 输入"))
    INPUT_HINTS = {
        "waiting_binding": "请将 teleop_device 连接到 teleop_control，并启动画布项目。",
        "stopped": "请在画布中启动项目。",
        "waiting_input": "已连接，等待 PICO 输入。",
        "input_stale": "输入超时（超过 300 毫秒），已自动暂停。",
    }
    CALIBRATE = "松开双手握键，同时按住 X+A 一秒完成标定。接通遥操后移动扳机，才会控制对应夹爪。"

    presentation = {
        "normalized_grippers": True,
        "session_start": "controller",
        "recording_label": "双臂 · 16 关节",
        "joint_groups": [{"label": label, "count": 8} for label in ("左臂", "右臂")],
        "prepare_hint": "请检查关节反馈、限位和 PICO 连接。",
        "next_hint": "请在 teleop_control 中启动真机模式（live）。" + CALIBRATE,
        "trial_hint": HINT,
        "conditions_placeholder": "请保持物体位置与录制时一致，并清空双臂运动路径。",
    }

    def __init__(self, control):
        self.control = control
        self.ticket = None
        self.generation = None
        self.session_id = None

    def stop(self):
        return self.control.stop()

    def record(self):
        result, self.ticket = self.control.begin_teaching_recording(self.generation, self.session_id)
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
            (lambda: c.device.arm_joint_positions(max_age_s=0.2) is not None, "请检查双臂关节反馈。"),
            (lambda: c.teaching_model_ready(), "请检查关节模型与硬件限位。"),
            (lambda: c.live and self.info()["can_prepare"], "请选择真机模式（live），并结束其他动作。"),
            (lambda: c.input_status()["state"] == "fresh", "请检查 PICO 连接并启动遥操。"),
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
        # The shared workbench validates this snapshot under the teaching lock
        # before record(). The controller rechecks both IDs under its own lock.
        self.session_id = value["operator_session_id"]
        rec = value["recording"] or {}
        prepare = not (rec.get("recording") or rec.get("stopping") or value["replay_active"]
                       or value["controller_switch_pending"])
        return {
            "authority_released": value["authority_released"],
            "session_id": self.session_id,
            "state": "teleop" if value["binding"] else value["state"],
            "can_prepare": prepare, "busy": not prepare or value["mapped"],
            "can_record": value["can_record"], "mapped": value["mapped"],
            "input_fresh": value["input_fresh"], "recording": rec,
            "teleop_hint": self.INPUT_HINTS.get(value["input_status"]["state"],
                                               "可以开始录制。" if value["can_record"] else self.CALIBRATE),
            "checks": [{"id": k, "label": v, "ok": None} for k, v in self.CHECKS],
            "recordings": self._call("recordings")["recordings"],
        }

    def compatibility(self):
        return {
            "manufacturer": "unixai", "model": "Panther Pro", "variant": "Panther Pro",
            "labels": ["优理奇 Panther Pro", "双臂", "双夹爪", "16 关节"],
            "scope": "dual_arm", "end_effectors": "双夹爪", "joint_names": JOINT_NAMES.copy(),
            "driver": "unixai/panther", "tool": "panther_teaching", "package_api": PACKAGE_SCHEMA,
            "recording_schema": RECORDING_SCHEMA, "driver_version": os.getenv("IMAGE_TAG", "unknown"),
            "requires_local_trial": True, **self.control._recording_binding(),
        }

    def export_recording(self, recording):
        # Panther headers contain the model digest only, no device or session identity.
        path = self.control._recording_dir / recording["filename"]
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        with os.fdopen(fd, "rb") as stream:
            data = stream.read(MAX_BYTES + 1)
        if len(data) > MAX_BYTES or hashlib.sha256(data).hexdigest() != recording["sha256"]:
            raise ValueError("recording_changed_record_again")
        return data

    def import_recording(self, manifest, data):
        current = self.compatibility()
        for key in current.keys() - {"driver_version", "labels"}:
            if manifest["compatibility"].get(key) != current[key]:
                raise ValueError("incompatible_robot_" + key)
        directory = self.control._recording_dir
        directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        filename = "panther-" + secrets.token_hex(16) + ".jsonl"
        # Never publish an unchecked trajectory in the recording picker.
        with tempfile.TemporaryDirectory(dir=directory) as staging:
            path = Path(staging) / filename
            with os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "wb") as stream:
                stream.write(data)
                stream.flush()
                os.fsync(stream.fileno())
            limits = self.control._recording_limits(self.control._build_kinematics())
            clip = read_recording(staging, filename, self.control._recording_binding(), limits)
            os.link(path, directory / filename)
        return self._preview(self.control._inspect_recording(clip))

    def inspect(self, filename, expected=None):
        clip = self._call("inspect", filename=filename)
        if expected and clip["sha256"] != expected:
            raise ValueError("recording_changed_record_again")
        return self._preview(clip)

    @staticmethod
    def _preview(clip):
        for frame in clip["preview"]:
            frame["joints"] = list(map(math.degrees, frame.pop("target_q")))
            frame.pop("feedback_q")
        return clip

    def start_difference(self, filename):
        value = self._call("start_difference", filename=filename)
        return {"can_trial": value["ready"] and self.control.live, "ready": value["ready"],
                "mode": "move_to_start", "message": self.HINT if self.control.live else "影子模式（shadow）仅支持预览。",
                "target_joints_deg": list(map(math.degrees, value["target_q"])),
                "joint_delta_deg": list(map(math.degrees, value["joint_delta_rad"]))}

class PantherTeaching(TeachingPlugin):
    PREFIX = "panther_teaching"

    def __init__(self, control):
        super().__init__(PantherTeachingAdapter(control), control.teaching_directory, self.PREFIX)
        self.control = control
        self.preview = None

    def get_tools(self):
        return [self.get_tool()]

    def get_tool(self):
        definition = super().get_tools()[0]
        definition["description"] = "使用 PICO 录制、试运行和保存 Panther 双臂技能，支持导入和导出动作包。每次执行均需用户确认。"
        schema = definition["inputSchema"]
        schema["x-is-dangerous"] = True
        schema["x-resource"] = ["arm_l", "arm_r", "hand_l", "hand_r"]
        schema["x-completion"] = {"actions": ["trial", "run"], "timeout": 750}
        props = schema["properties"]
        for key in ("execute", "workspace_clear", "take_control", "effect_confirmed"):
            props[key].update(enum=[False, True], default=False)
        props["execute"]["description"] = "请先预览，用户确认后才可设为 true 执行。"
        # Panther enters teleoperation through the controller, never through begin.
        action = props["action"]
        action["enum"].remove("begin")
        action["oneOf"] = [item for item in action["oneOf"] if item["const"] != "begin"]
        for item in action["oneOf"]:
            if item["const"] == "preview":
                item["title"] = "预览技能"
        public = schema["x-action-params"]
        public["preview"]["description"] = "预览技能，不移动机器人。"
        public["run"]["description"] = "请先预览，用户确认本次运动空间和控制权交接后执行。"
        public["run"]["required"] = public["run"]["params"]
        workbench = schema["x-workbench"]
        workbench["actions"] = action["enum"].copy()
        extra = {
            "ui": [], "check": [], "new": ["filename"], "record": ["draft_id"],
            "finish": ["draft_id"], "inspect": ["draft_id"],
            "trial": ["draft_id", "execute", "preview_id", "workspace_clear", "take_control"],
            "save": ["draft_id", "name", "conditions", "effect_confirmed", "description", "phrase"],
            "package_definition": ["asset_id"], "draft_list": [], "draft_open": ["draft_id"],
        }
        params = {**public, **{key: {"params": fields, "required": fields} for key, fields in extra.items()}}
        params["new"]["required"] = []
        params["trial"]["required"] = ["draft_id"]
        params["save"]["required"] = ["draft_id", "name", "conditions", "effect_confirmed"]
        workbench["action_params"] = params
        return definition

    def _validated_package(self, manifest, data):
        if manifest["recording"]["schema"] != RECORDING_SCHEMA:
            raise ValueError("incompatible_recording_schema")
        return super()._validated_package(manifest, data)

    def _sync(self):
        for pending in ((self.draft or {}).get("trial"), self.last_run):
            if pending and pending["status"] == "running":
                result = self.control.dispatch("action_status", {"action_id": pending["action_id"]})
                if result.get("action_id") != pending["action_id"]:
                    pending.update(status="error", result={"reason": "completion_unavailable"})
                else:
                    pending.update(result)

    def _run(self, args):
        asset, clip = self._read_asset(args.get("asset_id"))
        return self._play(clip, dict(args, asset_id=asset["id"]), "run")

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
                 "compatibility": self.adapter.compatibility(),
                 "attachment": {"schema": PACKAGE_SCHEMA, "tool": self.name, "asset_id": ident},
                 "instruction": (
                     f"Panther 固定轨迹。使用条件：{meta['conditions']}。无法适应物体位置变化。"
                     f"先调用 panther_teaching.preview，传入 asset_id={ident}。预览不会移动机器人。"
                     "请用户明确确认本次使用条件、双臂和夹爪的运动空间及控制权交接，不得代替用户确认。"
                     "再调用 panther_teaching.run，传入相同的 asset_id、本次 preview_id、"
                     "execute=true、workspace_clear=true 和 take_control=true。过期或停止后必须重新预览并确认。"
                     "running 仅表示已提交，请等待对应 action_id 完成或查询 info.last_run。"
                     "使用 stop 取消。失败后不得自动重试。完成只代表轨迹已下发，请现场核实实际效果。")}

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
            if action in ("new", "import", "draft_open"):
                self.preview = self.adapter.ticket = None
            return result
