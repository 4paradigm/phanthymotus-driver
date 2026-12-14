"""A3 双臂示教与 G1 共用工作台。录制、停止和回放均由 teleop_control 执行。"""

import math
import secrets
import time

from unitree.g1.skill_workbench import TeachingPlugin
from .teleop_replay import COMPLETION_TIMEOUT


def _degrees(values):
    return [math.degrees(q) for q in values]


class A3TeachingAdapter:
    title = "智元 A3 Ultra · 双臂"
    resources = ["arm_l", "arm_r"]
    completion_timeout = COMPLETION_TIMEOUT
    presentation = {
        "session_start": "controller",
        "joint_groups": [{"label": "左臂", "count": 7}, {"label": "右臂", "count": 7}],
        "grippers": False,
        "manage_recordings": True,
        "recording_label": "双臂 · 14 关节",
        "prepare_hint": "先连接 PICO 与 teleop_control 并启动画布项目，再检查本体反馈和运控状态。",
        "next_hint": "松开双握把，长按 X+A 一秒确认基准，松键后开始录制。",
        "record_hint": "松握暂停，双松后可长按 X+A 重新标定。松键再双握续录。单段 10 分钟，暂停不计时。",
        "trial_hint": "确认执行后，双臂会先低速移动到录制起点，再回放轨迹。请确认移至起点、续录衔接和回放路径均畅通。",
        "conditions_placeholder": "例如：物体位置与示教时一致，双臂移至起点和回放的路径畅通。",
    }
    replay_instruction = ("先在画布启动 A3 遥操。执行时双臂先低速移动到录制起点，再回放轨迹。"
                          "本次接管确认须覆盖移到起点和回放的完整路径。起点差值仅供显示。")
    checks = (
        ("feedback", "双臂与腰部反馈", "请检查本体连接及关节反馈。"),
        ("model", "机型与标定", "请检查 A3 Ultra 双臂模型和关节配置。"),
        ("control", "控制状态", "请检查运控状态与双臂控制权。"),
        ("transport", "VR 通道", "请连接 PICO 和 teleop_control，并启动实机画布项目。"),
    )

    def __init__(self, control):
        self.control, self.store = control, control.store
        self.preview = self.capture = None

    def _call(self, action, session_id, **args):
        result = self.control.teaching(action, session_id, **args)
        if result.get("state") == "error":
            raise ValueError(result.get("error") or "teaching_request_failed")
        return result

    def info(self):
        value = self.control.info()
        session = value.get("session") or {}
        live = value["state"] == "ready" and value["mode"] == "live" and not value.get("parked")
        capture = value.get("recording") or {}
        last = value.get("last_recording") or {}
        saved = last if self.capture and last.get("filename") == self.capture[2] else {}
        recording = bool(capture.get("active"))
        replay = (value.get("replay") or {}).get("active") or (value.get("last_action") or {}).get("status") == "running"
        busy = bool(replay or capture or session.get("offline_engaged") or value.get("output_active")
                    or (value.get("reference_executor") or {}).get("local_lease_held"))
        mapped = bool(live and session.get("mapped"))
        ready = bool(live and value.get("feedback_fresh") and value.get("control_ready")
                     and not value.get("output_fault"))
        fresh = bool(value.get("input_fresh"))
        if saved.get("complete"):
            hint = "上次录制已自动保存，请点「结束录制」查看轨迹。"
        elif capture.get("reason") == "recording_limit":
            hint = "已达到单段录制上限，请点击「结束录制」保存。"
        elif capture and not recording:
            hint = "本段采样已结束，请点击结束录制保存。"
        elif value.get("parked"):
            hint = "回放已结束。继续遥操请重新执行 teleop_control 的 start。"
        elif not live:
            hint = "请连接 teleop_device 与 teleop_control，在画布启动实机遥操。"
        elif not ready:
            hint = "等待双臂反馈与运控就绪，请检查控制卡状态。"
        elif not fresh:
            hint = "等待 PICO 实时输入，请检查头显和左右手柄跟踪。"
        elif not mapped:
            hint = self.presentation["next_hint"]
        else:
            hint = "可以开始录制。按住双握把示范，松握暂停。"
        return {
            "state": "teleop" if live else value["state"], "reason": value.get("error") or session.get("reason"),
            "busy": busy, "can_prepare": not busy, "session_id": value.get("session_id"),
            "mapping_epoch": session.get("mapping_epoch"), "mapped": mapped, "input_fresh": fresh,
            "can_record": bool(ready and mapped and fresh and value.get("session_id")
                               and not capture and not replay and not saved.get("complete")),
            "recording": {**(capture or saved), "recording": recording,
                          "complete": bool(capture and not recording or saved.get("complete"))},
            "teleop_hint": hint, "last_action": value.get("last_action"),
            "checks": [{"id": k, "label": label, "ok": None} for k, label, _ in self.checks],
            "recordings": [{"filename": f, "name": self.store.title(f), "complete": True} for f in self.store.names()],
        }

    def check(self):
        status = self.control.info()
        live = status["state"] == "ready" and status["mode"] == "live" and not status.get("parked")
        try:
            model = bool(self.compatibility())
        except (ValueError, KeyError, OSError):
            model = False
        results = {"feedback": bool(status.get("feedback_fresh")), "model": model,
                   "control": bool(status.get("control_ready") and not status.get("output_fault")),
                   "transport": live}
        checks = [{"id": key, "label": label, "ok": results[key], "help": help_text}
                  for key, label, help_text in self.checks]
        return {"ready": all(item["ok"] for item in checks), "checks": checks}

    def begin(self, args):
        raise ValueError("请在画布启动 teleop_control")

    def record(self):
        status = self.info()
        if status["recording"]["complete"]:
            raise ValueError("请先点「结束录制」查看上一次录制。")
        if not status["can_record"]:
            raise ValueError("live_mapped_teleop_required")
        session, mapping = status["session_id"], status["mapping_epoch"]
        result = self._call("record_start", session, expected_mapping=mapping)
        self.capture = session, mapping, result["recording"]["filename"]
        return result

    def finish(self):
        if self.capture is None:
            raise ValueError("no_teaching_recording")
        session, mapping, filename = self.capture
        last = self.control.info().get("last_recording") or {}
        if last.get("filename") == filename:
            result = last
        else:
            result = self._call("finish", session, expected_mapping=mapping, filename=filename)
        if not result.get("complete"):
            return {**result, "error": result.get("reason") or "recording_incomplete"}
        self.capture = None
        return result

    def stop(self):
        self.preview = None
        return self.control.dispatch("stop", {})

    def compatibility(self):
        return self.store.compatibility()

    def export_recording(self, recording):
        return self.store.export_recording(recording)

    def import_recording(self, manifest, data):
        return self.inspect(self.store.import_recording(manifest, data))

    def inspect(self, filename):
        recording = self.store.inspect(filename)
        return {**recording, "name": self.store.title(filename), "preview": [
            {"t": frame["t"], "joints": _degrees(frame["target_q"])} for frame in recording["preview"]]}

    def start_difference(self, filename):
        try:
            result = self._call("start_difference", self.control.info().get("session_id"), filename=filename)
        except ValueError as exc:
            return {"ready": False, "can_trial": False, "error": str(exc),
                    "message": "请先启动画布遥操并检查双臂反馈。"}
        return {"ready": result["ready"], "can_trial": True, "mode": "move_to_start",
                "target_joints_deg": _degrees(result["target_q"]),
                "joint_delta_deg": _degrees(result["joint_delta_rad"]),
                "message": "将先低速移动到录制起点，请确认移动路径畅通。"}

    def play(self, filename, args):
        status = self.info()
        session, mapping = status["session_id"], status["mapping_epoch"]
        recording = args["_validated_recording"]
        signature = (filename, session, mapping, recording["sha256"], args.get("asset_id"), args.get("draft_id"))
        if status["busy"]:
            raise ValueError("robot_busy_wait_for_completion")
        if args.get("execute") is not True:
            self._call("start_difference", session, filename=filename, expected_checksum=recording["sha256"])
            token = secrets.token_hex(16)
            self.preview = token, time.monotonic() + 60, signature
            return {"preview_id": token, "executed": False, "duration_seconds": recording["duration_seconds"],
                    "binding": recording["binding"], "binding_label": self.title,
                    "description": self.presentation["trial_hint"]}
        if args.get("workspace_clear") is not True or args.get("take_control") is not True:
            raise ValueError("user_confirmation_required")
        preview = self.preview
        if not preview or preview[0] != args.get("preview_id") or time.monotonic() >= preview[1] or preview[2] != signature:
            raise ValueError("teaching_preview_expired")
        self.preview = None
        return self._call("play", session, filename=filename, expected_mapping=mapping,
                          expected_checksum=recording["sha256"])

    def wait(self, action_id):
        # Only the motion owner sends ACP. A stale observer cannot stop a later session.
        deadline = time.monotonic() + self.completion_timeout
        while time.monotonic() < deadline:
            action = self.control.dispatch("action_status", {"action_id": action_id})
            if action.get("action_id") != action_id:
                return {"action_id": action_id, "status": "cancelled", "result": {"reason": "action_replaced"}}
            if action["status"] != "running":
                return action
            time.sleep(.05)
        return {"action_id": action_id, "status": "error", "result": {"reason": "completion_timeout"}}


class A3TeachingPlugin(TeachingPlugin):
    delete_preview = None

    def _check_references(self, filename):
        if self.adapter.capture and self.adapter.capture[2] == filename:
            raise ValueError("请先点击「结束录制」取回这段轨迹。")
        # Read only the small manifests, never deserialize every referenced trajectory.
        for directory, read in ((self.directory, self._asset_metadata),
                                (self.directory / "drafts", self._load_draft)):
            for path in directory.glob("*.json"):
                if read(path.stem)["recording"]["filename"] == filename:
                    raise ValueError("录制已被保存的技能或待验证动作引用，不能改名或删除。")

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
        if not renaming:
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
                new = store.rename(filename, args.get("name"), identity)
                current.update(filename=new, name=store.title(new))
            else:
                store.delete(filename, identity)
                if selected:
                    self.draft = self.record_started = None
            if (control.last_recording or {}).get("filename") == filename:
                control.last_recording = dict(control.last_recording, filename=new) if renaming else None
        self.adapter.preview = self.delete_preview = None
        if renaming:
            return {"filename": new, "name": current["name"]}
        return {"filename": filename, "deleted": True}

    def dispatch(self, action, args):
        if action not in ("record", "new", "draft_open", "import", "name_recording", "delete_recording"):
            return super().dispatch(action, args)
        with self.lock:
            if action in ("new", "draft_open", "import"):
                result = super().dispatch(action, args)
                # A different draft cannot finish this draft's auto-saved clip.
                self.adapter.capture = None
                self.delete_preview = None
                return result

            self._validate(action, args)
            if self.closed:
                raise RuntimeError("teaching_service_closed")
            if action in ("name_recording", "delete_recording"):
                return self._manage_recording(action, args)
            draft = self._current(args)
            if draft.get("recording") or draft.get("saved"):
                raise ValueError("已有录制，请点「重新录制」创建新草稿。")
            # A3 restarts its coordinator with a new session ID. An empty draft
            # follows the session that actually accepted this explicit start.
            result = self.adapter.record()
            draft["teleop_id"] = self.adapter.capture[0]
            self.record_started = time.monotonic()
            return result

    def _play(self, recording, args, purpose, draft_id=None):
        # Carry the exact digest validated against the draft/asset into the
        # coordinator. A replacement file must never inherit a prior trial.
        return super()._play(recording, dict(args, _validated_recording=recording), purpose, draft_id)


def teaching_plugin(control):
    return A3TeachingPlugin(A3TeachingAdapter(control), control.store.directory.parent / "skills", "a3_teaching")
