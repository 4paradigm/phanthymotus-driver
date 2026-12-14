"""A3 双臂示教与 G1 共用工作台。录制、停止和回放均由 teleop_control 执行。"""

import math
import secrets
import time

from unitree.g1.skill_workbench import TeachingPlugin
from .teleop_replay import REPLAY_START_TOLERANCE


def _degrees(values):
    return [math.degrees(q) for q in values]


class A3TeachingAdapter:
    title = "智元 A3 Ultra · 双臂"
    resources = ["arm_l", "arm_r"]
    completion_timeout = 620
    presentation = {
        "session_start": "controller",
        "joint_groups": [{"label": "左臂", "count": 7}, {"label": "右臂", "count": 7}],
        "grippers": False,
        "recording_label": "双臂 · 14 关节",
        "prepare_hint": "先连接 PICO 与 teleop_control 并启动画布项目，再检查本体反馈和运控状态。",
        "next_hint": "松开双握把，长按 X+A 一秒确认基准，松键后开始录制。",
        "trial_hint": "请先将双臂恢复至录制起点附近，确认活动空间后按录制速度试运行。",
    }
    replay_instruction = "先在画布启动 A3 遥操，检查起点差值，确认本次双臂接管与活动空间。"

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
        if value.get("parked"):
            hint = "回放已结束。继续遥操请重新执行 teleop_control 的 start。"
        elif not live:
            hint = "请连接 teleop_device 与 teleop_control，在画布启动实机遥操。"
        elif not ready:
            hint = "等待双臂反馈与运控就绪，请检查控制卡状态。"
        elif not fresh:
            hint = "等待 PICO 实时输入，请检查头显和左右手柄跟踪。"
        elif capture and not recording:
            hint = "本段采样已结束，请点击结束录制保存。"
        elif not mapped:
            hint = self.presentation["next_hint"]
        else:
            hint = "按住双握把示范，松开任一握把结束本段采样。"
        return {
            "state": "teleop" if live else value["state"], "reason": value.get("error") or session.get("reason"),
            "busy": busy, "can_prepare": not busy, "session_id": value.get("session_id"),
            "mapping_epoch": session.get("mapping_epoch"), "mapped": mapped, "input_fresh": fresh,
            "can_record": bool(ready and mapped and fresh and not capture and not replay),
            "recording": {**(capture or saved), "recording": recording,
                          "complete": bool(capture and not recording or saved.get("complete"))},
            "teleop_hint": hint, "last_action": value.get("last_action"),
            "recordings": [{"filename": f, "complete": True} for f in self.store.names()],
        }

    def check(self):
        status = self.control.info()
        live = status["state"] == "ready" and status["mode"] == "live" and not status.get("parked")
        checks = [
            {"id": "control", "label": "画布实机遥操", "ok": live,
             "reason": status.get("error") or "请在画布启动 teleop_control"},
            {"id": "feedback", "label": "双臂与腰部反馈", "ok": bool(status.get("feedback_fresh"))},
            {"id": "motion", "label": "运控与双臂控制权",
             "ok": bool(status.get("control_ready") and not status.get("output_fault"))},
        ]
        return {"ready": all(item["ok"] for item in checks), "checks": checks}

    def begin(self, args):
        raise ValueError("请在画布启动 teleop_control")

    def record(self):
        status = self.info()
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
        return {**recording, "preview": [
            {"t": frame["t"], "joints": _degrees(frame["target_q"])} for frame in recording["preview"]]}

    def start_difference(self, filename):
        try:
            result = self._call("start_difference", self.control.info().get("session_id"), filename=filename)
        except ValueError as exc:
            return {"ready": False, "can_trial": False, "error": str(exc),
                    "message": "请先启动画布遥操并检查双臂反馈。"}
        ready = result["ready"]
        return {"ready": ready, "can_trial": ready, "target_joints_deg": _degrees(result["target_q"]),
                "joint_delta_deg": _degrees(result["joint_delta_rad"]),
                "tolerance_label": f"每关节 ±{math.degrees(REPLAY_START_TOLERANCE):.2f}°",
                "message": "✓ 起点匹配" if ready else "起点不匹配，请手动恢复到录制起点附近再复查。"}

    def play(self, filename, args):
        status = self.info()
        session, mapping = status["session_id"], status["mapping_epoch"]
        recording = args["_validated_recording"]
        signature = (filename, session, mapping, recording["sha256"], args.get("asset_id"), args.get("draft_id"))
        if status["busy"]:
            raise ValueError("robot_busy_wait_for_completion")
        if args.get("execute") is not True:
            check = self._call("start_difference", session, filename=filename, expected_checksum=recording["sha256"])
            if not check["ready"]:
                raise ValueError("replay_start_pose_mismatch")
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
    def _play(self, recording, args, purpose, draft_id=None):
        # Carry the exact digest validated against the draft/asset into the
        # coordinator. A replacement file must never inherit a prior trial.
        return super()._play(recording, dict(args, _validated_recording=recording), purpose, draft_id)


def teaching_plugin(control):
    return A3TeachingPlugin(A3TeachingAdapter(control), control.store.directory.parent / "skills", "a3_teaching")
