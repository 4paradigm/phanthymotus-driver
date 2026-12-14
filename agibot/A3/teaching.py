"""Connect the shared teaching workbench to A3's existing motion owner."""

import math
import secrets
import time

from teleop_control import ESTOP_REASONS, REPLAY_COMPLETION_TIMEOUT_S, target_limit_hint
from unitree.g1.skill_workbench import TeachingPlugin


class A3TeachingAdapter:
    title = "智元 A3 Ultra · 双臂"
    resources = ["arm_l", "arm_r"]
    completion_timeout = REPLAY_COMPLETION_TIMEOUT_S
    presentation = {
        "session_start": "controller",
        "joint_groups": [{"label": "左臂", "count": 7}, {"label": "右臂", "count": 7}],
        "grippers": False,
        "recording_label": "双臂 · 14 关节",
        "prepare_hint": "检查本体反馈与运控状态。",
        "next_hint": "在画布启动 A3 遥操，检查双臂通道后按头显提示建立基准。",
        "trial_hint": "手动恢复到录制起点附近并确认活动空间畅通，再按原速度试运行。",
    }
    replay_instruction = (
        "执行前须满足 A3 原控制器的起点姿态和活动范围限制。"
        "确认本次移动路径、双臂活动空间与接管后执行。"
    )

    def __init__(self, control, store, guard, feedback):
        self.control = control
        self.store = store
        self.guard = guard
        self.feedback = feedback
        self.preview = None
        self.capture = None

    def info(self):
        status, generation, running, fresh, last_action = self.control.teaching_status()
        motion = status["motion"]
        capture = motion.get("recording", {})
        replay = motion.get("replay", {}).get("active", False)
        estop = ESTOP_REASONS.get(status.get("estop_feedback", {}).get("state"))
        blocked = estop or motion.get("robot_interlock")
        limited = bool(motion.get("limit"))
        waiting_target = status["reason"] in ("holding_last_command", "waiting_fresh_target")
        mapped = running and not blocked and (limited or not waiting_target) and (status["reason"] in {
            "grip_to_start", "release_confirmation_buttons", "following"} or motion["active"])
        if estop:
            hint = "急停反馈已过期，请检查反馈。" if estop == "estop_feedback_stale" else "急停已触发，请松开双握把。"
        elif blocked:
            hint = motion.get("interlock_hint") or f"双臂控制未就绪（{blocked}），请松开双握把。"
        elif not running:
            hint = "请在画布启动 A3 遥操。"
        elif not fresh or status["reason"] == "input_delayed":
            hint = "手柄数据未更新，请检查 PICO 连接和跟踪状态。"
        elif status["reason"] in ("release_controls_after_interlock", "release_controls_after_input_loss"):
            hint = "请先松开 X、A 和双握把，等待重新确认基准。"
        elif status["reason"] == "command_deadline_missed":
            hint = "发令中断，已停止。请松开双握把，重新确认基准。"
        elif limited:
            hint = target_limit_hint(motion["limit"])
        elif waiting_target and motion["active"]:
            hint = "正在保持当前姿态，等待新的双臂目标。"
        elif waiting_target:
            hint = "正在等待新的双臂目标，请松开双握把，检查输入和求解耗时。"
        elif not mapped:
            hint = "松开双握把并长按 X+A 建立基准。"
        else:
            hint = "按住双握把示范，松开握把暂停。"
        return {
            "state": "teleop" if running else status["state"], "reason": estop or status["reason"],
            "busy": running or replay, "can_prepare": not (capture or replay or estop),
            "session_id": str(generation) if running else None,
            "input_fresh": fresh, "mapped": mapped,
            "can_record": mapped and fresh and not limited and not capture,
            "recording": {**capture, "recording": bool(capture.get("active")),
                          "hint": hint if limited else None,
                          "complete": bool(capture and not capture["active"])},
            "teleop_hint": hint,
            "last_action": last_action, "recordings": self.store.names(),
        }

    def check(self):
        details = {}
        try:
            reason = self.guard(diagnostics=details)
            if not reason:
                self.feedback()
        except (OSError, RuntimeError, ValueError) as error:
            reason = str(error) or "robot_state_unavailable"
        available = self.info()["can_prepare"]
        return {"ready": not reason and available, "checks": [
            {"id": "feedback", "label": "本体反馈与运控状态", "ok": not reason,
             "reason": details.get("interlock_hint", reason)},
            {"id": "control", "label": "示教准备状态", "ok": available},
        ]}

    def begin(self, args):
        raise ValueError("请在画布启动 A3 遥操")

    def record(self):
        status = self.info()
        if not status["can_record"]:
            raise ValueError("live_mapped_teleop_required")
        generation = int(status["session_id"])
        result = self.control._record_start(generation)
        self.capture = generation, result["recording"]["filename"]
        return result

    def finish(self):
        if self.capture is None:
            raise ValueError("no_teaching_recording")
        generation, filename = self.capture
        result = self.control.stop(generation=generation, recording_name=filename)
        self.capture = None
        return result

    def stop(self):
        self.preview = None
        result = self.control.dispatch("stop", {})
        self.capture = None
        return result

    def inspect(self, filename):
        frames, checksum, binding = self.store.read(filename)
        return {
            "filename": filename, "sha256": checksum, "binding": binding,
            "duration_seconds": frames[-1][0] / 1e9,
            "preview": [{"t": stamp / 1e9, "joints": [math.degrees(q) for q in joints]}
                        for stamp, joints in frames],
        }

    def start_difference(self, filename):
        try:
            frames = self.store.load(filename)
            measured = self.control.preview_replay(filename, frames)
        except (OSError, RuntimeError, ValueError) as error:
            return {"ready": False, "can_trial": False, "error": str(error)}
        target = frames[0][1]
        return {"ready": True, "can_trial": True,
                "target_joints_deg": [math.degrees(q) for q in target],
                "joint_delta_deg": [math.degrees(q - actual) for q, actual in zip(target, measured)]}

    def play(self, filename, args):
        _, generation, _, _, _ = self.control.teaching_status()
        frames, checksum, binding = self.store.read(filename)
        signature = filename, generation, checksum
        if args.get("execute") is not True:
            self.control.preview_replay(filename, frames)
            token = secrets.token_hex(16)
            self.preview = token, time.monotonic() + 60, signature
            return {"preview_id": token, "executed": False, "duration_seconds": frames[-1][0] / 1e9,
                    "binding": binding, "binding_label": self.title, "description": self.presentation["trial_hint"]}
        if args.get("workspace_clear") is not True or args.get("take_control") is not True:
            raise ValueError("user_confirmation_required")
        preview = self.preview
        if not preview or preview[0] != args.get("preview_id") or time.monotonic() >= preview[1] or preview[2] != signature:
            raise ValueError("teaching_preview_expired")
        self.preview = None
        return self.control._play(filename, generation=generation, checksum=checksum)

    def wait(self, action_id):
        deadline = time.monotonic() + self.completion_timeout
        while True:
            _, generation, _, _, action = self.control.teaching_status()
            if action and action["action_id"] == action_id and action["status"] != "running":
                return action
            if not action or action["action_id"] != action_id or action["generation"] != generation:
                break
            if time.monotonic() >= deadline:
                try:
                    self.control.stop(generation=generation)
                except ValueError as exc:
                    if str(exc) != "teaching_session_changed":
                        raise
                    break
                return {"action_id": action_id, "status": "error", "result": {"reason": "completion_timeout"}}
            time.sleep(0.05)
        return {"action_id": action_id, "status": "cancelled", "result": {"reason": "action_replaced"}}


def teaching_plugin(control, store, guard, feedback):
    return TeachingPlugin(A3TeachingAdapter(control, store, guard, feedback),
                          store.directory.parent / "skills", "a3_teaching")
