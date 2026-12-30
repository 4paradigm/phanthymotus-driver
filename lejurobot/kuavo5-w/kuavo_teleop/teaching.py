"""Kuavo adapter for the same embedded teaching workbench used by G1."""
from __future__ import annotations

import hashlib
import math
import os
import threading
import time
from uuid import uuid4

from common.skill_workbench import TeachingPlugin

from .model import ARM_NAMES, SIDES
from .teach import (COMPLETION_TIMEOUT, MAX_BYTES, Player, SCHEMA, checked_playback_frames, check_playback_duration,
                    list_recordings, read_recording, read_recording_bytes, recording_path, parse_recording, playback_active,
                    shared_recorder, speed_scale_field, validate_speed_scale)


class KuavoTeachingAdapter:
    title = "库瓦索 5-W · 双臂"
    resources = ["arm_l", "arm_r"]
    completion_timeout = COMPLETION_TIMEOUT
    presentation = {
        "session_start": "controller",
        "joint_groups": [{"label": "左臂", "count": 7}, {"label": "右臂", "count": 7}],
        "grippers": False, "recording_label": "双臂 · 14 关节",
        "prepare_hint": "检查本体反馈、运行时模型、控制状态和 PICO 通道。",
        "next_hint": "启动画布遥操，按设备提示建立实测基准。松握后开始录制，再双握示范。",
        "trial_hint": "恢复物体布置。先低速移动到录制起点，再按原时间回放。",
        "conditions_placeholder": "例如：物体位置与示教时一致，移向起点及录制动作的路径畅通。",
    }
    replay_instruction = ("由库瓦索原遥操执行器限速移动到录制起点，再按 speed_scale 指定的 0.5～2 倍速回放双臂，默认 1 倍。"
                          "预览和执行须使用相同倍率，修改倍率后需重新预览；实际速度受双臂限速约束。"
                          "确认须覆盖移向起点的路径和录制动作空间。停止仅确认停止发送指令，"
                          "不表示机器人已物理静止；动作效果仍需现场确认。")
    checks = (("feedback", "本体反馈"), ("model", "运行时模型"),
              ("control", "控制状态"), ("transport", "PICO 通道"))

    def __init__(self, bundle, recorder, control=None, *, tool_name="kuavo5w_teaching"):
        # `control` is the teleop card this adapter drives, injected by the
        # bundle. None means it was not loaded: every motion path then refuses
        # and `info` reports the dependency instead of guessing.
        self.bundle, self.recorder, self.control = bundle, recorder, control
        self.player = Player(bundle, recorder.directory, tool_name=tool_name,
                             await_response=True)
        # Keep cancellation independent of the request lock: play can wait for
        # recording reads or BaseArm services while stop invalidates its token.
        self._cancellation_lock = threading.Lock()
        self._preview = None
        self._epoch = 0
        self._lock = threading.RLock()

    def _call(self, action, **args):
        if self.control is None:
            raise ValueError("teleop_control_required")
        result = self.control.dispatch(action, args)
        if result.get("error") or result.get("state") == "error":
            raise ValueError(result.get("error") or "teleop_control_error")
        return result

    def _require_live_control(self):
        control = self.control
        if control is None or not control.motion_ready:
            raise ValueError('teaching_playback_requires_explicit_live_teleop')
        return control

    def info(self):
        control = self.control
        value = control.dispatch("info", {}) if control else {}
        live = value.get("live") or {}
        recording = self.recorder.status()
        playing = self.player.status()["playing"] or playback_active(self.bundle)
        active = bool(value.get("preview_engaged"))
        can_record = bool(control and control.mode == "live" and value.get("input_fresh")
                          and value.get("mapped") and live.get("calibrated")
                          and not live.get("faulted") and not playing)
        motion_available = bool(control and control.motion_ready)
        return {"state": value.get("state", "idle"), "reason": value.get("reason"),
                "busy": active or recording["recording"] or playing,
                "can_prepare": motion_available and not recording["recording"] and not playing,
                "motion_available": motion_available,
                "dependency_error": None if motion_available else 'teaching_playback_requires_explicit_live_teleop',
                "session_id": f"{control.session.server_epoch}:{control.session.run_id}" if control else None,
                "input_fresh": value.get("input_fresh", False), "mapped": value.get("mapped", False),
                "can_record": can_record, "recording": recording,
                "teleop_hint": live.get("error") or ("可以录制，松握暂停，双握继续示范。" if can_record else
                    self._setup_hint()),
                "checks": [{"id": k, "label": v, "ok": None} for k, v in self.checks],
                "recordings": [dict(r, filename=r["file"]) for r in list_recordings(self.recorder.directory)]}

    def check(self):
        results = []
        for key, label in self.checks:
            try:
                if key in ("feedback", "model"):
                    self.bundle.sensors.teleop_snapshot()
                elif key == "control":
                    self._require_live_control()
                    self.bundle.state.require_motion((3,))
                    if self.player.status()["playing"] or playback_active(self.bundle):
                        raise ValueError("请先结束回放")
                elif not self.control or not self.control.session.running or not self.control.session.info()["input_fresh"]:
                    raise ValueError("请启动 PICO → 遥操卡连线并连接头显")
                results.append({"id": key, "label": label, "ok": True})
            except Exception as exc:
                results.append({"id": key, "label": label, "ok": False, "reason": str(exc)})
        return {"ready": all(r["ok"] for r in results), "checks": results}

    def _setup_hint(self):
        control = self.control
        if not control or not control.motion_ready:
            return "录制需要已启用且处于 live 模式的 teleop_control 卡片。"
        if control.session.require_chord:
            return "启动画布遥操，松开双手握把并长按 X+A 一秒建立基准。松开按钮后开始录制，再双握示范。"
        return "启动画布遥操，双握建立实测基准，再松握开始录制。"

    def begin(self, args):
        raise ValueError(self._setup_hint())

    def record(self):
        if not self.info()["can_record"]:
            raise ValueError("live_mapped_teleop_required")
        return self._call("record_start")

    def finish(self):
        result = self._call("record_stop")
        if result.get("file"):
            self._call("stop")
            return dict(result, complete=True, filename=result["file"])
        raise ValueError(result.get("error") or "complete_recording_required")

    def stop(self):
        playback = self.cancel_playback()
        if self.control:
            self._call("stop")
        return {"state": "idle", "busy": False,
                "authority_released": not playback['playing'],
                "physical_stop_confirmed": False}

    def execution_context(self):
        with self._cancellation_lock:
            return [self._epoch, self.control._generation if self.control else None,
                    self.bundle.ros1.connection]

    def cancel_playback(self):
        """Invalidate pending previews/preparation without waiting on play's lock."""
        with self._cancellation_lock:
            self._epoch += 1
            self._preview = None
        return self.player.stop()

    def _check_cancellation(self, epoch):
        with self._cancellation_lock:
            if self._epoch != epoch:
                raise ValueError('playback_cancelled_before_start')

    def _store_preview(self, epoch, preview):
        with self._cancellation_lock:
            if self._epoch != epoch:
                raise ValueError('playback_cancelled_before_start')
            self._preview = preview

    def _consume_preview(self, epoch, ident, signature):
        with self._cancellation_lock:
            if self._epoch != epoch:
                raise ValueError('playback_cancelled_before_start')
            preview = self._preview
            if not preview or preview[0] != ident or preview[1] <= time.monotonic() or preview[2] != signature:
                raise ValueError('teaching_preview_mismatch_or_expired')
            self._preview = None

    def _path(self, filename):
        return recording_path(self.recorder.directory, filename)

    def compatibility(self):
        snapshot = self.bundle.sensors.teleop_snapshot()
        return {"manufacturer": "lejurobot", "model": "Kuavo-5W",
                "labels": ["库瓦索 5-W", "双臂", "14 关节"],
                "joint_names": [n for side in SIDES for n in ARM_NAMES[side]],
                "model_sha256": snapshot['model_sha256'], "recording_schema": SCHEMA,
                "driver": "lejurobot/kuavo5-w", "tool": "kuavo5w_teaching",
                "requires_local_trial": True}

    def export_recording(self, recording):
        current, _, data = self._recording_snapshot(recording['filename'])
        if current['sha256'] != recording['sha256']:
            raise ValueError('recording_changed_record_again')
        return data

    def import_recording(self, manifest, data):
        if self.info()['busy']:
            raise ValueError('robot_busy_wait_for_completion')
        required = manifest['compatibility']
        for key, value in self.compatibility().items():
            if key != 'labels' and required.get(key) != value:
                raise ValueError('incompatible_robot_' + key)
        if manifest['recording']['schema'] != SCHEMA or len(data) > MAX_BYTES:
            raise ValueError('incompatible_recording_schema')
        self.recorder.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        name = 'kuavo5w-' + uuid4().hex + '.jsonl'
        path = self.recorder.directory / name
        try:
            with path.open('xb') as stream:
                os.chmod(path, 0o600)
                stream.write(data)
                stream.flush()
                os.fsync(stream.fileno())
            return self.inspect(name)
        except Exception:
            path.unlink(missing_ok=True)
            raise

    def inspect(self, filename):
        return self._recording_snapshot(filename)[0]

    def _recording_snapshot(self, filename):
        path = self._path(filename)
        data = read_recording_bytes(path)
        header, frames = parse_recording(data)
        binding = header.get("binding") or {"model_sha256": self.bundle.sensors.teleop_snapshot()["model_sha256"]}
        # Imported/recorded model identity must still match this robot.
        if binding["model_sha256"] != self.bundle.sensors.teleop_snapshot()["model_sha256"]:
            raise ValueError("recording_model_changed")
        stride = max(1, len(frames)//200)
        recording = {"filename": filename, "sha256": hashlib.sha256(data).hexdigest(),
                "binding": binding, "frames": len(frames), "duration_seconds": frames[-1]["t_ns"]/1e9,
                "preview": [{"t": f["t_ns"]/1e9, "kind": "target",
                             "joints": [math.degrees(v) for v in f["arms"]]}
                            for f in frames[::stride]]}
        return recording, frames, data

    def start_difference(self, filename):
        try:
            _, frames = read_recording(self._path(filename))
            _, rounding_adjustments = checked_playback_frames(self.bundle.sensors, frames)
            q = self.bundle.sensors.joint_positions()[0]
            measured = list(q[4:18])
            target = frames[0]["arms"]
            return {"ready": True, "can_trial": True, "mode": "move_to_start",
                    "message": "将先限速移动到录制起点，请确认双臂移动路径畅通。",
                    "rounding_adjustments": rounding_adjustments,
                    "target_joints_deg": [math.degrees(v) for v in target],
                    "joint_delta_deg": [math.degrees(a-b) for a,b in zip(target, measured)]}
        except Exception as exc:
            return {"ready": False, "can_trial": False, "error": str(exc)}

    def play(self, filename, args):
        speed = validate_speed_scale(args.get('speed_scale', 1.))
        request_epoch = self.execution_context()[0]
        with self._lock:
            control = self._require_live_control()
            if self.info()["busy"]:
                raise ValueError("stop_teleop_grips_before_playback")
            recording, frames, data = self._recording_snapshot(filename)
            expected = args.get('_recording_sha256')
            if expected is not None and recording['sha256'] != expected:
                raise ValueError('skill_recording_or_binding_changed')
            check_playback_duration(frames, speed)
            checked_playback_frames(self.bundle.sensors, frames)
            context = self.execution_context()
            self._check_cancellation(request_epoch)
            signature = (args.get('_preview_scope'), filename, recording["sha256"], context, speed)
            if not args.get("execute"):
                ident = uuid4().hex
                self._store_preview(request_epoch, (ident, time.monotonic()+60, signature))
                return {"preview_id": ident, "executed": False,
                        "requested_speed_scale": speed, "speed_scale": speed,
                        "duration_seconds": recording["duration_seconds"], "binding": recording["binding"],
                        "binding_label": self.title, "description": self.presentation["trial_hint"]}
            if not args.get("preview_id") or args.get("workspace_clear") is not True or args.get("take_control") is not True:
                raise ValueError("user_confirmation_required")
            self._consume_preview(request_epoch, args['preview_id'], signature)
            executor = control._executor

            def prepare():
                self._check_cancellation(request_epoch)
                executor.prepare()
                self._check_cancellation(request_epoch)

            self._call("stop")
            result = self.player.play(filename, speed=speed, recording_data=data, prepare=prepare)
            return dict(result, state="running")

    def wait(self, action_id):
        deadline = time.monotonic() + self.completion_timeout
        while time.monotonic() < deadline:
            result = self.player.status()
            if result.get("action_id") != action_id:
                raise ValueError("playback_action_changed")
            if result["status"] != "running":
                return result
            time.sleep(.02)
        self.stop()
        return {"action_id": action_id, "status": "error", "result": {"reason": "completion_timeout"}}


class KuavoTeachingWorkbench(TeachingPlugin):
    """Keep Kuavo's optional replay speed local to its own card schema."""

    def get_tools(self):
        tools = super().get_tools()
        schema = tools[0]['inputSchema']
        schema['properties']['speed_scale'] = speed_scale_field()
        for action in ('preview', 'run'):
            schema['x-action-params'][action]['params'].append('speed_scale')
        return tools

    def _validate(self, action, args):
        if action in ('preview', 'run'):
            validate_speed_scale(args.get('speed_scale', 1.))
        super()._validate(action, args)

    def _run(self, args):
        result = super()._run(args)
        if result.get('executed') is False:
            result['execution_arguments']['speed_scale'] = args.get('speed_scale', 1.)
        return result

    def _play(self, recording, args, purpose, draft_id=None):
        scope = (purpose, draft_id if purpose == "trial" else args["asset_id"])
        return super()._play(recording, dict(args, _recording_sha256=recording['sha256'],
                                             _preview_scope=scope), purpose, draft_id)

    def dispatch(self, action, args):
        # Canvas retains hidden values after switching action. A stale speed
        # must never prevent stop/info/save or alter a workbench trial.
        if action not in ('preview', 'run'):
            args = {key: value for key, value in args.items() if key != 'speed_scale'}
        return super().dispatch(action, args)


class KuavoTeachingPlugin:
    PREFIX = "kuavo5w_teaching"

    def __init__(self, plugin_cfg, namespace, ros2, *, bundle=None, factory=None, control=None):
        if bundle is None:
            raise ValueError("teaching_requires_the_robot_bundle")
        self.recorder = shared_recorder(bundle, (plugin_cfg or {}).get("recording_dir"))
        self.adapter = KuavoTeachingAdapter(bundle, self.recorder, control)
        self.workbench = KuavoTeachingWorkbench(self.adapter, self.recorder.directory.parent / "skills", self.PREFIX)

    def get_tool(self):
        return self.workbench.get_tools()[0]

    def start(self):
        self.workbench.start()

    def stop(self):
        self.workbench.stop()

    def dispatch(self, action, args):
        try:
            return self.workbench.dispatch(action, args or {})
        except (ValueError, RuntimeError, OSError, KeyError) as exc:
            return {"state": "error", "error": str(exc)}

    def playing(self):
        return bool(self.adapter.player.status()["playing"])

    def response_sent(self, action_id):
        self.adapter.player.response_sent(action_id)
