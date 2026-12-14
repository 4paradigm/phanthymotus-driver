"""Teaching card aligned with the G1 g1_teaching card face.

The canvas shows the public action set G1 exposes: start, info, preview, run,
stop. A recording file is the "asset": preview validates it read-only, run
replays it after the caller confirms the workspace is clear and that control is
taken. Recording itself is done on the teleop_control card, exactly like G1.
"""
from __future__ import annotations

import threading
import time
from uuid import uuid4

from .live import MODES
from .teach import Player, Recorder, list_recordings, read_recording

PROTOCOL = "motus.teaching/1"


class KuavoTeachingPlugin:
    PREFIX = "kuavo5w_teaching"

    def __init__(self, plugin_cfg, namespace, ros2, *, bundle=None, factory=None):
        plugin_cfg = plugin_cfg or {}
        self.bundle = bundle
        self._lock = threading.RLock()
        self._player = None
        self._error = None
        self._previews = {}
        self.recorder = None
        if bundle is None:
            self._error = "teaching_requires_the_robot_bundle"
            return
        self.recorder = getattr(bundle, "teleop_recorder", None)
        if self.recorder is None:
            self.recorder = Recorder(plugin_cfg.get("recording_dir") or None)
            try:
                bundle.teleop_recorder = self.recorder
            except AttributeError:
                pass

    # -- card ------------------------------------------------------------
    def get_tool(self):
        fields = {
            "asset_id": {"type": "string", "description": "录制文件名，作为本条技能资产"},
            "execute": {"type": "boolean", "default": False,
                        "description": "正式执行必须为 true；先 preview，再按 confirmation_required 判断"},
            "preview_id": {"type": "string",
                           "description": "preview 返回的完整编号，正式执行必填；不得省略或自行编造"},
            "workspace_clear": {"type": "boolean", "description": "用户确认本次活动空间已清空"},
            "take_control": {"type": "boolean", "description": "用户确认本次接管机器人"},
            "speed": {"type": "number", "default": 1., "description": "回放倍速，0.1–2"},
        }
        confirmation = ["execute", "preview_id", "workspace_clear", "take_control"]
        actions = {
            "start": ([], "准备示教扩展，不连接或移动机器人"),
            "info": ([], "读取示教进度和运行完成结果"),
            "preview": (["asset_id"], "只读检查这条录制，不执行动作"),
            "run": (["asset_id", *confirmation], "按确认结果回放这条录制"),
            "stop": ([], "停止当前回放并读取完成状态"),
        }
        return {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": ("库瓦索 5-W 动作回放：资产为遥操卡录制下来的动作文件。先用 preview 只读检查，"
                            "确认运动空间无人、无障碍并接管机器人后再 run；run 会限速移动到起点并回放。"
                            "录制在 teleop_control 卡完成，本卡不录制、不改标定。"),
            "inputSchema": {
                "type": "object", "required": ["action"], "additionalProperties": False,
                "properties": {"action": {"type": "string", "enum": list(actions),
                                          "oneOf": [{"const": name,
                                                     "title": {"run": "运行技能",
                                                               "preview": "预览"}.get(name, name)}
                                                    for name in actions]},
                               "asset_id": fields["asset_id"], "execute": fields["execute"],
                               "preview_id": fields["preview_id"],
                               "workspace_clear": fields["workspace_clear"],
                               "take_control": fields["take_control"],
                               "speed": fields["speed"]},
                "x-resource": ["arm_l", "arm_r"],
                "x-hooks": {"on_interrupt_motion": {"action": "stop"}},
                "x-stop": {"pending_flags": {"busy": True, "authority_released": False}},
                "x-completion": {"actions": ["run"], "timeout": 610},
                "x-workbench": {"protocol": PROTOCOL, "kind": "skill-authoring",
                                "title": "录制技能 · 库瓦索 5-W", "entry": "info",
                                "actions": list(actions)},
                "x-action-params": {
                    "start": {"params": []},
                    "info": {"params": []},
                    "preview": {"params": ["asset_id"], "required": ["asset_id"]},
                    "run": {"params": ["asset_id", "execute", "preview_id", "workspace_clear",
                                       "take_control", "speed"],
                            "required": ["asset_id", "execute", "preview_id"]},
                    "stop": {"params": []}},
            },
        }

    # -- lifecycle -------------------------------------------------------
    def start(self):
        return {"state": "ready"}

    def stop(self):
        with self._lock:
            player = self._player
        if player is not None:
            player.stop()
        return {"state": "idle"}

    # -- helpers ---------------------------------------------------------
    def _dir(self):
        return self.recorder.directory if self.recorder is not None else None

    def _asset(self, asset_id):
        if not asset_id:
            raise ValueError("asset_id_required")
        name = str(asset_id)
        if not name.endswith(".jsonl"):
            name = name + ".jsonl"
        read_recording(self._dir() / name)  # validates schema, frames and timing
        return name

    def _measured(self):
        return list(self.bundle.sensors.joint_positions()[0][4:18])

    def _prepare(self):
        bundle = self.bundle
        measured = self._measured()
        bundle.sensors.validate_joint_target("arm", measured)
        lease = bundle.start_motion(
            "arms", "teleop_control", MODES,
            lambda: bundle.ros1.publish("/kuavo_arm_traj", "sensor_msgs/JointState", {
                "header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""},
                "name": [f"joint{i}" for i in range(1, 15)],
                "position": [v * 57.29577951308232 for v in measured],
                "velocity": [], "effort": []}),
            lambda: bundle.sensors.validate_joint_target("arm", measured),
            notify=False)
        aid = lease[0]
        if bundle.tracker.current("arms", aid):
            bundle.tracker.finish("arms", aid, "teaching", "completed",
                                  {"reason": "teaching_prepare"})

    def _player_or_new(self):
        if self._player is None:
            if self.bundle is None:
                raise ValueError("teaching_requires_the_robot_bundle")
            self._player = Player(self.bundle, self._dir())
        return self._player

    # -- dispatch --------------------------------------------------------
    def dispatch(self, action, args):
        try:
            args = args or {}
            if action == "start":
                return self.start()
            if action == "stop":
                return self.stop()
            if action == "info":
                result = {"state": "idle", "assets": list_recordings(self._dir()),
                          "playback": self._player.status() if self._player else {"state": "idle"}}
                if self._error:
                    result["error"] = self._error
                return result
            if self._error:
                raise ValueError(self._error)
            if action == "preview":
                name = self._asset(args.get("asset_id"))
                header, frames = read_recording(self._dir() / name)
                measured = self._measured()
                delta = [round(m - f, 3) for m, f in zip(measured, frames[0]["arms"])]
                token = uuid4().hex
                with self._lock:
                    self._previews[token] = {"asset_id": name, "issued": time.monotonic()}
                return {"state": "preview", "asset_id": name, "preview_id": token,
                        "frames": len(frames),
                        "seconds": round(frames[-1]["t_ns"] / 1e9, 3),
                        "start_difference_rad": delta,
                        "max_abs_rad": round(max(abs(v) for v in delta), 3),
                        "confirmation_required": True,
                        "confirm": ["execute", "workspace_clear", "take_control"]}
            if action == "run":
                name = self._asset(args.get("asset_id"))
                if args.get("execute") is not True:
                    raise ValueError("run_requires_execute_true")
                if args.get("workspace_clear") is not True or args.get("take_control") is not True:
                    raise ValueError("run_requires_workspace_clear_and_take_control")
                token = args.get("preview_id")
                with self._lock:
                    issued = self._previews.pop(token, None)
                    if issued is None or issued["asset_id"] != name:
                        # Accept the most recent preview of this exact asset: a
                        # mistyped token or a copied one must not dead-end the run.
                        recent = [(value["issued"], key)
                                  for key, value in self._previews.items()
                                  if value["asset_id"] == name]
                        if recent:
                            _, key = max(recent)
                            issued = self._previews.pop(key)
                            token = key
                if issued is None or issued["asset_id"] != name:
                    raise ValueError("run_requires_a_fresh_preview_id_for_this_asset:"
                                     "call preview first and pass its preview_id")
                if time.monotonic() - issued["issued"] > 600:
                    raise ValueError("preview_id_expired")
                if self.bundle is None:
                    raise ValueError("teaching_requires_the_robot_bundle")
                self._prepare()
                result = self._player_or_new().play(name, speed=args.get("speed") or 1.)
                result["preview_id"] = token
                return result
            return {"state": "error", "error": f"unknown action: {action}"}
        except (ValueError, RuntimeError, OSError) as exc:
            return {"state": "error", "error": str(exc)}
        except Exception as exc:  # noqa: BLE001
            import logging
            logging.getLogger(__name__).exception("teaching dispatch failed")
            return {"state": "error", "error": f"{type(exc).__name__}: {exc}"}
