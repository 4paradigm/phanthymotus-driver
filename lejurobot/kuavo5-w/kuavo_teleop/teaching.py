"""Teaching card: record the live teleop commands and replay them.

Recording and playback are a different capability from streaming control, so
they live on their own card. Both cards share one Recorder instance on the
bundle, and playback takes the same channel leases as live output, so only one
command source is active at a time.
"""
from __future__ import annotations

import threading

from .teach import Player, Recorder, latest_recording, list_recordings
from .live import MODES

LOGGER_NAME = __name__


class KuavoTeachingPlugin:
    PREFIX = "teaching"

    def __init__(self, plugin_cfg, namespace, ros2, *, bundle=None, factory=None):
        plugin_cfg = plugin_cfg or {}
        self.bundle = bundle
        self._lock = threading.RLock()
        self._player = None
        self._error = None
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
        return {"name": self.PREFIX, "type": "actuator", "multiInstance": False,
                "description": ("录制与回放遥操作动作。拖动本卡即可：record_start 开始录制当前遥操作下发的"
                                "双臂与头部指令，record_stop 结束并落盘；play 直接回放最新一条录制"
                                "（speed 默认 1.0），play_stop 停止。回放前要求机器人已 prepare，"
                                "且遥操未接通；停止只保证停止发指令，不代表机器人已物理停止。"),
                "inputSchema": {"type": "object", "required": ["action"],
                                "properties": {"action": {"type": "string",
                                                          "enum": ["info", "record_start", "record_stop",
                                                                   "recordings", "play", "play_stop"]},
                                               "file": {"type": "string"},
                                               "speed": {"type": "number"}},
                                "x-resource": ["arm_l", "arm_r", "head"],
                                "x-is-dangerous": True,
                                "x-hooks": {"on_interrupt_motion": {"action": "play_stop"},
                                            "on_interrupt_all": {"action": "play_stop"}},
                                "x-action-params": {
                                    "info": {"params": []},
                                    "record_start": {"params": []},
                                    "record_stop": {"params": []},
                                    "recordings": {"params": []},
                                    "play": {"params": [], "description": "回放最新一条录制"},
                                    "play_stop": {"params": []}}}}

    def start(self):
        """Inert: recording is an explicit operator action."""

    def stop(self):
        with self._lock:
            player = self._player
        if self.recorder is not None and self.recorder.status()["recording"]:
            # A project stop must not leave a half-written file behind.
            self.recorder.stop()
        if player is not None:
            player.stop()

    def _dir(self):
        return self.recorder.directory if self.recorder is not None else None

    def _player_or_new(self):
        if self._player is None:
            if self.bundle is None:
                raise ValueError("teaching_requires_the_robot_bundle")
            self._player = Player(self.bundle, self._dir())
        return self._player

    def _prepare(self):
        """Resume BaseArm control with a measured-pose hold, like the live card."""
        bundle = self.bundle
        measured = bundle.sensors.joint_positions()[0][4:18]
        bundle.sensors.validate_joint_target("arm", measured)
        lease = bundle.start_motion(
            "arms", "teleop_control", MODES,
            lambda: bundle.ros1.publish("/kuavo_arm_traj", "sensor_msgs/JointState", {
                "header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""},
                "name": [f"joint{i}" for i in range(1, 15)],
                "position": [__import__("math").degrees(v) for v in measured],
                "velocity": [], "effort": []}),
            lambda: bundle.sensors.validate_joint_target("arm", measured),
            notify=False)
        aid = lease[0]
        if bundle.tracker.current("arms", aid):
            bundle.tracker.finish("arms", aid, "teleop_control", "completed",
                                  {"reason": "teaching_prepare"})

    def dispatch(self, action, args):
        try:
            args = args or {}
            if action == "start":
                self.start()
                return {"state": "ready"}
            if action == "stop":
                self.stop()
                return {"state": "idle"}
            if action == "info":
                result = {"recording": self.recorder.status() if self.recorder else None,
                          "playback": self._player.status() if self._player else {"state": "idle"},
                          "recordings": list_recordings(self._dir())}
                if self._error:
                    result["error"] = self._error
                return result
            if self._error:
                raise ValueError(self._error)
            if action == "record_start":
                return self.recorder.start({"source": "teleop_control"})
            if action == "record_stop":
                return self.recorder.stop()
            if action == "recordings":
                return {"recordings": list_recordings(self._dir())}
            if action == "play_stop":
                player = self._player
                return player.stop() if player is not None else {"state": "idle"}
            if action != "play":
                return None
            name = args.get("file")
            if not name:
                name = latest_recording(self._dir())
                if not name:
                    raise ValueError("no_recordings: record_start then record_stop first")
            if not str(name).endswith(".jsonl"):
                name = str(name) + ".jsonl"
            if self.recorder is not None and self.recorder.status()["recording"]:
                raise ValueError("stop_recording_before_playback")
            self._prepare()
            return self._player_or_new().play(name, speed=args.get("speed") or 1.)
        except (ValueError, RuntimeError) as exc:
            return {"state": "error", "error": str(exc)}
        except Exception as exc:  # noqa: BLE001
            import logging
            logging.getLogger(LOGGER_NAME).exception("teaching dispatch failed")
            return {"state": "error", "error": f"{type(exc).__name__}: {exc}"}
