"""Independent Kuavo teleop card: PICO input, preview output, optional live output."""
from __future__ import annotations

import logging
import threading

from common.teleop_contract import COMMAND_FORMAT, FEEDBACK_FORMAT, STATE_TOPIC
from .session import PreviewSession, validate_topic

LOGGER = logging.getLogger(__name__)


class KuavoTeleopPlugin:
    PREFIX = "teleop_control"

    def __init__(self, plugin_cfg, namespace, ros2, *, session=None, bus_factory=None,
                 bundle=None, executor_factory=None):
        plugin_cfg = plugin_cfg or {}
        # Live motion requires an explicit mode in the persisted operator config.
        self.mode = plugin_cfg.get("mode", "preview")
        live_cfg = plugin_cfg.get("live", {})
        config_error = None
        if not isinstance(live_cfg, dict):
            live_cfg = {}
            config_error = "teleop_live_config_must_be_object"
        require_chord = live_cfg.get("require_chord", True)
        if type(require_chord) is not bool:
            require_chord = True
            config_error = "teleop_require_chord_must_be_boolean"
        self.session = session or PreviewSession(
            require_chord=require_chord)
        self.ros2 = ros2
        self._bus_factory = bus_factory
        self._bundle = bundle
        self._executor_factory = executor_factory
        self._bus = None
        self._retired_bus = None
        self._stop_failed = False
        self._lock = threading.RLock()
        self._generation = 0
        self._executor = None
        self._player = None
        self._live_error = config_error
        if config_error:
            LOGGER.error("teleop live output disabled: %s", config_error)
        elif self.mode not in ("preview", "live"):
            self._live_error = "teleop_mode_must_be_preview_or_live"
        elif self.mode == "live":
            # Never raise here: one bad config must not stop the whole driver
            # bundle. The card reports the reason on start instead.
            try:
                factory = executor_factory
                if factory is None:
                    from .live import LiveExecutor
                    factory = LiveExecutor
                if bundle is None:
                    raise ValueError("live_output_requires_the_robot_bundle")
                self._executor = factory(bundle, live_cfg)
                self.session.baseline_provider = self._executor.baseline
            except (ValueError, RuntimeError, ImportError) as exc:
                self._live_error = f"{type(exc).__name__}: {exc}"
                LOGGER.error("teleop live output disabled: %s", self._live_error)
        if bundle is not None and getattr(bundle, "teleop_recorder", None) is None:
            from .teach import Recorder
            try:
                bundle.teleop_recorder = Recorder(
                    live_cfg.get("recording_dir") or None)
            except (OSError, ValueError) as exc:
                LOGGER.error("teleop recorder unavailable: %s", exc)

    def get_tool(self):
        """Card face mirrors the G1 teleop_control card: same actions and params."""
        from .teach import COMPLETION_TIMEOUT, speed_scale_field
        description = (
            "库瓦索 5-W 双臂遥操：在画布添加 teleop_device 并连接本卡；在设备卡齿轮页获取 App 下载和配对入口。"
            "默认仅预览；显式启用 live 后，松开握把并长按 X+A 一秒建立实测基准，松开按钮后双握接通，松任一握把暂停。"
            "支持轨迹录制与回放：play 传文件名，可选 speed_scale 设置 0.5～2 倍速（默认 1）。"
            "回放会接管双臂并限速移动到起点；本次路径、环境和双臂接管经用户确认后，须显式传 confirm=true 才执行。"
            "遥操故障后锁定下发，故障恢复后须先松开双手握把，再重新双握继续。"
            "松握只停止遥操下发指令，不代表机器人已物理停止。")
        return {"name": self.PREFIX, "type": "actuator", "multiInstance": False,
                "description": description,
                "configSchema": {"type": "object", "additionalProperties": False,
                                 "properties": {"usage_guide": {
                                     "type": "string", "title": "使用说明（固定，无需配置）",
                                     "enum": ["无需配置"], "default": "无需配置",
                                     "scope": "instance"}}},
                "inputSchema": {"type": "object", "required": ["action"],
                                "properties": {"action": {"type": "string",
                                                          "enum": ["info", "config", "start", "stop",
                                                                   "record_start", "record_stop", "recordings",
                                                                   "inspect", "start_difference", "play",
                                                                   "action_status"]},
                                               "input_topic": {"type": "string"},
                                               "filename": {"type": "string"},
                                               "speed_scale": speed_scale_field(),
                                               "confirm": {"type": "boolean", "default": False,
                                                           "title": "确认本次双臂接管与回放",
                                                           "description": "用户已确认移向起点及完整回放路径畅通，并同意本次接管双臂后才可设为 true"},
                                               "action_id": {"type": "string"}},
                                "x-completion": {"actions": ["play"], "timeout": COMPLETION_TIMEOUT},
                                "x-resource": ["arm_l", "arm_r"],
                                "x-is-dangerous": True,
                                "x-hooks": {"on_interrupt_motion": {"action": "stop"},
                                            "on_interrupt_all": {"action": "stop"}},
                                "x-action-params": {
                                    "info": {"params": []}, "config": {"params": []},
                                    "start": {"params": ["input_topic"]}, "stop": {"params": []},
                                    "record_start": {"params": []}, "record_stop": {"params": []},
                                    "recordings": {"params": []},
                                    "inspect": {"params": ["filename"]},
                                    "start_difference": {"params": ["filename"]},
                                    "play": {"params": ["filename", "speed_scale", "confirm"],
                                             "required": ["confirm"]},
                                    "action_status": {"params": ["action_id"]}}},
                "topic_in": [{"port_id": "command", "format": COMMAND_FORMAT}],
                "topic_out": [{"port_id": "state", "topic": STATE_TOPIC, "format": FEEDBACK_FORMAT}]}

    def start(self):
        """Bundle lazy-start is inert; Canvas must supply a connected input."""

    def stop(self):
        with self._lock:
            self._generation += 1
            self.session.stop()
            self._stop_failed = True
            executor, bus = self._executor, self._bus or self._retired_bus
        errors = []
        def cleanup(operation):
            try:
                operation()
            except Exception as exc:
                errors.append(exc)
        if self._player is not None:
            cleanup(self._player.stop)
        if executor is not None:
            cleanup(lambda: executor.recorder.stop() if executor.recorder.status()["recording"] else None)
            cleanup(executor.close)
            cleanup(lambda: self.session.set_execution(executor.status()))
        if bus is not None:
            cleanup(lambda: self._close_bus(bus))
        self._stop_failed = bool(errors)
        if errors:
            raise errors[0]

    def _close_bus(self, bus):
        try:
            bus.close()
        except Exception:
            with self._lock:
                self._retired_bus = bus
                self._stop_failed = True
            raise
        else:
            with self._lock:
                if self._retired_bus is bus:
                    self._retired_bus = None
        finally:
            with self._lock:
                if self._bus is bus:
                    self._bus = None

    def _cancel_start(self, bus):
        with self._lock:
            if self._bus is bus:
                self._generation += 1
                self.session.stop()
                executor = self._executor
            else:
                executor = None
        try:
            if executor is not None:
                executor.stop_publishing("start_cancelled")
        except Exception:
            self._stop_failed = True
            raise
        finally:
            self._close_bus(bus)


    # -- teaching helpers (same files as the teaching card) --------------
    @property
    def motion_ready(self):
        """Live output is explicitly configured and its executor is loaded.

        The teaching card asks this instead of reading the executor; nothing
        outside this module may reach into how the output is wired.
        """
        return self.mode == "live" and self._executor is not None

    def _recorder(self):
        shared = getattr(self._bundle, "teleop_recorder", None) if self._bundle is not None else None
        if shared is not None:
            return shared
        if self._executor is not None:
            return self._executor.recorder
        raise ValueError(self._live_error or "recording_requires_the_robot_bundle")

    def _recording_dir(self):
        return self._recorder().directory

    def _require_replay_idle(self):
        from .teach import playback_active
        if playback_active(self._bundle) or (self._player and self._player.status().get('playing')):
            raise ValueError('robot_busy_wait_for_completion')

    def _inspect(self, name):
        from .teach import read_recording, recording_path
        if not name:
            raise ValueError("inspect_requires_filename")
        path = recording_path(self._recording_dir(), name, allow_stem=True)
        name = path.name
        header, frames = read_recording(path)
        arms = [f["arms"] for f in frames]
        return {"file": name, "frames": len(frames),
                "seconds": round(frames[-1]["t_ns"] / 1e9, 3),
                "created_unix": header.get("created_unix"),
                "range_rad": [round(max(a[i] for a in arms) - min(a[i] for a in arms), 3)
                              for i in range(14)]}

    def _difference(self, name):
        from .teach import checked_playback_frames, read_recording, recording_path
        if not name:
            raise ValueError("start_difference_requires_filename")
        path = recording_path(self._recording_dir(), name, allow_stem=True)
        name = path.name
        _, frames = read_recording(path)
        _, rounding_adjustments = checked_playback_frames(self._bundle.sensors, frames)
        measured = list(self._bundle.sensors.joint_positions()[0][4:18])
        first = frames[0]["arms"]
        delta = [round(m - f, 3) for m, f in zip(measured, first)]
        return {"file": name, "start_difference_rad": delta,
                "rounding_adjustments": rounding_adjustments,
                "max_abs_rad": round(max(abs(v) for v in delta), 3)}

    def _play(self, name, speed=None):
        from .teach import Player, latest_recording, recording_path, validate_speed_scale
        speed = validate_speed_scale(1. if speed is None else speed)
        self._require_replay_idle()
        if self._bundle is None or self.mode != "live" or self._executor is None:
            raise ValueError(self._live_error or "playback_requires_explicit_live_teleop")
        if self.session.engaged:
            raise ValueError("stop_teleop_grips_before_playback")
        if self._executor is not None and self._executor.recorder.status()["recording"]:
            raise ValueError("stop_recording_before_playback")
        if not name:
            name = latest_recording(self._recording_dir())
            if not name:
                raise ValueError("no_recordings: record_start then record_stop first")
        name = recording_path(self._recording_dir(), name, allow_stem=True).name
        if self._player is None:
            self._player = Player(self._bundle, self._recording_dir(), await_response=True)
        return self._player.play(name, speed=speed, prepare=self._executor.prepare)

    def response_sent(self, action_id):
        if self._player is not None:
            self._player.response_sent(action_id)

    def _status(self):
        bus = self._bus or self._retired_bus
        result = {"transport": bus.status() if bus is not None else {"state": "stopped"},
                  "cleanup_pending": self._stop_failed}
        if self._executor is not None:
            result["live"] = self._executor.status()
            result["recording"] = self._executor.recorder.status()
        if self._live_error:
            result["live_error"] = self._live_error
        return result

    def dispatch(self, action, args):
        try:
            args = args or {}
            if action in ("info", "config"):
                result = self.session.info()
                result["mode"] = "live" if self._executor is not None else "preview"
                result["actuation_enabled"] = bool(self._executor and
                                                   self._executor.status()["streaming"])
                result.update(self._status())
                if action == "config":
                    result["usage_guide"] = "无需配置"
                return result
            if action == "stop":
                self.stop()
                return self.dispatch("info", {})
            if action == "record_start":
                self._require_replay_idle()
                if self._executor is None:
                    raise ValueError(self._live_error or 'recording_requires_live_teleop')
                if not self.session.running:
                    raise ValueError('start_teleop_control_before_recording')
                meta = {"source": "teleop_control"}
                if self._bundle is not None:
                    meta['binding'] = {'model_sha256': self._bundle.sensors.teleop_snapshot()['model_sha256']}
                result = self._recorder().start(meta)
                result.update(streaming=self._executor.status()['streaming'],
                              published=self._executor.status()['published'],
                              note='record_start 只开始录制。建立实测基准后双握 PICO 手柄开始双臂遥操。')
                return result
            if action == "record_stop":
                return self._recorder().stop()
            if action == "recordings":
                from .teach import list_recordings
                return {"recordings": list_recordings(self._recording_dir())}
            if action == "inspect":
                return self._inspect(args.get("filename") or args.get("file"))
            if action == "start_difference":
                return self._difference(args.get("filename") or args.get("file"))
            if action == "play":
                if args.get("confirm") is not True:
                    raise ValueError("play_requires_explicit_confirmation")
                from .teach import validate_speed_scale
                speed = validate_speed_scale(args.get("speed_scale", args.get("speed", 1.)))
                return self._play(args.get("filename") or args.get("file"),
                                  speed)
            if action == "action_status":
                player = self._player
                status = player.status() if player is not None else {"state": "idle"}
                requested = args.get("action_id")
                if requested and str(requested) != status.get("action_id"):
                    raise ValueError('action_id_not_current')
                return status
            if action != "start":
                raise ValueError("unsupported_teleop_action")
            if self._stop_failed:
                # Retry pending cleanup before permitting another ROS owner.
                self.stop()
            self._require_replay_idle()
            if self._live_error and self._executor is None:
                raise ValueError(self._live_error)
            topic = validate_topic(args.get("input_topic"))
            instance_id = args.get("instance_id", "teleop_control")
            with self._lock:
                if self._bus is not None:
                    if self.session.running and (topic, instance_id) == (self.session.input_topic, self.session.instance_id):
                        return self.dispatch("info", {})
                    raise ValueError("stop_before_rebinding_teleop")
                if self.ros2 is None and self._bus_factory is None:
                    raise ValueError("ros2_required_for_device_input_use_offline_demo")
                if self._bus_factory is None:
                    from .transport import PreviewBus
                    factory = PreviewBus
                else:
                    factory = self._bus_factory
                run_id = self.session.start(topic, instance_id)
                self._generation += 1
                generation = self._generation
                try:
                    bus = factory(self.ros2, self.session, run_id)
                except Exception:
                    self.session.stop()
                    raise
                _attach_executor(bus, self._executor)
                self._bus = bus
            # Do not hold the lifecycle lock while waiting for ROS startup: stop
            # can cancel this generation and the session fences late callbacks.
            try:
                if self._executor is not None:
                    # Prepare before accepting input; never reset a mapping after
                    # the headset has already gripped and begun streaming.
                    self._executor.prepare()
                bus.start()
            except Exception:
                self._cancel_start(bus)
                raise
            with self._lock:
                if generation != self._generation:
                    raise ValueError("teleop_start_cancelled")
            return self.dispatch("info", {})
        except (ValueError, RuntimeError) as exc:
            return {"state": "error", "error": str(exc), "mode": self.mode,
                    "actuation_enabled": False}
        except Exception as exc:
            # A transport or ROS entity failure must surface as a card error with a
            # reason, not as an opaque 500 from the MCP server.
            LOGGER.exception("teleop_control dispatch failed")
            return {"state": "error", "error": f"{type(exc).__name__}: {exc}",
                    "mode": self.mode, "actuation_enabled": False}


def _attach_executor(bus, executor):
    """Preview buses stream feedback only; the live path needs the same loop."""
    if executor is None:
        return
    if hasattr(bus, "executor"):
        bus.executor = executor
