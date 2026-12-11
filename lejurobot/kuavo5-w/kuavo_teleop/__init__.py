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
        self.mode = plugin_cfg.get("mode", "preview")
        self.session = session or PreviewSession(
            require_chord=bool((plugin_cfg.get("live") or {}).get("require_chord", True)))
        self.ros2 = ros2
        self._bus_factory = bus_factory
        self._bundle = bundle
        self._executor_factory = executor_factory
        self._bus = None
        self._lock = threading.RLock()
        self._generation = 0
        self._executor = None
        self._player = None
        self._live_error = None
        if self.mode not in ("preview", "live"):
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
                self._executor = factory(bundle, plugin_cfg.get("live") or {})
                self.session.baseline_provider = self._executor.baseline
            except (ValueError, RuntimeError, ImportError) as exc:
                self._live_error = f"{type(exc).__name__}: {exc}"
                LOGGER.error("teleop live output disabled: %s", self._live_error)

    def get_tool(self):
        description = (
            "乐聚Kuavo 5-W双臂与头部遥操。连接PICO teleop_device；启动后松开双握把，长按X+A一秒"
            "建立模型基准，松键后双握预览，松握暂停，长按Y+B清除基准。"
            + ("当前 mode=live，实测标定后双握可输出双臂与头部。机器人须已处于 BaseArm 模式并使能；本卡不自动使能。" if self._executor is not None
               else "当前 mode=preview，只计算模型，不驱动机器人；模型姿态不是实测反馈。"))
        return {"name": self.PREFIX, "type": "actuator", "multiInstance": False,
                "description": description,
                "inputSchema": {"type": "object", "required": ["action"],
                                "properties": {"action": {"type": "string",
                                                          "enum": ["info", "start", "stop", "calibrate",
                                                                   "prepare", "record_start", "record_stop",
                                                                   "recordings", "play", "play_stop"]},
                                               "input_topic": {"type": "string"}},
                                "x-resource": ["arm_l", "arm_r", "head"],
                                "x-is-dangerous": self._executor is not None,
                                "x-hooks": {"on_interrupt_motion": {"action": "stop"},
                                            "on_interrupt_all": {"action": "stop"}},
                                "x-action-params": {
                                    "info": {"params": []},
                                    "start": {"params": ["input_topic"]},
                                    "stop": {"params": []},
                                    "record_start": {"params": [],
                                                     "description": "开始录制实际下发的双臂+头部指令"},
                                    "record_stop": {"params": [], "description": "结束录制并落盘"},
                                    "recordings": {"params": [], "description": "列出已录制文件"},
                                    "play": {"params": ["file", "speed"],
                                             "description": "回放录制；遥操必须先松开"},
                                    "play_stop": {"params": [], "description": "停止回放"},
                                    "prepare": {"params": [],
                                                "description": "mode=live 时显式恢复 BaseArm 控制；只发布实测姿态，不动手臂"},
                                    "calibrate": {"params": [],
                                                  "description": "松开双握把，读取当前机器人与PICO姿态作为基准，不点动电机"}}},
                "topic_in": [{"port_id": "command", "format": COMMAND_FORMAT}],
                "topic_out": [{"port_id": "state", "topic": STATE_TOPIC, "format": FEEDBACK_FORMAT}]}

    def start(self):
        """Bundle lazy-start is inert; Canvas must supply a connected input."""

    def stop(self):
        with self._lock:
            self._generation += 1
            self.session.stop()
            executor, bus = self._executor, self._bus
        if self._player is not None:
            self._player.stop()
        if executor is not None:
            executor.close()
            self.session.set_execution(executor.status())
        if bus is not None:
            bus.close()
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
        if executor is not None:
            executor.stop_publishing("start_cancelled")
        try:
            bus.close()
        finally:
            with self._lock:
                if self._bus is bus:
                    self._bus = None

    def _status(self):
        bus = self._bus
        result = {"transport": bus.status() if bus is not None else {"state": "stopped"}}
        if self._executor is not None:
            result["live"] = self._executor.status()
        if self._player is not None:
            result["playback"] = self._player.status()
        if self._live_error:
            result["live_error"] = self._live_error
        return result

    def dispatch(self, action, args):
        try:
            args = args or {}
            if action == "info":
                result = self.session.info()
                result["mode"] = "live" if self._executor is not None else "preview"
                result["actuation_enabled"] = bool(self._executor and self._executor.status()["streaming"])
                result.update(self._status())
                return result
            if action == "stop":
                self.stop()
                return self.dispatch("info", {})
            if action == "record_start":
                if self._executor is None:
                    raise ValueError(self._live_error or "recording_requires_mode_live")
                return self._executor.recorder.start({"mode": self.mode})
            if action == "record_stop":
                if self._executor is None:
                    raise ValueError(self._live_error or "recording_requires_mode_live")
                return self._executor.recorder.stop()
            if action == "recordings":
                from .teach import list_recordings
                return {"recordings": list_recordings()}
            if action == "play":
                if self._bundle is None:
                    raise ValueError("playback_requires_the_robot_bundle")
                if self.session.engaged:
                    raise ValueError("stop_teleop_grips_before_playback")
                if self._player is None:
                    from .teach import Player
                    self._player = Player(self._bundle)
                if self._executor is not None:
                    # Playback writes the same topics as live output, so it needs
                    # the same resume/mode preparation. require_motion alone only
                    # checks the driver's own flags and can be stale.
                    self._executor.prepare()
                name = args.get("file")
                if not name:
                    # The canvas does not render this action's parameters, so a
                    # bare play must still be usable: replay the newest file.
                    from .teach import list_recordings
                    complete = [r for r in list_recordings() if r.get("complete")]
                    if len(complete) != 1:
                        raise ValueError(
                            "file_required: pass file, or keep exactly one complete recording")
                    name = complete[0]["file"]
                if not str(name).endswith(".jsonl"):
                    name = str(name) + ".jsonl"
                return self._player.play(name, speed=args.get("speed", 1.))
            if action == "play_stop":
                return self._player.stop() if self._player is not None else {"state": "idle"}
            if action == "prepare":
                if self._executor is None:
                    raise ValueError(self._live_error or "prepare_requires_mode_live")
                return self._executor.prepare()
            if action == "calibrate":
                if 'joint' in args or 'delta_rad' in args:
                    raise ValueError('calibrate_is_read_only_baseline_capture_remove_joint_and_delta_rad')
                if self._live_error:
                    raise ValueError(self._live_error)
                self.session.calibrate()
                return self.dispatch('info', {})
            if action != "start":
                return None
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
