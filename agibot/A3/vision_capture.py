"""Save A3 camera snapshots (chest D457 RGB) to persistent storage.

帧源是 A3Nodes 的 `LatestFrameCache`（latest_frames.py）：relay 转发与容器内重编码
两条路径都在发布前写入，本卡只登记自己消费的流并按年龄取帧，因此不新增任何 DDS
订阅，也不独占相机——预览流与快照共享同一路流。

本文件只放 A3 自己的部分：从帧缓存取帧（`_ChestFrames`，即 snapshot_archive 的
FrameSource adapter）、卡片契约、录像编码（av_recording.py）。存档规则（命名、
原子写、list/delete、结果信封）和录像生命周期（单路、取消优先、一次 ACP 终态）
在 `common/snapshot_archive.py`。
"""

from pathlib import Path

from common import snapshot_archive as sa

FRAME_KEY = "camera_chest_front_d457_rgb"
STREAM_NAME = "chest_front_d457_rgb"
# 预览流正常刷新间隔是几十毫秒到几百毫秒（真机实测 frame_age 0.01–0.25 s）；
# 超过这个秒数说明流已经停了或卡住。存档不能拿旧画面当“现在”交差——调用方会
# 拿它当刚拍的证据，所以宁可直接报 CAMERA_UNAVAILABLE 让调用方重试。
DEFAULT_MAX_FRAME_AGE_S = 2.0
# 录像固定 10 秒：用户无需思考时长，卡也不暴露动态时长参数。
DEFAULT_RECORD_DURATION_S = 10
# 音频必选：A3 媒体节点已经把 mic 音频按 32ms 块 pacing 到 /agibot_a3/mic/audio
# （audio/pcm-16k），音频时钟与视频时钟在 header.stamp 上对齐。无音频录像没有
# 验收意义（雨强判据是“音画同步”），所以默认且只接受 include_audio=true。
DEFAULT_INCLUDE_AUDIO = True

# The actuator contract in one place: get_tool() and dispatch() both read this.
# Adding an action is one row, not an enum entry plus an if-branch.
ACTIONS = {
    "capture_photo": {"params": ("image_name", "photo_name"),
                      "description": "保存胸前相机当前画面为 JPEG。",
                      "handler": "_capture_photo"},
    "list": {"params": (), "description": "列出已保存的照片和录像。",
             "handler": "_list"},
    "delete": {"params": ("name",), "description": "按完整文件名删除照片或录像。",
               "handler": "_delete"},
    "info": {"params": (), "description": "查看存档目录、最近一次拍照与录像结果。",
             "handler": "_info"},
    "record_video": {"params": ("include_audio",),
                     "description": "用胸前相机录 10 秒视频（固定时长，音频必选）。",
                     "handler": "_start_video_recording"},
}

PROPERTIES = {
    "action": {"type": "string", "enum": list(ACTIONS)},
    "image_name": {"type": "string", "description": "照片文件名，不含 .jpg；留空则自动命名。"},
    "photo_name": {"type": "string", "deprecated": True,
                   "description": "image_name 的过渡别名（as2w 口径）；新调用请用 image_name。"},
    "name": {"type": "string", "description": "删除时填写完整的 .jpg 文件名。"},
    "include_audio": {"type": "boolean", "default": True,
                      "description": "录像必带麦克风音轨；只接受 true（可省略）。"},
}


class _ChestFrames:
    """FrameSource adapter over the chest D457 entry of LatestFrameCache."""

    def __init__(self, cache, max_age_s):
        self._cache = cache
        self._max_age_s = max_age_s

    def take_frame(self):
        frame = self._cache.get(FRAME_KEY, self._max_age_s)
        if frame is None:
            raise sa.FrameUnavailable(self._unavailable_message())
        return sa.Frame(frame.data, frame.age_s)

    def frame_info(self):
        age = self._cache.age(FRAME_KEY)
        return {"frame_available": age is not None,
                "frame_fresh": self._cache.get(FRAME_KEY, self._max_age_s) is not None,
                "frame_age_s": None if age is None else round(max(age, 0.0), 2)}

    def _unavailable_message(self):
        age = self._cache.age(FRAME_KEY)
        if age is None:
            return "预览流暂无可用帧；确认相机流在跑后重试"
        if age > self._max_age_s:
            return (f"缓存帧已过期（{age:.1f} s，上限 "
                    f"{self._max_age_s:g} s）；确认预览流在跑后重试")
        # 时钟回退时时间戳在未来：无法判定新鲜度，等下一帧。
        return "缓存帧时间戳异常（时钟回退）；等待下一帧后重试"


class VisionCapturePlugin:
    PREFIX = "vision_capture"

    # av_recording.record_av 通过插件回调这两个名字，实现在 snapshot_archive。
    _remove_partial = staticmethod(sa.remove_partial)
    _terminate_encoder = staticmethod(sa.terminate_process)

    def __init__(self, nodes, plugin_config, executor=None):
        # 接线错误要炸在构建时：没有帧缓存就不可能拍照。
        self._frames = nodes.latest_frames
        self._frames.register(FRAME_KEY, jpeg=True)
        # 录像音频走 device 的进程内 tap：A3 的 mic 音频经过独立 bridge 进程，
        # 录像节点在真机上发现不到那个发布端（相机同桥接可见）。tap 的是同一批
        # 已解码、已 pacing 的 32 ms 帧。
        self._audio_tap_register = getattr(nodes, "register_audio_tap", None)
        self._audio_tap_unregister = getattr(nodes, "unregister_audio_tap", None)
        self._output_dir = Path(plugin_config.get(
            "output_dir", "/opt/phanthy-motus/data/vision_capture"))
        self._max_frame_age_s = float(plugin_config.get(
            "max_frame_age_s", DEFAULT_MAX_FRAME_AGE_S))
        self._source = _ChestFrames(self._frames, self._max_frame_age_s)
        self._last_capture = None
        # 同一时间只允许一个录像，避免两个 ffmpeg 进程同时消费同一路相机流。
        # 录像的 ACP 终态必须等 MCP 把带 action_id 的响应发出去之后再发，
        # 否则快失败会和 dispatch 响应赛跑，Agent Core 还没登记 pending action。
        self._completion_gate = sa.CompletionGate()
        self._recorder = sa.RecordingSlot(
            self.PREFIX, failure_code="AV_RECORD_FAILED", gate=self._completion_gate)
        # executor_core（core domain 42）：录像订阅的 input_node 挂在这上面。
        self._executor = executor
        namespace = getattr(nodes, "namespace", "agibot_a3")
        self._camera_topic = _core_topic(namespace, FRAME_KEY)
        self._audio_topic = _core_topic(namespace, "mic/audio")

    # -- tool card --

    def get_tool(self):
        return {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": "把 A3 胸前相机当前画面（预览分辨率）拍成照片保存到机器人上，可列出、删除存档。",
            "inputSchema": {
                "type": "object",
                "properties": dict(PROPERTIES),
                "required": ["action"], "additionalProperties": False,
                # capture_photo 同步返回文件路径，不申报 x-completion；
                # record_video 走异步 ACP 通知（与 G1 同款），见 x-completion。
                "x-completion": {"actions": ["record_video"], "timeout": DEFAULT_RECORD_DURATION_S + 45},
                "x-action-params": {
                    name: {"params": list(spec["params"]),
                           "description": spec["description"]}
                    for name, spec in ACTIONS.items()
                },
            },
        }

    def start(self):
        return sa.ok("ready")

    def stop(self):
        return self._recorder.stop()

    def shutdown(self):
        pass

    def response_sent(self, action_id):
        """MCP 已发出带该 action_id 的响应；放行录像的 ACP 终态。"""
        self._completion_gate.release(action_id)

    def dispatch(self, action, args):
        args = dict(args or {})
        args.pop("_tool_name", None)  # DriverBundle injects it
        # start/stop are bundle lifecycle, not declared actions; every card
        # answers them through dispatch so the bundle can drive a uniform set.
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        spec = ACTIONS.get(action)
        if spec is None:
            return None
        return getattr(self, spec["handler"])(args)

    # -- photos --

    def _capture_photo(self, args):
        result = sa.save_photo(self._source, self._output_dir, args.get("image_name"),
                               photo_name=args.get("photo_name"), auto_prefix=STREAM_NAME)
        self._last_capture = {"status": result["state"], "result": result}
        return result

    def _list(self, _args):
        return sa.list_all(self._output_dir)

    def _delete(self, args):
        return sa.delete_by_ext(self._output_dir, args.get("name"))

    def _info(self, _args=None):
        frame = self._source.frame_info()
        info = sa.ok(
            "ready", output_dir=str(self._output_dir),
            photos_dir=str(self._output_dir / "photos"),
            videos_dir=str(self._output_dir / "videos"),
            stream=STREAM_NAME,
            frame_available=frame["frame_available"],
            frame_fresh=frame["frame_fresh"],
            max_frame_age_s=self._max_frame_age_s,
            last_capture=self._last_capture,
            last_recording=self._recorder.last)
        if frame["frame_age_s"] is not None:
            info["frame_age_s"] = frame["frame_age_s"]
        return info

    # -- recording: lifecycle in RecordingSlot, encoding in av_recording --

    def _start_video_recording(self, args):
        """Queue a 10 s audio-enabled recording; completion is reported via ACP."""
        include_audio = args.get("include_audio", DEFAULT_INCLUDE_AUDIO)
        if type(include_audio) is not bool:
            return sa.error("INVALID_AUDIO_OPTION", "include_audio must be a boolean")
        if not include_audio:
            return sa.error("AUDIO_REQUIRED", "A3 vision_capture requires audio for video recording")
        admitted = self._recorder.start(
            self._record_av, duration_s=DEFAULT_RECORD_DURATION_S, include_audio=True)
        if not admitted["ok"]:
            return admitted
        return {**admitted, "media_type": "video",
                "requested_duration_s": DEFAULT_RECORD_DURATION_S, "include_audio": True,
                "message": "Video recording started; completion will be reported asynchronously."}

    def _record_av(self, session):
        module = import_av_recording()
        if module is None:
            raise RuntimeError("av_recording module unavailable")
        host = module.RecordingHost(
            output_dir=self._output_dir, camera_topic=self._camera_topic,
            audio_topic=self._audio_topic, executor=self._executor,
            remove_partial=self._remove_partial,
            terminate_encoder=self._terminate_encoder,
            audio_tap_register=self._audio_tap_register,
            audio_tap_unregister=self._audio_tap_unregister)
        result = module.record_av(host, session)
        # 录像完成事件也带和拍照一致的 file 元数据：调用方不必再 list 一次
        # 才能拿到文件名和通道路径。
        if result.get("ok") and result.get("file_path"):
            path = Path(result["file_path"])
            result["filename"] = path.name
            result["channel_reply_path"] = sa.build_channel_path(path, self._output_dir)
        return result


def _core_topic(namespace, suffix):
    """Build a core-domain topic without duplicating the configured namespace."""
    return f"/{namespace.strip('/')}/{suffix.lstrip('/')}"


def import_av_recording():
    """Lazy import keeps the card importable without ffmpeg installed."""
    import importlib
    try:
        return importlib.import_module("agibot.A3.av_recording")
    except ImportError:
        return None


def make_vision_capture(nodes, plugin_config, executor=None):
    return VisionCapturePlugin(nodes, plugin_config, executor=executor)
