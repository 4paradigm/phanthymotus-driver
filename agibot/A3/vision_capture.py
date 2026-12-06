"""Save A3 camera snapshots (chest D457 RGB) to persistent storage.

帧源是 A3Nodes 的 `LatestFrameCache`（latest_frames.py）：relay 转发与容器内重编码
两条路径都在发布前写入，本卡只登记自己消费的流并按年龄取帧，因此不新增任何 DDS
订阅，也不独占相机——预览流与快照共享同一路流。

本文件只放 A3 自己的部分：从帧缓存取帧（`_ChestFrames`，即 snapshot_archive 的
FrameSource adapter）、卡片契约、录像编码（av_recording.py）。存档规则（命名、
原子写、list/delete、结果信封）和录像生命周期（单路、取消优先、一次 ACP 终态）
在 `common/snapshot_archive.py`。
"""

import json
import math
import os
import sys
import threading
import time
from array import array
from pathlib import Path
from uuid import uuid4

from common import snapshot_archive as sa

try:  # package import in the image; flat import in the offline tests
    from .latest_frames import jpeg_dimensions
except ImportError:  # pragma: no cover - flat import for offline tests
    from latest_frames import jpeg_dimensions

FRAME_KEY = "camera_chest_front_d457_rgb"
STREAM_NAME = "chest_front_d457_rgb"
# 预览流正常刷新间隔是几十毫秒到几百毫秒（真机实测 frame_age 0.01–0.25 s）；
# 超过这个秒数说明流已经停了或卡住。存档不能拿旧画面当“现在”交差——调用方会
# 拿它当刚拍的证据，所以宁可直接报 CAMERA_UNAVAILABLE 让调用方重试。
DEFAULT_MAX_FRAME_AGE_S = 2.0
# 录像固定 10 秒：用户无需思考时长，卡也不暴露动态时长参数。
DEFAULT_RECORD_DURATION_S = 10
# 音频默认请求，但不再是硬契约：探测不到可用麦克风时改录无声视频并在回执里
# 说明（雨强 2026-12-03 的口径：两只麦都不可用就默认不录音）。
DEFAULT_INCLUDE_AUDIO = True
# 录像专用画质档位：只在录制/拍照期间生效，结束后撤销。relay 侧按此写
# `hq_request.json`；请求文件带过期时间，卡进程崩了也不会把 relay 永久留在 720p。
DEFAULT_HQ_PROFILE = {"max_dimension": 1280, "quality": 70, "fps": 15}
DEFAULT_HQ_REQUEST_PATH = "/opt/phanthy-motus/data/a3-relay/hq_request.json"
DEFAULT_HQ_MIN_WIDTH = 1000
DEFAULT_HQ_WAIT_S = 2.0
DEFAULT_HQ_LEASE_S = 60.0
# 麦克风探测窗口：HAL capture 每 10 ms 一块，0.4 s 足够判断通路是否全零。
DEFAULT_MIC_WINDOW_S = 0.4
DEFAULT_MIC_SETTLE_S = 0.3
MIC_SOURCE_NAMES = {0: "internal", 1: "external"}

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
                     "description": "用胸前相机录 10 秒视频（固定时长；优先带音轨，无可用麦时录无声视频并说明）。",
                     "handler": "_start_video_recording"},
}

PROPERTIES = {
    "action": {"type": "string", "enum": list(ACTIONS)},
    "image_name": {"type": "string", "description": "照片文件名，不含 .jpg；留空则自动命名。"},
    "photo_name": {"type": "string", "deprecated": True,
                   "description": "image_name 的过渡别名（as2w 口径）；新调用请用 image_name。"},
    "name": {"type": "string", "description": "删除时填写完整的 .jpg 文件名。"},
    "include_audio": {"type": "boolean", "default": True,
                      "description": "true 请求麦克风音轨（自动探测内置/外置麦；都不可用则录无声视频并在回执说明）；false 只录视频。"},
}


class RelayLease:
    """Reference-counted request for the relay's recording-quality profile.

    The relay runs on the robot host and polls a small JSON file; this card
    writes it. Recording and photo capture share one counter, so a photo taken
    during a recording cannot revert the profile the recorder still needs. The
    request carries an expiry: if the card dies mid-take, the relay drops back
    to the preview profile instead of encoding 720p forever.
    """

    def __init__(self, path, stream_key, profile, lease_s=DEFAULT_HQ_LEASE_S,
                 clock=time.time):
        self.path = Path(path)
        self.stream_key = stream_key
        self.profile = dict(profile)
        self.lease_s = float(lease_s)
        self._clock = clock
        self._lock = threading.Lock()
        self._count = 0

    def acquire(self):
        with self._lock:
            self._count += 1
            try:
                self._write()
            except OSError:
                self._count -= 1
                raise
        return True

    def release(self):
        with self._lock:
            if self._count <= 0:
                return
            self._count -= 1
            if self._count == 0:
                try:
                    self.path.unlink(missing_ok=True)
                except OSError:
                    pass
            else:
                self._write()

    def _write(self):
        payload = {"expires_at": self._clock() + self.lease_s,
                   "streams": {self.stream_key: self.profile}}
        temporary = self.path.with_name(f".{self.path.name}.{uuid4().hex}.tmp")
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary.write_text(json.dumps(payload), encoding="utf-8")
            os.replace(str(temporary), str(self.path))
        except OSError:
            temporary.unlink(missing_ok=True)
            raise


class _OneShotFrames:
    """FrameSource that hands the HQ frame the card already waited for."""

    def __init__(self, frame):
        self._frame = frame
        self.last_frame = None
        self._taken = False

    def take_frame(self):
        if self._taken:
            raise sa.FrameUnavailable("frame already consumed")
        self._taken = True
        self.last_frame = self._frame
        return sa.Frame(self._frame.data, self._frame.age_s)

    def frame_info(self):
        age = max(self._frame.age_s or 0.0, 0.0)
        return {"frame_available": True, "frame_fresh": True,
                "frame_age_s": round(age, 2)}


class _ChestFrames:
    """FrameSource adapter over the chest D457 entry of LatestFrameCache."""

    def __init__(self, cache, max_age_s):
        self._cache = cache
        self._max_age_s = max_age_s
        self.last_frame = None

    def take_frame(self):
        frame = self._cache.get(FRAME_KEY, self._max_age_s)
        if frame is None:
            raise sa.FrameUnavailable(self._unavailable_message())
        self.last_frame = frame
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
        # 拾音源 RPC：内置/外置麦走同一个 HAL capture，只有切 mic_source 才能
        # 分辨哪只可用（外接麦的独立 topic 在真机上是空的，见 2026-12-03 实测）。
        self._rpc = getattr(nodes, "rpc", None)
        self._output_dir = Path(plugin_config.get(
            "output_dir", "/opt/phanthy-motus/data/vision_capture"))
        self._max_frame_age_s = float(plugin_config.get(
            "max_frame_age_s", DEFAULT_MAX_FRAME_AGE_S))
        hq = plugin_config.get("hq") or {}
        self._hq_enabled = bool(hq.get("enabled", False))
        self._hq_min_width = int(hq.get("min_width", DEFAULT_HQ_MIN_WIDTH))
        self._hq_wait_s = float(hq.get("wait_s", DEFAULT_HQ_WAIT_S))
        self._hq_profile = {
            "max_dimension": int(hq.get("max_dimension", DEFAULT_HQ_PROFILE["max_dimension"])),
            "quality": int(hq.get("quality", DEFAULT_HQ_PROFILE["quality"])),
            "fps": float(hq.get("fps", DEFAULT_HQ_PROFILE["fps"])),
        }
        self._hq = None
        if self._hq_enabled:
            self._hq = RelayLease(
                hq.get("request_path", DEFAULT_HQ_REQUEST_PATH),
                hq.get("stream", STREAM_NAME),
                self._hq_profile,
                lease_s=float(hq.get("lease_s", DEFAULT_HQ_LEASE_S)))
        mic = plugin_config.get("mic_probe") or {}
        self._mic_probe_enabled = bool(mic.get("enabled", True))
        self._mic_window_s = float(mic.get("window_s", DEFAULT_MIC_WINDOW_S))
        self._mic_settle_s = float(mic.get("settle_s", DEFAULT_MIC_SETTLE_S))
        self._last_mic_probe = None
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
        lease = self._acquire_hq()
        try:
            frame = self._wait_for_hq_frame() if lease else None
            source = self._source if frame is None else _OneShotFrames(frame)
            result = sa.save_photo(source, self._output_dir, args.get("image_name"),
                                   photo_name=args.get("photo_name"), auto_prefix=STREAM_NAME)
            last = getattr(source, "last_frame", None)
            dims = jpeg_dimensions(last.data) if last is not None else None
            if result.get("ok"):
                if dims:
                    result["image_width"], result["image_height"] = dims
                result["quality"] = "hq" if frame is not None else "preview"
            self._last_capture = {"status": result["state"], "result": result}
            return result
        finally:
            if lease:
                self._release_hq()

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
            last_recording=self._recorder.last,
            last_mic_probe=self._last_mic_probe,
            hq={"enabled": bool(self._hq), "profile": self._hq_profile,
                "min_width": self._hq_min_width})
        if frame["frame_age_s"] is not None:
            info["frame_age_s"] = frame["frame_age_s"]
        return info

    # -- recording: lifecycle in RecordingSlot, encoding in av_recording --

    def _start_video_recording(self, args):
        """Queue a 10 s recording; completion is reported via ACP."""
        include_audio = args.get("include_audio", DEFAULT_INCLUDE_AUDIO)
        if type(include_audio) is not bool:
            return sa.error("INVALID_AUDIO_OPTION", "include_audio must be a boolean")
        admitted = self._recorder.start(
            self._record_av, duration_s=DEFAULT_RECORD_DURATION_S,
            include_audio=include_audio)
        if not admitted["ok"]:
            return admitted
        return {**admitted, "media_type": "video",
                "requested_duration_s": DEFAULT_RECORD_DURATION_S,
                "include_audio": include_audio,
                "message": "Video recording started; completion will be reported asynchronously."}

    def _record_av(self, session):
        module = import_av_recording()
        if module is None:
            raise RuntimeError("av_recording module unavailable")
        requested_audio = bool(session.include_audio)
        probe = None
        collect_audio = requested_audio
        if requested_audio:
            probe = self._probe_mic()
            self._last_mic_probe = probe
            # "unknown" keeps the old behaviour (let the stream decide); only a
            # confirmed dead pair drops the audio track.
            if probe["audio_state"] == "no_signal":
                collect_audio = False
        audio_meta = {}
        if probe is not None:
            audio_meta = {"audio_source": probe["audio_source"],
                          "audio_switched": probe["audio_switched"],
                          "audio_rms_db": probe["audio_rms_db"],
                          "audio_peak_db": probe["audio_peak_db"]}
            if not collect_audio:
                audio_meta["audio_state"] = probe["audio_state"]
        elif not requested_audio:
            audio_meta = {"audio_source": "none", "audio_state": "disabled"}
        lease = self._acquire_hq()
        try:
            host = module.RecordingHost(
                output_dir=self._output_dir, camera_topic=self._camera_topic,
                audio_topic=self._audio_topic, executor=self._executor,
                remove_partial=self._remove_partial,
                terminate_encoder=self._terminate_encoder,
                audio_tap_register=self._audio_tap_register,
                audio_tap_unregister=self._audio_tap_unregister)
            result = module.record_av(
                host, session, collect_audio=collect_audio,
                video_min_width=self._hq_min_width if lease else None,
                video_wait_s=self._hq_wait_s, audio_meta=audio_meta)
            if result.get("ok") and not result.get("quality"):
                result["quality"] = "preview"
            # 录像完成事件也带和拍照一致的 file 元数据：调用方不必再 list 一次
            # 才能拿到文件名和通道路径。
            if result.get("ok") and result.get("file_path"):
                path = Path(result["file_path"])
                result["filename"] = path.name
                result["channel_reply_path"] = sa.build_channel_path(path, self._output_dir)
            return result
        finally:
            if lease:
                self._release_hq()

    # -- microphone availability ------------------------------------------------

    def _acquire_hq(self):
        if self._hq is None:
            return False
        try:
            return self._hq.acquire()
        except Exception as exc:
            print(f"[vision_capture] relay HQ request failed, using preview: {exc}", flush=True)
            return False

    def _release_hq(self):
        try:
            self._hq.release()
        except Exception as exc:
            print(f"[vision_capture] relay HQ release failed: {exc}", flush=True)

    def _wait_for_hq_frame(self):
        """Return a cached frame at least ``hq_min_width`` wide, or None on timeout."""
        deadline = time.monotonic() + self._hq_wait_s
        while True:
            frame = self._frames.get(FRAME_KEY, self._max_frame_age_s)
            if frame is not None:
                dims = jpeg_dimensions(frame.data)
                if dims and dims[0] >= self._hq_min_width:
                    return frame
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.02)

    def _probe_mic(self):
        """Pick whichever HAL microphone source actually delivers PCM.

        A3 publishes both physical microphones through one capture endpoint;
        ``mic_source`` (0 internal, 1 external) decides which one feeds it.
        The built-in microphone is broken on this robot (all-zero PCM), so the
        probe keeps a live source and only switches when the current one is
        dead. A missing tap or RPC means "unknown": keep the previous recording
        behaviour instead of silently dropping audio.
        """
        base = {"audio_source": "unknown", "audio_state": "unknown",
                "audio_switched": False, "audio_rms_db": None, "audio_peak_db": None}
        if not self._mic_probe_enabled or self._audio_tap_register is None:
            return base
        try:
            current = self._read_mic_source()
            stats = self._analyze_pcm(self._sample_tap(self._mic_window_s))
        except Exception as exc:
            return {**base, "audio_probe_error": str(exc)}
        if stats["has_signal"]:
            return {**base, "audio_source": _source_name(current), "audio_state": "ok",
                    "audio_rms_db": stats["rms_db"], "audio_peak_db": stats["peak_db"]}
        if stats["received"] == 0:
            # No PCM at all is a tap/timing problem, not proof the microphone
            # is dead. Keep the old behaviour and let the take decide.
            return {**base, "audio_state": "unknown",
                    "audio_probe_error": "no PCM arrived during the probe"}
        if current is None:
            return {**base, "audio_state": "no_signal",
                    "audio_rms_db": stats["rms_db"], "audio_peak_db": stats["peak_db"]}
        other = 1 - current
        stats_other = {"rms_db": None, "peak_db": None}
        try:
            self._switch_mic_source(other)
            time.sleep(self._mic_settle_s)
            stats_other = self._analyze_pcm(self._sample_tap(self._mic_window_s))
        except Exception as exc:
            # The switch may have half-applied; put the HAL back before reporting.
            restore_error = self._restore_mic_source(current)
            failed = {**base, "audio_source": "none", "audio_state": "no_signal",
                      "audio_switch_error": str(exc),
                      "audio_rms_db": stats["rms_db"], "audio_peak_db": stats["peak_db"]}
            if restore_error is not None:
                failed["audio_switched"] = True
                failed["audio_restore_error"] = restore_error
            return failed
        if stats_other["has_signal"]:
            return {**base, "audio_source": _source_name(other), "audio_state": "ok",
                    "audio_switched": True,
                    "audio_rms_db": stats_other["rms_db"],
                    "audio_peak_db": stats_other["peak_db"]}
        # Neither microphone delivers signal: put the HAL back where it was, so
        # the probe leaves no trace for ASR or the next caller.
        restore_error = self._restore_mic_source(current)
        result = {**base, "audio_source": "none", "audio_state": "no_signal",
                  "audio_rms_db": stats["rms_db"], "audio_peak_db": stats["peak_db"]}
        if restore_error is None:
            result["audio_switched"] = False
        else:
            result["audio_switched"] = True
            result["audio_restore_error"] = restore_error
        return result

    def _restore_mic_source(self, source):
        """Switch the HAL back to *source*; return an error string or None."""
        try:
            self._switch_mic_source(source)
            return None
        except Exception as exc:  # the caller reports it in the result
            return str(exc)

    def _sample_tap(self, seconds):
        """Collect PCM from a short-lived in-process tap; returns bytes."""
        register = self._audio_tap_register
        if register is None or self._audio_tap_unregister is None:
            raise RuntimeError("audio tap unavailable")
        tap = register()
        chunks = []
        try:
            deadline = time.monotonic() + seconds
            first = _tap_get(tap, min(0.5, seconds))
            if first is None:
                return b""
            chunks.append(_tap_payload(first))
            while time.monotonic() < deadline:
                item = _tap_get(tap, min(0.05, max(0.0, deadline - time.monotonic())))
                if item is not None:
                    chunks.append(_tap_payload(item))
        finally:
            try:
                self._audio_tap_unregister(tap)
            except Exception:
                pass
        return b"".join(chunks)

    @staticmethod
    def _analyze_pcm(pcm):
        if not pcm or len(pcm) < 2:
            return {"received": 0, "has_signal": False, "rms_db": None, "peak_db": None}
        values = array("h", pcm[:len(pcm) - (len(pcm) % 2)])
        if sys.byteorder != "little":
            values.byteswap()
        if not values:
            return {"received": 0, "has_signal": False, "rms_db": None, "peak_db": None}
        peak = max(max(values), -min(values))
        rms = math.sqrt(sum(value * value for value in values) / len(values))

        def db(level):
            return round(20 * math.log10(level / 32768.0), 1) if level > 0 else None

        return {"received": len(values), "has_signal": any(values),
                "rms_db": db(rms), "peak_db": db(peak)}

    def _read_mic_source(self):
        if self._rpc is None:
            return None
        try:
            response = self._rpc.get_mic_source()
        except Exception:
            return None
        return _mic_source_from_response(response)

    def _switch_mic_source(self, source):
        if self._rpc is None:
            raise RuntimeError("RPC client unavailable")
        self._rpc.set_mic_source(int(source))


def _core_topic(namespace, suffix):
    """Build a core-domain topic without duplicating the configured namespace."""
    return f"/{namespace.strip('/')}/{suffix.lstrip('/')}"


def _tap_get(tap, timeout):
    """Queue get with queue.Empty and test stubs both treated as "no item"."""
    try:
        return tap.get(timeout=max(0.0, float(timeout)))
    except Exception:
        return None


def _tap_payload(item):
    if isinstance(item, (tuple, list)) and len(item) >= 2:
        return bytes(item[1])
    return bytes(item)


def _source_name(source):
    return MIC_SOURCE_NAMES.get(source, "unknown")


def _mic_source_from_response(response):
    """Read ``mic_source`` from the HAL response shapes seen in the field."""
    if not isinstance(response, dict):
        return None
    for candidate in (response, response.get("data"), response.get("result")):
        if isinstance(candidate, dict) and "mic_source" in candidate:
            try:
                value = int(candidate["mic_source"])
            except (TypeError, ValueError):
                return None
            return value if value in MIC_SOURCE_NAMES else None
    return None


def import_av_recording():
    """Lazy import keeps the card importable without ffmpeg installed."""
    import importlib
    try:
        return importlib.import_module("agibot.A3.av_recording")
    except ImportError:
        return None


def make_vision_capture(nodes, plugin_config, executor=None):
    return VisionCapturePlugin(nodes, plugin_config, executor=executor)
