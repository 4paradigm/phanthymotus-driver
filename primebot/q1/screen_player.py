"""Shared PlayEmotion transport for Q1 expression and screen_media."""
import multiprocessing
import os
import queue
import threading
import time
from contextlib import closing
from pathlib import PurePosixPath

if __package__:
    from . import expression
    from .speech_face import SpeakingArbiter
else:
    import expression
    from speech_face import SpeakingArbiter

CALL_TIMEOUT = expression.CALL_TIMEOUT
STOP_REPLY_TIMEOUT = 1.0


def loop_count(value):
    if type(value) is not int or not 0 <= value <= 2147483647:
        raise ValueError("loop_count 必须为 0 至 2147483647 的整数，0 表示循环播放")
    return value


def playback_spec(action, args):
    if action == "play_video":
        path = args.get("path")
        if (not isinstance(path, str) or len(path) > 4096 or any(ord(c) < 32 for c in path)
                or not path.startswith("/") or path.startswith("//") or PurePosixPath(path).suffix.lower() != ".mp4"):
            raise ValueError("请使用 Q1 本机 MP4 视频绝对路径")
        return {"type": "file", "emotion_ids": [], "file_paths": [path],
                "priority": 0, "loop_count": loop_count(args.get("loop_count", 1))}
    if action == "play_effect":
        spec = expression.playback_spec("play", args)
        spec["loop_count"] = loop_count(args.get("loop_count", 0))
        return spec
    return expression.playback_spec(action, args)


# Q1 has no named wake-up or error clip. Use open eyes and confusion.
BUILTIN_EFFECTS = {
    "on_kws_wakeup": ("open_eyes", 1),
    "on_hearing": ("listening", 1),
    "on_thinking": ("thinking", 0),
    "on_speaking": ("speaking", 0),
    "on_error": ("confused", 0),
}


def effect_requests(config, *, timing_errors=None):
    """Validate strictly, or omit visuals with invalid repeat or fixed-timer settings."""
    def invalid_timing(message):
        if timing_errors is None:
            raise ValueError(message)
        timing_errors.append(f"{message}，已禁用该状态的画面")

    config = {} if config is None else config
    if not isinstance(config, dict):
        raise ValueError("screen_media 配置必须为字典")
    effects = config.get("effects", {})
    if not isinstance(effects, dict):
        raise ValueError("screen_media.effects 必须为字典")
    if effects.keys() - BUILTIN_EFFECTS.keys():
        raise ValueError("未知的 screen_media.effects 钩子，空闲画面请使用 idle_e_path")
    preset = os.environ.get("Q1_SCREEN_EFFECTS", "")
    if preset not in ("", "builtin"):
        raise ValueError("Q1_SCREEN_EFFECTS 须为空或 builtin")
    bindings, durations = {}, {}
    for hook, (default_emotion, default_repeat) in BUILTIN_EFFECTS.items():
        effect = effects.get(hook, {})
        if not isinstance(effect, dict):
            raise ValueError(f"screen_media.effects.{hook} 必须为字典")
        emotion, path = effect.get("emotion", ""), effect.get("e_path", "")
        repeat = effect.get("repeat", default_repeat)
        if not isinstance(emotion, str) or not isinstance(path, str) or (emotion and path):
            raise ValueError(f"{hook} 的 emotion 和 e_path 须为字符串，且只能选择一种")
        if hook == "on_error" and "duration_s" in effect:
            invalid_timing("screen_media.effects.on_error.duration_s 不可设置，报错表情固定显示三秒")
            continue
        if not emotion and not path:
            if not preset:
                continue
            emotion = default_emotion
        try:
            if hook in ("on_speaking", "on_error") and (type(repeat) is not int or repeat != 0):
                end = "语音结束" if hook == "on_speaking" else "三秒报错定时器结束"
                raise ValueError(f"必须为整数 0（循环播放至{end}）")
            repeat = loop_count(repeat)
        except ValueError as exc:
            invalid_timing(f"screen_media.effects.{hook}.repeat {exc}")
            continue
        binding = ("play_video", {"path": path, "loop_count": repeat}) if path else (
            "play_effect", {"emotion": emotion, "loop_count": repeat})
        playback_spec(*binding)
        bindings[hook] = binding
        if "duration_s" in effect:
            duration = effect["duration_s"]
            if type(duration) not in (int, float) or not 0 < duration <= 3600:
                raise ValueError(f"{hook}.duration_s 须大于 0 且不超过 3600 秒")
            if repeat:
                if duration * repeat > threading.TIMEOUT_MAX:
                    raise ValueError(f"{hook} 总时长超过系统定时器上限")
                durations[hook] = duration * repeat
    if not bindings:
        return None
    idle_path, idle_hold = config.get("idle_e_path", ""), config.get("idle_hold", False)
    if not isinstance(idle_path, str) or type(idle_hold) is not bool or (idle_hold and not idle_path):
        raise ValueError("idle_e_path 须为字符串，idle_hold 须为布尔值且开启时需要 idle_e_path")
    idle = ("play_video", {"path": idle_path, "loop_count": 0 if idle_hold else 1}) if idle_path else ("reset", {})
    playback_spec(*idle)
    return bindings, idle, durations


def interpret_response(code, status, message, spec, *, reason=None):
    if spec["type"] == "emotion":
        result = expression.interpret_response(code, status, message, spec)
        return {**result, "response_reason": reason}
    accepted = code == 0 and status == 1
    result = {"state": "accepted" if accepted else "rejected", "accepted": accepted,
              "playback_completed": None, "request_sent": True,
              "response_code": code, "response_status": status,
              "response_reason": reason,
              "message": message or ("服务已接受播放请求；未确认屏幕播放完成" if accepted else "屏幕请求被拒绝")}
    result.update(media_type=spec["type"], loop_count=spec["loop_count"])
    return result


def screen_worker(domain, channel, stopping, events, active_since=None):
    """Spin the native speech subscriber on the same DDS node as the screen client."""
    from common import logsafe
    logsafe.install(check_fd=False)
    import rclpy
    if __package__:
        from .sdk_network import vendor_node
    else:
        from sdk_network import vendor_node
    from aimdk_msgs.srv import PlayEmotion

    with closing(channel), vendor_node("q1_screen_media", domain) as node:
        client = node.create_client(PlayEmotion, expression.SERVICE)
        observer_error = None
        if events is not None:
            # The driver may be shutting down with undelivered speech events.
            events.cancel_join_thread()
            try:
                if __package__:
                    from .screen_speech import NativeSpeech
                else:
                    from screen_speech import NativeSpeech
                NativeSpeech(node, events, active_since)
            except Exception as exc:
                # An optional TTS subscriber must not take both screen cards offline.
                observer_error = type(exc).__name__
                print(f"[screen_media] native TTS observer unavailable: {observer_error}", flush=True)
        while not stopping.is_set():
            rclpy.spin_once(node, timeout_sec=.1)
            try:
                if not channel.poll():
                    continue
                command = channel.recv()
            except (EOFError, OSError):
                break
            action = command.get("action")
            sent = False
            try:
                spec = command.get("spec")
                if action == "info":
                    ready = client.service_is_ready()
                    result = {"state": "ready" if ready else "warming",
                              "service_ready": ready, "service": expression.SERVICE,
                              "request_sent": False, "message": "查询服务，不改变屏幕"}
                    if observer_error:
                        result["native_speech_error"] = observer_error
                elif not client.service_is_ready():
                    result = {"state": "unavailable", "accepted": False, "request_sent": False,
                              "service_ready": False, "message": expression.WARMING}
                else:
                    request = PlayEmotion.Request()
                    request.header.header.stamp = node.get_clock().now().to_msg()
                    for name in ("type", "emotion_ids", "file_paths", "priority", "loop_count"):
                        setattr(request, name, spec[name])
                    sent = None  # Middleware may fail after attempting to send.
                    future = client.call_async(request)
                    sent = True
                    deadline = time.monotonic() + CALL_TIMEOUT
                    while not future.done() and time.monotonic() < deadline and not stopping.is_set():
                        rclpy.spin_once(node, timeout_sec=.05)
                    if not future.done():
                        future.cancel()
                        client.remove_pending_request(future)
                        result = {"state": "unknown", "request_sent": True, "accepted": None,
                                  "message": "表情请求已发送但响应超时，播放结果未知；不自动重试"}
                    else:
                        response = future.result()
                        if response is None:
                            raise RuntimeError("表情服务返回空响应，播放结果未知")
                        common = response.header
                        result = interpret_response(common.header.code, common.status.value,
                                                    common.message, spec, reason=common.status.reason)
            except Exception as exc:
                result = {"state": "error" if sent is False else "unknown", "request_sent": sent,
                          "accepted": False if sent is False else None,
                          "message": str(exc)}
            if action != "info":
                result.setdefault("playback_completed", None)
            result["id"] = command.get("id")
            try:
                channel.send(result)
            except (BrokenPipeError, OSError):
                break


class ScreenPlayer:
    def __init__(self, robot_domain, config=None):
        self.lock = threading.Lock()
        self.closed = threading.Event()
        self.counter = 0
        self.last_request = None
        self.speech_effect = None
        self.speech_error = None
        ctx = multiprocessing.get_context("spawn")
        active_since = None
        timing_errors = []
        try:
            requests = effect_requests(config, timing_errors=timing_errors)
        except ValueError as exc:
            # URL parsing errors can contain user-supplied media addresses.
            print("[screen_media] 自动表情配置无效，已停用。请查看 info.speech_effect.config_error", flush=True)
            self.speech_error = str(exc)
        else:
            if requests is not None:
                active_since = ctx.Value("d", 0.0)
                self.speech_effect = SpeakingArbiter(self.lock, self.closed, self._hook_request, *requests,
                                                     active_since=active_since)
        if timing_errors:
            warning = "；".join(timing_errors)
            print(f"[screen_media] {warning}", flush=True)
            self.speech_error = f"{warning}；{self.speech_error}" if self.speech_error else warning

        self.channel, self.child = ctx.Pipe()
        self.stopping = ctx.Event()
        observe_speech = self.speech_effect is not None and "on_speaking" in self.speech_effect.hooks
        self.events = ctx.Queue(maxsize=64) if observe_speech else None
        self.listener = None
        self._boot_lock = threading.Lock()
        self._send_lock = threading.Lock()
        self.worker = ctx.Process(target=screen_worker,
                                  args=(robot_domain, self.child, self.stopping, self.events, active_since))

    def start(self):
        # Both plugins are loaded at bundle startup. Warm DDS exactly once,
        # without activating the screen_media canvas or playing anything.
        with self._boot_lock:
            if self.closed.is_set() or self.worker.pid:
                return
            self.worker.start()
            self.child.close()
            if self.events is not None:
                self.listener = threading.Thread(target=self._listen, name="q1-screen-speech", daemon=True)
                self.listener.start()

    def _listen(self):
        # Never block the ROS callback on a PlayEmotion response from its own node.
        while not self.closed.is_set():
            try:
                stamp, hook, trace = self.events.get(timeout=.2)
            except queue.Empty:
                continue
            except (EOFError, OSError, ValueError):
                return
            try:
                self.speech_effect.on_hook(hook, {"q1_native_trace": trace, "after_speech": hook == "on_idle"},
                                           received_at=stamp)
            except Exception as exc:
                print(f"[screen_media] native speech hook failed: {type(exc).__name__}", flush=True)

    def stop(self):
        with self._boot_lock:
            if self.stopping.is_set():
                return
            # Serialize closing admission with pipe writes, never reply waits.
            # Leave the worker alive for the final automatic handback.
            acquired = self._send_lock.acquire(timeout=STOP_REPLY_TIMEOUT)
            self.closed.set()
            if acquired:
                self._send_lock.release()
            if self.speech_effect is not None:
                try:
                    self.speech_effect.stop_canvas(close=True, reply_timeout=STOP_REPLY_TIMEOUT)
                except Exception as exc:
                    print(f"[screen_media] speech release during shutdown failed: {type(exc).__name__}", flush=True)
            self.stopping.set()
        if self.listener is not None:
            self.listener.join(timeout=STOP_REPLY_TIMEOUT + .3)
        if self.worker.pid:
            self.worker.join(timeout=3)
            if self.worker.is_alive():
                self.worker.terminate()
                self.worker.join(timeout=1)
        if self.events is not None:
            self.events.close()
        self.channel.close()
        self.child.close()

    def _request(self, action, args, *, reply_timeout=None, release=False):
        """Send one worker request while the caller owns the shared screen lock."""
        if self.stopping.is_set() or not self.worker.is_alive():
            return {"state": "error", "request_sent": False, "accepted": False,
                    "playback_completed": None,
                    "message": "表情驱动未启动或已关闭"}
        deadline = None if reply_timeout is None else time.monotonic() + reply_timeout
        self.counter += 1
        request_id = self.counter
        try:
            # Only send the validated SDK fields. Core can supply other hidden canvas
            # fields (including a previous image_base64 value) alongside this action.
            spec = playback_spec(action, args) if action != "info" else None
            with self._send_lock:
                if self.closed.is_set() and not release:
                    return self._closed_result()
                self.channel.send({"id": request_id, "action": action, "spec": spec})
        except (BrokenPipeError, OSError) as exc:
            return {"state": "error", "request_sent": False, "accepted": False,
                    "request_id": request_id, "playback_completed": None,
                    "message": f"表情进程通道不可用：{exc}"}
        if deadline is None:
            deadline = time.monotonic() + expression.REPLY_TIMEOUT
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            try:
                has_reply = self.channel.poll(min(.05, remaining))
            except (OSError, EOFError):
                break
            if not has_reply:
                continue
            try:
                reply = self.channel.recv()
            except (EOFError, OSError):
                break
            if isinstance(reply, dict) and reply.get("id") == request_id:
                reply.pop("id", None)
                reply["request_id"] = request_id
                return reply
        return {"state": "unknown", "request_sent": None, "accepted": None,
                "request_id": request_id, "playback_completed": None,
                "message": "表情进程未在预期时间内响应；未确认是否已发送"}

    def dispatch(self, action, args):
        if action in ("start", "stop"):
            if self.speech_effect is not None:
                if action == "stop":
                    return self.speech_effect.stop_canvas(reply_timeout=STOP_REPLY_TIMEOUT)
                return self.speech_effect.start_canvas()
            return {"state": "ready" if action == "start" else "idle", "request_sent": False}
        if action == "effect":
            if self.speech_effect is None:
                return {"state": "skipped", "request_sent": False}
            return self.speech_effect.on_hook(args.get("hook_id"), args)
        return None

    def _hook_request(self, action, args, *, hook, reply_timeout=None):
        # SpeakingArbiter holds the same lock as both manual screen cards.
        if hook == "on_idle" and self.closed.is_set():
            result = self._request(action, args, reply_timeout=reply_timeout, release=True)
        elif reply_timeout is None:
            result = self._request(action, args)
        else:
            result = self._request(action, args, reply_timeout=reply_timeout)
        self.last_request = {"card": "screen_media", "action": hook, **result}
        return result

    @staticmethod
    def _closed_result():
        return {"state": "error", "request_sent": False, "accepted": False,
                "playback_completed": None, "message": "屏幕驱动已关闭，未发送播放请求"}

    def submit(self, action, args, origin, requested_action=None, prepare=None):
        """Serialize against expression, tracking only screen_media requests."""
        spec = None
        if action != "info" and prepare is None:
            spec = playback_spec(action, args)
        if self.closed.is_set():
            return self._closed_result()
        media = origin == "screen_media"
        stop_query = media and action == "info" and self.speech_effect is not None
        if stop_query:
            stop_info = self.speech_effect.stop_status()
            if stop_info is not None and stop_info["speech_stop_pending"]:
                return {**stop_info, "busy": True, "request_sent": False, "last_request": self.last_request}
        acquired = self.lock.acquire(blocking=False)
        if acquired and self.speech_effect is not None and self.speech_effect.preparing:
            self.lock.release()
            acquired = False
        if not acquired:
            if stop_query:
                stop_info = self.speech_effect.stop_status()
                if stop_info is not None:
                    return {**stop_info, "busy": True, "request_sent": False, "last_request": self.last_request}
            return {"state": "busy", "busy": True, "request_sent": False, "accepted": False,
                    "playback_completed": None, "message": "正在处理另一个屏幕请求"}
        try:
            if prepare is not None:
                try:
                    args = self.speech_effect.prepare_media(prepare) if self.speech_effect else prepare()
                    spec = playback_spec(action, args)
                except (OSError, ValueError, RuntimeError) as exc:
                    # The caller owns the lock here. An info query must not show
                    # a previous success as the result of a failed transfer.
                    failure = {"state": "error", "message": str(exc), "accepted": False,
                               "request_sent": False, "playback_completed": None}
                    self.last_request = {"card": origin, "action": requested_action or action, **failure}
                    return failure
            # A concurrent shutdown may already have restored the idle face.
            if self.closed.is_set():
                return self._closed_result()
            stop_info = self.speech_effect.stop_status() if stop_query else None
            if stop_info is not None:
                result = {**stop_info, "request_sent": False}
                if not stop_info["speech_stop_pending"]:
                    # Core must still see a failed stop even if a different
                    # caller has queried the service since the release.
                    live = self._request("info", {}, reply_timeout=STOP_REPLY_TIMEOUT)
                    result["service_ready"] = live.get("service_ready")
                    for field in ("service", "native_speech_error"):
                        if field in live:
                            result[field] = live[field]
            elif prepare is not None:
                # Bound the vendor reply separately from the 10 s MP4 preparation budget.
                result = self._request(action, args, reply_timeout=CALL_TIMEOUT + 2)
            else:
                result = self._request(action, args)
            if action != "info":
                if media:
                    self.last_request = {"card": origin, "action": requested_action or action, **result}
                if self.speech_effect is not None:
                    self.speech_effect.note_manual(action, spec["loop_count"], result)
            elif media:
                speech_info = self.speech_effect.info() if self.speech_effect is not None else {"enabled": False, "active": False}
                if self.speech_error is not None:
                    speech_info["config_error"] = self.speech_error
                result = {**result, "speech_effect": speech_info,
                          "busy": bool(result.get("speech_stop_pending")),
                          "last_request": self.last_request, "playback_completed": None}
            return result
        finally:
            self.lock.release()
