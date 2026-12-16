"""PrimeBot Q1 audiovisual speaker-facing card. No inference imports in ROS."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from speaker_sensors import HEADER

_FOLLOW_ALLOWED_ARGS = {"_tool_name", "action", "instance_id", "dry_run", "confirm_hardware", "seconds"}


def _terminate_worker(worker):
    pid = getattr(worker, "pid", None)
    if os.name == "posix" and isinstance(pid, int) and pid > 0:
        try:
            os.killpg(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError, OSError):
            pass
    try:
        worker.terminate()
    except OSError:
        pass


def _kill_worker(worker):
    pid = getattr(worker, "pid", None)
    if os.name == "posix" and isinstance(pid, int) and pid > 0:
        try:
            os.killpg(pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError, OSError):
            pass
    try:
        worker.kill()
    except OSError:
        pass


class SpeakerFacingCard:
    PREFIX = "speaker_facing"

    def __init__(self, camera, link, pulse_server, source):
        self.camera = camera
        self.link = link
        self.server, self.source = pulse_server, source
        self.enabled = os.environ.get("Q1_SPEAKER_FACING_LIVE") == "1"
        self.lock = threading.Lock()
        self.closed = False
        self.thread = None
        self.cancel = threading.Event()
        self.status = {"state": "idle"}

    def get_tool(self):
        schema = action_schema({
            "start": ([], "启用工具，不录音、不转动"),
            "follow": (["dry_run", "confirm_hardware", "seconds"],
                       "视听联合选择发言人，仅原地转向。默认空跑 30 秒"),
            "stop": ([], "取消跟随并释放麦克风及底盘"),
            "info": ([], "查看音频判定、可见人数、临时目标和建议角速度"),
        }, {
            "dry_run": {"type": "boolean", "default": True},
            "confirm_hardware": {"type": "boolean", "default": False},
            "seconds": {"type": "integer", "minimum": 1, "maximum": 60, "default": 30},
        })
        schema["additionalProperties"] = False
        schema["x-resource"] = "base"
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {k: {"action": "stop"} for k in
                             ("on_interrupt_all", "on_interrupt_motion")}
        return tool(self.PREFIX, "actuator", "Q1 面向当前说话人。仅使用本机头部相机和麦克风，"
                    "多人同时发言或证据不足时停转。", schema)

    def start(self):
        pass

    def stop(self):
        with self.lock:
            self.closed = True
        self.dispatch("stop", {})

    def dispatch(self, action, args):
        with self.lock:
            active = self.thread is not None and self.thread.is_alive()
            if action == "info":
                return dict(self.status, hardware_enabled=self.enabled)
            if action == "start":
                if self.closed:
                    return {"state": "idle", "error": "驱动已关闭"}
                return dict(self.status) if active else {"state": "ready"}
            if action == "stop":
                self.cancel.set()
                thread = self.thread
                if active:
                    self.status["state"] = "stopping"
                else:
                    self.status = {"state": "idle"}
                    return dict(self.status)
            elif action == "follow":
                if active or self.closed:
                    return {"error": "上一轮尚未退出或驱动已关闭"}
                if set(args) - _FOLLOW_ALLOWED_ARGS:
                    return {"error": "follow 包含不支持的参数"}
                dry, seconds = args.get("dry_run", True), args.get("seconds", 30)
                confirm = args.get("confirm_hardware", False)
                if (type(dry) is not bool or type(confirm) is not bool
                        or type(seconds) is not int or not 1 <= seconds <= 60):
                    return {"error": "dry_run/confirm_hardware 须为布尔值，seconds 须为 1–60 的整数"}
                if not dry and not (self.enabled and confirm is True):
                    return {"error": "实机模式需部署端开启并显式确认"}
                if not self.server:
                    return {"error": "请先配置 Q1_MIC_PULSE_SERVER"}
                if not isinstance(self.source, str) or not self.source:
                    return {"error": "请先配置 Q1_MIC_SOURCE"}
                stamp, jpeg = self.camera.snapshot()
                if not jpeg or stamp is None or not 0 <= time.monotonic() - stamp < .3:
                    return {"error": "没有新鲜的 Q1 头部相机画面"}
                cancel = threading.Event()
                self.cancel = cancel
                self.status = {"state": "starting", "dry_run": dry, "yaw": 0.}
                self.thread = threading.Thread(target=self._run, args=(dry, seconds, cancel),
                                               name="q1-speaker-facing", daemon=True)
                self.thread.start()
                return dict(self.status)
            else:
                return None
        if active:
            thread.join(timeout=4.5)
        with self.lock:
            return dict(self.status)

    def _request(self, action, session, cancel, **values):
        payload = {"_tool_name": self.PREFIX, "session": session, **values}
        timeout = 1.0 if action == "speaker_end" else .2
        return self.link.request("locomotion", (action, payload), timeout,
                                 cancelled=None if action == "speaker_end" else cancel)

    def _release_motion(self, session, timeout=3.5):
        # 持续确认直到运控报告 stopped（零速且释放输入源完成），保留底层失败状态。
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return "停止请求未确认，请核对运控状态"
            reply = self.link.request(
                "locomotion",
                ("speaker_end", {"_tool_name": self.PREFIX, "session": session}),
                min(1.0, max(.2, remaining)),
                cancelled=None,
            )
            state = reply.get("state") if isinstance(reply, dict) else None
            if state == "stopped":
                return None
            if state == "stopping":
                time.sleep(.02)
                continue
            return ((reply.get("error") or reply.get("message")) if isinstance(reply, dict) else None) or "停止请求未确认，请核对运控状态"

    def _open(self):
        kwargs = {"start_new_session": True} if os.name == "posix" else {}
        return subprocess.Popen(
            ["/opt/q1-av/bin/python", "-u", str(Path(__file__).with_name("speaker_sensors.py"))],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            env={**os.environ, "PYTHONPATH": "", "PULSE_SERVER": self.server,
                 "Q1_MIC_SOURCE": self.source}, **kwargs)

    def _guard_worker(self, worker, cancel, finished, timeout):
        # 优先优雅发 SIGTERM 让子进程清理 parec，宽限后若仍阻塞再强杀整组。
        deadline = time.monotonic() + timeout
        while not finished.wait(.05):
            if cancel.is_set() or time.monotonic() >= deadline:
                _terminate_worker(worker)
                if not finished.wait(.35):
                    _kill_worker(worker)
                return

    def _run(self, dry, seconds, cancel):
        session, engaged, worker = uuid4().hex, False, None
        error = None
        finished = threading.Event()
        try:
            worker = self._open()
            threading.Thread(target=self._guard_worker, args=(worker, cancel, finished, seconds + 12),
                             daemon=True, name="q1-speaker-guard").start()
            if worker.stdout.readline() != b"ready\n":
                raise RuntimeError("视听模型未就绪")
            deadline = time.monotonic() + seconds
            last, previous, audio_lost = 0., None, None
            while not cancel.is_set() and time.monotonic() < deadline:
                stamp, jpeg = self.camera.snapshot()
                now = time.monotonic()
                if not jpeg or stamp is None or not 0 <= now - stamp < .25:
                    raise RuntimeError("画面过期或相机已停止")
                if stamp <= last or jpeg == previous:
                    if last and now - last > .25:
                        raise RuntimeError("画面未更新")
                    cancel.wait(.01)
                    continue
                last, previous = stamp, jpeg
                worker.stdin.write(HEADER.pack(stamp, len(jpeg)) + jpeg)
                worker.stdin.flush()
                line = worker.stdout.readline()
                if not line:
                    raise RuntimeError("视听进程退出，请检查 Q1 麦克风、相机及模型")
                result = json.loads(line)
                if not isinstance(result, dict) or "audio" not in result or "yaw" not in result:
                    raise RuntimeError("视听决策无效")
                now = time.monotonic()
                if cancel.is_set() or now >= deadline:
                    break
                if not 0 <= now - stamp < .25:
                    raise RuntimeError("推理延迟过大")
                if result["audio"] in ("audio_stale", "unpaired"):
                    audio_lost = audio_lost or now
                    if now - audio_lost > 1:
                        raise RuntimeError("声音中断或音画不同步")
                else:
                    audio_lost = None
                yaw = result["yaw"]
                if type(yaw) not in (int, float) or not math.isfinite(yaw):
                    raise RuntimeError("视听决策无效")
                if yaw and (result["audio"] != "speech" or result.get("reason") != "turn"
                            or not result.get("target") or not .2 <= abs(yaw) <= .32):
                    raise RuntimeError("视听决策无效")
                if not dry and (engaged or yaw):
                    action = "speaker_update" if engaged else "speaker_begin"
                    reply = self._request(action, session, cancel, stamp=stamp, yaw=yaw)
                    if action == "speaker_begin" and (reply.get("accepted") or reply.get("state") == "unknown"):
                        engaged = True
                    if not reply.get("accepted"):
                        raise RuntimeError(reply.get("error") or reply.get("message") or "运控拒绝")
                with self.lock:
                    if not cancel.is_set():
                        self.status = dict(result, state="running", dry_run=dry)
        except Exception as exc:
            if not cancel.is_set():
                error = str(exc) or type(exc).__name__
        finally:
            if engaged:
                try:
                    release_error = self._release_motion(session)
                except Exception:
                    release_error = "停止请求未确认，请核对运控状态"
                if release_error:
                    if not error:
                        error = release_error
                    elif release_error not in error:
                        error = f"{error}；{release_error}"
            finished.set()
            if worker:
                try:
                    worker.stdin.close()
                except OSError:
                    pass
                try:
                    worker.wait(timeout=1.5)
                except subprocess.TimeoutExpired:
                    _kill_worker(worker)
                    try:
                        worker.wait(timeout=1.5)
                    except subprocess.TimeoutExpired:
                        pass
                try:
                    worker.stdout.close()
                except OSError:
                    pass
            with self.lock:
                self.status = {"state": "error" if error else "idle", "dry_run": dry,
                               "yaw": 0., **({"error": error} if error else {})}
