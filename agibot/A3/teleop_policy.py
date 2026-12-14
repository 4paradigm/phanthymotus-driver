"""在一次 A3 遥操会话内配对暂停和恢复 ADU 的 humanoid_policy。"""

import json
import os
import time
from http.client import HTTPConnection
from pathlib import Path
from threading import Lock


def _policy_running(proc=Path("/proc")):
    # 使用宿主 PID 命名空间。不能把其他程序的参数、进程名片段当作目标。
    for entry in proc.iterdir():
        if not entry.name.isdecimal():
            continue
        try:
            argv0 = (entry / "cmdline").read_bytes().partition(b"\0")[0]
        except (FileNotFoundError, ProcessLookupError):
            continue  # 枚举之后进程退出。其他读取错误不能当作已停止。
        if os.path.basename(argv0) == b"humanoid_policy":
            return True
    return False


def _request(action):
    # HTTPConnection 直连本机，不读取代理设置、不跟随重定向。
    connection = HTTPConnection("127.0.0.1", 50080, timeout=2)
    try:
        connection.request("POST", "/json/" + action, body=b'{"app_name":"humanoid_policy"}',
                           headers={"Content-Type": "application/json"})
        response = connection.getresponse()
        if not 200 <= response.status < 300:
            raise RuntimeError("app_manager_http_error")
        body = response.read(8193)
        if len(body) > 8192:
            raise ValueError("app_manager_response_too_large")
        return json.loads(body)
    finally:
        connection.close()


class HumanoidPolicy:
    """只有本次会话发现进程并尝试暂停后，release 才可能请求恢复。"""

    def __init__(self, *, command_lock=None, probe=_policy_running, request=_request, sleep=time.sleep):
        self._probe = probe
        self._request = request
        self._sleep = sleep
        # 与 A3 原有的关节发令共用锁，避免在其他本地指令仍在下发时交接。
        self._lock = command_lock if command_lock is not None else Lock()
        self._acquired = False
        self._status = {"restore_pending": False, "error": None}

    def status(self):
        # 整体替换快照。状态发布线程不等待管理请求或进程切换。
        return self._status.copy()

    def _fail(self, reason, cause=None):
        self._status = {**self._status, "error": reason}
        raise RuntimeError(reason) from cause

    def _running(self):
        try:
            running = self._probe()
        except Exception as exc:
            self._fail("humanoid_policy_probe_failed", exc)
        if type(running) is not bool:
            self._fail("humanoid_policy_probe_failed")
        return running

    def _change(self, *, start):
        action = "start_app" if start else "stop_app"
        error = None
        try:
            result = self._request(action)
            if not isinstance(result, dict) or result.get("status") != "success":
                raise ValueError("app_manager_rejected_request")
        except Exception as exc:
            # 回包丢失时服务端仍可能完成操作，照常检查实际进程。
            error = exc
        for attempt in range(31):
            if attempt:
                self._sleep(0.1)
            if self._running() == start:
                break
        else:
            if not start:
                # 全程仍在运行，不能因它将来被别人停掉而代为启动。
                self._status = {"restore_pending": False, "error": None}
            if error is None:
                self._fail(f"humanoid_policy_{action}_timeout")
        if error is not None:
            self._fail(f"humanoid_policy_{action}_failed", error)

    def acquire(self, *, cancelled=None):
        with self._lock:
            if self._acquired:
                return
            if self._status["restore_pending"]:
                raise RuntimeError("humanoid_policy_restore_pending")
            running = self._running()
            # 等待关节指令释放锁或扫描进程期间，画布可能已取消本次启动。
            if cancelled is not None and cancelled():
                raise RuntimeError("motion_changed_during_load")
            self._status = {"restore_pending": running, "error": None}
            if running:
                self._change(start=False)
            self._acquired = True

    def release(self):
        with self._lock:
            self._acquired = False
            if self._status["restore_pending"]:
                if not self._running():
                    self._change(start=True)
                self._status = {"restore_pending": False, "error": None}
