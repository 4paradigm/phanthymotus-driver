"""One private SDK process per scan or open handle, shared across that camera's routes.

Only the child searches the host SDK for shared libraries. A private socket carries
bounded JSON headers followed by owned image bytes, never pickled objects or logs.
"""

import json
from pathlib import Path
import socket
import subprocess
import sys

if __package__:
    from .camera_codec import RawFrame
    from .camera_layout import RUNTIME, sdk_environment
    from .hikrobot_camera import CameraError, Device, HikrobotSDK as _Adapter
else:
    if __name__ == "__main__":  # python -I excludes the driver directory.
        sys.path.insert(0, str(Path(__file__).resolve().parent))
    from camera_codec import RawFrame
    from camera_layout import RUNTIME, sdk_environment
    from hikrobot_camera import CameraError, Device, HikrobotSDK as _Adapter


_MAX_HEADER = 1024 * 1024
_MAX_IMAGE = 64 * 1024**2
_IO_TIMEOUT = 6.


def _send(sock, header):
    line = json.dumps(header, allow_nan=False).encode() + b"\n"
    if len(line) > _MAX_HEADER:
        raise ValueError("Oversized camera metadata")
    sock.sendall(line)


def _receive(reader):
    line = reader.readline(_MAX_HEADER)
    if not line.endswith(b"\n"):
        raise EOFError("Incomplete camera header")
    return json.loads(line)


def _error(exc):
    result = {"error": exc.code, "message": str(exc)}
    if exc.close_error:
        result["cleanup"] = _error(exc.close_error)
    return result


def _decode_error(info):
    error = CameraError(info["error"], info["message"])
    if "cleanup" in info:  # The primary message already includes the cleanup text.
        error.close_error = _decode_error(info["cleanup"])
    return error


def _serve(sock, reader):
    request = _receive(reader)
    sdk = _Adapter(request["settings"])
    if request["op"] == "enumerate":
        _send(sock, {"devices": [vars(device) for device in sdk.enumerate()]})
        return

    stream = sdk.open(request["serial"])
    try:
        _send(sock, {"channels": sorted(stream.channels) if stream.channels else None})
        while True:
            request = _receive(reader)
            if request["op"] == "close":
                break
            try:
                frames = stream.read(request["timeout_ms"])
            except CameraError as exc:
                _send(sock, _error(exc))
                continue  # FRAME_INVALID is recoverable. The caller decides when to close.
            header = {ch: _error(value) if isinstance(value, CameraError)
                      else dict(vars(value), data=len(value.data)) for ch, value in frames.items()}
            _send(sock, {"frames": header})
            for frame in frames.values():
                if isinstance(frame, RawFrame):
                    sock.sendall(frame.data)
    finally:
        stream.close()
    _send(sock, {"closed": True})


def _child():
    # -I excludes PYTHONPATH and user installs. Keep the image's installed
    # dependencies available to the binding, with this SDK selected explicitly.
    sys.path.insert(1, str(Path(sys.argv[2]) / "python"))
    with socket.socket(fileno=int(sys.argv[1])) as sock, sock.makefile("rb") as reader:
        try:
            _serve(sock, reader)
        except CameraError as exc:
            _send(sock, _error(exc))


class _Worker:
    def __init__(self):
        if not (RUNTIME / "python/Mv3dRgbdImport/Mv3dRgbdApi.py").is_file():
            raise CameraError("SDK_MISSING", f"未找到海康 RGB-D SDK，请核对 Jetson 上的 {RUNTIME} 挂载")
        self._sock, child = socket.socketpair()
        try:
            with child:
                fd = child.fileno()
                self._process = subprocess.Popen(
                    [sys.executable, "-IB", str(Path(__file__).resolve()), str(fd), str(RUNTIME)],
                    pass_fds=(fd,), env=sdk_environment(RUNTIME), cwd="/tmp", stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                )
        except BaseException:
            self._sock.close()
            raise
        self._sock.settimeout(_IO_TIMEOUT)
        self._reader = self._sock.makefile("rb")
        self._transport_error = None

    def _failure_message(self, exc):
        status = self._process.poll()
        if status is None and isinstance(exc, (EOFError, ConnectionError)):
            # The socket can close just before the kernel reports the exit.
            try:
                status = self._process.wait(timeout=.2)
            except subprocess.TimeoutExpired:
                pass
        if status is not None:
            detail = f"终止信号 {-status}" if status < 0 else f"退出码 {status}"
            return f"海康相机进程异常退出（{detail}）"
        if isinstance(exc, socket.timeout):
            return "海康相机进程通信超时"
        return "海康相机进程通信异常"

    def _call(self, op, **args):
        code = "ENUM_FAILED" if op == "enumerate" else op.upper() + "_FAILED"
        if self._transport_error is not None:
            # A broken or timed-out reader cannot acknowledge another request.
            raise CameraError(code, self._transport_error)
        try:
            _send(self._sock, dict(op=op, **args))
            reply = _receive(self._reader)
            if "error" in reply:
                raise _decode_error(reply)
            for channel, item in reply.get("frames", {}).items():
                if "error" in item:
                    frame = _decode_error(item)
                else:
                    size = item.pop("data")
                    if not 0 < size <= _MAX_IMAGE:
                        raise ValueError("Invalid camera frame length")
                    data = self._reader.read(size)
                    if len(data) != size:
                        raise EOFError("Truncated camera frame")
                    item["invalid_values"] = tuple(item["invalid_values"])
                    frame = RawFrame(data=data, **item)
                reply["frames"][channel] = frame
            return reply
        except (OSError, EOFError, ValueError, KeyError, TypeError) as exc:
            self._transport_error = self._failure_message(exc)
            raise CameraError(code, self._transport_error) from exc

    def finish(self, primary=None):
        self._reader.close()
        self._sock.close()
        try:
            try:
                self._process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait(timeout=1)
        except (OSError, subprocess.TimeoutExpired):
            pass  # The worker may have exited between wait and kill. Confirm below.
        if self._process.poll() is None:
            cleanup = CameraError("CLOSE_FAILED", "未能确认海康相机进程已退出")
            if isinstance(primary, CameraError):
                # A failed open must also prevent retry while its owner may be alive.
                failure = CameraError(primary.code, f"{primary}。{cleanup}")
                failure.close_error = primary.close_error or cleanup
                raise failure from primary
            raise cleanup

    def read(self, timeout_ms):
        return self._call("read", timeout_ms=timeout_ms)["frames"]

    def close(self):
        sdk_error = None
        try:
            if not self._reader.closed and self._transport_error is None and self._process.poll() is None:
                self._call("close")
        except CameraError as exc:
            # Only a lost transport can be resolved by reaping the sole handle
            # owner. A real SDK STOP/CLOSE rejection must reach the session.
            if self._transport_error is None:
                sdk_error = exc
                raise
        finally:
            self.finish(sdk_error)


class HikrobotSDK:
    def __init__(self, settings):
        self.settings = settings

    def enumerate(self):
        worker = _Worker()
        try:
            reply = worker._call("enumerate", settings=self.settings)
            return [Device(**device) for device in reply["devices"]]
        finally:
            worker.finish()

    def open(self, serial_number):
        worker = _Worker()
        try:
            channels = worker._call("open", settings=self.settings, serial=serial_number)["channels"]
            worker.channels = frozenset(channels) if channels else None
            return worker
        except BaseException as exc:
            worker.finish(exc)
            raise


if __name__ == "__main__":
    _child()
