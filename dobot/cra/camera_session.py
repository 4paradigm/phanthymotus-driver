"""One grab loop and encoder per serial, one latest-frame mailbox per ROS topic."""

from __future__ import annotations

import errno
import logging
import threading
import time

if __package__:
    from .camera_codec import encode_frame
    from .hikrobot_camera import CameraError
else:
    from camera_codec import encode_frame
    from hikrobot_camera import CameraError


log = logging.getLogger(__name__)


def camera_error(exc, fallback):
    if isinstance(exc, CameraError):
        return exc
    if isinstance(exc, PermissionError):
        return CameraError("ACCESS_DENIED", "没有访问相机的权限，请核对设备访问规则")
    if isinstance(exc, OSError) and exc.errno == errno.EBUSY:
        return CameraError("DEVICE_BUSY", "相机被占用，请关闭独占设备的程序")
    if isinstance(exc, OSError) and exc.errno in (errno.ENODEV, errno.ENXIO):
        return CameraError("DEVICE_OFFLINE", "相机已断开，等待原设备接入")
    return CameraError(fallback, f"相机操作失败 ({type(exc).__name__})")


class Subscription:
    """A new object per start. Unsubscribed objects cannot accept late frames."""

    def __init__(self, channel, publisher, clock, startup_s, stale_s):
        self.channel = channel
        self._publisher = publisher
        self._clock = clock
        self._startup_s = startup_s
        self._stale_s = stale_s
        self._ready = threading.Condition()
        self._closed = False
        self._pending = None
        self._error = None
        self._epoch = 0
        self._requested = clock()
        self._last = self._first = None
        self._count = 0
        self._profile = {}
        self.thread = threading.Thread(target=self._publish, daemon=True, name="cra-camera-publish")
        self.thread.start()

    def offer(self, packet, captured):
        with self._ready:
            if self._closed or captured < self._requested:
                return
            self._pending = (self._epoch, packet, captured)
            self._ready.notify()

    def fail(self, error, *, expected_epoch=None):
        with self._ready:
            if self._closed or (expected_epoch is not None and self._epoch != expected_epoch):
                return
            self._error = error
            self._epoch += 1
            self._pending = None

    def reconnected(self):
        with self._ready:
            self._epoch += 1
            self._requested = self._clock()
            self._error = self._pending = self._last = self._first = None
            self._count = 0
            self._profile = {}

    def cancel(self):
        with self._ready:
            self._closed = True
            self._pending = None
            self._ready.notify()

    def _publish(self):
        try:
            while True:
                with self._ready:
                    self._ready.wait_for(lambda: self._closed or self._pending is not None)
                    if self._closed:
                        return
                    epoch, packet, captured = self._pending
                    self._pending = None
                if self._clock() - captured >= self._stale_s:
                    continue
                try:
                    self._publisher.publish(packet.data)
                except Exception as exc:
                    self.fail(camera_error(exc, "PUBLISH_FAILED"), expected_epoch=epoch)
                    continue
                with self._ready:
                    if self._closed or self._epoch != epoch:
                        continue
                    if self._clock() - captured >= self._stale_s:
                        self._error = CameraError("STREAM_STALLED", "发布返回时图像已过期")
                        continue
                    self._error = None
                    self._last = self._clock()
                    if self._first is None:
                        self._first = self._last
                    self._count += 1
                    self._profile = {
                        "width": packet.width, "height": packet.height,
                        "source_size": list(packet.source_size),
                        "preview_mapping": {
                            "method": "nearest" if self.channel == "depth" else "identity",
                            "content_xywh": list(packet.content_xywh),
                        },
                    }
        finally:
            self._publisher.close()

    def status(self):
        with self._ready:
            now = self._clock()
            age = None if self._last is None else max(0.0, now - self._last)
            error = self._error
            if error is None:
                if age is None and now - self._requested >= self._startup_s:
                    error = CameraError("FIRST_FRAME_TIMEOUT", "等待首帧超时，请核对相机输出模式")
                elif age is not None and age >= self._stale_s:
                    error = CameraError("STREAM_STALLED", "本通道图像已停止更新")
            state = "error" if error else ("starting" if age is None else "running")
            fps = None
            if state == "running" and self._last > self._first:
                fps = (self._count - 1) / (self._last - self._first)
            return {**self._profile, "state": state, "fresh": state == "running",
                    "error": str(error) if error else None,
                    "error_code": error.code if error else None,
                    "frames_published": self._count, "last_frame_age_s": age, "fps": fps}


class CameraSession:
    """No device call runs under a registry lock. Only this worker owns the handle."""

    def __init__(self, sdk, serial, clock, retry_s):
        self._sdk = sdk
        self._serial = serial
        self._clock = clock
        self._retry_s = retry_s
        self._lock = threading.Lock()
        self._ready = threading.Condition(self._lock)
        self._pending = {}
        self._epoch = 0
        self._last_encoded_epoch = None
        self._routes = set()
        self._stop = threading.Event()
        self._failure = None
        self._channels = None
        self.close_error = None
        self.thread = threading.Thread(target=self._run, daemon=True, name="cra-camera-capture")

    def add(self, route):
        with self._lock:
            if self._failure:
                raise self._failure
            if self._channels is not None and route.channel not in self._channels:
                raise CameraError("MODE_CONFLICT", "当前模式不支持新增通道，已有流保持不变")
            self._routes.add(route)

    def remove(self, route):
        with self._lock:
            self._routes.discard(route)
            if not self._routes:
                self._stop.set()
                self._ready.notify()
                return True
            return False

    def _snapshot(self):
        with self._lock:
            return tuple(self._routes)

    def _capture(self, stream):
        # Some backends expose the set of streams enabled in the current mode.
        # Never restart a working channel to probe or enable another one.
        enabled = getattr(stream, "channels", None)
        with self._lock:
            self._channels = enabled
            if self._failure:
                for route in self._routes:
                    route.reconnected()
            self._failure = None
        while not self._stop.is_set():
            targets = {}
            for route in self._snapshot():
                if enabled is not None and route.channel not in enabled:
                    route.fail(CameraError("MODE_CONFLICT", "设备当前模式不支持此通道"))
                else:
                    targets.setdefault(route.channel, []).append(route)
            captured = self._clock()
            try:
                batch = stream.read(200)
            except CameraError as exc:
                if exc.code != "FRAME_INVALID":
                    raise
                batch = {ch: exc for ch in targets}
            if self._stop.is_set():
                return
            if not batch:
                self._stop.wait(0.01)
                continue
            # read() returns owned bytes. Keep the readers from before the read:
            # a new subscriber must never inherit a prior subscription's frame.
            with self._ready:
                for channel, readers in targets.items():
                    if batch.get(channel) is not None:
                        self._pending[channel] = (batch[channel], readers, captured)
                if self._pending:
                    self._ready.notify()
            del batch

    def _encode(self):
        while not self._stop.is_set():
            self._encode_pending()

    def _encode_pending(self):
        # Limit raw image lifetimes to one batch, including during reconnects.
        with self._ready:
            self._ready.wait_for(lambda: self._stop.is_set() or self._pending)
            if self._stop.is_set():
                return
            epoch, work = self._epoch, self._pending
            self._pending = {}
        for channel, (frame, readers, captured) in work.items():
            error = None
            try:
                if isinstance(frame, CameraError):
                    raise frame
                packet = encode_frame(channel, frame)
            except Exception as exc:
                error = camera_error(exc, "FRAME_INVALID")
            with self._lock:
                if self._stop.is_set() or epoch != self._epoch:
                    break
                if error is None:
                    self._last_encoded_epoch = epoch
                for route in readers:
                    if error is not None:
                        route.fail(error)
                    else:
                        route.offer(packet, captured)

    def _run(self):
        encoder = threading.Thread(target=self._encode, daemon=True, name="cra-camera-encode")
        encoder.start()
        try:
            self._grab()
        finally:
            with self._ready:
                self._stop.set()
                self._pending.clear()
                self._ready.notify()
            encoder.join()

    def _grab(self):
        delay = self._retry_s
        last_error_code = None
        while not self._stop.is_set():
            stream = None
            try:
                stream = self._sdk.open(self._serial)
                self._capture(stream)
            except Exception as exc:
                error = camera_error(exc, "OPEN_FAILED" if stream is None else "READ_FAILED")
                # A failed Start can also fail to release its partial handle.
                # Surface the primary error but never reopen an unconfirmed handle.
                if error.close_error:
                    self.close_error = error.close_error
                with self._lock:
                    # Opening a handle alone does not prove that streaming recovered.
                    if self._last_encoded_epoch == self._epoch:
                        delay = self._retry_s
                        last_error_code = None
                    # Discard queued work and any late result from this handle.
                    self._epoch += 1
                    self._pending.clear()
                    self._failure = error
                    self._channels = None
                    targets = tuple(self._routes)
                if error.code != last_error_code:
                    log.warning("[ext_camera] %s failed: %s", "open" if stream is None else "read", error.code)
                    last_error_code = error.code
                for route in targets:
                    route.fail(error)
            finally:
                if stream is not None:
                    try:
                        stream.close()
                    except Exception as exc:
                        self.close_error = camera_error(exc, "CLOSE_FAILED")
                        with self._lock:
                            self._failure = self.close_error
                        for route in self._snapshot():
                            route.fail(self.close_error)
            if self.close_error:
                log.error("[ext_camera] close failed: %s", self.close_error.code)
                return
            if self._stop.is_set():
                return
            if self._failure.code not in ("DEVICE_OFFLINE", "READ_FAILED"):
                return  # Explicit stop/start after fixing permissions, mode, etc.
            if self._stop.wait(delay):
                return
            delay = min(8.0, 2 * delay)
