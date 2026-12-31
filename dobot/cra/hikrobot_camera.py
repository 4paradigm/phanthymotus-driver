"""Hikrobot RGB-D Python binding adapter. No SDK import or hardware I/O at import time."""

from __future__ import annotations

from collections import Counter
import ctypes as ct
from dataclasses import dataclass
import math
from urllib.parse import quote

if __package__:
    from .camera_codec import RawFrame
else:
    from camera_codec import RawFrame


MODEL = "MV-DB02SNU"
_ZERO_INVALID_FIRMWARE = "V2.5.1 250228 1488529"
_LOAD_HINT = "请核对 ARM64 版 libMv3dRgbd.so、MVS 依赖库及动态库搜索路径"
_LEGACY_ERRORS = {
    0x80060005: "MV3D_RGBD_E_RESOURCE",
    0x80060006: "MV3D_RGBD_E_NODATA",
    0x8006000A: "MV3D_RGBD_E_ABNORMAL_IMAGE",
    0x8006000B: "MV3D_RGBD_E_LOAD_LIBRARY",
    0x8006000D: "MV3D_RGBD_E_DEVICE_OFFLINE",
    0x8006000E: "MV3D_RGBD_E_ACCESS_DENIED",
}


class CameraError(Exception):
    def __init__(self, code, message, *, close_error=None):
        if close_error is not None:
            message += f"。清理设备时也发生错误（{close_error}）"
        super().__init__(message)
        self.code = code
        self.close_error = close_error


@dataclass(frozen=True)
class Device:
    serial_number: str
    name: str = "Hikrobot " + MODEL
    usb_type: str = "unknown"

    @property
    def path(self):
        return "hikrobot://" + quote(self.serial_number, safe="")

    def describe(self):
        return {"name": self.name, "path": self.path, "serial_number": self.serial_number,
                "usb_type": self.usb_type}


def _error_name(defs, rc):
    # A newer SDK may reassign an old number to an entirely different error.
    for name, value in vars(defs).items():
        if name.startswith("MV3D_RGBD_E_") and isinstance(value, int) and value & 0xffffffff == rc:
            return name
    legacy = _LEGACY_ERRORS.get(rc)
    if legacy and not isinstance(getattr(defs, legacy, None), int):
        return legacy


def _check(defs, rc, operation):
    """Return False only when a fetch completed without a new frame."""
    if not rc:
        return True
    rc &= 0xffffffff
    name = _error_name(defs, rc)
    if operation == "READ" and name == "MV3D_RGBD_E_NODATA":
        return False
    code = {
        "MV3D_RGBD_E_ABNORMAL_IMAGE": "FRAME_INVALID",
        "MV3D_RGBD_E_LOAD_LIBRARY": "SDK_LOAD_FAILED",
        "MV3D_RGBD_E_DEVICE_OFFLINE": "DEVICE_OFFLINE",
        "MV3D_RGBD_E_ACCESS_DENIED": "ACCESS_DENIED",
    }.get(name, operation + "_FAILED")
    message = f"海康 RGB-D SDK {operation} 失败 (0x{rc:08X})"
    if name:
        message += f" [{name}]"
    if operation == "START" and name == "MV3D_RGBD_E_RESOURCE":
        message += "，请检查 USB 传输资源，并核对 SDK 的 [U3V] TransferWays=1 设置"
    if code == "SDK_LOAD_FAILED":
        message += "，" + _LOAD_HINT
    raise CameraError(code, message)


def _text(field):
    return bytes(field).split(b"\0", 1)[0].decode("utf-8", errors="strict").strip()


def _usb_type(defs, entry):
    """Report the SDK's protocol descriptor, never infer link speed from the model."""
    if getattr(entry, "enDeviceType", None) != defs.DeviceType_USB:
        return "unknown"
    try:
        protocol = entry.SpecialInfo.stUsbInfo.enUsbProtocol
    except AttributeError:
        return "unknown"
    if protocol is not None:
        if protocol == getattr(defs, "UsbProtocol_USB2", None):
            return "2.0"
        if protocol == getattr(defs, "UsbProtocol_USB3", None):
            return "3.0"
    return "unknown"


def _close_device(defs, camera, primary=None):
    """Keep a preceding START or STOP failure when releasing the handle also fails."""
    try:
        _check(defs, camera.MV3D_RGBD_CloseDevice(), "CLOSE")
    except (Exception, SystemExit) as cleanup:
        if not isinstance(cleanup, CameraError):
            cleanup = CameraError("CLOSE_FAILED", f"SDK CLOSE 异常 ({type(cleanup).__name__})")
        if primary is not None:
            raise CameraError(primary.code, str(primary), close_error=cleanup) from primary
        raise cleanup from None


class HikrobotSDK:
    """Use the vendor-supplied structures, never an inferred native ABI."""

    def __init__(self, settings):
        self.settings = settings

    @staticmethod
    def _bindings():
        try:
            import Mv3dRgbdImport.Mv3dRgbdDefine as defs
            from Mv3dRgbdImport.Mv3dRgbdApi import Mv3dRgbd
        except (ImportError, SyntaxError) as exc:
            name = getattr(exc, "name", None)
            if not (isinstance(name, str) and len(name) <= 96 and name.isascii()
                    and all(part.isidentifier() for part in name.split("."))):
                name = None
            module = f" {name}" if name else ""
            raise CameraError("SDK_IMPORT_FAILED",
                              f"无法导入海康 RGB-D SDK 的 Python 模块{module}，请核对绑定文件和依赖模块") from exc
        except (OSError, SystemExit) as exc:
            raise CameraError("SDK_LOAD_FAILED", f"海康 RGB-D SDK 动态库加载失败，{_LOAD_HINT}") from exc
        return Mv3dRgbd, defs

    def _scan(self):
        api, defs = self._bindings()
        count = ct.c_uint()
        _check(defs, api.MV3D_RGBD_GetDeviceNumber(defs.DeviceType_USB, ct.byref(count)), "ENUM")
        if not count.value:
            return api, defs, {}
        entries = defs.MV3D_RGBD_DEVICE_INFO_LIST().DeviceInfo
        if count.value > len(entries):
            raise CameraError("ENUM_FAILED", "设备数超过 SDK 列表容量")
        _check(defs, api.MV3D_RGBD_GetDeviceList(defs.DeviceType_USB, ct.pointer(entries[0]),
                                                len(entries), ct.byref(count)), "ENUM")
        if count.value > len(entries):
            raise CameraError("ENUM_FAILED", "设备列表在枚举期间发生变化")
        found = []
        for i in range(count.value):
            entry = entries[i]
            if _text(entry.chModelName) not in (MODEL, "Hikrobot " + MODEL):
                continue
            serial = _text(entry.chSerialNumber)
            if serial:
                found.append((serial, entry))
        counts = Counter(sn for sn, _ in found)
        return api, defs, {sn: entry for sn, entry in found if counts[sn] == 1}

    def enumerate(self):
        _, defs, entries = self._scan()
        return [Device(sn, usb_type=_usb_type(defs, entry)) for sn, entry in sorted(entries.items())]

    def open(self, serial_number):
        # Re-resolve the serial on every open. USB indexes can change on reconnect.
        api, defs, entries = self._scan()
        if serial_number not in entries:
            raise CameraError("DEVICE_OFFLINE", "未找到唯一匹配的海康相机")
        camera = api()
        _check(defs, camera.MV3D_RGBD_OpenDevice(ct.pointer(entries[serial_number])), "OPEN")
        try:
            stream = _Stream(camera, defs, self.settings, entries[serial_number])
            _check(defs, camera.MV3D_RGBD_Start(), "START")
            return stream
        except (Exception, SystemExit) as startup:
            if not isinstance(startup, CameraError):
                startup = CameraError("OPEN_FAILED", f"相机启动异常 ({type(startup).__name__})")
            _close_device(defs, camera, startup)
            raise startup from None


class _Stream:
    """One owner thread, native mode left intact. Copy before the next fetch."""

    def __init__(self, camera, defs, settings, device):
        self.camera = camera
        self.defs = defs
        self.settings = dict(settings)  # Never reuse a device's ZUnit on another open.
        self._sequence = {}
        # Optional confirmed mode, not a request to restart or change the device.
        mode = settings.get("mode_channels")
        if mode is not None and (not isinstance(mode, list) or not mode or
                                 any(ch not in ("rgb", "depth") for ch in mode)):
            raise CameraError("MODE_CONFLICT", "请检查配置文件中的相机模式")
        self.channels = frozenset(mode) if mode else None
        self._depth_hint = None
        if self.channels is None or "depth" in self.channels:
            self._depth_hint = self._resolve_depth(device)

    @staticmethod
    def _firmware(device):
        # Only expose a bounded, printable version string from USB metadata.
        try:
            version = bytes(device.chDeviceVersion).split(b"\0", 1)[0].decode("ascii")
        except (AttributeError, TypeError, ValueError):
            return "未知"
        if not version.strip() or len(version) > 64 or any(
                not (c.isalnum() or c in " ._+-") for c in version):
            return "未知"
        return version

    def _resolve_depth(self, device):
        need_scale = self.settings.get("depth_scale_m") is None
        need_invalid = self.settings.get("depth_invalid_values") is None
        if not (need_scale or need_invalid):
            return
        try:
            param = self.defs.MV3D_RGBD_PARAM()
            rc = self.camera.MV3D_RGBD_GetParam("ZUnit", ct.pointer(param))
            if rc:
                return f"ZUnit 读取失败 (0x{rc & 0xffffffff:08X})"
            if param.enParamType != self.defs.ParamType_Float:
                return "ZUnit 返回类型异常，预期浮点数"
            mm = param.ParamInfo.stFloatParam.fCurValue
            # Guard against metres or micrometres reported as millimetres.
            if not 0.1 <= mm <= 100.0:
                return "ZUnit 超出自动识别范围（0.1 至 100 毫米）"
        except Exception:
            # Optional SDK query. Keep RGB usable and reject unresolved C16 in _copy.
            return "ZUnit 读取失败"
        if need_scale:
            self.settings["depth_scale_m"] = mm / 1000
        if need_invalid:
            firmware = self._firmware(device)
            if firmware != _ZERO_INVALID_FIRMWARE:
                return f"固件版本 {firmware} 的深度无效码尚未确认"
            self.settings["depth_invalid_values"] = [0]

    def close(self):
        camera, self.camera = self.camera, None
        if camera is None:
            return
        failure = None
        try:
            _check(self.defs, camera.MV3D_RGBD_Stop(), "STOP")
        except CameraError as exc:
            failure = exc
        except (Exception, SystemExit) as exc:
            failure = CameraError("STOP_FAILED", f"SDK STOP 异常 ({type(exc).__name__})")
        finally:
            _close_device(self.defs, camera, failure)
        if failure is not None:
            raise failure

    def _format(self, kind):
        for symbol, fmt in (
            ("ImageType_Depth", "16UC1"),
            ("ImageType_Jpeg", "jpeg"),
            ("ImageType_RGB8_Planar", "rgb8_planar"),
            ("ImageType_YUV422", "yuv422"),
            ("ImageType_YUV420SP_NV12", "nv12"),
            ("ImageType_YUV420SP_NV21", "nv21"),
        ):
            value = getattr(self.defs, symbol, None)
            if value is not None and (int(value) & 0xffffffff) == (kind & 0xffffffff):
                return fmt
        return None  # Ignore IR, point clouds and unknown pixel types.

    def _copy(self, image, fmt):
        if fmt in ("nv12", "nv21"):
            raise CameraError("COLOR_FORMAT_UNKNOWN", f"{fmt.upper()} 尚未验证，请使用 RGB8 Planar")
        width, height, size = image.nWidth, image.nHeight, image.nDataLen
        if not (0 < width <= 8192 and 0 < height <= 8192 and
                0 < size <= 64 * 1024**2 and image.pData):
            raise CameraError("FRAME_INVALID", "无效的图像尺寸或缓冲区")
        pixels = width * height
        expected = {"16UC1": pixels * 2, "rgb8_planar": pixels * 3, "yuv422": pixels * 2}
        if fmt in expected and size != expected[fmt]:
            raise CameraError("FRAME_INVALID", "请核对像素格式、行跨度和缓冲区长度")
        if fmt == "yuv422":
            fmt = self.settings.get("yuv422_order")
            if fmt not in ("yuyv", "uyvy"):
                raise CameraError("COLOR_FORMAT_UNKNOWN", "请先确认 YUV422 字节顺序")
        scale, invalid = None, ()
        if fmt == "16UC1":
            scale = self.settings.get("depth_scale_m")
            invalid = self.settings.get("depth_invalid_values")
            if not (type(scale) in (int, float) and math.isfinite(scale) and scale > 0):
                reason = self._depth_hint if scale is None else None
                raise CameraError("DEPTH_UNIT_UNKNOWN",
                                  f"{reason or '深度比例无效'}，请核对 depth_scale_m（米/单位）")
            if not (isinstance(invalid, (list, tuple))
                    and all(type(i) is int and 0 <= i <= 65535 for i in invalid)):
                raise CameraError("DEPTH_UNIT_UNKNOWN",
                                  f"{self._depth_hint or '深度无效码配置错误'}，请核对 depth_invalid_values")
        return RawFrame(ct.string_at(image.pData, size), width, height, fmt,
                        depth_scale_m=scale, invalid_values=tuple(invalid))

    def read(self, timeout_ms):
        batch = self.defs.MV3D_RGBD_FRAME_DATA()
        rc = self.camera.MV3D_RGBD_FetchFrame(ct.pointer(batch), timeout_ms)
        if not _check(self.defs, rc, "READ"):
            return {}
        if getattr(batch, "nValidInfo", 0) or not 0 <= batch.nImageCount <= len(batch.stImageData):
            raise CameraError("FRAME_INVALID", "海康复合帧不完整")
        result, candidates = {}, {}
        for i in range(batch.nImageCount):
            image = batch.stImageData[i]
            fmt = self._format(image.enImageType)
            if not fmt:
                continue
            channel = "depth" if fmt == "16UC1" else "rgb"
            if channel in candidates:
                result[channel] = CameraError("MODE_CONFLICT", "同一通道存在多个候选流，请核对设备模式")
            candidates[channel] = image, fmt
        for channel, (image, fmt) in candidates.items():
            if channel in result:
                continue
            number = getattr(image, "nFrameNum", None)
            # Some modes do not populate a sequence number. Zero alone is
            # insufficient evidence that the SDK returned a duplicate frame.
            if number and number == self._sequence.get(channel):
                continue
            try:
                result[channel] = self._copy(image, fmt)
                self._sequence[channel] = number
            except CameraError as exc:
                result[channel] = exc
        return result
