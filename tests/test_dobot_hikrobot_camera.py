"""Exercise the Mv3dRgbdImport adapter without a vendor library, USB or ROS."""
from contextlib import closing
import ctypes as ct
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

import pytest

from dobot.cra.hikrobot_camera import CameraError, HikrobotSDK


MODEL = b"MV-DB02SNU"
FIRMWARE = b"V2.5.1 250228 1488529"
SETTINGS = {"depth_scale_m": .001, "depth_invalid_values": [0], "yuv422_order": "yuyv"}
DEPTH = 0x011000B8
YUV422 = 0x02100032
NV12 = 0x020C8001
NV21 = 0x020C8002
PLANAR = 0x02180021
MONO8 = 0x01080001
NO_DATA = 0x80060006
OFFLINE = 0x8006000D
DENIED = 0x8006000E


# These emulate Python attributes and pointer ownership, not the native ABI.
class DeviceInfo(ct.Structure):
    _fields_ = [("chModelName", ct.c_char * 64), ("chSerialNumber", ct.c_char * 64),
                ("chDeviceVersion", ct.c_char * 32)]


class FloatParam(ct.Structure):
    _fields_ = [("fCurValue", ct.c_float)]


class ParamInfo(ct.Union):
    _fields_ = [("stFloatParam", FloatParam)]


class Param(ct.Structure):
    _fields_ = [("enParamType", ct.c_int), ("ParamInfo", ParamInfo)]


class DeviceList(ct.Structure):
    _fields_ = [("DeviceInfo", DeviceInfo * 8)]


class ImageData(ct.Structure):
    _fields_ = [
        ("enImageType", ct.c_uint), ("nWidth", ct.c_uint), ("nHeight", ct.c_uint),
        ("nDataLen", ct.c_uint), ("pData", ct.POINTER(ct.c_ubyte)),
        ("nFrameNum", ct.c_uint),
    ]


class FrameData(ct.Structure):
    _fields_ = [
        ("nImageCount", ct.c_uint), ("stImageData", ImageData * 4),
        ("nValidInfo", ct.c_uint),
    ]


@pytest.fixture
def vendor(monkeypatch):
    package = ModuleType("Mv3dRgbdImport")
    api = ModuleType(package.__name__ + ".Mv3dRgbdApi")
    defs = ModuleType(package.__name__ + ".Mv3dRgbdDefine")
    defs.DeviceType_USB = 2
    defs.MV3D_RGBD_DEVICE_INFO_LIST = DeviceList
    defs.MV3D_RGBD_FRAME_DATA = FrameData
    defs.MV3D_RGBD_PARAM = Param
    defs.ParamType_Float = 3
    defs.ImageType_Depth = DEPTH
    defs.ImageType_YUV422 = YUV422
    defs.ImageType_RGB8_Planar = PLANAR
    defs.ImageType_Mono8 = MONO8
    defs.ImageType_Jpeg = 0x80180001
    defs.ImageType_YUV420SP_NV12 = NV12
    defs.ImageType_YUV420SP_NV21 = NV21
    defs.MV3D_RGBD_E_NODATA = NO_DATA
    defs.MV3D_RGBD_E_DEVICE_OFFLINE = OFFLINE
    defs.MV3D_RGBD_E_ACCESS_DENIED = DENIED
    state = SimpleNamespace(
        devices=[(MODEL, b"A"), (MODEL, b"B")], calls=[], images=[], buffers=[],
        open_rc=0, start_rc=0, stop_rc=0, close_rc=0, fetch_rc=0, sequence=0, frame_flags=0,
        zunit=1.0, param_type=defs.ParamType_Float, param_rc=0,
    )

    class Mv3dRgbd:
        @staticmethod
        def MV3D_RGBD_GetDeviceNumber(kind, count):
            assert kind == defs.DeviceType_USB
            ct.cast(count, ct.POINTER(ct.c_uint))[0] = len(state.devices)
            return 0

        @staticmethod
        def MV3D_RGBD_GetDeviceList(kind, items, capacity, count):
            assert kind == defs.DeviceType_USB and capacity <= 8
            for index, device in enumerate(state.devices[:capacity]):
                items[index] = DeviceInfo(*device)
            ct.cast(count, ct.POINTER(ct.c_uint))[0] = min(capacity, len(state.devices))
            return 0

        def MV3D_RGBD_OpenDevice(self, info):
            state.calls.append(("open", info.contents.chSerialNumber))
            return state.open_rc

        def MV3D_RGBD_GetParam(self, key, param):
            state.calls.append(("get", key))
            if isinstance(state.param_rc, Exception):
                raise state.param_rc
            param.contents.enParamType = state.param_type
            param.contents.ParamInfo.stFloatParam.fCurValue = state.zunit
            return state.param_rc

        def MV3D_RGBD_Start(self):
            state.calls.append("start")
            if isinstance(state.start_rc, BaseException):
                raise state.start_rc
            return state.start_rc

        def MV3D_RGBD_FetchFrame(self, target, timeout_ms):
            state.calls.append(("fetch", timeout_ms))
            if state.fetch_rc:
                return state.fetch_rc
            state.buffers.clear()
            frame = target.contents
            frame.nValidInfo = state.frame_flags
            frame.nImageCount = len(state.images)
            for i, (kind, data) in enumerate(state.images):
                buf = (ct.c_ubyte * len(data)).from_buffer_copy(data)
                state.buffers.append(buf)
                frame.stImageData[i] = ImageData(kind, 2, 2, len(data), buf, state.sequence)
            return 0

        def MV3D_RGBD_Stop(self):
            state.calls.append("stop")
            if isinstance(state.stop_rc, BaseException):
                raise state.stop_rc
            return state.stop_rc

        def MV3D_RGBD_CloseDevice(self):
            state.calls.append("close")
            if isinstance(state.close_rc, BaseException):
                raise state.close_rc
            return state.close_rc

    api.Mv3dRgbd = Mv3dRgbd
    package.Mv3dRgbdApi = api
    package.Mv3dRgbdDefine = defs
    for module in (package, api, defs):
        monkeypatch.setitem(sys.modules, module.__name__, module)
    return state


def test_list_usb_targets_and_open_reordered_device_by_exact_serial(vendor):
    vendor.devices.extend([(b"Other", b"C"), (MODEL, b"")])
    sdk = HikrobotSDK(SETTINGS)
    devices = sdk.enumerate()
    assert {d.serial_number for d in devices} == {"A", "B"}
    assert all("MV-DB02SNU" in d.name for d in devices)
    assert all(d.usb_type == "unknown" for d in devices)  # Older binding without USB information.
    assert not vendor.calls
    vendor.devices.reverse()
    stream = sdk.open("B")
    stream.close()
    stream.close()
    assert vendor.calls == [("open", b"B"), "start", "stop", "close"]


def test_enumeration_maps_usb_descriptors_by_symbol_and_serial(monkeypatch):
    sdk = HikrobotSDK(SETTINGS)
    defs = SimpleNamespace(DeviceType_USB=2, UsbProtocol_USB2=42, UsbProtocol_USB3=43)

    def entry(protocol, kind=2):
        usb = SimpleNamespace(enUsbProtocol=protocol)
        return SimpleNamespace(enDeviceType=kind, SpecialInfo=SimpleNamespace(stUsbInfo=usb))

    entries = {"B": entry(43), "A": entry(42), "C": entry(99), "D": entry(43, kind=1),
               "E": SimpleNamespace(enDeviceType=2), "F": entry(None)}
    monkeypatch.setattr(sdk, "_scan", lambda: (None, defs, entries))
    assert [(d.serial_number, d.describe()["usb_type"]) for d in sdk.enumerate()] == [
        ("A", "2.0"), ("B", "3.0"), ("C", "unknown"), ("D", "unknown"),
        ("E", "unknown"), ("F", "unknown")]
    del defs.UsbProtocol_USB2
    assert [d.usb_type for d in sdk.enumerate()] == ["unknown", "3.0"] + ["unknown"] * 4


def test_unavailable_vendor_package_is_diagnostic(monkeypatch):
    monkeypatch.setitem(sys.modules, "Mv3dRgbdImport", None)
    with pytest.raises(CameraError) as error:
        HikrobotSDK({}).enumerate()
    assert error.value.code == "SDK_IMPORT_FAILED"


@pytest.mark.parametrize("failure,code,hint", [
    (ModuleNotFoundError("private", name="vendor.helpers"), "SDK_IMPORT_FAILED", "vendor.helpers"),
    (ImportError("private", name="Mv3dRgbdImport.Mv3dRgbdApi"), "SDK_IMPORT_FAILED", "Mv3dRgbdImport.Mv3dRgbdApi"),
    (ImportError("private", name="/private/path\nsecret"), "SDK_IMPORT_FAILED", "Python"),
    (ImportError("private", name="private" * 100), "SDK_IMPORT_FAILED", "Python"),
    (SyntaxError("private"), "SDK_IMPORT_FAILED", "Python"),
    (OSError("/opt/dobot-camera/private.so"), "SDK_LOAD_FAILED", "libMv3dRgbd.so"),
    (SystemExit("private"), "SDK_LOAD_FAILED", "ARM64"),
])
def test_binding_failures_only_expose_safe_module_names(failure, code, hint):
    with pytest.raises(CameraError) as error, patch("builtins.__import__", side_effect=failure):
        HikrobotSDK({}).enumerate()
    message = str(error.value)
    assert error.value.code == code and hint in message
    assert "private" not in message and "/opt/" not in message and "\n" not in message


def test_empty_scan_and_more_devices_than_sdk_capacity(vendor):
    sdk = HikrobotSDK(SETTINGS)
    vendor.devices = []
    assert sdk.enumerate() == []
    vendor.devices = [(MODEL, str(i).encode()) for i in range(9)]
    with pytest.raises(CameraError) as error:
        sdk.enumerate()
    assert error.value.code == "ENUM_FAILED"
    assert not vendor.calls


def test_no_fallback_to_another_device_when_serial_disappears(vendor):
    sdk = HikrobotSDK(SETTINGS)
    sdk.enumerate()
    vendor.devices = [(MODEL, b"B"), (b"Other", b"A")]
    with pytest.raises(CameraError) as error:
        sdk.open("A")
    assert error.value.code == "DEVICE_OFFLINE"
    assert not vendor.calls


def test_ambiguous_serial_never_opens_a_handle(vendor):
    vendor.devices.append((MODEL, b"A"))
    assert [d.serial_number for d in HikrobotSDK(SETTINGS).enumerate()] == ["B"]
    with pytest.raises(CameraError):
        HikrobotSDK(SETTINGS).open("A")
    assert not vendor.calls


def test_frame_types_not_positions_and_owned_data(vendor):
    vendor.sequence = 1
    rgb = bytes(range(8))
    depth = b"\x34\x12\x00\x00\xff\xff\x01\x00"
    vendor.images = [(YUV422, rgb), (MONO8, b"gray"), (DEPTH, depth)]
    with closing(HikrobotSDK(SETTINGS).open("A")) as stream:
        frames = stream.read(137)
        assert vendor.calls[-1] == ("fetch", 137)
        # The SDK may reuse its buffers immediately after this read.
        for buf in vendor.buffers:
            ct.memset(buf, 0, len(buf))
        assert frames.keys() == {"rgb", "depth"}
        color, z = frames["rgb"], frames["depth"]
        assert (color.pixel_format, color.data) == ("yuyv", rgb)
        assert (z.pixel_format, z.data, z.width, z.height) == ("16UC1", depth, 2, 2)
        assert z.depth_scale_m == .001 and tuple(z.invalid_values) == (0,)
        assert stream.read(40) == {}  # Neither channel has a fresh frame.
        vendor.sequence += 1
        vendor.images = [(DEPTH, depth), (PLANAR, bytes(12))]
        assert stream.read(40)["rgb"].pixel_format == "rgb8_planar"


def test_zero_frame_number_does_not_suppress_new_frames(vendor):
    vendor.sequence = 0
    vendor.images = [(DEPTH, bytes(8)), (PLANAR, bytes(12))]
    with closing(HikrobotSDK(SETTINGS).open("A")) as stream:
        assert set(stream.read(50)) == {"depth", "rgb"}
        vendor.images = [(DEPTH, b"\x01\x00" * 4), (PLANAR, b"\x80" * 12)]
        later = stream.read(50)
        assert later["depth"].data == b"\x01\x00" * 4
        assert later["rgb"].data == b"\x80" * 12
        vendor.sequence = 1
        assert set(stream.read(50)) == {"depth", "rgb"}
        assert stream.read(50) == {}


def test_no_assumed_depth_scale_or_yuv_byte_order(vendor):
    vendor.images = [(DEPTH, bytes(8)), (YUV422, bytes(8))]
    with closing(HikrobotSDK({}).open("A")) as stream:
        result = stream.read(50)
        assert result["depth"].code == "DEPTH_UNIT_UNKNOWN"
        assert result["rgb"].code == "COLOR_FORMAT_UNKNOWN"


@pytest.mark.parametrize("kind,name", [(NV12, "NV12"), (NV21, "NV21")])
def test_unverified_yuv420_rejected_without_discarding_depth(vendor, kind, name):
    vendor.sequence = 1
    vendor.images = [(kind, bytes(6)), (DEPTH, bytes(8))]
    with closing(HikrobotSDK(SETTINGS).open("A")) as stream:
        frames = stream.read(50)
        assert frames["rgb"].code == "COLOR_FORMAT_UNKNOWN"
        assert name in str(frames["rgb"])
        assert frames["depth"].data == bytes(8)
        # A rejected format must not consume the frame number for the RGB stream.
        vendor.images = [(PLANAR, bytes(12))]
        assert stream.read(50)["rgb"].pixel_format == "rgb8_planar"


@pytest.mark.parametrize("order", ["uyvy", "yuyv", None, "nv12"])
def test_yuv422_requires_explicit_byte_order(vendor, order):
    vendor.images = [(YUV422, bytes(8)), (DEPTH, bytes(8))]
    with closing(HikrobotSDK(dict(SETTINGS, yuv422_order=order)).open("A")) as stream:
        frames = stream.read(50)
        if order in ("uyvy", "yuyv"):
            assert frames["rgb"].pixel_format == order
        else:
            assert frames["rgb"].code == "COLOR_FORMAT_UNKNOWN"
        assert frames["depth"].pixel_format == "16UC1"


def test_read_device_zunit_before_start_on_every_open(vendor):
    vendor.devices = [(MODEL, b"A", FIRMWARE)]
    vendor.images = [(DEPTH, bytes(8))]
    settings = {"depth_scale_m": None, "depth_invalid_values": None}
    sdk = HikrobotSDK(settings)
    for mm in (1.0, 0.25, 0.1, 100.0):
        vendor.zunit = mm
        with closing(sdk.open("A")) as stream:
            assert vendor.calls[-3:] == [("open", b"A"), ("get", "ZUnit"), "start"]
            depth = stream.read(50)["depth"]
            assert depth.depth_scale_m == pytest.approx(mm / 1000)
            assert depth.invalid_values == (0,)
    assert settings == {"depth_scale_m": None, "depth_invalid_values": None}


def test_zunit_out_of_range_does_not_reuse_previous_scale_or_override_manual_profile(vendor):
    vendor.devices = [(MODEL, b"A", FIRMWARE)]
    vendor.images = [(DEPTH, bytes(8))]
    sdk = HikrobotSDK({"depth_invalid_values": [0]})
    with closing(sdk.open("A")) as stream:
        assert stream.read(50)["depth"].depth_scale_m == .001
    vendor.zunit = .001
    with closing(sdk.open("A")) as stream:
        assert stream.read(50)["depth"].code == "DEPTH_UNIT_UNKNOWN"
    with closing(HikrobotSDK(SETTINGS).open("A")) as stream:
        assert stream.read(50)["depth"].depth_scale_m == .001


@pytest.mark.parametrize("settings,firmware,scale,invalid", [
    ({"depth_scale_m": .002}, FIRMWARE, .002, (0,)),
    ({"depth_invalid_values": []}, FIRMWARE, .001, ()),
    ({"depth_invalid_values": [65535]}, b"other", .001, (65535,)),
])
def test_zunit_preserves_explicit_depth_settings(vendor, settings, firmware, scale, invalid):
    vendor.devices = [(MODEL, b"A", firmware)]
    vendor.images = [(DEPTH, bytes(8))]
    with closing(HikrobotSDK(settings).open("A")) as stream:
        depth = stream.read(50)["depth"]
        assert (depth.depth_scale_m, depth.invalid_values) == (scale, invalid)


@pytest.mark.parametrize("field,value", [
    ("zunit", .001), ("zunit", .099), ("zunit", 100.1), ("zunit", 1000),
    ("zunit", 0), ("zunit", -1), ("zunit", float("nan")), ("zunit", float("inf")),
    ("param_type", 1), ("param_rc", DENIED), ("param_rc", AttributeError("GetParam")),
])
def test_invalid_zunit_does_not_prevent_rgb(vendor, field, value):
    vendor.devices = [(MODEL, b"A", FIRMWARE)]
    setattr(vendor, field, value)
    vendor.images = [(DEPTH, bytes(8)), (PLANAR, bytes(12))]
    with closing(HikrobotSDK({}).open("A")) as stream:
        frames = stream.read(50)
        assert frames["depth"].code == "DEPTH_UNIT_UNKNOWN"
        message = str(frames["depth"])
        assert "ZUnit" in message and "depth_scale_m" in message
        assert "固件" not in message
        assert frames["rgb"].data == bytes(12)


@pytest.mark.parametrize("firmware,display", [
    (FIRMWARE + b"-other", "V2.5.1 250228 1488529-other"),
    (b"", "未知"), (b"\xff", "未知"), (b"bad\nlog", "未知"),
    (b"<tag>", "未知"), (FIRMWARE + b"\n", "未知"),
])
def test_missing_invalid_codes_identify_only_safe_firmware_versions(vendor, firmware, display):
    vendor.devices = [(MODEL, b"A", firmware)]
    vendor.images = [(DEPTH, bytes(8)), (PLANAR, bytes(12))]
    with closing(HikrobotSDK({}).open("A")) as stream:
        frames = stream.read(50)
        assert frames["depth"].code == "DEPTH_UNIT_UNKNOWN"
        message = str(frames["depth"])
        assert f"固件版本 {display}" in message and "depth_invalid_values" in message
        assert "ZUnit" not in message and "depth_scale_m" not in message
        assert "\n" not in message and "<tag>" not in message
        assert frames["rgb"].data == bytes(12)


def test_failed_zunit_cannot_infer_invalid_codes_even_with_manual_scale(vendor):
    vendor.devices = [(MODEL, b"A", FIRMWARE)]
    vendor.param_rc = ct.c_int32(DENIED).value
    vendor.images = [(DEPTH, bytes(8))]
    with closing(HikrobotSDK({"depth_scale_m": .001}).open("A")) as stream:
        error = stream.read(50)["depth"]
        assert error.code == "DEPTH_UNIT_UNKNOWN"
        assert "ZUnit" in str(error) and "0x8006000E" in str(error)
        assert "depth_invalid_values" in str(error) and "depth_scale_m" not in str(error)


@pytest.mark.parametrize("field,value", [("depth_scale_m", 0), ("depth_invalid_values", [65536])])
def test_invalid_manual_depth_setting_names_the_field(vendor, field, value):
    vendor.images = [(DEPTH, bytes(8))]
    with closing(HikrobotSDK({**SETTINGS, field: value}).open("A")) as stream:
        error = stream.read(50)["depth"]
        assert error.code == "DEPTH_UNIT_UNKNOWN" and field in str(error)
        assert "ZUnit" not in str(error) and "固件" not in str(error)
        assert ("get", "ZUnit") not in vendor.calls


@pytest.mark.parametrize("images,code", [
    ([(DEPTH, bytes(7))], "FRAME_INVALID"),
    ([(DEPTH, bytes(8)), (DEPTH, bytes(8))], "MODE_CONFLICT"),
])
def test_bad_depth_does_not_discard_color(vendor, images, code):
    vendor.images = images + [(PLANAR, bytes(12))]
    with closing(HikrobotSDK(SETTINGS).open("A")) as stream:
        result = stream.read(50)
        assert result["depth"].code == code
        assert result["rgb"].data == bytes(12)


def test_damaged_composite_frame_is_not_counted_as_new(vendor):
    vendor.images = [(DEPTH, bytes(8))]
    with closing(HikrobotSDK(SETTINGS).open("A")) as stream:
        vendor.frame_flags = 1
        with pytest.raises(CameraError) as error:
            stream.read(50)
        assert error.value.code == "FRAME_INVALID"
        vendor.frame_flags = 0
        assert stream.read(50)["depth"].data == bytes(8)


def test_no_data_then_disconnect_and_close(vendor):
    with closing(HikrobotSDK(SETTINGS).open("A")) as stream:
        vendor.fetch_rc = ct.c_int32(NO_DATA).value
        assert stream.read(50) == {}
        vendor.fetch_rc = OFFLINE
        with pytest.raises(CameraError) as error:
            stream.read(50)
        assert error.value.code == "DEVICE_OFFLINE"
    assert vendor.calls[-2:] == ["stop", "close"]


@pytest.mark.parametrize("symbol,legacy,expected", [
    ("NODATA", NO_DATA, None),
    ("ABNORMAL_IMAGE", 0x8006000A, "FRAME_INVALID"),
    ("LOAD_LIBRARY", 0x8006000B, "SDK_LOAD_FAILED"),
    ("DEVICE_OFFLINE", OFFLINE, "DEVICE_OFFLINE"),
    ("ACCESS_DENIED", DENIED, "ACCESS_DENIED"),
])
@pytest.mark.parametrize("exported", [True, False], ids=["renumbered", "missing"])
def test_sdk_symbols_override_legacy_numbers(vendor, symbol, legacy, expected, exported):
    defs = sys.modules["Mv3dRgbdImport.Mv3dRgbdDefine"]
    name = "MV3D_RGBD_E_" + symbol
    if exported:
        setattr(defs, name, ct.c_int32(0x8100ABCD).value)
        vendor.fetch_rc = 0x8100ABCD
    else:
        vars(defs).pop(name, None)
        vendor.fetch_rc = ct.c_int32(legacy).value
    with closing(HikrobotSDK(SETTINGS).open("A")) as stream:
        if expected is None:
            assert stream.read(50) == {}
        else:
            with pytest.raises(CameraError, match=name) as error:
                stream.read(50)
            assert error.value.code == expected
            if expected == "SDK_LOAD_FAILED":
                assert "libMv3dRgbd.so" in str(error.value)


def test_old_number_never_masks_a_different_vendor_error(vendor):
    defs = sys.modules["Mv3dRgbdImport.Mv3dRgbdDefine"]
    defs.MV3D_RGBD_E_NODATA = 0x81000001
    defs.MV3D_RGBD_E_PARAMETER = 0x8006000A  # Old ABNORMAL_IMAGE, absent in these defs.
    with closing(HikrobotSDK(SETTINGS).open("A")) as stream:
        vendor.fetch_rc = NO_DATA
        with pytest.raises(CameraError) as moved:
            stream.read(50)
        assert moved.value.code == "READ_FAILED"
        vendor.fetch_rc = 0x8006000A
        with pytest.raises(CameraError, match="MV3D_RGBD_E_PARAMETER") as reassigned:
            stream.read(50)
        assert reassigned.value.code == "READ_FAILED"


def test_renumbered_resource_error_preserves_start_hint_and_cleanup_error(vendor):
    defs = sys.modules["Mv3dRgbdImport.Mv3dRgbdDefine"]
    defs.MV3D_RGBD_E_RESOURCE = 0x81000001
    defs.MV3D_RGBD_E_ACCESS_DENIED = 0x81000002
    vendor.start_rc = ct.c_int32(defs.MV3D_RGBD_E_RESOURCE).value
    vendor.close_rc = defs.MV3D_RGBD_E_ACCESS_DENIED
    with pytest.raises(CameraError, match="0x81000001.*TransferWays=1") as error:
        HikrobotSDK(SETTINGS).open("A")
    assert error.value.code == "START_FAILED"
    assert error.value.close_error.code == "ACCESS_DENIED"


def test_permission_error_does_not_start_stream(vendor):
    vendor.open_rc = ct.c_int32(DENIED).value
    with pytest.raises(CameraError) as error:
        HikrobotSDK(SETTINGS).open("A")
    assert error.value.code == "ACCESS_DENIED"
    assert "start" not in vendor.calls


def test_failed_start_closes_open_device(vendor):
    vendor.start_rc = OFFLINE
    with pytest.raises(CameraError):
        HikrobotSDK(SETTINGS).open("B")
    assert vendor.calls[-1] == "close"


def test_start_exception_is_sanitized_after_successful_cleanup(vendor):
    vendor.start_rc = RuntimeError("private SDK details")
    with pytest.raises(CameraError, match="RuntimeError") as error:
        HikrobotSDK(SETTINGS).open("A")
    assert error.value.code == "OPEN_FAILED" and "private" not in str(error.value)
    assert vendor.calls == [("open", b"A"), "start", "close"]


@pytest.mark.parametrize("stop,close,primary,secondary", [
    (OFFLINE, 0, "DEVICE_OFFLINE", None),
    (0, DENIED, "ACCESS_DENIED", None),
    (OFFLINE, DENIED, "DEVICE_OFFLINE", "ACCESS_DENIED"),
    (OSError("private stop"), 0, "STOP_FAILED", None),
    (0, RuntimeError("private close"), "CLOSE_FAILED", None),
    (SystemExit("private stop"), OSError("private close"), "STOP_FAILED", "CLOSE_FAILED"),
])
def test_stop_and_close_preserve_errors_and_release_exactly_once(vendor, stop, close, primary, secondary):
    vendor.stop_rc, vendor.close_rc = stop, close
    stream = HikrobotSDK(SETTINGS).open("A")
    with pytest.raises(CameraError) as error:
        stream.close()
    stream.close()
    assert vendor.calls == [("open", b"A"), "start", "stop", "close"]
    assert error.value.code == primary
    message = str(error.value)
    assert "private" not in message
    assert ("STOP" in message) == bool(stop)
    assert ("CLOSE" in message) == bool(close)
    if secondary:
        cleanup = error.value.close_error
        assert cleanup.code == secondary and message.count(str(cleanup)) == 1
        assert message.index("STOP") < message.index("CLOSE")
    else:
        assert error.value.close_error is None


def test_usb_resource_failure_has_actionable_start_error(vendor):
    vendor.start_rc = ct.c_int32(0x80060005).value
    with pytest.raises(CameraError, match="0x80060005.*USB.*TransferWays=1") as error:
        HikrobotSDK(SETTINGS).open("A")
    assert error.value.code == "START_FAILED"
    assert error.value.close_error is None
    assert vendor.calls[-1] == "close"


@pytest.mark.parametrize("start,close,primary,secondary,detail", [
    (0x80060005, OFFLINE, "START_FAILED", "DEVICE_OFFLINE", "0x8006000D"),
    (OFFLINE, DENIED, "DEVICE_OFFLINE", "ACCESS_DENIED", "0x8006000E"),
    (0x80060005, OSError(), "START_FAILED", "CLOSE_FAILED", "OSError"),
])
def test_failed_start_preserves_both_sdk_errors(vendor, start, close, primary, secondary, detail):
    vendor.start_rc = ct.c_int32(start).value
    vendor.close_rc = close
    with pytest.raises(CameraError) as error:
        HikrobotSDK(SETTINGS).open("A")
    assert error.value.code == primary
    assert error.value.close_error.code == secondary
    message = str(error.value)
    assert f"START 失败 (0x{start:08X})" in message
    if primary == "START_FAILED":
        assert "TransferWays=1" in message
    assert "CLOSE" in message and detail in message
    assert vendor.calls == [("open", b"A"), "start", "close"]


def test_duplicate_channel_cannot_bypass_ambiguity_check_with_old_frame_number(vendor):
    vendor.sequence = 1
    vendor.images = [(DEPTH, bytes(8))]
    with closing(HikrobotSDK(SETTINGS).open("A")) as stream:
        assert stream.read(50)["depth"].pixel_format == "16UC1"
        vendor.images *= 2
        assert stream.read(50)["depth"].code == "MODE_CONFLICT"


def test_confirmed_mode_and_invalid_setting_cleanup(vendor):
    with closing(HikrobotSDK({"mode_channels": ["rgb"]}).open("A")) as stream:
        assert stream.channels == {"rgb"}
    with pytest.raises(CameraError) as error:
        HikrobotSDK({"mode_channels": ["infrared"]}).open("A")
    assert error.value.code == "MODE_CONFLICT"
    assert vendor.calls[-2:] == [("open", b"A"), "close"]
