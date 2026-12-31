"""Run the real camera subprocess and adapter against a temporary Python-only SDK."""

from contextlib import closing
import os
import signal
import sys
from unittest.mock import patch

import pytest

from dobot.cra import camera_worker
from dobot.cra.camera_codec import RawFrame
from dobot.cra.hikrobot_camera import CameraError, Device


_SDK_ENV = {"MV3D_RGBD_SDK_PATH", "MV3D_RGBD_COMMON_RUNENV", "MVCAM_COMMON_RUNENV"}
_DEFINITIONS = r"""
import ctypes as ct
from types import SimpleNamespace

DeviceType_USB, ImageType_RGB8_Planar, ImageType_Depth = 2, 3, 4

class Device(ct.Structure):
    _fields_ = [("chModelName", ct.c_char * 32), ("chSerialNumber", ct.c_char * 32)]

class MV3D_RGBD_DEVICE_INFO_LIST:
    DeviceInfo = (Device * 2)(Device(b"MV-DB02SNU", b"A"), Device(b"MV-DB02SNU", b"B"))

def image(kind, data):
    return SimpleNamespace(enImageType=kind, nWidth=640, nHeight=480,
                           nDataLen=len(data), pData=data)

class MV3D_RGBD_FRAME_DATA(ct.Structure):
    stImageData = (image(ImageType_RGB8_Planar, bytes(range(256)) * 3600),
                   image(ImageType_Depth, b"\x00\x00\x34\x12\xff\xff\x01\x00" * 76800))
    nImageCount = len(stImageData)
"""

_API = r"""
import ctypes as ct
import os
from pathlib import Path
import signal
import sys
import time

root = Path(__file__).parents[2]
assert sys.flags.isolated and not sys.flags.no_site and sys.dont_write_bytecode
assert sys.flags.no_user_site
assert "PYTHONPATH" not in os.environ
assert "CAMERA_TEST_PARENT_ONLY" not in os.environ
assert os.environ["MV3D_RGBD_SDK_PATH"] == str(root / "Mv3dRgbdSDK")
assert os.environ["MV3D_RGBD_COMMON_RUNENV"] == str(root / "Mv3dRgbdSDK/lib")
assert os.environ["MVCAM_COMMON_RUNENV"] == str(root / "MVS/lib")
assert os.environ["LD_LIBRARY_PATH"].split(":") == [
    str(root / "Mv3dRgbdSDK/lib/aarch64"), str(root / "MVS/lib/aarch64")]

class Mv3dRgbd:
    @staticmethod
    def MV3D_RGBD_GetDeviceNumber(kind, count):
        ct.cast(count, ct.POINTER(ct.c_uint))[0] = 2
        return 0

    @staticmethod
    def MV3D_RGBD_GetDeviceList(kind, items, capacity, count):
        return 0  # DeviceInfo already holds both entries.

    def MV3D_RGBD_OpenDevice(self, info):
        self.failed = info.contents.chSerialNumber == b"B"
        return 0

    def MV3D_RGBD_Start(self):
        return 0x80060005 if self.failed else 0

    def MV3D_RGBD_FetchFrame(self, target, timeout_ms):
        # Distinct requests exercise native return codes and lost workers.
        if timeout_ms == 11:
            os.write(2, b"private SDK diagnostic\n")
            os.close(int(sys.argv[1]))  # EOF arrives before the exit status.
            time.sleep(.025)
            os._exit(17)
        if timeout_ms == 12:
            time.sleep(30)
        if timeout_ms == 15:
            os.kill(os.getpid(), signal.SIGTERM)
        return {13: 0x80060006, 14: 0x8006000A}.get(timeout_ms, 0)

    def MV3D_RGBD_Stop(self):
        self.stopped = True
        return 0

    def MV3D_RGBD_CloseDevice(self):
        if self.failed:
            return 1
        assert self.stopped
        with (root / "closed").open("a") as trace:
            trace.write(f"{os.getpid()}\n")
        return 0
"""


@pytest.fixture
def sdk(tmp_path, monkeypatch):
    monkeypatch.setattr(camera_worker, "RUNTIME", tmp_path)
    monkeypatch.setenv("CAMERA_TEST_PARENT_ONLY", "marker")
    monkeypatch.setenv("PYTHONPATH", str(tmp_path / "parent-only"))
    monkeypatch.setenv("LD_LIBRARY_PATH", "/parent-only")
    for key in _SDK_ENV:
        monkeypatch.delenv(key, raising=False)
    package = tmp_path / "python/Mv3dRgbdImport"
    package.mkdir(parents=True)
    (package / "__init__.py").touch()
    (package / "Mv3dRgbdDefine.py").write_text(_DEFINITIONS)
    (package / "Mv3dRgbdApi.py").write_text(_API)
    yield camera_worker.HikrobotSDK({"mode_channels": ["rgb", "depth"],
                                     "depth_scale_m": .0005, "depth_invalid_values": [0, 65535]})
    assert _SDK_ENV.isdisjoint(os.environ)
    assert os.environ["LD_LIBRARY_PATH"] == "/parent-only"
    assert str(tmp_path / "python") not in sys.path


def test_child_sdk_roundtrip_and_reopen(sdk, tmp_path):
    assert sdk.enumerate() == [Device("A"), Device("B")]
    pids = []
    for _ in range(2):
        with closing(sdk.open("A")) as stream:
            pids.append(str(stream._process.pid))
            assert _SDK_ENV.isdisjoint(os.environ)
            assert stream.channels == {"rgb", "depth"}
            assert stream.read(13) == {}
            with pytest.raises(CameraError) as error:
                stream.read(14)
            assert error.value.code == "FRAME_INVALID"
            assert stream.read(200) == {
                "rgb": RawFrame(bytes(range(256)) * 3600, 640, 480, "rgb8_planar"),
                "depth": RawFrame(b"\0\0\x34\x12\xff\xff\x01\0" * 76800, 640, 480, "16UC1",
                                  depth_scale_m=.0005, invalid_values=(0, 65535)),
            }
        stream.close()
        assert stream._process.returncode == 0
    assert (tmp_path / "closed").read_text().splitlines() == pids


def test_channel_error_and_failed_start_cleanup(sdk):
    with closing(camera_worker.HikrobotSDK({}).open("A")) as stream:
        assert stream.channels is None
        frames = stream.read(200)
        assert isinstance(frames["rgb"], RawFrame)
        assert frames["depth"].code == "DEPTH_UNIT_UNKNOWN"
    with pytest.raises(CameraError) as error:
        sdk.open("B")
    assert error.value.code == "START_FAILED" and "0x80060005" in str(error.value)
    assert error.value.close_error.code == "CLOSE_FAILED"


def test_stop_and_close_diagnostics_survive_child_protocol(sdk, tmp_path):
    binding = tmp_path / "python/Mv3dRgbdImport/Mv3dRgbdApi.py"
    binding.write_text(_API + """
class Mv3dRgbd(Mv3dRgbd):
    def MV3D_RGBD_Stop(self):
        super().MV3D_RGBD_Stop()
        return 0x8006000D

    def MV3D_RGBD_CloseDevice(self):
        super().MV3D_RGBD_CloseDevice()
        raise OSError("private SDK details")
""")
    stream = sdk.open("A")
    with pytest.raises(CameraError, match="STOP.*0x8006000D.*CLOSE.*OSError") as error:
        stream.close()
    stream.close()
    assert error.value.code == "DEVICE_OFFLINE"
    assert error.value.close_error.code == "CLOSE_FAILED"
    assert str(error.value).count(str(error.value.close_error)) == 1
    assert "private" not in str(error.value)
    assert (tmp_path / "closed").read_text().splitlines() == [str(stream._process.pid)]
    assert stream._process.returncode == 0


@pytest.mark.parametrize("request_ms,detail", [
    (11, "退出码 17"),
    (12, "通信超时"),
    (15, f"终止信号 {int(signal.SIGTERM)}"),
], ids=["eof-before-exit", "timeout", "signal"])
def test_lost_worker_is_reaped(sdk, monkeypatch, capfd, request_ms, detail):
    monkeypatch.setattr(camera_worker, "_IO_TIMEOUT", 1.)
    stream = sdk.open("A")
    try:
        with patch.object(stream._process, "wait", wraps=stream._process.wait) as wait:
            with pytest.raises(CameraError, match=detail) as error:
                stream.read(request_ms)
            if request_ms == 12:
                wait.assert_not_called()
        assert error.value.code == "READ_FAILED"
        assert "private" not in str(error.value)
    finally:
        with pytest.raises(CameraError, match=detail) as cleanup:
            stream.close()
        assert cleanup.value.code == "CLOSE_FAILED"
    assert "private" not in str(cleanup.value) and "private" not in capfd.readouterr().err
    assert stream._reader.closed and stream._sock.fileno() == -1
    if request_ms == 11:
        assert stream._process.returncode == 17
    elif request_ms == 15:
        assert stream._process.returncode == -signal.SIGTERM
    else:
        assert stream._process.returncode < 0  # Hung subprocess was terminated and reaped.


def test_missing_runtime_is_diagnostic(tmp_path, monkeypatch):
    monkeypatch.setattr(camera_worker, "RUNTIME", tmp_path)
    with pytest.raises(CameraError) as error:
        camera_worker.HikrobotSDK({}).enumerate()
    assert error.value.code == "SDK_MISSING"


def test_installed_dependency_importable_in_isolated_child(sdk, tmp_path):
    binding = tmp_path / "python/Mv3dRgbdImport/Mv3dRgbdApi.py"
    binding.write_text("import numpy as np\nassert np.uint16(42) == 42\n" + _API)
    assert sdk.enumerate() == [Device("A"), Device("B")]


def test_missing_python_dependency_survives_child_protocol(sdk, tmp_path):
    binding = tmp_path / "python/Mv3dRgbdImport/Mv3dRgbdApi.py"
    binding.write_text("import absent_camera_binding_dependency\n")
    with pytest.raises(CameraError) as error:
        sdk.enumerate()
    assert error.value.code == "SDK_IMPORT_FAILED"
    assert "absent_camera_binding_dependency" in str(error.value)


def test_native_load_error_survives_child_protocol(sdk, tmp_path):
    binding = tmp_path / "python/Mv3dRgbdImport/Mv3dRgbdApi.py"
    binding.write_text("raise OSError('private library path')\n")
    with pytest.raises(CameraError) as error:
        sdk.enumerate()
    assert error.value.code == "SDK_LOAD_FAILED"
    assert "private library path" not in str(error.value)


def test_missing_definitions_identifies_binding(sdk, tmp_path):
    (tmp_path / "python/Mv3dRgbdImport/Mv3dRgbdDefine.py").unlink()
    with pytest.raises(CameraError) as error:
        sdk.enumerate()
    assert error.value.code == "SDK_IMPORT_FAILED"
    assert "Mv3dRgbdImport.Mv3dRgbdDefine" in str(error.value)
