"""Offline staging with synthetic ARM64 file headers and inert SDK fixtures."""

import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys
from zipfile import ZipFile, ZipInfo

import pytest

from dobot.cra.camera_layout import RUNTIME, sdk_environment
from dobot.cra.deploy import stage_ext_camera_sdk as sdk


ELF = b"\x7fELF\x02\x01\x01".ljust(16, b"\0") + b"\x03\x00\xb7\x00" + bytes(44)
API = "Res/demo/python/Mv3dRgbdImport/Mv3dRgbdApi.py"
INI = "MVCC/Libs/aarch64/CommonParameters.ini"


@pytest.fixture
def members():
    files = {
        API: b'raise AssertionError("never import")\n# ' + sdk.OLD_PATH,
        API.replace("Api", "Define"): b'raise AssertionError("never import")',
        INI: b"\xef\xbb\xbf; USB\r\n[U3V]\r\nTransferSize=1048576\r\n[GIGE]\r\nTransferWays=7\r\n",
        "Libs/aarch64/Mv3dRgbdCfg.ini": b"[CameraConfig]\nBufferNode=5\n",
        "Libs/linux64/libMv3dRgbd.so": b"x86",
        "Libs/aarch64/../../escape.so": b"unsafe",
        "Libs/aarch64/setup.sh": b"exit 1",
        "MVCC/Libs/aarch64/MvProducerU3V.cti": ELF,
    }
    for lib in ("Mv3dRgbd.so", "Mv3dCalibUtil.so", "Mv3DDataProcess.so", "Mv3DDataProcess.so.1"):
        files["Libs/aarch64/lib" + lib] = ELF
    for lib in ("MvCameraControl.so.4", "MvCameraControlWrapper.so.2", "MvUsb3vTL.so.4",
                "MVGigEVisionSDK.so.4", "MediaProcess.so", "usb-1.0.so.0",
                "avutil.so", "swscale.so", "FormatConversion.so"):
        files["MVCC/Libs/aarch64/lib" + lib] = ELF
    return files


def make_zip(tmp_path, members):
    archive = tmp_path / "sdk.zip"
    with ZipFile(archive, "w") as z:
        for name, data in members.items():
            z.writestr(name, data)
    return archive


def test_stage_private_copy_with_relative_aliases_and_only_usb_change(tmp_path, members):
    archive = make_zip(tmp_path, members)
    output = tmp_path / "runtime"
    original = archive.read_bytes()
    sdk.main([str(archive), str(output)])
    assert archive.read_bytes() == original
    assert not list(tmp_path.rglob("escape.so")) and not list(output.rglob("*.sh"))
    assert (output / sdk.RGBD / "libMv3dRgbd.so").read_bytes() == ELF
    assert (output / sdk.RGBD / "Mv3dRgbdCfg.ini").read_bytes() == members["Libs/aarch64/Mv3dRgbdCfg.ini"]
    assert (output / sdk.PACKAGE / "Mv3dRgbdApi.py").read_bytes() == members[API].replace(
        sdk.OLD_PATH, sdk.NEW_PATH)
    mvs = output / sdk.MVS
    assert (mvs / "CommonParameters.ini").read_bytes() == members[INI].replace(
        b"[U3V]\r\n", b"[U3V]\r\nTransferWays=1\r\n")
    assert os.readlink(mvs / "libMvUsb3vTL.so") == "libMvUsb3vTL.so.4"
    assert (mvs / "MvProducerU3V.cti").read_bytes() == ELF
    with pytest.raises(FileExistsError):
        sdk.stage(archive, output)
    assert (mvs / "libMvUsb3vTL.so").read_bytes() == ELF


def test_stage_retains_only_the_known_optional_notice(tmp_path, members):
    members[sdk.NOTICE] = b"synthetic notice\r\n"
    members["Res/license/other.txt"] = b"ignore"
    members["Res/license/../" + Path(sdk.NOTICE).name] = b"ignore"
    output = tmp_path / "runtime"
    sdk.stage(make_zip(tmp_path, members), output)
    assert list(output.rglob("*.txt")) == [output / Path(sdk.NOTICE).name]
    assert (output / Path(sdk.NOTICE).name).read_bytes() == members[sdk.NOTICE]
    assert not output.stat().st_mode & 0o077


def test_reject_oversized_notice_and_clean_up(tmp_path, members):
    members[sdk.NOTICE] = b"X" * (sdk.NOTICE_LIMIT + 1)
    output = tmp_path / "runtime"
    with pytest.raises(ValueError, match="Oversized SDK notice"):
        sdk.stage(make_zip(tmp_path, members), output)
    assert not output.exists()


def test_standalone_script_stages_with_only_the_standard_library(tmp_path, members):
    script = tmp_path / "stage_ext_camera_sdk.py"
    shutil.copyfile(sdk.__file__, script)
    archive = make_zip(tmp_path, members)
    output = tmp_path / "runtime"
    result = subprocess.run(
        [sys.executable, "-IBS", str(script), str(archive), str(output)],
        cwd=tmp_path, check=True, capture_output=True, text=True, timeout=10, env={},
    )
    assert result.stdout.strip() == str(output.resolve())
    assert (output / sdk.RGBD / "libMv3dRgbd.so").read_bytes() == ELF
    assert not (output / Path(sdk.NOTICE).name).exists()
    assert sdk._staged_runtime(output.resolve()) is None


def test_existing_u3v_parameter_is_replaced_not_duplicated():
    data = b"[U3V]\nTransferWays = 5\nTransferSize=1024\n"
    assert sdk._usb_config(data) == b"[U3V]\nTransferWays=1\nTransferSize=1024\n"


@pytest.mark.parametrize("member,bad", [
    (API, b"unknown loader"),
    (sdk.NOTICE, b""),
    (INI, b"[GIGE]\n"),
    (INI, b"[U3V]\n[U3V]\n"),
    ("Libs/aarch64/libMv3dRgbd.so", ELF[:18] + b"\x3e\x00" + ELF[20:]),
    ("MVCC/Libs/aarch64/MvProducerU3V.cti", b"MZ"),
    ("MVCC/Libs/aarch64/libMvUsb3vTL.so.5", ELF),
    ("Libs/aarch64/libMv3DDataProcess.so.1", None),
    ("MVCC/Libs/aarch64/libMediaProcess.so", None),
])
def test_reject_invalid_or_incomplete_sdk_and_clean_new_directory(tmp_path, members, member, bad):
    if bad is None:
        del members[member]
    else:
        members[member] = bad
    output = tmp_path / "runtime"
    with pytest.raises(ValueError):
        sdk.stage(make_zip(tmp_path, members), output)
    assert not output.exists()


@pytest.mark.parametrize("member,attributes", [
    (API, (stat.S_IFLNK | 0o777) << 16),
    (sdk.NOTICE, (stat.S_IFLNK | 0o777) << 16),
    (sdk.NOTICE, 0x10),  # DOS directory attribute, even without a trailing slash
])
def test_reject_non_regular_archive_entries(tmp_path, members, member, attributes):
    entry = ZipInfo(member)
    entry.external_attr = attributes
    members.pop(member, None)
    members[entry] = b"/outside"
    with pytest.raises(ValueError, match="Invalid SDK member"):
        sdk.stage(make_zip(tmp_path, members), tmp_path / "runtime")
    assert not (tmp_path / "runtime").exists()


def test_staged_binding_uses_the_workers_sdk_path(tmp_path, members):
    # Exercise only this synthetic loader, never an extracted vendor module.
    members[API] = b"import os\nprint(" + sdk.OLD_PATH + b")\n"
    output = tmp_path / "runtime"
    sdk.stage(make_zip(tmp_path, members), output)
    binding = output / sdk.PACKAGE / "Mv3dRgbdApi.py"
    for root in (RUNTIME, tmp_path / "other mount"):
        result = subprocess.run([sys.executable, "-IB", str(binding)], env=sdk_environment(root),
                                check=True, text=True, capture_output=True, timeout=10)
        assert result.stdout.strip() == str(root / sdk.RGBD / "libMv3dRgbd.so")
