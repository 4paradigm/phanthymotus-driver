"""Offline staging with synthetic ARM64 file headers and inert SDK fixtures."""

from hashlib import sha256
import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys
from zipfile import ZipFile, ZipInfo

import pytest

from dobot.cra.deploy import build_camera_sdk as build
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
        sdk.OLD_PATH, b"/opt/dobot-camera/Mv3dRgbdSDK/lib/aarch64/libMv3dRgbd.so")
    mvs = output / sdk.MVS
    assert (mvs / "CommonParameters.ini").read_bytes() == members[INI].replace(
        b"[U3V]\r\n", b"[U3V]\r\nTransferWays=1\r\n")
    assert os.readlink(mvs / "libMvUsb3vTL.so") == "libMvUsb3vTL.so.4"
    assert (mvs / "MvProducerU3V.cti").read_bytes() == ELF
    with pytest.raises(FileExistsError):
        sdk.stage(archive, output)
    assert (mvs / "libMvUsb3vTL.so").read_bytes() == ELF


def test_mirror_build_stages_synthetic_sdk_and_license(tmp_path, members, monkeypatch):
    members[build.NOTICE] = b"synthetic notice"
    archive = make_zip(tmp_path, members)
    monkeypatch.setattr(build, "SHA256", sha256(archive.read_bytes()).hexdigest())
    output = tmp_path / "runtime"
    build.install(archive, output)
    assert (output / Path(build.NOTICE).name).read_bytes() == members[build.NOTICE]
    assert not list(output.rglob("*.zip"))
    assert not list(output.rglob("*.sh"))
    assert (output / sdk.RGBD / "libMv3dRgbd.so").read_bytes() == ELF
    assert (output / sdk.MVS / "libMvUsb3vTL.so").is_symlink()


def test_builder_can_stage_without_host_compose_script(tmp_path, members):
    deploy = Path(sdk.__file__).parent
    for script in ("build_camera_sdk.py", "stage_ext_camera_sdk.py"):
        shutil.copyfile(deploy / script, tmp_path / script)
    make_zip(tmp_path, members)
    subprocess.run(
        [sys.executable, "-BS", "-c",
         "from build_camera_sdk import stage; from pathlib import Path; "
         "stage(Path('sdk.zip'), Path('runtime'))"],
        cwd=tmp_path, check=True, timeout=10, env={},
    )
    assert (tmp_path / "runtime" / sdk.RGBD / "libMv3dRgbd.so").read_bytes() == ELF


def test_existing_u3v_parameter_is_replaced_not_duplicated():
    data = b"[U3V]\nTransferWays = 5\nTransferSize=1024\n"
    assert sdk._usb_config(data) == b"[U3V]\nTransferWays=1\nTransferSize=1024\n"


@pytest.mark.parametrize("member,bad", [
    (API, b"unknown loader"),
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


def test_archive_symlink_cannot_escape(tmp_path, members):
    link = ZipInfo(API)
    link.external_attr = (stat.S_IFLNK | 0o777) << 16
    del members[API]
    members[link] = b"/outside"
    with pytest.raises(ValueError, match="Invalid SDK member"):
        sdk.stage(make_zip(tmp_path, members), tmp_path / "runtime")
    assert not (tmp_path / "runtime").exists()
