"""Generate a temporary Compose override for a single CR3A camera on Jetson.

Run on the host. This script only reads sysfs, file metadata and ELF headers.
It never loads native code, opens the camera, runs Docker or changes permissions.
"""

import argparse
import json
import os
from pathlib import Path
import platform
import stat
import sys


SYS_USB = Path("/sys/bus/usb/devices")
DEV_USB = Path("/dev/bus/usb")
LIBUSB = Path("/lib/aarch64-linux-gnu/libusb-1.0.so.0")
RUNTIME = "/opt/dobot-camera"


def _read(device, field):
    return (device / field).read_text(encoding="utf-8").strip()


def _camera(port):
    matches = []
    for device in SYS_USB.iterdir():
        if ":" in device.name or (port and device.name != port):
            continue
        try:
            if (_read(device, "idVendor"), _read(device, "idProduct")) != ("2bdf", "0001"):
                continue
            if _read(device, "product") != "MV-DB02SNU":
                continue
        except FileNotFoundError:
            continue
        matches.append(device)
    if not matches:
        raise ValueError("No matching MV-DB02SNU (2bdf:0001) on the selected USB path")
    if len(matches) != 1:
        ports = ", ".join(sorted(d.name for d in matches))
        raise ValueError(f"Multiple cameras detected. Select one with --port: {ports}")
    device = matches[0]
    bus, number = (int(_read(device, key)) for key in ("busnum", "devnum"))
    if not (1 <= bus <= 999 and 1 <= number <= 127):
        raise ValueError("Invalid USB bus or device number")
    node = DEV_USB / f"{bus:03d}" / f"{number:03d}"
    info = node.lstat()
    major, minor = os.major(info.st_rdev), os.minor(info.st_rdev)
    if (not stat.S_ISCHR(info.st_mode) or major != 189
            or _read(device, "dev") != f"{major}:{minor}"
            or int(_read(device, "devnum")) != number):
        raise ValueError("USB node does not match sysfs. Recheck the camera and retry")
    speed = _read(device, "speed")
    if float(speed) < 5000:
        print(f"Warning: USB link is only {speed} Mb/s", file=sys.stderr)
    return str(node)


def _arm64_library(path):
    if not path.is_file():
        raise ValueError(f"Missing library: {path}")
    with path.open("rb") as stream:
        header = stream.read(64)
    # ELF64 little endian, ET_DYN, EM_AARCH64. Do not run ldd on a supplied SDK.
    if (len(header) != 64 or header[:7] != b"\x7fELF\x02\x01\x01"
            or header[16:20] != b"\x03\x00\xb7\x00"):
        raise ValueError(f"Expected an AArch64 shared object: {path}")


def _bind(source, target):
    source = source.resolve(strict=True)
    if "$" in str(source) or "\n" in str(source):
        raise ValueError("Unsupported Compose source path")
    return {"type": "bind", "source": str(source), "target": f"{RUNTIME}/{target}",
            "read_only": True, "bind": {"create_host_path": False}}


def _check_files(directory, *names):
    if directory.resolve(strict=True) != directory or not directory.is_dir():
        raise ValueError(f"Use a dedicated SDK directory: {directory}")
    for name in names:
        path = directory / name
        if (not path.is_file() or not path.resolve().is_relative_to(directory)
                or path.stat().st_size == 0):
            raise ValueError(f"Missing or external SDK file: {path}")
        if ".so" in name:
            _arm64_library(path)


def _staged_runtime(root):
    # The two SDK components look up their ini files next to the ARM64 libraries.
    rgbd = "Mv3dRgbdSDK/lib/aarch64"
    mvcc = "MVS/lib/aarch64"
    python = "python/Mv3dRgbdImport"
    _check_files(root / python, "Mv3dRgbdApi.py", "Mv3dRgbdDefine.py")
    _check_files(root / rgbd, "libMv3dRgbd.so", "libMv3dCalibUtil.so",
                 "libMv3DDataProcess.so", "Mv3dRgbdCfg.ini")
    _check_files(root / mvcc, "libMvCameraControl.so", "libMvUsb3vTL.so",
                 "libMediaProcess.so", "libusb-1.0.so.0", "CommonParameters.ini")
    return [_bind(root / sub, sub) for sub in (rgbd, mvcc, python)], {
        "PYTHONPATH": f"/work:{RUNTIME}/python",
        "LD_LIBRARY_PATH": f"{RUNTIME}/{rgbd}:{RUNTIME}/{mvcc}",
        "MV3D_RGBD_SDK_PATH": f"{RUNTIME}/Mv3dRgbdSDK",
        "MV3D_RGBD_COMMON_RUNENV": f"{RUNTIME}/Mv3dRgbdSDK/lib",
        "MVCAM_COMMON_RUNENV": f"{RUNTIME}/MVS/lib",
    }


def override(port, sdk_dir):
    if platform.machine() not in ("aarch64", "arm64") or sys.platform != "linux":
        raise ValueError("Run this check on the Linux ARM64 Jetson host")
    root = sdk_dir.resolve(strict=True) if sdk_dir is not None else None
    if root is not None and ((root / "Mv3dRgbdSDK").exists() or (root / "MVS").exists()):
        volumes, env = _staged_runtime(root)
    else:
        # USB-only check or a previously prepared, flat runtime directory.
        _arm64_library(LIBUSB)
        volumes = [_bind(LIBUSB, "usb/libusb-1.0.so.0")]
        env = {"LD_LIBRARY_PATH": f"{RUNTIME}/usb"}
        if root is not None:
            _check_files(root / "lib", "libMv3dRgbd.so")
            _check_files(root / "python/Mv3dRgbdImport", "Mv3dRgbdApi.py", "Mv3dRgbdDefine.py")
            volumes.extend(_bind(root / sub, sub) for sub in ("lib", "python/Mv3dRgbdImport"))
            env["PYTHONPATH"] = f"/work:{RUNTIME}/python"
            env["LD_LIBRARY_PATH"] += f":{RUNTIME}/lib"
    env["DOBOT_CONTROLLER_IP"] = ""
    # Compose merges volumes by target. Mask both standard directory binds
    # before mounting just the selected node and the validated SDK pieces.
    # Otherwise --usb-only would inherit a working SDK and the entire USB bus.
    isolated = [{"type": "tmpfs", "target": path} for path in (str(DEV_USB), RUNTIME)]
    if sdk_dir is None:
        env["PYTHONPATH"] = "/work"
    node = _camera(port)
    return {"services": {"dobot-cra": {
        "devices": [f"{node}:{node}:rw"],
        "cap_drop": ["MKNOD"],
        "volumes": isolated + volumes,
        "environment": env,
        # A later boot can assign the same device number to unrelated hardware.
        "restart": "no",
    }}}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--usb-only", action="store_true", help="check the USB mapping without an SDK")
    mode.add_argument("--sdk-dir", type=Path, help="directory prepared by stage_ext_camera_sdk.py")
    parser.add_argument("--port", help="physical USB path from sysfs when multiple cameras are present")
    args = parser.parse_args(argv)
    try:
        config = override(args.port, args.sdk_dir)
    except (OSError, ValueError, RuntimeError) as exc:
        parser.error(str(exc))
    if args.usb_only:
        print("USB-only check. Vendor SDK not checked or mapped.", file=sys.stderr)
    print(json.dumps(config, indent=2))


if __name__ == "__main__":
    main()
