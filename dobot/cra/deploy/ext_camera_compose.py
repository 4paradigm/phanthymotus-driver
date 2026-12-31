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

if __package__:
    from . import stage_ext_camera_sdk as sdk
    from ..camera_layout import RUNTIME
else:
    # The documented python3 -IB invocation excludes the script directory.
    # Load only the trusted repository files without extending sys.path.
    from importlib.util import module_from_spec, spec_from_file_location

    def _source_module(path):
        spec = spec_from_file_location(path.stem, path)
        module = module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    _deploy = Path(__file__).resolve().parent
    sdk = _source_module(_deploy / "stage_ext_camera_sdk.py")
    RUNTIME = _source_module(_deploy.parent / "camera_layout.py").RUNTIME


SYS_USB = Path("/sys/bus/usb/devices")
DEV_USB = Path("/dev/bus/usb")
# Must expand to exactly the same volume target as the standard service.
BUS_TARGET = "/dev/bus/usb/${DOBOT_CAMERA_USB_BUS:-002}"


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


def _readonly_bind(source, target):
    return {"type": "bind", "source": str(source), "target": target,
            "read_only": True, "bind": {"create_host_path": False}}


def override(port, sdk_dir):
    if platform.machine() not in ("aarch64", "arm64") or sys.platform != "linux":
        raise ValueError("Run this check on the Linux ARM64 Jetson host")
    if sdk_dir is None:
        runtime = {"type": "tmpfs", "target": str(RUNTIME)}
    else:
        root = sdk_dir.resolve(strict=True)
        if "$" in str(root) or "\n" in str(root):
            raise ValueError("Unsupported Compose source path")
        sdk._staged_runtime(root)
        runtime = _readonly_bind(root, str(RUNTIME))
    node = _camera(port)
    return {"services": {"dobot-cra": {
        # Compose merges by target. Mask the configured bus itself, even
        # when the single selected node belongs to a different bus.
        # Bind the device itself over the empty directory. Character-device
        # I/O uses the base service's c 189:* rw rule, without creating nodes.
        "volumes": [{"type": "tmpfs", "target": BUS_TARGET}, _readonly_bind(node, node), runtime],
        "environment": {"DOBOT_CONTROLLER_IP": ""},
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
