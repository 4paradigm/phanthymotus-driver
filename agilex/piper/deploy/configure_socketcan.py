#!/usr/bin/env python3
"""Install host SocketCAN startup for a selected PiPER USB-CAN adapter."""

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

BITRATE = 1_000_000
SYS_NET = Path("/sys/class/net")
HELPER = Path("/usr/local/sbin/phanthy-piper-socketcan")
SYSTEMD_DIR = Path("/etc/systemd/system")
UDEV_DIR = Path("/etc/udev/rules.d")


def adapter_serial(interface: str) -> str:
    device = (SYS_NET / interface / "device").resolve(strict=True)
    driver = (device / "driver").resolve(strict=True).name
    if driver != "gs_usb":
        raise ValueError(f"{interface} uses {driver}, expected gs_usb")

    # gs_usb binds the USB interface. The serial belongs to its parent device.
    serial = (device.parent / "serial").read_text(encoding="ascii").rstrip("\n")
    if not re.fullmatch(r"[A-Za-z0-9_-]+", serial):
        raise ValueError(f"{interface} has no usable USB serial")
    return serial


def activate(interface: str, serial: str) -> None:
    if adapter_serial(interface) != serial:
        raise ValueError(f"{interface} no longer belongs to the selected USB adapter")

    output = subprocess.check_output(
        ["ip", "-json", "-details", "link", "show", "dev", interface], text=True
    )
    link, = json.loads(output)
    if "UP" in link["flags"]:
        can = link["linkinfo"]["info_data"]
        modes = can.get("ctrlmode", ())
        if (
            can.get("bittiming", {}).get("bitrate") != BITRATE
            or any(mode in modes for mode in ("LISTEN-ONLY", "LOOPBACK"))
        ):
            raise ValueError(f"{interface} is already up with different CAN settings")
        print(f"{interface} is already up at {BITRATE} bit/s")
        return

    subprocess.run(
        [
            "ip", "link", "set", "dev", interface, "up", "type", "can",
            "bitrate", str(BITRATE), "listen-only", "off", "loopback", "off",
        ],
        check=True,
    )
    print(f"{interface} is up at {BITRATE} bit/s")


def write_file(path: Path, content: bytes, mode: int) -> None:
    output = tempfile.NamedTemporaryFile(dir=path.parent, delete=False)
    temporary = Path(output.name)
    try:
        with output:
            output.write(content)
        temporary.chmod(mode)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def install(interface: str) -> None:
    serial = adapter_serial(interface)
    service = f"phanthy-piper-{interface}.service"
    device = f"sys-subsystem-net-devices-{interface}.device"
    unit = f"""[Unit]
Description=Configure PiPER SocketCAN interface {interface}
BindsTo={device}
After={device}

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/bin/python3 {HELPER} activate {interface} {serial}
CapabilityBoundingSet=CAP_NET_ADMIN
NoNewPrivileges=yes
ProtectSystem=strict
"""
    rule = (
        f'ACTION=="add", SUBSYSTEM=="net", KERNEL=="{interface}", '
        f'ENV{{ID_NET_DRIVER}}=="gs_usb", ATTRS{{serial}}=="{serial}", '
        f'TAG+="systemd", ENV{{SYSTEMD_WANTS}}+="{service}"\n'
    )

    write_file(HELPER, Path(__file__).read_bytes(), 0o755)
    write_file(SYSTEMD_DIR / service, unit.encode(), 0o644)
    write_file(UDEV_DIR / f"91-phanthy-piper-{interface}.rules", rule.encode(), 0o644)
    subprocess.run(["systemctl", "daemon-reload"], check=True)
    subprocess.run(["udevadm", "control", "--reload-rules"], check=True)
    # The adapter may already be present, so its add event won't start this unit.
    subprocess.run(["systemctl", "restart", service], check=True)
    print(f"Installed {service} for {interface}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    actions.add_parser("install", help="configure a connected PiPER adapter").add_argument(
        "interface"
    )
    runtime = actions.add_parser("activate", help="bring up the installed adapter")
    runtime.add_argument("interface")
    runtime.add_argument("serial")
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9_]{1,15}", args.interface):
        parser.error("interface must contain 1–15 ASCII letters, digits or underscores")
    if os.geteuid() != 0:
        parser.error("run this command as root on the PiPER host")

    try:
        if args.action == "install":
            install(args.interface)
        else:
            activate(args.interface, args.serial)
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        print(f"PiPER SocketCAN: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
