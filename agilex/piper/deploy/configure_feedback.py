#!/usr/bin/env python3
"""Persist PiPER joint feedback over host SocketCAN or Linux USB direct."""

import argparse
import json
import os
import re
import stat
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Optional

BITRATE = 1_000_000
CANDLELIGHT_USB_ID = ("1d50", "606f")
DEFAULT_SERVICE = "agilex-piper"
SYS_NET = Path("/sys/class/net")
USB_DEVICES = Path("/sys/bus/usb/devices")
HELPER = Path("/usr/local/sbin/phanthy-piper-socketcan")
SYSTEMD_DIR = Path("/etc/systemd/system")
UDEV_DIR = Path("/etc/udev/rules.d")
INSTALL_LOCK = Path("/run/phanthy-piper-feedback.lock")

SERIAL_PATTERN = re.compile(r"[A-Za-z0-9_-]+")
INTERFACE_PATTERN = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,14}")
SERVICE_PATTERN = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]*")


def usb_serial(device: Path) -> str:
    try:
        serial = (device / "serial").read_text(encoding="ascii").rstrip("\n")
    except (FileNotFoundError, UnicodeDecodeError):
        serial = ""
    if not SERIAL_PATTERN.fullmatch(serial):
        raise ValueError(f"{device.name} has no usable USB serial")
    return serial


def candlelight_adapters(sysfs: Path) -> dict[str, str]:
    adapters = {}
    for device in sysfs.iterdir():
        try:
            vendor = (device / "idVendor").read_text(encoding="ascii").strip()
            product = (device / "idProduct").read_text(encoding="ascii").strip()
            if (vendor, product) == CANDLELIGHT_USB_ID:
                adapters[device.name] = usb_serial(device)
        except (FileNotFoundError, ValueError):
            # Ignore USB interface entries, removed devices and unusable serials.
            continue
    return adapters


def compose_override(
    port: Optional[str],
    sysfs: Path = USB_DEVICES,
    *,
    serial: Optional[str] = None,
    service: str = DEFAULT_SERVICE,
) -> dict[str, dict]:
    if (port is None) == (serial is None):
        raise ValueError("select exactly one USB port or serial")
    if not SERVICE_PATTERN.fullmatch(service):
        raise ValueError("invalid Compose service name")

    adapters = candlelight_adapters(sysfs)
    if port is not None:
        serial = adapters.get(port)
        if serial is None:
            raise ValueError(f"No candleLight USB-CAN with a usable serial at port {port}")
    matches = sum(candidate == serial for candidate in adapters.values())
    if matches == 0:
        raise ValueError("No connected candleLight USB-CAN matches the selected serial")
    if matches > 1:
        raise ValueError("The selected USB-CAN has a duplicate USB serial")

    return {
        "services": {
            service: {
                # Map the bus rather than one USB device number so serial
                # selection still works after the host enumerates it at boot.
                "volumes": ["/dev/bus/usb:/dev/bus/usb"],
                "device_cgroup_rules": ["c 189:* rmw"],
                "environment": {
                    "PIPER_CAN_INTERFACE": "",
                    "PIPER_USB_CAN_SERIAL": serial,
                }
            }
        }
    }


def adapter_serial(interface: str) -> str:
    if not INTERFACE_PATTERN.fullmatch(interface):
        raise ValueError(f"invalid SocketCAN interface name: {interface}")
    device = (SYS_NET / interface / "device").resolve(strict=True)
    driver = (device / "driver").resolve(strict=True).name
    if driver != "gs_usb":
        raise ValueError(f"{interface} uses {driver}, expected gs_usb")

    # gs_usb binds the USB interface. The serial belongs to its parent device.
    return usb_serial(device.parent)


def socketcan_is_up(interface: str, serial: str) -> bool:
    if adapter_serial(interface) != serial:
        raise ValueError(f"{interface} no longer belongs to the selected USB adapter")

    output = subprocess.check_output(
        ["ip", "-json", "-details", "link", "show", "dev", interface], text=True
    )
    try:
        link, = json.loads(output)
        flags = link["flags"]
        if not isinstance(flags, list):
            raise ValueError("expected a list of link flags")
        if "UP" not in flags:
            return False
        can = link["linkinfo"]["info_data"]
        bitrate = can.get("bittiming", {}).get("bitrate")
        conflicting_modes = {"LISTEN-ONLY", "LOOPBACK", "FD"}.intersection(can.get("ctrlmode", ()))
        state = can.get("state")
    except (AttributeError, KeyError, TypeError, ValueError) as error:
        raise ValueError(f"cannot read SocketCAN link settings for {interface}") from error

    if bitrate != BITRATE or conflicting_modes:
        raise ValueError(f"{interface} is already up with different CAN settings")
    if state in ("BUS-OFF", "STOPPED"):
        raise ValueError(f"{interface} cannot receive CAN feedback ({state})")
    return True


def activate(interface: str, serial: str) -> None:
    if socketcan_is_up(interface, serial):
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


def reload_boot_hooks() -> None:
    subprocess.run(["systemctl", "daemon-reload"], check=True)
    subprocess.run(["udevadm", "control", "--reload-rules"], check=True)


def install_boot_files(service: Path, files: dict[Path, tuple[bytes, int]]) -> None:
    previous = {}
    for path in files:
        try:
            mode = path.lstat().st_mode
        except FileNotFoundError:
            continue
        if not stat.S_ISREG(mode):
            raise ValueError(f"cannot replace non-regular file {path}")
        previous[path] = (path.read_bytes(), stat.S_IMODE(mode))

    written = []
    restart_prior_service = False
    try:
        for path, settings in files.items():
            if previous.get(path) != settings:
                write_file(path, *settings)
                written.append(path)
        subprocess.run(["systemd-analyze", "verify", str(service)], check=True)
        reload_boot_hooks()
        if service in previous:
            status = subprocess.run(["systemctl", "is-active", "--quiet", service.name], check=False)
            restart_prior_service = status.returncode == 0
        # The already connected adapter will not emit an add event.
        subprocess.run(["systemctl", "restart", service.name], check=True)
    except (OSError, subprocess.CalledProcessError) as install_error:
        try:
            for path in reversed(written):
                if path in previous:
                    write_file(path, *previous[path])
                else:
                    path.unlink(missing_ok=True)
            if written:
                reload_boot_hooks()
            if restart_prior_service:
                subprocess.run(["systemctl", "start", service.name], check=True)
        except (OSError, subprocess.CalledProcessError) as restore_error:
            raise RuntimeError(
                f"installation failed ({install_error}); restore failed ({restore_error})"
            ) from restore_error
        raise


def install(interface: str) -> None:
    # The helper is shared by all interfaces on a host.
    import fcntl

    with INSTALL_LOCK.open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        serial = adapter_serial(interface)
        socketcan_is_up(interface, serial)
        service = SYSTEMD_DIR / f"phanthy-piper-{interface}.service"
        device = subprocess.check_output(
            ["systemd-escape", "--path", "--suffix=device", f"/sys/subsystem/net/devices/{interface}"],
            text=True,
        ).strip()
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
            f'TAG+="systemd", ENV{{SYSTEMD_WANTS}}+="{service.name}"\n'
        )
        files = {
            HELPER: (Path(__file__).read_bytes(), 0o755),
            service: (unit.encode("utf-8"), 0o644),
            UDEV_DIR / f"91-phanthy-piper-{interface}.rules": (rule.encode("utf-8"), 0o644),
        }
        install_boot_files(service, files)
    print(f"Installed {service.name} for {interface}")


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    socketcan = actions.add_parser("socketcan", help="install the host CAN startup hook")
    socketcan.add_argument("interface", help="gs_usb interface configured in the PiPER driver")
    direct = actions.add_parser("usb-direct", help="configure a USB-direct PiPER image")
    selector = direct.add_mutually_exclusive_group(required=True)
    selector.add_argument("port", nargs="?", help="USB topology path of the wired candleLight adapter")
    selector.add_argument("--serial", help="serial of a connected candleLight adapter")
    direct.add_argument("--service", default=DEFAULT_SERVICE, help="existing Compose service name")
    direct.add_argument("--output", type=Path, help="write the Compose override atomically")
    runtime = actions.add_parser("activate", help="bring up the installed SocketCAN adapter")
    runtime.add_argument("interface")
    runtime.add_argument("serial")
    args = parser.parse_args(argv)

    if args.action != "usb-direct" and (sys.platform != "linux" or os.geteuid() != 0):
        parser.error("run this command as root on the Linux PiPER host")

    try:
        if args.action == "socketcan":
            install(args.interface)
        elif args.action == "activate":
            activate(args.interface, args.serial)
        else:
            override = compose_override(
                args.port, USB_DEVICES, serial=args.serial, service=args.service
            )
            output = json.dumps(override, indent=2) + "\n"
            if args.output is None:
                sys.stdout.write(output)
            else:
                write_file(args.output, output.encode("utf-8"), 0o600)
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        print(f"PiPER joint feedback: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
