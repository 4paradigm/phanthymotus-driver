#!/usr/bin/env python3
"""Render a Compose override for a selected PiPER USB-CAN adapter."""

import argparse
import json
import re
import sys
from pathlib import Path

USB_DEVICES = Path("/sys/bus/usb/devices")


def candlelight_adapters(sysfs: Path) -> dict[str, str]:
    adapters = {}
    for device in sysfs.iterdir():
        try:
            vendor = (device / "idVendor").read_text().strip()
            product = (device / "idProduct").read_text().strip()
            if (vendor, product) == ("1d50", "606f"):
                adapters[device.name] = (device / "serial").read_text().strip()
        except FileNotFoundError:
            # USB interface entries lack device attributes, and devices may unplug.
            continue
    return adapters


def compose_override(port: str, sysfs: Path = USB_DEVICES) -> dict:
    adapters = candlelight_adapters(sysfs)
    serial = adapters.get(port)
    if not serial or not re.fullmatch(r"[A-Za-z0-9_-]+", serial):
        raise ValueError(f"No candleLight USB-CAN with a usable serial at port {port}")
    if list(adapters.values()).count(serial) != 1:
        raise ValueError(f"The adapter at port {port} has a duplicate USB serial")

    return {
        "services": {
            "agilex-piper": {
                "environment": {
                    "PIPER_CAN_INTERFACE": "",
                    "PIPER_USB_CAN_SERIAL": serial,
                }
            }
        }
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="USB topology path of the wired PiPER adapter")
    args = parser.parse_args()
    try:
        override = compose_override(args.port)
    except (OSError, ValueError) as error:
        print(f"PiPER USB joints: {error}", file=sys.stderr)
        return 1
    json.dump(override, sys.stdout, indent=2)
    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
