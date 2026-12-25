#!/usr/bin/env python3
"""MCP HTTP server entry point for the NVIDIA Jetson Orin companion peripheral driver."""

from __future__ import annotations

import threading

from common.vendor_runtime import run_driver
from nvidia.jetson_orin.device import build_plugins

DRIVER_ID = "nvidia-jetson-orin-driver"
SERVER_NAME = "nvidia-jetson-orin"


def main() -> None:
    registration_refresh = threading.Event()
    run_driver(
        __file__,
        DRIVER_ID,
        SERVER_NAME,
        lambda config, namespace, ros2: build_plugins(
            config, namespace, ros2, refresh_event=registration_refresh
        ),
        registration_refresh=registration_refresh,
    )


if __name__ == "__main__":
    main()
