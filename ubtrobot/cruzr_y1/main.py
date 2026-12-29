#!/usr/bin/env python3
"""UBTECH Cruzr Y1 MCP driver entry point.

The main process joins only Agent Core's isolated DDS domain. An independent
reader receives robot ROS data and calls installed factory services.
"""

from __future__ import annotations

from common import logsafe
logsafe.install()

from common.vendor_runtime import run_driver, load_config
from reader_process import ReaderProcess
from device import build_plugins
from canvas_lifecycle import CanvasCard


def canvas_plugins(config, namespace, ros2):
    return [card if getattr(card, 'owns_canvas_lifecycle', False) is True else CanvasCard(card)
            for card in build_plugins(config, namespace, ros2)]


def main() -> None:
    with ReaderProcess(load_config(__file__)):
        run_driver(__file__, "ubtrobot-cruzr-y1-driver", "ubtrobot-cruzr-y1", canvas_plugins,
                   listen_host="127.0.0.1")


if __name__ == "__main__":
    main()
