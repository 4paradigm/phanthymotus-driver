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
from base_servo import BaseServoPlugin
from canvas_lifecycle import CanvasCard


def canvas_plugins(config, namespace, ros2):
    # The servo already boots idle and guards resume itself. Its stop must
    # reach an in-progress admission, before start has returned "ready".
    return [card if isinstance(card, BaseServoPlugin) else CanvasCard(card)
            for card in build_plugins(config, namespace, ros2)]


def main() -> None:
    with ReaderProcess(load_config(__file__)):
        run_driver(__file__, "ubtrobot-cruzr-y1-driver", "ubtrobot-cruzr-y1", canvas_plugins,
                   listen_host="127.0.0.1")


if __name__ == "__main__":
    main()
