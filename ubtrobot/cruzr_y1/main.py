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
from face import start_face_sync


def canvas_plugins(config, namespace, ros2):
    return [CanvasCard(card) for card in build_plugins(config, namespace, ros2)]


def main() -> None:
    config = load_config(__file__)
    if (config.get('plugins') or {}).get('face', {}).get('enabled', False):
        # The face card only shows expressions.  Filling in its missing image
        # files is part of the driver's startup, not a card action.
        start_face_sync()
    with ReaderProcess(config):
        run_driver(__file__, "ubtrobot-cruzr-y1-driver", "ubtrobot-cruzr-y1", canvas_plugins,
                   listen_host="127.0.0.1", config=config)


if __name__ == "__main__":
    main()
