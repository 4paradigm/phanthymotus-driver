#!/usr/bin/env python3
"""UBTECH Cruzr Y1 MCP driver entry point.

The board-side ROSA worker owns vendor API calls. This container joins only
Agent Core's isolated DDS domain and proxies the documented control methods.
"""

from __future__ import annotations

from common.vendor_runtime import run_driver
from device import build_plugins


def main() -> None:
    run_driver(__file__, "ubtrobot-cruzr-y1-driver", "ubtrobot-cruzr-y1", build_plugins)


if __name__ == "__main__":
    main()
