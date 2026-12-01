"""Separate LED-only MCP endpoint; never register motion tools."""
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from common.vendor_runtime import run_driver
from led import LedCard


def build_plugins(config, namespace, ros):
    return [LedCard(namespace, ros, config["ros"]["robot_domain_id"])]


if __name__ == "__main__":
    os.environ.setdefault("CONFIG_PATH", str(Path(__file__).with_suffix(".yaml")))
    run_driver(__file__, "primebot-q1-led-debug", "primebot-q1-led-debug", build_plugins)
