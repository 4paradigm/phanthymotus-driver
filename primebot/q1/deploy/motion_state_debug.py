"""Separate read-only motion_state MCP server; no actuator tools are registered."""
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from common.vendor_runtime import run_driver
from motion_state import MotionStateCard
from preset_postures import PresetPosturesCard


class TelemetrySource:
    """Own the passive worker lifecycle without exposing the preset dispatcher."""

    def __init__(self, presets):
        self.presets = presets

    def get_tools(self):
        return []

    def start(self):
        # start() only enables local readiness assessment; it sends no RPC.
        self.presets.start()

    def stop(self):
        self.presets.close()


def build_plugins(config, namespace, ros):
    presets = PresetPosturesCard(namespace, ros, config["ros"]["robot_domain_id"])
    return [TelemetrySource(presets), MotionStateCard(namespace, ros, presets)]


if __name__ == "__main__":
    os.environ.setdefault("CONFIG_PATH", str(Path(__file__).with_suffix(".yaml")))
    run_driver(__file__, "primebot-q1-motion-state-debug", "primebot-q1-motion-state-debug", build_plugins)
