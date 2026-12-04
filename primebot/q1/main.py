"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from common.vendor_runtime import run_driver
from battery import BatteryCard
from loco_state import LocoStateCard


def build_plugins(config, namespace, ros):
    state = LocoStateCard(namespace, ros)
    return [state, BatteryCard(namespace, ros, config["ros"]["robot_domain_id"], state.samples)]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
