"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from common.vendor_runtime import run_driver
from battery import BatteryCard
from loco import LocoCard
from loco_state import LocoStateCard


def build_plugins(config, namespace, ros):
    loco_state = LocoStateCard(namespace, ros)
    loco = LocoCard()
    battery = BatteryCard(namespace, ros, config["ros"]["robot_domain_id"], loco.robot_end, loco_state.samples)
    return [loco_state, battery, loco]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
