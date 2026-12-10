"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from common.vendor_runtime import run_driver
from battery import BatteryCard
from expression import ExpressionCard
from joints import JointsCard
from mic import MicCard
from preset_postures import PresetPosturesCard
from vendor_link import VendorLink


def build_plugins(config, namespace, ros):
    domain = config["ros"]["robot_domain_id"]
    link = VendorLink(domain)
    return [
        BatteryCard(namespace, ros, link),
        PresetPosturesCard(link),
        MicCard.from_ros(namespace, ros, config.get("mic", {})),
        JointsCard(namespace, ros, domain),
        ExpressionCard(namespace, ros, domain),
    ]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
