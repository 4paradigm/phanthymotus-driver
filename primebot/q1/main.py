"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from common.vendor_runtime import run_driver
from battery import BatteryCard
from mic import MicCard
from preset_postures import PresetPosturesCard
from speaker import SpeakerCard
from vendor_link import VendorLink


def build_plugins(config, namespace, ros):
    # One process on the Q1's vendor DDS network serves battery and postures.
    # The microphone and speaker attach to the core domain.
    robot_domain = config["ros"]["robot_domain_id"]
    link = VendorLink(robot_domain)
    return [
        BatteryCard(namespace, ros, link),
        PresetPosturesCard(link),
        MicCard.from_ros(namespace, ros, config.get("mic", {})),
        SpeakerCard(ros, robot_domain, config.get("speaker", {})),
    ]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
