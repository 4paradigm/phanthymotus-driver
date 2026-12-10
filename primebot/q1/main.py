"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from common.vendor_runtime import run_driver
from battery import BatteryCard
from mic import MicCard
from preset_postures import PresetPosturesCard
from vendor_link import VendorLink
from vision_capture import VisionCaptureCard


def build_plugins(config, namespace, ros):
    # One process on the Q1's vendor DDS network serves battery and postures.
    # The microphone publishes straight to the core domain.
    link = VendorLink(config["ros"]["robot_domain_id"])
    mic = MicCard.from_ros(namespace, ros, config.get("mic", {}))
    return [
        BatteryCard(namespace, ros, link),
        PresetPosturesCard(link),
        mic,
        VisionCaptureCard(
            config["vision_capture"], pulse_server=mic.pulse_server, pulse_source=mic.source,
        ),
    ]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
