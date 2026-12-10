"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from functools import partial

from common.vendor_runtime import run_driver
from battery import BatteryCard
from mic import MicCard
from preset_postures import PresetPosturesCard
from loco import LocoCard
from loco_state import LocoStateCard
from vendor_link import VendorLink, run_link
from vision_capture import VisionCaptureCard


def build_plugins(config, namespace, ros):
    # One process on the Q1's vendor DDS network serves battery and postures.
    # The microphone publishes straight to the core domain.
    state = LocoStateCard(namespace, ros)
    link = VendorLink(config["ros"]["robot_domain_id"],
                      target=partial(run_link, loco_state_output=state.samples, locomotion=True))
    mic = MicCard.from_ros(namespace, ros, config.get("mic", {}))
    return [
        state,
        BatteryCard(namespace, ros, link),
        PresetPosturesCard(link),
        mic,
        LocoCard(link),
        VisionCaptureCard(config.get("vision_capture", {}),
                          pulse_server=mic.pulse_server, pulse_source=mic.source),
    ]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
