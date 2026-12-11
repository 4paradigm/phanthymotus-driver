"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from functools import partial

from common.vendor_runtime import run_driver
from battery import BatteryCard
from mic import MicCard
from preset_postures import PresetPosturesCard
from loco import LocoCard
from loco_state import LocoStateCard
from speaker import SpeakerCard
from vendor_link import VendorLink, run_link


def build_plugins(config, namespace, ros):
    # Battery, postures and locomotion share the vendor link. Audio uses Core DDS.
    robot_domain = config["ros"]["robot_domain_id"]
    state = LocoStateCard(namespace, ros)
    link = VendorLink(robot_domain, target=partial(run_link, loco_state_output=state.samples, locomotion=True))
    return [
        state,
        BatteryCard(namespace, ros, link),
        PresetPosturesCard(link),
        MicCard.from_ros(namespace, ros, config.get("mic", {})),
        SpeakerCard(ros, robot_domain, config.get("speaker", {})),
        LocoCard(link),
    ]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
