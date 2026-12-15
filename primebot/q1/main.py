"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from functools import partial

from common.vendor_runtime import run_driver
from battery import BatteryCard
from driver_health import DriverHealthCard
from expression import ExpressionCard
from joints import JointsCard
from led import LedCard
from mic import MicCard
from preset_postures import PresetPosturesCard
from loco import LocoCard
from loco_state import LocoStateCard
from vendor_link import VendorLink, run_link
from tts import NativeTtsCard
from vision_capture import VisionCaptureCard

def build_plugins(config, namespace, ros):
    # The vendor DDS cards share a single connection to the Q1.
    # The microphone publishes straight to the core domain.
    state = LocoStateCard(namespace, ros)
    link = VendorLink(config["ros"]["robot_domain_id"],
                      target=partial(run_link, loco_state_output=state.samples, locomotion=True))
    mic = MicCard.from_ros(namespace, ros, config.get("mic", {}))
    battery = BatteryCard(namespace, ros, link)
    joints = JointsCard(namespace, ros, config["ros"]["robot_domain_id"])
    return [
        state,
        battery,
        LedCard(link, config.get("light", {})),
        PresetPosturesCard(link),
        NativeTtsCard(link),
        mic,
        LocoCard(link),
        joints,
        ExpressionCard(config["ros"]["robot_domain_id"]),
        VisionCaptureCard(config.get("vision_capture", {}),
                          pulse_server=mic.pulse_server, pulse_source=mic.source),
        DriverHealthCard(link, battery, joints, state, mic),
    ]

if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
