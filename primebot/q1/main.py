"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from functools import partial
from threading import Event

from common.vendor_runtime import run_driver
from action_recording import ActionRecordingCard
from battery import BatteryCard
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

def build_plugins(config, namespace, ros, *, tools_changed=None):
    # Battery, light, presets, TTS and locomotion share the link. Recording has its own worker.
    # The microphone publishes straight to the core domain.
    state = LocoStateCard(namespace, ros)
    link = VendorLink(config["ros"]["robot_domain_id"],
                      target=partial(run_link, loco_state_output=state.samples, locomotion=True))
    mic = MicCard.from_ros(namespace, ros, config.get("mic", {}))
    return [
        state,
        BatteryCard(namespace, ros, link),
        LedCard(link, config.get("light", {})),
        PresetPosturesCard(link),
        ActionRecordingCard(config["ros"]["robot_domain_id"], motion_link=link, tools_changed=tools_changed),
        NativeTtsCard(link),
        mic,
        LocoCard(link),
        JointsCard(namespace, ros, config["ros"]["robot_domain_id"]),
        ExpressionCard(config["ros"]["robot_domain_id"]),
        VisionCaptureCard(config.get("vision_capture", {}),
                          pulse_server=mic.pulse_server, pulse_source=mic.source),
    ]

if __name__ == "__main__":
    tools_changed = Event()
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle",
               partial(build_plugins, tools_changed=tools_changed), tools_changed=tools_changed)
