"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from functools import partial

from common.vendor_runtime import run_driver
from action_recording import ActionRecordingCard
from battery import BatteryCard
from camera_rgb import CameraRgbCard
from expression import ExpressionCard
from imu import ImuCard
from joints import JointsCard
from led import LedCard
from mic import MicCard
from sound_direction import SoundDirectionCard
from speaker_turn import SpeakerTurnCard
from preset_postures import PresetPosturesCard
from loco import LocoCard
from loco_state import LocoStateCard
from vendor_link import VendorLink, run_link
from tts import NativeTtsCard
from vision_capture import VisionCaptureCard

def build_plugins(config, namespace, ros):
    # The vendor DDS cards share a single connection to the Q1.
    # Recording runs in its own worker and reserves body control through the shared link.
    # The microphone publishes straight to the core domain.
    state = LocoStateCard(namespace, ros)
    imu = ImuCard(namespace, ros)
    link = VendorLink(config["ros"]["robot_domain_id"],
                      target=partial(run_link, loco_state_output=state.samples,
                                     imu_output=imu.samples, locomotion=True))
    mic = MicCard.from_ros(namespace, ros, config.get("mic", {}))
    sound_direction = SoundDirectionCard.from_ros(
        namespace, ros, config.get("mic", {}), config.get("sound_direction", {}))
    camera = CameraRgbCard(namespace, ros, config.get("camera_rgb", {}))
    loco = LocoCard(link)
    speaker_turn = SpeakerTurnCard(namespace, ros, camera, sound_direction, loco,
                                   config.get("speaker_turn", {}))
    # Reverse shutdown closes BatteryCard's vendor link before the telemetry queues.
    return [
        state,
        imu,
        BatteryCard(namespace, ros, link),
        LedCard(link, config.get("light", {})),
        PresetPosturesCard(link),
        ActionRecordingCard(config["ros"]["robot_domain_id"], motion_link=link),
        NativeTtsCard(link),
        mic,
        sound_direction,
        loco,
        JointsCard(namespace, ros, config["ros"]["robot_domain_id"]),
        ExpressionCard(config["ros"]["robot_domain_id"]),
        camera,
        speaker_turn,
        VisionCaptureCard(config.get("vision_capture", {}),
                          pulse_server=mic.pulse_server, pulse_source=mic.source),
    ]

if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
