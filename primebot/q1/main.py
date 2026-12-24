"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from functools import partial
from threading import Event

from common.vendor_runtime import run_driver
from replay_config import replay_output_enabled
from arm_gesture import ArmGestureCard
from replay_controller import ReplayController
from action_recording import ActionRecordingCard
from battery import BatteryCard
from camera_rgb import CameraRgbCard
from expression import ExpressionCard
from imu import ImuCard
from joints import JointsCard
from led import LedCard
from mic import MicCard
from preset_postures import PresetPosturesCard
from loco import LocoCard, WaistCard
from loco_state import LocoStateCard
from vendor_link import VendorLink, run_link
from tts import NativeTtsCard
from vision_capture import VisionCaptureCard

def build_plugins(config, namespace, ros, *, registration_refresh=None):
    # The vendor DDS cards share a single connection to the Q1.
    # Recording runs in its own worker and reserves body control through the shared link.
    # The microphone publishes straight to the core domain.
    state = LocoStateCard(namespace, ros)
    imu = ImuCard(namespace, ros)
    link = VendorLink(config["ros"]["robot_domain_id"], registration_refresh=registration_refresh,
                      target=partial(run_link, loco_state_output=state.samples,
                                     imu_output=imu.samples, locomotion=True,
                                     replay_enabled=replay_output_enabled(config),
                                     replay_storage_dir=config.get("replay_storage_dir")))
    mic = MicCard.from_ros(namespace, ros, config.get("mic", {}))
    recording = ActionRecordingCard(config["ros"]["robot_domain_id"], motion_link=link,
                                    replay=ReplayController(link))
    # Reverse shutdown closes BatteryCard's vendor link before the telemetry queues.
    return [
        state,
        imu,
        BatteryCard(namespace, ros, link),
        LedCard(link, config.get("light", {})),
        PresetPosturesCard(link),
        recording,
        NativeTtsCard(link),
        mic,
        LocoCard(link),
        WaistCard(link),
        ArmGestureCard(recording, link),
        JointsCard(namespace, ros, config["ros"]["robot_domain_id"]),
        ExpressionCard(config["ros"]["robot_domain_id"]),
        CameraRgbCard(namespace, ros, config.get("camera_rgb", {})),
        VisionCaptureCard(config.get("vision_capture", {}),
                          pulse_server=mic.pulse_server, pulse_source=mic.source),
    ]

if __name__ == "__main__":
    refresh = Event()
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle",
               partial(build_plugins, registration_refresh=refresh), registration_refresh=refresh)
