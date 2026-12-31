"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from functools import partial

from common.vendor_runtime import run_driver
from action_recording import ActionRecordingCard
from battery import BatteryCard
from camera_rgb import CameraRgbCard
from expression import ExpressionCard
from screen_media import ScreenMediaCard
from imu import ImuCard
from joints import JointsCard
from joint_command import JointCommandCard
from joint_servo import JointServoCard
from q1_ik import Q1IKCard
from led import LedCard
from mic import MicCard
from speaker import SpeakerCard
from preset_postures import PresetPosturesCard
from loco import LocoCard, WaistCard
from loco_state import LocoStateCard
from teleop_control import (
    Q1TeleopControlCard,
    Q1TeleopLinkClient,
    make_joints_reader,
    make_motion_reader,
)
from teleop_vendor_link import TeleopVendorLink, run_teleop_link
from tts import NativeTtsCard
from vision_capture import VisionCaptureCard

def build_plugins(config, namespace, ros):
    # The vendor DDS cards share a single connection to the Q1.
    # Recording runs in its own worker and reserves body control through the shared link.
    # The microphone publishes straight to the core domain.
    state = LocoStateCard(namespace, ros)
    imu = ImuCard(namespace, ros)
    link = TeleopVendorLink(
        config["ros"]["robot_domain_id"],
        target=partial(run_teleop_link, loco_state_output=state.samples,
                       imu_output=imu.samples, locomotion=True),
    )
    joints = JointsCard(namespace, ros, config["ros"]["robot_domain_id"], publish_angles=True)
    read_joints = make_joints_reader(joints)
    servo = JointServoCard(namespace, ros, Q1TeleopLinkClient(link, owner="joint_servo"),
                           read_joints, joints.model_path)
    teleop_cfg = config.get("teleop_control", {})
    teleop_client = Q1TeleopLinkClient(
        link,
        source_timeout_ms=int(teleop_cfg.get("source_timeout_ms", 500)),
    )
    mic = MicCard.from_ros(namespace, ros, config.get("mic", {}))
    speaker = SpeakerCard(ros, link, config.get("speaker", {}), mic_server=mic.pulse_server,
                          mic_topic=mic.topic_out[0]["topic"])
    domain = config["ros"]["robot_domain_id"]
    media = ScreenMediaCard.from_config(domain, config.get("screen_media", {}))
    # Reverse shutdown closes BatteryCard's vendor link before the telemetry queues.
    return [
        state,
        imu,
        BatteryCard(namespace, ros, link),
        LedCard(link, config.get("light", {})),
        PresetPosturesCard(link),
        ActionRecordingCard(config["ros"]["robot_domain_id"], motion_link=link),
        speaker,
        NativeTtsCard(link, speaker=speaker, volume=speaker.volume),
        mic,
        LocoCard(link),
        WaistCard(link),
        joints,
        JointCommandCard(link, read_joints, joints.model_path),
        Q1IKCard(namespace, ros, read_joints, joints.model_path, servo.ik_session),
        servo,
        Q1TeleopControlCard(
            {**teleop_cfg, "core_domain_id": config["ros"].get("core_domain_id", 42)},
            ros,
            teleop_client,
            read_joints,
            make_motion_reader(state),
            urdf_path=joints.model_path,
        ),
        ExpressionCard(media.screen),
        media,
        CameraRgbCard(namespace, ros, config.get("camera_rgb", {})),
        VisionCaptureCard(config.get("vision_capture", {}),
                          pulse_server=mic.pulse_server, pulse_source=mic.source),
    ]

if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
