"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from functools import partial

from common.vendor_runtime import run_driver
from battery import BatteryCard
from expression import ExpressionCard
from joints import JointsCard
from mic import MicCard
from preset_postures import PresetPosturesCard
from loco import LocoCard
from loco_state import LocoStateCard
from teleop_control import (
    Q1TeleopControlCard,
    Q1TeleopLinkClient,
    make_joints_reader,
    make_motion_reader,
)
from vendor_link import VendorLink, run_link

def build_plugins(config, namespace, ros):
    state = LocoStateCard(namespace, ros)
    link = VendorLink(config["ros"]["robot_domain_id"],
                      target=partial(run_link, loco_state_output=state.samples, locomotion=True))
    joints = JointsCard(namespace, ros, config["ros"]["robot_domain_id"])
    teleop_cfg = config.get("teleop_control", {})
    teleop_client = Q1TeleopLinkClient(
        link,
        source_timeout_ms=int(teleop_cfg.get("source_timeout_ms", 500)),
    )
    return [
        state,
        BatteryCard(namespace, ros, link),
        PresetPosturesCard(link),
        MicCard.from_ros(namespace, ros, config.get("mic", {})),
        LocoCard(link),
        joints,
        Q1TeleopControlCard(
            teleop_cfg,
            ros,
            teleop_client,
            make_joints_reader(joints),
            make_motion_reader(state),
            urdf_path=joints.model_path,
        ),
        ExpressionCard(config["ros"]["robot_domain_id"]),
    ]

if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
