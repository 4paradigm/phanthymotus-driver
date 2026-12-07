"""Motus MCP entry point for the PrimeBot Q1 Explorer."""
from common.vendor_runtime import run_driver
from asr import AsrCard
from battery import BatteryCard
from imu import ImuCard
from mic import MicCard, RobotMicCard
from direction import DirectionCard


def build_plugins(config, namespace, ros):
    robot_domain = config["ros"]["robot_domain_id"]
    return [
        BatteryCard(namespace, ros, robot_domain),
        ImuCard(namespace, ros, robot_domain),
        MicCard(config.get("mic", {}), namespace, ros),
        RobotMicCard({**config.get("mic", {}), "server": "tcp:10.1.1.100:4713",
                      **config.get("robot_mic", {})}, namespace, ros),
        DirectionCard(config.get("mic", {}), namespace, ros),
        AsrCard(namespace, ros, robot_domain),
    ]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-driver", "primebot-q1-device-bundle", build_plugins)
