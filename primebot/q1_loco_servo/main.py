"""Standalone PrimeBot Q1 dry-run velocity stream driver."""

from common.vendor_runtime import run_driver
from loco_servo import LocoServoCard


def build_plugins(config, namespace, ros):
    return [LocoServoCard(ros)]


if __name__ == "__main__":
    run_driver(__file__, "primebot-q1-loco-servo", "primebot-q1-loco-servo", build_plugins)
