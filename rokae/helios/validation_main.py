"""Entry point for the test branch's default, non-production image."""

from pathlib import Path
import sys
import threading

import yaml

from .main import main
from .eef_test_source import EefTestSource
from .servo_eef import HeliosServoEef


def validation_cards(config, namespace, ros2, motion_gate):
    servo = HeliosServoEef(config, namespace, ros2, motion_gate)
    return servo, EefTestSource(namespace, ros2, servo)


def check_image():
    """Check packaged files without connecting to ROS, Core or the robot."""
    directory = Path(__file__).parent
    catalogue = yaml.safe_load((directory / "driver.yaml").read_text())
    cards = validation_cards(yaml.safe_load((directory / "config.yaml").read_text()),
                             "helios", None, threading.Lock())
    servo, source = cards
    try:
        for card in cards:
            tool = card.get_tool()
            entry = {"name": tool["name"], "type": tool["type"]}
            if catalogue["cards"].count(entry) != 1:
                raise RuntimeError(f"Expected exactly one validation card: {entry}")
        if servo.enabled or source.mode != "preview":
            raise RuntimeError("Validation image must default to disabled motion and preview")
        if source.get_tool()["topic_out"][0]["format"] != servo.get_tool()["topic_in"][0]["format"]:
            raise RuntimeError("Incompatible validation ports")
    finally:
        source.stop()


if __name__ == "__main__":
    if sys.argv[1:] == ["--check"]:
        check_image()
    else:
        main(validation_cards)
