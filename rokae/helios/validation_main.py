"""Dedicated entry point for the non-production servo-validation Docker target."""

from .main import main
from .eef_test_source import EefTestSource
from .servo_eef import HeliosServoEef


def validation_cards(config, namespace, ros2, motion_gate):
    servo = HeliosServoEef(config, namespace, ros2, motion_gate)
    return servo, EefTestSource(namespace, ros2, servo)


if __name__ == "__main__":
    main(validation_cards)
