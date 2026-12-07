"""Jetson entry: only the Q1 screen expression actuator."""
from common.vendor_runtime import run_driver
from expression import ExpressionCard


def plugins(config, namespace, ros):
    return [ExpressionCard(namespace, ros, config["ros"]["robot_domain_id"])]


if __name__ == "__main__":
    run_driver(__file__, "q1-jetson-expression", "q1-jetson-expression", plugins)
