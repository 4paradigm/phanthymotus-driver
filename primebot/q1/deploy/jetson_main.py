"""Jetson entry: only the Q1 joints card and its kinematic resource."""
from common.vendor_runtime import run_driver
from joints import JointsCard


def plugins(config, namespace, ros):
    return [JointsCard(namespace, ros, config["ros"]["robot_domain_id"])]


if __name__ == "__main__":
    run_driver(__file__, "q1-jetson-joints", "q1-jetson-joints", plugins)
