"""Shared helpers for isolated Fast DDS publisher processes."""

import os
from contextlib import contextmanager
from queue import Empty, Full


@contextmanager
def core_publisher_node(profile, domain, name):
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ.pop("FASTDDS_DEFAULT_PROFILES_FILE", None)
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile

    import rclpy
    from rclpy.node import Node

    rclpy.init(domain_id=domain)
    try:
        node = Node(name)
        try:
            yield node
        finally:
            node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def put_latest(messages, item):
    """Replace a pending sample without blocking the producer."""
    try:
        messages.put_nowait(item)
        return True
    except Full:
        pass
    try:
        messages.get_nowait()
    except Empty:
        # A reader can take the previous item before the feeder releases capacity.
        pass
    try:
        messages.put_nowait(item)
        return True
    except Full:
        return False
