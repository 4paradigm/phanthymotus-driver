"""Spawn target for the isolated A3 Core bridge lifecycle tests.

Keep the child independent of test_device, its fake ROS modules and the
driver's numeric stack. The ready deadline measures the pipe handshake.
"""
import time


def bridge_worker(messages, stop, profile, domain, topic, msg_type, qos, *, monitored):
    assert monitored and qos == 1
    if topic == "/bad_init":
        return
    if topic == "/unsupported":
        messages.send_bytes(b"unsupported_type")
        return
    if topic == "/timeout":
        time.sleep(20)
        return
    messages.send_bytes(b"ready")
    while not stop.is_set():
        time.sleep(.01)
