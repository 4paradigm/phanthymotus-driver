"""Synthetic PICO -> actual ROS2 -> Kuavo preview -> actual ROS2 feedback.

Run only in the documented Docker --network none container, with this checkout
mounted read-only into the existing Kuavo driver image -- the same shape as
`unitree/g1/tests/validate_ros_lifecycle.py`; no separate image is built. No
robot SDK or domain-0 controller is created, and this is not a headset or robot
acceptance test. Not collected by pytest.
"""
from __future__ import annotations

import json
import importlib.util
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import types

DRIVER = Path(__file__).resolve().parents[1]
ROOT = DRIVER.parents[1]
sys.path[:0] = [str(ROOT), str(DRIVER)]
if os.environ.get("KUAVO_TELEOP_ISOLATED_TEST") != "1":
    raise SystemExit("Use --network none --read-only, then set KUAVO_TELEOP_ISOLATED_TEST=1")


def main():
    # Fixed domain 42 is part of the input contract. A separate network namespace
    # prevents this synthetic source from being seen by another robot consumer.
    # Docker Desktop can expose DOWN kernel tunnel templates (tunl0, gre0,
    # etc.) even in a network-none namespace. Only loopback may be UP; an
    # Ethernet/Wi-Fi/active tunnel interface still rejects the test.
    active = {name for _, name in socket.if_nameindex()
              if int((Path("/sys/class/net") / name / "flags").read_text().strip(), 16) & 1}
    if active != {"lo"}:
        raise RuntimeError("Run this check in docker run --network none, not on a robot host")
    profile = Path(os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '/opt/phanthy-motus/dds-local.xml'))
    if not profile.is_file():
        raise RuntimeError("missing_local_dds_profile")
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
    os.environ.setdefault("ROS_LOG_DIR", "/tmp/kuavo-preview-ros")

    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
    from std_msgs.msg import String
    from common.teleop_contract import validate_feedback
    from kuavo_teleop import KuavoTeleopPlugin
    from kuavo_teleop.offline import sample

    context = Context()
    rclpy.init(context=context, domain_id=42)
    plugin = KuavoTeleopPlugin({}, "isolated_test", types.SimpleNamespace(context=context))
    node = Node("synthetic_pico_preview_check", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    qos = QoSProfile(depth=16, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
    publisher = node.create_publisher(String, "/teleop/command", qos)
    received = []
    node.create_subscription(String, "/teleop/state", lambda msg: received.append(json.loads(msg.data)), qos)
    sequence = 0
    cli = None

    display_spec = importlib.util.spec_from_file_location("pico_display", ROOT / "pico/4ultra/ext_vr/feedback.py")
    display = importlib.util.module_from_spec(display_spec)
    display_spec.loader.exec_module(display)

    def wait_for(predicate, timeout=5, *, label="condition"):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
            if predicate():
                return
            if cli is not None and cli.poll() is not None:
                stdout, stderr = cli.communicate()
                raise RuntimeError(f"preview_cli_exited_{cli.returncode}: {stderr}; {stdout}")
        raise RuntimeError(f"DDS preview check timed out ({label}): " + json.dumps({
            "available_feedback": sum(1 for f in received
                                      if f.get("visualization", {}).get("available")),
            "engaged_feedback": sum(1 for f in received if f.get("execution", {}).get("started")),
            "reasons": sorted({f.get("reason") for f in received}),
            "card": plugin.dispatch("info", {}), "command_subscribers": publisher.get_subscription_count(),
            "state_publishers": node.count_publishers("/teleop/state"), "received_feedback": len(received)}))

    def send(*, grip=0., confirm=False, move=False):
        nonlocal sequence
        sequence += 1
        frame = sample(sequence, time.monotonic_ns(), grip=grip, confirm=confirm)
        frame["clock_id"] = plugin.session.clock_id
        if move:
            frame["left"]["position"][0] += .02
            frame["right"]["position"][0] += .02
        msg = String()
        msg.data = json.dumps(frame, allow_nan=False)
        publisher.publish(msg)
        deadline = time.monotonic()+.05
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.005)

    try:
        result = plugin.dispatch("start", {"input_topic": "/teleop/command", "instance_id": "isolated_kuavo"})
        if result["state"] == "error":
            raise RuntimeError(result["error"])
        wait_for(lambda: publisher.get_subscription_count() > 0 and node.count_publishers("/teleop/state") > 0, 10,
                 label="card_discovery")
        if received:
            raise RuntimeError("feedback_published_before_first_valid_input")
        send()
        wait_for(lambda: bool(received))
        for _ in range(24):
            send(confirm=True)
        if not plugin.session.info()["mapped"]:
            raise RuntimeError("baseline_not_established")
        send()
        for _ in range(6):
            send(grip=1., move=True)
        wait_for(lambda: any(f["visualization"]["available"] for f in received))
        feedback = next(f for f in reversed(received) if f["visualization"]["available"])
        validate_feedback(feedback, instance_id="offline_pico", clock_id=plugin.session.clock_id,
                          now_ns=time.monotonic_ns())
        display.validate_display(feedback)
        if feedback["execution"]["armed"] or feedback["visualization"]["measured"]:
            raise RuntimeError("synthetic_preview_claimed_real_motion_or_measurement")
        send()
        wait_for(lambda: not plugin.session.info()["preview_engaged"])
        # A paused input now drops the target and keeps the session; it must not
        # surface an error reason the headset would paint as a failure.
        wait_for(lambda: plugin.session.info()["preview"] is None)
        reason = plugin.session.info()["reason"]
        if reason and ("error" in reason or reason.endswith("_failed")):
            raise RuntimeError("paused_input_surfaced_an_error:" + reason)
        if plugin.dispatch("stop", {})["state"] != "idle":
            raise RuntimeError("stop_failed")
        result = plugin.dispatch("start", {"input_topic": "/teleop/command"})
        if result["state"] == "error":
            raise RuntimeError("restart_failed:" + result["error"])
        wait_for(lambda: publisher.get_subscription_count() > 0)
        send()
        wait_for(lambda: plugin.session.info()["accepted_inputs"] > sequence-1)
        if plugin.session.info()["mapped"]:
            raise RuntimeError("restart_restored_an_old_mapping")
        plugin.stop()
        wait_for(lambda: publisher.get_subscription_count() == 0 and node.count_publishers("/teleop/state") == 0,
                 label="card_shutdown_discovery")
        received.clear()
        cli_env = dict(os.environ)
        cli_env["PYTHONPATH"] = os.pathsep.join([str(ROOT), str(DRIVER), cli_env.get("PYTHONPATH", "")])
        cli = subprocess.Popen([sys.executable, "-m", "kuavo_teleop.preview", "--status-period", "1"],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                               env=cli_env)
        wait_for(lambda: publisher.get_subscription_count() > 0 and node.count_publishers("/teleop/state") > 0, 10,
                 label="cli_discovery")
        send()
        wait_for(lambda: bool(received), label="cli_input_feedback")
        for _ in range(24):
            send(confirm=True)
        send()
        send(grip=1., move=True)
        wait_for(lambda: any(f["visualization"]["available"] for f in received))
        feedback = next(f for f in reversed(received) if f["visualization"]["available"])
        validate_feedback(feedback, instance_id="offline_pico", clock_id=plugin.session.clock_id,
                          now_ns=time.monotonic_ns())
        display.validate_display(feedback)
        cli.terminate()
        stdout, stderr = cli.communicate(timeout=5)
        if cli.returncode != 0:
            raise RuntimeError("device_preview_cli_failed:" + stderr)
        statuses = [json.loads(line) for line in stdout.splitlines()]
        if not statuses or any(status["actuation_enabled"] for status in statuses):
            raise RuntimeError("device_preview_cli_invalid_status")
        print(json.dumps({"passed": True, "transport": "real_ros2_dds", "domain_id": 42,
                          "input": "synthetic", "actuation_enabled": False,
                          "checks": ["discovery", "input", "baseline", "dual_arm_ik", "feedback_contract",
                                     "pico_display_contract", "release", "stale_input", "stop_and_restart",
                                     "device_only_cli_input_and_signal_shutdown"]}))
    finally:
        if cli is not None and cli.poll() is None:
            cli.terminate()
            try:
                cli.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                cli.kill()
                cli.communicate()
        plugin.stop()
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"ROS CHECK FAILED: {exc}", file=sys.stderr)
        raise SystemExit(1)
