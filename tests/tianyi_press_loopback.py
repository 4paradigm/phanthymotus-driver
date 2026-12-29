"""Opt-in ROS 2 transport smoke test. Synthetic fixture, unique remaps, loopback only."""
import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from uuid import uuid4

DRIVER = Path(__file__).resolve().parents[1] / "x-humanoid" / "tianyi2.0"
sys.path.insert(0, str(DRIVER))
os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(DRIVER / "dds-local.xml")
os.environ["FASTDDS_DEFAULT_PROFILES_FILE"] = str(DRIVER / "dds-local.xml")
os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ.pop("ROS_DISCOVERY_SERVER", None)

import rclpy
from rclpy.executors import SingleThreadedExecutor
from bodyctrl_msgs.msg import (CmdSetMotorPosition, MotorStatusMsg, MotorStatus,
                               PowerBoardKeyStatus)
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import JointState
from press_demo import DEMO
from press_button_ros import build_card
from weigh import ARM_CMD_TOPIC, ARM_STATUS_TOPIC, FORCE_TOPICS, HAND_CMD_TOPICS, POWER_STATUS_TOPIC


def main():
    prefix = "/press_fixture_" + uuid4().hex
    hand_state = "/inspire_hand/state/right_hand"
    topics = [ARM_STATUS_TOPIC, POWER_STATUS_TOPIC, FORCE_TOPICS["right"], hand_state,
              ARM_CMD_TOPIC, HAND_CMD_TOPICS["right"]]
    args = ["--ros-args"]
    for topic in topics:
        args.extend(["-r", topic + ":=" + prefix + topic])
    context = rclpy.context.Context()
    rclpy.init(args=args, context=context, domain_id=89)
    node = rclpy.create_node("press_fixture", context=context)
    for topic in topics:
        if node.resolve_topic_name(topic) != prefix + topic:
            raise RuntimeError("test remapping failed")
    arm, hand = MotorStatusMsg(), JointState()
    hand.name = list("123456")
    hand.position = [1.] * 6
    arm.status = [MotorStatus(name=i) for i in range(21, 28)]
    power = PowerBoardKeyStatus()
    power.is_power_on.data = True
    force = WrenchStamped()
    pubs = [(node.create_publisher(type(msg), topic, 1), msg)
            for topic, msg in zip(topics, [arm, power, force, hand])]
    history = []

    def move(msg):
        assert [x.name for x in msg.cmds] == list(range(21, 28))
        for x, s in zip(msg.cmds, arm.status):
            s.pos = x.pos
        force.wrench.force.x = 1.2 if arm.status[0].pos < -0.113 else 0.
        history.append(arm.status[0].pos)

    def shape(msg):
        hand.position = list(msg.position)

    def tick():
        for pub, msg in pubs:
            pub.publish(msg)

    node.create_subscription(CmdSetMotorPosition, ARM_CMD_TOPIC, move, 1)
    node.create_subscription(JointState, HAND_CMD_TOPICS["right"], shape, 1)
    node.create_timer(0.01, tick)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    loco = SimpleNamespace(dispatch=lambda *a: {
        "sample_timestamps_ms": {"speed": time.time() * 1000}, "motion_status": "stationary"})
    cfg = {"press_button": {"allow_motion": True, "targets": {"fixture": DEMO}}}
    card = build_card(cfg, SimpleNamespace(ctx_tianyi=context), loco)
    card.simulated = True  # Mark the isolated fixture result, even with the real ROS adapter.
    done = threading.Event()
    card.notify = lambda *a: done.set()
    try:
        card.dispatch("press", {"target": "fixture", "confirm_motion": True})
        assert done.wait(12), "no completion"
        print("ISOLATED ROS FIXTURE", card.last, "arm frames", len(history))
        assert card.last["state"] == "completed" and card.last["contact_detected"]
        assert card.last["retracted"] and not card.last["trigger_verified"]
        assert history[-1] == 0.0 and min(history) > -0.12 and list(hand.position) == [1.] * 6
    finally:
        card.stop()
        executor.shutdown(timeout_sec=1)
        thread.join(1)
        node.destroy_node()
        rclpy.shutdown(context=context)


if __name__ == "__main__":
    main()
