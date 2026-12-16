"""One-shot read-only A3 integration capture, no command publishers or mode change.

Run only inside the deployed image, with its constrained robot DDS profile.
Publishes no data, creates no ROS daemon, performs one GetAction request.
Unknown stop/authority facts remain explicitly unknown in the output.
"""
import json
import os
from pathlib import Path
import platform
import time
import urllib.request


def wrapper_bytes(data):
    """Normalize ROS byte[] representations, matching A3Nodes._wrapper_bytes.

    Humble/Jazzy can expose octets as bytes, integer arrays or lists of bytes.
    A failed conversion must stay unknown, never become estop=false.
    """
    if isinstance(data, (list, tuple)):
        return b"".join(bytes([part]) if type(part) is int else bytes(part) for part in data)
    return bytes(data)


def capture(seconds=5., *, profile_path="/work/agibot/A3/dds-profile.xml", output_dir="/tmp"):
    from common import logsafe
    logsafe.install(check_fd=False)
    profile = Path(profile_path)
    if not profile.is_file():
        raise ValueError("running_a3_robot_dds_profile_required")
    os.environ.update(ROS_DOMAIN_ID="232", RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
        ROS_SUPER_CLIENT="TRUE", ROS_DISCOVERY_SERVER="10.42.10.10:11811;10.42.10.12:11811",
        FASTRTPS_DEFAULT_PROFILES_FILE=str(profile), ROS_LOCALHOST_ONLY="0")
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    result = {"schema": "motus.a3.integration-probe/1", "read_only": True,
        "platform": platform.platform(), "sample_seconds": seconds, "samples": {},
        "graph": {}, "errors": [], "mode": None,
        "unverified": {"motion_player_control_handover": None, "stop_strategy": None,
            "stop_confirmation": None, "tcp_measured": None, "master_motion_permission": None}}
    request = urllib.request.Request(
        "http://10.42.10.12:56322/rpc/aimdk.protocol.MotionControlActionService/GetAction",
        data=b"{}", headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(request, timeout=5.) as response:
            result["mode"] = json.load(response)
    except Exception as exc:
        result["errors"].append("GetAction: "+str(exc))
    rclpy.init()
    node = Node("a3_readonly_integration_probe")
    subscriptions = []
    observations = {}
    topics = {group: f"/motion/control/{group}_joint_state" for group in ("arm", "waist", "hand")}
    def observe(msg, group):
        now = time.monotonic_ns()
        item = observations.setdefault(group, {"count": 0, "first_ns": now,
            "last_ns": now, "last_stamp_ns": None, "stamp_advances": 0, "stamp_regressions": 0,
            "max_receive_gap_ns": 0})
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if item["last_stamp_ns"] is not None:
            item["stamp_advances"] += stamp > item["last_stamp_ns"]
            item["stamp_regressions"] += stamp < item["last_stamp_ns"]
        item["max_receive_gap_ns"] = max(item["max_receive_gap_ns"], now-item["last_ns"])
        item.update(count=item["count"]+1, last_ns=now, last_stamp_ns=stamp,
            names=list(msg.name), positions=list(msg.position), velocity_count=len(msg.velocity),
            effort_count=len(msg.effort), frame_id=msg.header.frame_id)
    try:
        for group, topic in topics.items():
            subscriptions.append(node.create_subscription(JointState, topic,
                lambda msg, group=group: observe(msg, group),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)))
        estop_topic = "/hal_state/emergency/pb_3Aaimdk_2Eprotocol_2EEmergencyStateChannel"
        try:
            from ros2_plugin_proto.msg import RosMsgWrapper
            from aimdk.protocol.hal.state.hal_state_channel_pb2 import EmergencyStateChannel
            from google.protobuf.json_format import MessageToDict
            def emergency(msg):
                try:
                    parsed = EmergencyStateChannel()
                    parsed.ParseFromString(wrapper_bytes(msg.data))
                    result["estop"] = {"received_ns": time.monotonic_ns(),
                        "value": MessageToDict(parsed, preserving_proto_field_name=True)}
                except Exception as exc:
                    result["estop_decode_error"] = str(exc)
            subscriptions.append(node.create_subscription(RosMsgWrapper, estop_topic, emergency,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)))
        except ImportError as exc:
            result["errors"].append("estop decoder unavailable: "+str(exc))
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.02)
        for group, item in observations.items():
            elapsed = (item["last_ns"]-item["first_ns"])/1e9
            result["samples"][group] = {**item,
                "receive_hz": (item["count"]-1)/elapsed if elapsed > 0 else None,
                "age_ms_at_end": (time.monotonic_ns()-item["last_ns"])/1e6}
        inspected = [*topics.values(), "/motion/control/arm_joint_command",
                     "/motion/control/pnc/arm_joint_command", estop_topic]
        for topic in inspected:
            result["graph"][topic] = {"publishers": [
                {"node": info.node_name, "namespace": info.node_namespace,
                 "type": info.topic_type, "reliability": str(info.qos_profile.reliability)}
                for info in node.get_publishers_info_by_topic(topic)],
                "subscriber_count": len(node.get_subscriptions_info_by_topic(topic))}
        result["model_candidates"] = []
        import hashlib
        for model in Path(__file__).resolve().parents[1].glob("resource/a3*.urdf"):
            result["model_candidates"].append({"name": model.name,
                "sha256": hashlib.sha256(model.read_bytes()).hexdigest()})
    finally:
        node.destroy_node()
        rclpy.shutdown()
    # A single JSON document goes to a file, not through the bounded log writer.
    path = Path(output_dir)/("a3-integration-probe-"+time.strftime("%Y%m%d-%H%M%S")+".json")
    path.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    print("Integration probe file: "+str(path))
    return path


if __name__ == "__main__":
    capture()
