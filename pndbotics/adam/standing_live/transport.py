"""SPPRO motion output and independent DDS, PAC and controller observations."""
import json
import math
import os
import re
import subprocess
import threading
import time

from estop import EStopPlugin
from standing_mpc import StandingStatus
from .transition import MAX_AGE, NOMINAL as PERIOD

PAC_MS = 1000
OBSERVE_SEC = 3.
BODY = ("dof_pos/waistRoll", "dof_pos/waistPitch", "dof_pos/waistYaw",
        "dof_pos/neckYaw", "dof_pos/neckPitch") + tuple(
    f"dof_pos/{joint}_{side}" for side in ("Left", "Right")
    for joint in ("shoulderPitch", "shoulderRoll", "shoulderYaw", "elbow",
                  "wristYaw", "wristPitch", "wristRoll"))
LEGS = tuple(f"{joint}_{side}" for side in ("Left", "Right") for joint in
             ("hipPitch", "hipRoll", "hipYaw", "kneePitch", "anklePitch", "ankleRoll"))
JOINTS = LEGS + tuple(k.removeprefix("dof_pos/") for k in BODY)
IY = JOINTS.index("neckYaw")
IP = JOINTS.index("neckPitch")


def emit(event, **fields):
    print(json.dumps(dict(event=event, utc_ns=time.time_ns(), ns=time.monotonic_ns(), **fields),
                     ensure_ascii=False, allow_nan=False, separators=(",", ":")), flush=True)


def aligned(q):
    if len(q) != 31 or not all(map(math.isfinite, q)):
        raise ValueError("need 31 finite encoder positions")
    by_name = dict(zip(JOINTS, q, strict=True))
    return {k: by_name[k.removeprefix("dof_pos/")] for k in BODY}


def preflight(state, cmd, pac, now, *, event_utc_ns=None):
    """Hard readiness checks only. Quiet/settle speed is Transition's job.

    A single instantaneous dq spike is a normal vendor adjustment; judging it
    here would duplicate (and contradict) the recoverable quiet-window gate.
    """
    for name, data in (("LowState", state), ("existing LowCmd", cmd)):
        if data is None:
            raise ValueError("missing " + name)
        age = now - data["received"]
        if not 0 <= age <= MAX_AGE:
            raise ValueError(f"{name} age {age:.3f}s outside 0..{MAX_AGE}s")
        wall_ns = time.time_ns() if event_utc_ns is None else event_utc_ns
        source_age = (wall_ns - data["source_ns"]) / 1e9
        if not 0 <= source_age <= MAX_AGE:
            raise ValueError(f"{name} source age {source_age:.3f}s outside 0..{MAX_AGE}s")
        if len(data["q"]) != 31 or not all(map(math.isfinite, data["q"])):
            raise ValueError(f"invalid {name} positions")
    if not pac.get("standing_ready") or pac.get("emergency_stop") is not False:
        raise ValueError(pac.get("standing_reason") or pac.get("message") or "MPC Stand or PAC unavailable")
    if pac.get("poll_age_ms") is None or not 0 <= pac["poll_age_ms"] <= PAC_MS:
        raise ValueError(f"PAC age {pac.get('poll_age_ms')}ms outside 0..{PAC_MS}")
    if len(state["state"]) != 31 or len(state["dq"]) != 31:
        raise ValueError("incomplete motor feedback")
    for i, (status, dq) in enumerate(zip(state["state"], state["dq"], strict=True)):
        if status or not math.isfinite(dq):
            raise ValueError(f"{JOINTS[i]} code={status}, dq={dq} rad/s")
    if max(abs(state["q"][i]) for i in (IY, IP)) > math.radians(60):
        raise ValueError("neck feedback outside mechanical range ±60°")


class Sensors:
    """Volatile best-effort readers. Never create a DDS writer or a vendor control client."""
    def __init__(self):
        from cyclonedds.domain import Domain, DomainParticipant
        from cyclonedds.sub import DataReader
        from cyclonedds.topic import Topic
        from cyclonedds.qos import Qos, Policy
        from pndbotics_sdk_py.idl.pnd_adam.msg.dds_ import LowState_, LowCmd_
        self.domain = Domain(0, '<CycloneDDS><Domain Id="0"><General><Interfaces>'
                             '<NetworkInterface name="eth0"/></Interfaces></General></Domain></CycloneDDS>')
        self.participant = DomainParticipant(0)
        qos = Qos(Policy.Reliability.BestEffort, Policy.History.KeepLast(1))
        self.readers = {name: DataReader(self.participant, Topic(self.participant, name, typ), qos)
                        for name, typ in (("rt/lowstate", LowState_), ("rt/lowcmd", LowCmd_))}
        self.latest = {}
        self.mpc = StandingStatus("10.10.20.127")
        # No executor: the plugin only reads PAC and the two MPC getter RPCs.
        self.power = EStopPlugin({}, "stand_yaw", None, self.mpc)
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.poll, daemon=True)
        self.thread.start()

    def poll(self):
        while not self.done.is_set():
            self.power._refresh()
            self.done.wait(1 / self.power.poll_rate_hz)

    def close(self):
        self.done.set()
        self.thread.join(timeout=5)
        self.mpc.close()

    def read(self):
        for name, reader in self.readers.items():
            for msg in reader.take(1):
                info = msg.sample_info
                if not info.valid_data:
                    continue
                old = self.latest.get(name)
                if old and old["source"] != info.publication_handle:
                    raise ValueError(f"{name} writer changed")
                if old and old["source_ns"] >= info.source_timestamp:
                    continue
                row = dict(received=time.monotonic(), source_ns=info.source_timestamp,
                           source=info.publication_handle, mode_pr=msg.mode_pr)
                if name == "rt/lowstate":
                    if old and old["tick"] == msg.tick:
                        continue
                    if old and (msg.tick - old["tick"]) % (1 << 32) >= 1 << 31:
                        raise ValueError("LowState tick regressed")
                    motors = msg.motor_state
                    row.update(tick=msg.tick, state=[m.state for m in motors],
                               tau_est=[m.tau_est for m in motors], ypr=list(msg.imu_state.ypr),
                               gyro=list(msg.imu_state.gyroscope))
                else:
                    motors = msg.motor_cmd
                row.update(q=[m.q for m in motors], dq=[m.dq for m in motors], mode=[m.mode for m in motors])
                self.latest[name] = row
        return self.latest.get("rt/lowstate"), self.latest.get("rt/lowcmd"), self.power.cached_status()


class LocalRos:
    """Read end first. No publishing entity is constructed until follow after discovery."""
    def __init__(self):
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or os.environ.get("ROS_DOMAIN_ID", "0") != "0":
            raise ValueError("NUC ROS 2 loopback domain 0 required")
        self.context = Context()
        self.context.init(args=[], domain_id=0, initialize_logging=False)
        self.node = Node("stand_yaw_" + str(os.getpid()), context=self.context, enable_rosout=False,
                         start_parameter_services=False, use_global_arguments=False)
        self.message = JointState
        self.received = 0
        self.pub = self.peer = self.discovery = None
        self.node.create_subscription(JointState, "/robot_states", self.record, qos_profile_sensor_data)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)

    def record(self, msg):
        self.received += 1
        emit("robot_states", stamp=[msg.header.stamp.sec, msg.header.stamp.nanosec],
             names=list(msg.name), position=list(msg.position))

    def graph(self):
        n = self.node
        return dict(robot_states=[e.node_name for e in n.get_publishers_info_by_topic("/robot_states")],
                    subscribers=[e.node_name for e in n.get_subscriptions_info_by_topic("/joint_states")],
                    writers=[e.node_name for e in n.get_publishers_info_by_topic("/joint_states")],
                    samples=self.received)

    def observe(self):
        self.executor.spin_once(timeout_sec=0.)

    def receiver(self, *, discovering=False):
        from rclpy.qos import ReliabilityPolicy
        peers = self.node.get_subscriptions_info_by_topic("/joint_states")
        writers = self.node.get_publishers_info_by_topic("/joint_states")
        if discovering:
            # Log the exact sample used for admission, including unresolved DDS names.
            snapshot = dict(subscribers=[
                dict(node=p.node_name, namespace=p.node_namespace, type=p.topic_type,
                     reliability=p.qos_profile.reliability.name, gid=bytes(p.endpoint_gid).hex())
                for p in peers], writers=[w.node_name for w in writers])
            if snapshot != self.discovery:
                self.discovery = snapshot
                emit("receiver_discovery", **snapshot)
        if len(writers) != int(self.pub is not None) or any(
                w.node_name != self.node.get_name() for w in writers):
            raise ValueError("another /joint_states publisher is present")
        # Discovery can lag the endpoint. Never wait on an ownership conflict
        # or substitute a new endpoint once a receiver has been selected.
        pending = discovering and self.peer is None and self.pub is None
        if pending and not peers:
            return None
        if len(peers) != 1:
            raise ValueError("exclusive SPPRO receiver unavailable")
        peer = peers[0]
        name, qos = peer.node_name, peer.qos_profile.reliability
        expected = "adam_joint_state_subscriber"
        if name != expected or qos != ReliabilityPolicy.RELIABLE:
            if (pending and name in ("", "_NODE_NAME_UNKNOWN_", expected)
                    and qos in (ReliabilityPolicy.RELIABLE, ReliabilityPolicy.UNKNOWN,
                                ReliabilityPolicy.SYSTEM_DEFAULT)):
                return None
            raise ValueError("exclusive SPPRO receiver unavailable")
        gid = bytes(peer.endpoint_gid)
        if self.peer is not None and self.peer != gid:
            raise ValueError("SPPRO receiver changed")
        return gid

    def connect(self, session, observe_entry):
        end = time.monotonic() + 2
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=PERIOD)
            observe_entry()
            if session.status() != "start":
                raise ValueError("MPC left reception during discovery")
            if self.pub is None:
                if self.node.count_subscribers("/joint_states") == 0:
                    continue
                self.peer = self.receiver()
                self.pub = self.node.create_publisher(self.message, "/joint_states", 1)
            if self.pub.get_subscription_count() == 1:
                self.receiver()
                return
        raise ValueError("no matching SPPRO receiver")

    def send(self, values):
        self.receiver()
        if self.pub.get_subscription_count() != 1:
            raise ValueError("lost SPPRO subscription")
        msg = body_message(self.message(), self.node.get_clock().now().to_msg(), values)
        start_ns = time.time_ns()
        self.pub.publish(msg)
        return start_ns, time.time_ns()

    def disconnect(self):
        if self.pub is not None:
            self.node.destroy_publisher(self.pub)
            self.pub = None

    def close(self):
        self.disconnect()
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.shutdown()


def body_message(msg, stamp, values):
    # Use the same named upper-body fields as the isolated Stand yaw experiment.
    if set(values) != set(BODY) or not all(map(math.isfinite, values.values())):
        raise ValueError("expected exactly 19 finite body references")
    msg.header.stamp = stamp
    msg.name = list(BODY)
    msg.position = [float(values[k]) for k in BODY]
    msg.velocity = [0.] * len(BODY)
    msg.effort = [0.] * len(BODY)
    return msg


class Session:
    """Watch only new events from the running MPC service. Stand alone is not ownership."""
    def __init__(self):
        self.event = self.start_at = self.start_utc_ns = None
        self.end_seen = False
        self.armed_at = None
        self.log = subprocess.Popen(
            ["journalctl", "--quiet", "--follow", "--lines=0", "--unit=pnd_adam_dds.service",
             "--output=json", "--output-fields=MESSAGE", "--no-pager", "--grep=real time retarget|Retarget/teleop session cleared"],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, text=True)
        self.thread = threading.Thread(target=self.watch, daemon=True)
        self.thread.start()

    def arm(self):
        self.armed_at = time.monotonic()

    def watch(self):
        try:
            for line in self.log.stdout:
                entry = json.loads(line)
                msg = entry["MESSAGE"]
                if isinstance(msg, list):  # journald encodes ANSI-colored text as bytes
                    msg = bytes(msg).decode("utf-8", "replace")
                match = re.search(r"real time retarget (post handle|start|stop|end)\b", msg)
                if match:
                    marker = match[1]
                elif "Retarget/teleop session cleared" in msg:
                    marker = "session cleared"
                else:
                    continue
                stamp = int(entry["__MONOTONIC_TIMESTAMP"]) / 1e6
                if marker == "start":
                    if self.event or self.armed_at is None or stamp <= self.armed_at:
                        marker = "unexpected start"
                    else:
                        self.start_at = stamp
                        self.start_utc_ns = int(entry["__REALTIME_TIMESTAMP"]) * 1000
                if marker == "end":
                    self.end_seen = True
                self.event = marker
                emit("controller_event", marker=marker, journal_monotonic=stamp)
        except (ValueError, KeyError, TypeError):
            self.event = "invalid journal"

    def status(self):
        if self.log.poll() is not None or self.event == "invalid journal":
            raise ValueError("MPC session log unavailable")
        return self.event

    def close(self):
        self.log.terminate()
        self.log.wait(timeout=2)
        self.thread.join(timeout=1)
        self.log.stdout.close()
