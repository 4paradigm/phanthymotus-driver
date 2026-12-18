"""Isolated ROS bridge for A3 PICO teleop.

In preview mode, robot domain only subscribes and never publishes.
In live mode, robot_live child subscribes arm/waist/estop/command,
polls mode and player authority independently, and publishes validated 14-DOF references.
Core input FIFO is bounded; overflow latches a fault rather than dropping a
release edge. Feedback uses latest snapshots. No ROS daemon is started/stopped.
"""
from collections import deque
import copy
from http.client import HTTPConnection
import json
import math
import os
from pathlib import Path
import queue
import socket
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

from .teleop_worker import python_command
from .teleop_executor import ReferenceExecutor
from .teleop_kinematics import (ARM_REFERENCE_LIMIT_RAD_S, JOINT_NAMES, START_SPEED_RAD_S,
                                TRACKING_SPEED_RAD_S, finite_vector)
from .teleop_output import (ESTOP_AGE_NS, RosJointReferenceWriter, decode_emergency,
                            decode_motion, emergency_state)
from .teleop_motion_player import (
    AUTHORITY_AGE_NS, EXTERNAL_QUIET_NS, MDU_ENV, PROBE_PERIOD_S, PlayerListening,
    mdu_address, require_closed_listener,
)


# Match A3 locomotion's GetAction cadence and RPC budget. One poll period,
# one response and 100 ms scheduling margin fit inside two periods. Age is
# measured from request start, independently of the arm writer's 100 Hz loop.
MODE_PERIOD_NS = 500_000_000
MODE_RPC_TIMEOUT_NS = 400_000_000
MODE_AGE_NS = 2 * MODE_PERIOD_NS


class JointSamples:
    """Receive-time snapshots; source stamps must progress but are not clock-synced."""
    def __init__(self):
        self.groups, self.stamps = {}, {}
        self.epoch, self.dirty = 1, False

    def update(self, group, names, positions, stamp_ns, received_ns):
        count = {"arm": 14, "waist": 3}.get(group)
        if count is None or not isinstance(names, (list, tuple)) or len(names) != count:
            raise ValueError("invalid_joint_feedback")
        if any(not isinstance(n, str) or not n for n in names) or len(set(names)) != count:
            raise ValueError("invalid_joint_feedback")
        values = finite_vector(positions, count, "joint_feedback")
        if type(stamp_ns) is not int or stamp_ns <= 0:
            raise ValueError("joint_source_timestamp_missing")
        if type(received_ns) is not int or received_ns < 0:
            raise ValueError("invalid_joint_receive_time")
        old = self.stamps.get(group)
        if old == stamp_ns:
            return False
        if old is not None and stamp_ns < old:
            self.groups.clear()
            self.stamps.clear()
            self.epoch += 1
        self.stamps[group] = stamp_ns
        self.groups[group] = {"name": list(names), "position": list(values),
                              "received_ns": received_ns, "source_stamp_ns": stamp_ns}
        self.dirty = True
        return True

    def snapshot(self):
        if set(self.groups) != {"arm", "waist"} or not self.dirty:
            return None
        self.dirty = False
        return {"kind": "feedback", "groups": copy.deepcopy(self.groups), "epoch": self.epoch}


class ArmSettle:
    """Observe distinct, same-epoch arm samples after the publisher has been cut."""

    SAMPLE_AGE_NS = 200_000_000  # 停发后的低速观测窗口独立于实时跟踪时效。

    def __init__(self, samples):
        self.samples = samples
        self.changed = threading.Condition()
        self.cut_ns = None
        self.velocity = None
        self.low = deque(maxlen=2)
        self.measuring = False
        self.peak_feedback = None

    def begin_measurement(self):
        with self.changed:
            self.peak_feedback = None
            self.measuring = True

    def update(self, group, msg, received_ns):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        with self.changed:
            try:
                fresh = self.samples.update(group, list(msg.name), list(msg.position), stamp, received_ns)
            except ValueError:
                self.low.clear()
                raise
            if not fresh or (self.cut_ns is None and not self.measuring):
                return
            if group == "arm":
                velocities = getattr(msg, "velocity", ())
                valid = (set(msg.name) == set(JOINT_NAMES) and len(velocities) == len(JOINT_NAMES)
                         and all(type(v) in (int, float) and math.isfinite(v) for v in velocities))
                speed = max(map(abs, velocities)) if valid else None
                if self.measuring and speed is not None:
                    self.peak_feedback = max(self.peak_feedback or 0., speed)
                if self.cut_ns is None or received_ns <= self.cut_ns:
                    return
                self.velocity = speed
                if self.velocity is not None and self.velocity < .05:
                    self.low.append(received_ns)
                else:
                    self.low.clear()
            self.changed.notify_all()  # A waist timestamp reset also changes the feedback epoch.

    def cut_and_wait(self, live_writer, stop):
        epoch = self.samples.epoch
        live_writer.cut()
        with self.changed:
            self.measuring = False
            self.cut_ns = time.monotonic_ns()
            deadline = time.monotonic() + .4
            self.velocity = None
            self.low.clear()
            try:
                while not stop.is_set() and self.samples.epoch == epoch:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    # At least two consecutive low-speed observations. The last
                    # must be acquired after the 30 ms command gap, not just read later.
                    now = time.monotonic_ns()
                    if (len(self.low) == 2 and self.low[1] > self.cut_ns + ReferenceExecutor.MAX_GAP_NS
                            and now - self.SAMPLE_AGE_NS <= self.low[0] < self.low[1] <= now):
                        return True, self.velocity
                    self.changed.wait(remaining)
                return False, self.velocity
            finally:
                self.cut_ns = None


def core_environment(profile):
    root = ET.parse(profile).getroot()
    for element in root.iter():
        element.tag = element.tag.split("}")[-1]
    participants = root.findall(".//participant")
    defaults = [p for p in participants if p.get("is_default_profile") == "true"]
    if len(defaults) != 1 or defaults[0].findtext("rtps/useBuiltinTransports") != "false":
        raise ValueError("loopback_dds_profile_required")
    descriptors = {d.findtext("transport_id"): d for d in root.findall(".//transport_descriptor")}
    refs = defaults[0].findall("rtps/userTransports/transport_id")
    if not refs:
        raise ValueError("loopback_dds_profile_required")
    for ref in refs:
        descriptor = descriptors.get(ref.text)
        if descriptor is None or descriptor.findtext("type") != "UDPv4" or [
                node.text for node in descriptor.findall("interfaceWhiteList/address")] != ["127.0.0.1"]:
            raise ValueError("loopback_dds_profile_required")
    env = dict(os.environ)
    for name in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "FASTDDS_DEFAULT_PROFILES_FILE",
                 "CYCLONEDDS_URI"):
        env.pop(name, None)
    env.update(ROS_DOMAIN_ID="42", RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
               FASTRTPS_DEFAULT_PROFILES_FILE=str(profile), ROS_LOCALHOST_ONLY="0")
    return env


class PreviewBridge:
    def __init__(self, profile="/opt/phanthy-motus/dds-local.xml", *, live=False, robot_profile=None):
        self.live = bool(live)
        self.lock = threading.Lock()
        self.stop_ack_cond = threading.Condition(self.lock)
        self.stop_ack_seq = 0
        self.stop_acks = {}
        self.arm_write_lock = threading.Lock()
        self.events = deque(maxlen=128)
        self.latest = {}
        self.pending_state = queue.Queue(maxsize=1)
        self.fault = None
        self.closed = threading.Event()
        self.children = []
        self.readers = []
        self.protocol_streams = []
        self.ready = set()
        self.sequence = 0
        robot_role = "robot_live" if self.live else "robot"
        try:
            for role in ("core", robot_role):
                env = core_environment(profile) if role == "core" else dict(os.environ)
                if role != "core":
                    env.update(ROS_DOMAIN_ID="232", RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                               ROS_SUPER_CLIENT="TRUE", ROS_LOCALHOST_ONLY="0")
                    if self.live:
                        env["ROS_DISCOVERY_SERVER"] = f"10.42.10.10:11811;{mdu_address(env.get(MDU_ENV))}:11811"
                        candidate = robot_profile or env.get("FASTRTPS_DEFAULT_PROFILES_FILE") or "/opt/phanthy-motus/data/a3-relay/dds-profile.xml"
                        if candidate and Path(candidate).is_file():
                            env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(candidate)
                parent_channel, child_channel = socket.socketpair()
                try:
                    child = subprocess.Popen(python_command()+["-m", "agibot.A3.teleop_bridge", role,
                        str(child_channel.fileno())], pass_fds=(child_channel.fileno(),),
                        cwd=str(Path(__file__).resolve().parents[2]), env=env,
                        stdin=subprocess.PIPE, stdout=None, stderr=None, text=True, bufsize=1)
                except BaseException:
                    parent_channel.close()
                    raise
                finally:
                    child_channel.close()
                protocol = parent_channel.makefile("r", encoding="utf-8")
                parent_channel.close()
                self.protocol_streams.append(protocol)
                self.children.append(child)
                reader = threading.Thread(target=self._read, args=(child, role, protocol), daemon=True)
                reader.start()
                self.readers.append(reader)
            self.writer = threading.Thread(target=self._write, daemon=True)
            self.writer.start()
            deadline = time.monotonic()+8
            while len(self.ready) != 2 and time.monotonic() < deadline:
                self.check()
                time.sleep(.01)
            if len(self.ready) != 2:
                raise ValueError("preview_bridge_startup_timeout")
        except BaseException:
            self.close()
            raise

    def _read(self, child, role, protocol=None):
        try:
            stream = protocol if protocol is not None else child.stdout
            while not self.closed.is_set():
                line = stream.readline(131073)
                if not line:
                    break
                if len(line) > 131072 or not line.endswith("\n"):
                    raise ValueError("bridge_event_too_large")
                value = json.loads(line)
                value["bridge_parent_received_ns"] = time.monotonic_ns()
                kind = value.get("kind")
                with self.lock:
                    if kind == "ready":
                        self.ready.add(role)
                    elif kind == "startup_error":
                        self.fault = value["reason"]
                    elif kind == "feedback" and role in ("robot", "robot_live"):
                        self.sequence += 1
                        value["sequence"] = self.sequence
                        self.latest[kind] = value
                    elif role == "robot_live" and kind in ("mode", "estop", "authority"):
                        # A negative probe must reach the controller even if
                        # another successful poll arrives before the next drain.
                        pending = self.latest.get(kind)
                        if pending is None or kind == "estop" or (
                                kind == "authority" and pending.get("motion_player_stopped") is True
                                or kind == "mode" and decode_motion(pending.get("value")) is True):
                            self.latest[kind] = value
                    elif kind == "arm_stop_ack" and role == "robot_live":
                        self.stop_acks[value.get("seq")] = value
                        self.stop_ack_cond.notify_all()
                    else:
                        if len(self.events) == self.events.maxlen:
                            raise ValueError("preview_input_overflow")
                        self.events.append(value)
        except Exception as exc:
            self.fault = str(exc)
        finally:
            if not self.closed.is_set():
                self.fault = self.fault or "preview_bridge_process_exited"
            cond = getattr(self, "stop_ack_cond", None)
            if cond is not None:
                with cond:
                    cond.notify_all()

    def drain(self):
        self.check()
        with self.lock:
            # Coalesce state only. Process it in priority order before every queued input edge.
            order = ("mode", "authority", "estop", "feedback")
            events = [self.latest[key] for key in order if key in self.latest]
            self.latest.clear()
            events.extend(self.events)
            self.events.clear()
            return events

    def begin_arm_output(self, *, replay=False):
        # Ordered on the same pipe as CUT. Only a new lease can reopen a writer.
        if not self.live:
            raise ValueError("live_mode_required_for_arm_output")
        with self.arm_write_lock:
            self.check()
            self.children[1].stdin.write(json.dumps({"kind": "arm_begin", "replay": replay}) + "\n")
            self.children[1].stdin.flush()

    def stop_arm_output(self, timeout=.6):
        if not self.live:
            return {"confirmed": False, "reason": "not_live_bridge"}
        self.check()
        with self.stop_ack_cond:
            self.stop_ack_seq += 1
            seq = self.stop_ack_seq
        payload = json.dumps({"kind": "arm_stop", "seq": seq}, separators=(",", ":")) + "\n"
        with self.arm_write_lock:
            if self.closed.is_set() or len(self.children) < 2 or self.children[1].poll() is not None:
                raise ValueError("robot_live_bridge_unavailable")
            self.children[1].stdin.write(payload)
            self.children[1].stdin.flush()
        deadline = time.monotonic() + timeout
        with self.stop_ack_cond:
            while seq not in self.stop_acks:
                if self.fault or self.closed.is_set():
                    return {"confirmed": False, "reason": self.fault or "bridge_closed"}
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return {"confirmed": False, "reason": "arm_stop_ack_timeout"}
                self.stop_ack_cond.wait(remaining)
            return self.stop_acks.pop(seq)

    def send_arm_reference(self, names, positions, velocities, efforts, *, deadline_ns=None, rate_limit_rad_s):
        if not self.live:
            raise ValueError("live_mode_required_for_arm_output")
        self.check()
        payload = json.dumps({
            "kind": "arm_command",
            "submitted_ns": time.monotonic_ns(),
            "deadline_ns": deadline_ns,
            "rate_limit_rad_s": rate_limit_rad_s,
            "names": list(names),
            "positions": list(positions),
            "velocities": list(velocities),
            "efforts": list(efforts),
        }, allow_nan=False, separators=(",", ":")) + "\n"
        with self.arm_write_lock:
            if self.closed.is_set() or len(self.children) < 2 or self.children[1].poll() is not None:
                raise ValueError("robot_live_bridge_unavailable")
            _check_arm_deadline(deadline_ns)
            self.children[1].stdin.write(payload)
            self.children[1].stdin.flush()

    def publish(self, feedback):
        self.check()
        try:
            self.pending_state.get_nowait()
        except queue.Empty:
            pass
        try:
            self.pending_state.put_nowait(feedback)
        except queue.Full:
            pass

    def _write(self):
        while not self.closed.is_set():
            try:
                value = self.pending_state.get(timeout=.1)
            except queue.Empty:
                continue
            try:
                self.children[0].stdin.write(json.dumps(value, allow_nan=False)+"\n")
                self.children[0].stdin.flush()
            except Exception as exc:
                if not self.closed.is_set():
                    self.fault = str(exc)
                return

    def check(self):
        if self.fault:
            raise ValueError(self.fault)
        if any(child.poll() is not None for child in self.children):
            raise ValueError("preview_bridge_process_exited")

    def close(self):
        self.closed.set()
        for child in self.children:
            if child.poll() is None:
                child.terminate()
            try:
                child.wait(timeout=.3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=.5)
        for child in self.children:
            for stream in (child.stdin, child.stdout):
                if stream:
                    stream.close()
        for stream in self.protocol_streams:
            stream.close()
        for thread in self.readers+[getattr(self, "writer", None)]:
            if thread and thread is not threading.current_thread():
                thread.join(.5)


def subscribe_pnc_raw_monitor(node, qos, emit, get_message=None):
    """Subscribe to raw PNC arm commands when official joint_msgs type support is available.

    Never infers vendor-specific PD fields; any raw packet emits external_command.
    If the container lacks joint_msgs, return None so the live bridge can
    reject startup before creating a command publisher or starting its reader.
    """
    try:
        if get_message is None:
            from rosidl_runtime_py.utilities import get_message
        kind = get_message("joint_msgs/msg/JointCommand")
        def on_pnc_raw(raw):
            emit({"kind": "external_command", "topic": "/motion/control/pnc/arm_joint_command",
                  "serialized_bytes": len(raw)})
        return node.create_subscription(kind, "/motion/control/pnc/arm_joint_command",
                                        on_pnc_raw, qos, raw=True)
    except Exception as exc:
        print(f"[warn] pnc_raw_monitor_unavailable: {exc}", file=sys.stderr, flush=True)
        return None


class _ExpiredCommand(ValueError):
    def __init__(self, checked_ns):
        super().__init__("arm_command_expired")
        self.checked_ns = checked_ns


class _RateLimit(ValueError):
    def __init__(self, stage, checked_ns, earliest_ns):
        super().__init__("arm_command_rate_limit")
        self.stage = stage
        self.checked_ns = checked_ns
        self.earliest_ns = earliest_ns


def _check_arm_deadline(deadline_ns):
    if type(deadline_ns) is not int:
        raise ValueError("arm_command_expired")
    now = time.monotonic_ns()
    if now >= deadline_ns:
        raise _ExpiredCommand(now)
    return now


class _ReferenceRate:
    """Enforce the teleop limit even when IPC compresses two scheduler ticks."""
    def __init__(self):
        self.previous = None
        self.peak = None
        self.wait_ns = 0

    def check(self, positions, deadline_ns, rate_limit_rad_s=TRACKING_SPEED_RAD_S):
        if (type(rate_limit_rad_s) not in (int, float)
                or rate_limit_rad_s not in (START_SPEED_RAD_S, TRACKING_SPEED_RAD_S, ARM_REFERENCE_LIMIT_RAD_S)):
            raise ValueError("invalid_arm_rate_limit")
        now = _check_arm_deadline(deadline_ns)
        # The feedback thread samples while the reader sleeps. Keep the last
        # completed wait visible until this frame has passed the rate check.
        wait_ns = 0
        if self.previous is not None:
            stamp, prior = self.previous
            delta = max(abs(p - q) for p, q in zip(positions, prior))
            if delta:
                earliest = stamp + math.ceil(delta * 1e9 / rate_limit_rad_s)
                if earliest >= deadline_ns:
                    raise _RateLimit("deadline_conflict", now, earliest)
                if now < earliest:
                    started = now
                    time.sleep((earliest - now) / 1e9)
                    now = _check_arm_deadline(deadline_ns)
                    wait_ns = now - started
                    if now < earliest:
                        raise _RateLimit("early_wake", now, earliest)
                speed = delta * 1e9 / (now - stamp)
            else:
                speed = 0.
            self.peak = max(self.peak or 0., speed)
        self.previous = now, positions
        self.wait_ns = wait_ns
        return now


def _get_action(host):
    # Connect directly to the same MDU as the player probe. No proxy or redirects.
    connection = HTTPConnection(host, 56322, timeout=MODE_RPC_TIMEOUT_NS / 1e9)
    try:
        connection.request("POST", "/rpc/aimdk.protocol.MotionControlActionService/GetAction",
                           body=b"{}", headers={"Content-Type": "application/json"})
        response = connection.getresponse()
        if response.status != 200:
            raise ValueError("motion_mode_http_error")
        return json.load(response)
    finally:
        connection.close()


def _poll_mode(host, stop, emit):
    while not stop.is_set():
        started = time.monotonic_ns()
        event = {"kind": "mode", "received_ns": started}
        try:
            payload = _get_action(host)
            # HTTPConnection applies its timeout per operation. Reject a late
            # success too, including time spent connecting and decoding.
            if time.monotonic_ns() - started >= MODE_RPC_TIMEOUT_NS:
                raise TimeoutError("motion_mode_timeout")
            event["value"] = payload
        except Exception as exc:
            event.update(value={}, error=str(exc))
        emit(event)
        # Never overlap requests or catch up with a burst after a slow reply.
        stop.wait(max(0, started + MODE_PERIOD_NS - time.monotonic_ns()) / 1e9)


def _poll_authority(host, stop, emit):
    while not stop.is_set():
        started = time.monotonic_ns()
        try:
            error = None if require_closed_listener(host) is True else "motion_player_status_unverifiable"
        except PlayerListening:
            # A later refusal cannot renew a revoked manager receipt. Stop
            # the live session, leaving the arm reader up for its cut receipt.
            emit({"kind": "fault", "reason": "motion_player_handoff_revoked"})
            return
        except ValueError as exc:
            error = str(exc)
        emit({"kind": "authority", "motion_player_stopped": error is None,
              "error": error, "received_ns": started})
        stop.wait(PROBE_PERIOD_S)


def serve(role, protocol):
    # Both normal streams are logs, never JSON IPC. The dedicated inherited
    # socket preserves large packets without logsafe truncation/scrubbing.
    from common import logsafe
    logsafe.install(check_fd=False)
    os.environ["RCUTILS_LOGGING_USE_STDOUT"] = "0"
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from sensor_msgs.msg import JointState
    rclpy.init()
    node = Node("a3_teleop_"+("live" if role == "robot_live" else "preview_"+role))
    output_lock = threading.Lock()
    def emit(value):
        with output_lock:
            encoded = json.dumps({**value, "bridge_child_emit_ns": time.monotonic_ns()},
                                 allow_nan=False, separators=(",", ":")) + "\n"
            data = encoded.encode("utf-8")
            if len(data) > 131072:
                raise ValueError("bridge_event_too_large")
            protocol.sendall(data)
    subscriptions = []
    stop = threading.Event()
    live_writer = None
    if role == "core":
        qos = QoSProfile(depth=16, reliability=ReliabilityPolicy.RELIABLE)
        def command(msg):
            if len(msg.data.encode()) > 65536:
                emit({"kind": "fault", "reason": "input_too_large"})
            else:
                emit({"kind": "input", "data": msg.data})
        subscriptions.append(node.create_subscription(String, "/teleop/command", command, qos))
        publisher = node.create_publisher(String, "/teleop/state", qos)
        states = queue.Queue(maxsize=1)
        def reader():
            while not stop.is_set():
                line = sys.stdin.readline(131073)
                if not line:
                    return
                try:
                    value = json.loads(line)
                    if len(line) > 131072:
                        return
                    try:
                        states.get_nowait()
                    except queue.Empty:
                        pass
                    states.put_nowait(value)
                except Exception:
                    return
        threading.Thread(target=reader, daemon=True).start()
    else:
        samples = JointSamples()
        settle = ArmSettle(samples)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        def joint(msg, name):
            try:
                settle.update(name, msg, time.monotonic_ns())
            except ValueError as exc:
                emit({"kind": "fault", "reason": str(exc)})
        for name in ("arm", "waist"):
            subscriptions.append(node.create_subscription(JointState, f"/motion/control/{name}_joint_state",
                lambda msg, name=name: joint(msg, name), qos))
        if role == "robot_live":
            quiet_until_ns = 0

            def external_command(event):
                nonlocal quiet_until_ns
                # Block queued positions here before the coordinator's
                # event loop can observe and stop the competing stream.
                quiet_until_ns = time.monotonic_ns() + EXTERNAL_QUIET_NS
                emit(event)

            pnc_sub = subscribe_pnc_raw_monitor(node, qos, external_command)
            if pnc_sub is None:
                emit({"kind": "startup_error", "reason": "pnc_raw_monitor_unavailable"})
                node.destroy_node()
                rclpy.shutdown()
                return
            subscriptions.append(pnc_sub)
            host = mdu_address(os.environ.get(MDU_ENV))
            from ros2_plugin_proto.msg import RosMsgWrapper
            own_frame_id = f"motus_teleop_live_{os.getpid()}"
            arm_deadline = publish_ns = arm_limit = None
            replay = False
            rate = _ReferenceRate()
            authority_deadline = mode_deadline = estop_deadline = 0
            last_estop_ns = -1
            submitted = None

            def report_mode(event):
                nonlocal mode_deadline
                # Revoke in the publishing process before IPC can block.
                mode_deadline = (event["received_ns"] + MODE_AGE_NS
                                 if decode_motion(event["value"]) is True else 0)
                emit(event)

            def report_authority(event):
                nonlocal authority_deadline
                # Invalidate locally before notifying the parent. A position may
                # already be queued or waiting for its minimum publish interval.
                authority_deadline = (event["received_ns"] + AUTHORITY_AGE_NS
                                      if event.get("motion_player_stopped") is True else 0)
                emit(event)

            def before_publish(msg):
                nonlocal publish_ns
                msg.header.frame_id = own_frame_id
                if stop.is_set():
                    raise ValueError("bridge_closed")
                publish_ns = rate.check(msg.position, arm_deadline, arm_limit)
                if replay:
                    # Scheduling can slip even after the rate wait. Use the
                    # final check for both the next rate and the next gap.
                    publish_ns = _check_arm_deadline(arm_deadline)
                    rate.previous = publish_ns, msg.position
                if stop.is_set():
                    raise ValueError("bridge_closed")
                if publish_ns >= authority_deadline:
                    raise ValueError("motion_player_status_unverifiable")
                if publish_ns >= mode_deadline:
                    raise ValueError("motion_mode_unverified")
                if publish_ns >= estop_deadline or (last_estop_ns >= 0 and
                        (type(submitted) is not int or submitted <= last_estop_ns)):
                    raise ValueError("arm_estop_unverified")
                if publish_ns < quiet_until_ns:
                    raise ValueError("external_arm_command_detected")

            live_writer = RosJointReferenceWriter(node, JointState, before_publish=before_publish)
            def on_estop(msg):
                nonlocal estop_deadline, last_estop_ns
                now = time.monotonic_ns()
                try:
                    value = decode_emergency(msg)
                    if emergency_state(value) is False:
                        estop_deadline = now + ESTOP_AGE_NS
                    else:
                        estop_deadline, last_estop_ns = 0, now
                    emit({"kind": "estop", "value": value, "received_ns": now})
                except Exception as exc:
                    estop_deadline, last_estop_ns = 0, now
                    emit({"kind": "fault", "reason": "estop_decode: "+str(exc)})
            subscriptions.append(node.create_subscription(RosMsgWrapper,
                "/hal_state/emergency/pb_3Aaimdk_2Eprotocol_2EEmergencyStateChannel", on_estop, qos))
            def on_arm_command(msg):
                if getattr(getattr(msg, "header", None), "frame_id", None) != own_frame_id:
                    external_command({"kind": "external_command", "topic": "/motion/control/arm_joint_command",
                                      "frame_id": getattr(getattr(msg, "header", None), "frame_id", "")})
            subscriptions.append(node.create_subscription(JointState, "/motion/control/arm_joint_command",
                on_arm_command, qos))
            threading.Thread(target=_poll_mode, args=(host, stop, report_mode), daemon=True).start()
            threading.Thread(target=_poll_authority, args=(host, stop, report_authority), daemon=True).start()
            def arm_reader():
                nonlocal arm_deadline, arm_limit, rate, replay, submitted
                write_error = None
                previous_publish_ns = previous_return_ns = None
                while not stop.is_set():
                    line = sys.stdin.readline(131073)
                    read_ns = time.monotonic_ns()
                    if not line or stop.is_set():
                        return
                    try:
                        cmd = json.loads(line)
                        if cmd.get("kind") == "arm_begin":
                            if not write_error:
                                live_writer.begin()
                                replay = cmd.get("replay") is True
                                rate = _ReferenceRate()
                                settle.begin_measurement()
                                previous_publish_ns = previous_return_ns = None
                        elif cmd.get("kind") == "arm_command":
                            if write_error:
                                continue  # A failed writer can only acknowledge a stop.
                            arm_deadline = cmd.get("deadline_ns")
                            arm_limit = cmd.get("rate_limit_rad_s")
                            submitted = cmd.get("submitted_ns")
                            decoded_ns = None
                            # Replay tolerates scheduler jitter, but the A3 command
                            # topic still requires <=30 ms between publications.
                            # Keep this deadline through the rate wait and final check.
                            if replay and previous_publish_ns is not None and type(arm_deadline) is int:
                                publish_deadline = previous_publish_ns + ReferenceExecutor.MAX_GAP_NS + 1
                                arm_deadline = min(arm_deadline, publish_deadline)
                            decoded_ns = _check_arm_deadline(arm_deadline)
                            live_writer(cmd["names"], cmd["positions"], cmd["velocities"], cmd["efforts"])
                            previous_publish_ns, previous_return_ns = publish_ns, time.monotonic_ns()
                        elif cmd.get("kind") == "arm_stop":
                            try:
                                settled, observed_vel = settle.cut_and_wait(live_writer, stop)
                            except Exception as exc:
                                # Only this CUT can fail this seq. A fault event alone
                                # does not wake the parent waiting for its receipt.
                                emit({"kind": "arm_stop_ack", "seq": cmd.get("seq"),
                                      "write_error": write_error, "confirmed": False,
                                      "reason": f"arm_stop_failed: {exc}"})
                                raise  # Latch the writer fault and report it as usual.
                            # The coordinator can be blocked waiting for this
                            # receipt while a competing ROS sample arrives.
                            quiet = time.monotonic_ns() >= quiet_until_ns
                            reason = "measured_joints_settled" if settled else "joints_not_confirmed_settled"
                            if not quiet:
                                reason = "external_arm_command_active_during_stop"
                            # CUT can succeed even when a queued frame failed after the last drain.
                            emit({"kind": "arm_stop_ack", "seq": cmd.get("seq"),
                                  "write_error": write_error,
                                  "confirmed": settled and quiet,
                                  "max_joint_velocity_rad_s": observed_vel,
                                  "peak_reference_rad_s": rate.peak,
                                  "peak_feedback_rad_s": settle.peak_feedback,
                                  "reason": reason})
                    except Exception as exc:
                        expired = isinstance(exc, _ExpiredCommand)
                        write_error = write_error or ("arm_command_expired" if expired else "arm_command_write_failed")
                        fault = {"kind": "fault", "reason": "arm_command_write_failed: "+str(exc)}
                        if expired or isinstance(exc, _RateLimit):
                            fault["deadline_timing"] = {
                                "stage": "after_decode" if decoded_ns is None else "before_publish",
                                "submitted_ns": cmd.get("submitted_ns"), "deadline_ns": arm_deadline,
                                "read_ns": read_ns, "decoded_ns": decoded_ns, "checked_ns": exc.checked_ns,
                                "previous_publish_ns": previous_publish_ns, "previous_return_ns": previous_return_ns}
                            if arm_deadline != cmd.get("deadline_ns"):
                                fault["deadline_timing"]["requested_deadline_ns"] = cmd["deadline_ns"]
                            if isinstance(exc, _RateLimit):
                                fault["deadline_timing"].update(stage=exc.stage, earliest_ns=exc.earliest_ns,
                                    previous_wait_ns=rate.wait_ns, rate_limit_rad_s=arm_limit)
                        emit(fault)
            threading.Thread(target=arm_reader, daemon=True).start()
    emit({"kind": "ready"})
    next_publish = 0.
    period = .01 if role == "robot_live" else 1/30
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.005)
            if time.monotonic() < next_publish:
                continue
            next_publish = time.monotonic()+period
            if role == "core":
                try:
                    value = states.get_nowait()
                except queue.Empty:
                    continue
                msg = String()
                msg.data = json.dumps(value, allow_nan=False)
                publisher.publish(msg)
            else:
                snapshot = samples.snapshot()
                if snapshot:
                    if role == "robot_live":
                        snapshot["rate_wait_ns"] = rate.wait_ns
                    emit(snapshot)
    finally:
        stop.set()
        if live_writer is not None:
            try:
                live_writer.close()
            except Exception:
                pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    if sys.argv[1] == "robot_live":
        # Let the command reader run sooner when ROS callbacks compete for the GIL.
        sys.setswitchinterval(min(sys.getswitchinterval(), .001))
    with socket.socket(fileno=int(sys.argv[2])) as protocol:
        serve(sys.argv[1], protocol)
