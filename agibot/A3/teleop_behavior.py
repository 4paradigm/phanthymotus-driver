"""Experimental A3 execution-behaviour tool; default is independent read-only recording.

No PICO/live card wiring. Actual output is a separately selected supported-rig
experiment. Ending a bounded command stream is the experiment, NOT a verified
physical stop. An independent recorder outlives normal/failed sender completion.
"""
from __future__ import annotations

import argparse
from dataclasses import replace
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import queue
import select
import sys
import threading
import time
import urllib.request

from .teleop_kinematics import JOINT_NAMES, MODEL_SHA256, SOURCE_MODEL_SHA256, A3Kinematics
from .teleop_executor import ExecutionContext, OfflineTarget, ReferenceExecutor
from .teleop_output import ControlStateCache, RobotReferenceBus, RosJointReferenceWriter
from .teleop_probe import wrapper_bytes
from .teleop_session import IntentToken


class Journal:
    """One exclusive file per process; failures propagate, no silent lost records."""
    def __init__(self, path):
        self.stream = Path(path).open("x", encoding="utf-8")

    def write(self, kind, **fields):
        self.stream.write(json.dumps({"at_ns": time.monotonic_ns(), "kind": kind, **fields},
                                     allow_nan=False, separators=(",", ":"))+"\n")
        self.stream.flush()

    def close(self):
        self.stream.close()


def robot_environment(profile):
    if not Path(profile).is_file():
        raise ValueError("robot_dds_profile_required")
    os.environ.update(ROS_DOMAIN_ID="232", RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
        ROS_SUPER_CLIENT="TRUE", ROS_DISCOVERY_SERVER="10.42.10.10:11811;10.42.10.12:11811",
        ROS_LOCALHOST_ONLY="0", FASTRTPS_DEFAULT_PROFILES_FILE=str(profile), RCUTILS_LOGGING_USE_STDOUT="0")


def decode_emergency(msg):
    if getattr(msg, "serialization_type", None) != "pb":
        raise ValueError("protobuf_emergency_wrapper_required")
    from aimdk.protocol.hal.state.hal_state_channel_pb2 import EmergencyStateChannel
    from google.protobuf.json_format import MessageToDict
    parsed = EmergencyStateChannel()
    parsed.ParseFromString(wrapper_bytes(msg.data))
    payload = MessageToDict(parsed, preserving_proto_field_name=True)
    # Read defaults from the generated schema, not guessed missing JSON fields.
    data = parsed.data
    required = ("wired_emergency_stop", "wireless_emergency_stop", "software_emergency_stop")
    value = payload.setdefault("data", {})
    for key in required:
        if key not in data.DESCRIPTOR.fields_by_name:
            raise ValueError("emergency_schema_missing_switch")
        value[key] = bool(getattr(data, key))
    field = data.DESCRIPTOR.fields_by_name.get("reason")
    if field is None or field.enum_type is None:
        raise ValueError("emergency_schema_missing_reason")
    value["reason"] = field.enum_type.values_by_number[int(data.reason)].name
    return payload


def recorder(status, finish, directory, profile, own_frame_id, max_seconds):
    from common import logsafe
    logsafe.install(check_fd=False)
    journal = None
    node = None
    try:
        robot_environment(profile)
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from ros2_plugin_proto.msg import RosMsgWrapper
        from rosidl_runtime_py.utilities import get_message
        journal = Journal(Path(directory)/"observations.jsonl")
        rclpy.init()
        node = Node("a3_behavior_independent_recorder")
        state = {"arm": None, "estop": None, "mode": None, "fatal": None,
                 "last_external_command_ns": None, "pnc_monitor": False,
                 "recorder_started_ns": time.monotonic_ns(), "published_ns": 0}
        lock = threading.Lock()
        mode_stop = threading.Event()
        def mode_poll():
            while not mode_stop.is_set():
                started = time.monotonic_ns()
                request = urllib.request.Request(
                    "http://10.42.10.12:56322/rpc/aimdk.protocol.MotionControlActionService/GetAction",
                    data=b"{}", headers={"Content-Type": "application/json"})
                try:
                    with urllib.request.urlopen(request, timeout=1.) as response:
                        payload = json.load(response)
                    value = {"value": payload, "received_ns": started}
                except Exception as exc:
                    value = {"value": {}, "received_ns": started, "error": str(exc)}
                with lock:
                    state["mode"] = value
                mode_stop.wait(5.)  # No high-frequency state RPC.
        thread = threading.Thread(target=mode_poll, daemon=True)
        thread.start()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        subscriptions = []
        def joint(msg, group):
            value = {"received_ns": time.monotonic_ns(), "source_stamp_ns":
                msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec,
                "names": list(msg.name), "positions": list(msg.position), "velocities": list(msg.velocity),
                "frame_id": msg.header.frame_id}
            journal.write(group, **value)
            if group == "arm":
                old = state["arm"]
                if old and value["source_stamp_ns"] == old["source_stamp_ns"]:
                    return
                if old and value["source_stamp_ns"] < old["source_stamp_ns"]:
                    state["fatal"] = "arm_source_clock_regressed"
                state["arm"] = value
        for group in ("arm", "waist", "hand"):
            subscriptions.append(node.create_subscription(JointState, f"/motion/control/{group}_joint_state",
                lambda msg, group=group: joint(msg, group), qos))
        def emergency(msg):
            now = time.monotonic_ns()
            try:
                payload = decode_emergency(msg)
                state["estop"] = {"received_ns": now, "value": payload}
                journal.write("estop", value=payload)
            except Exception as exc:
                state["fatal"] = "estop_decode: "+str(exc)
        subscriptions.append(node.create_subscription(RosMsgWrapper,
            "/hal_state/emergency/pb_3Aaimdk_2Eprotocol_2EEmergencyStateChannel", emergency, qos))
        def command(msg, topic):
            own = topic.endswith("/arm_joint_command") and msg.header.frame_id == own_frame_id
            journal.write("observed_command", topic=topic, own=own,
                frame_id=msg.header.frame_id, names=list(msg.name), positions=list(msg.position))
            if not own:
                state["last_external_command_ns"] = time.monotonic_ns()
        subscriptions.append(node.create_subscription(JointState, "/motion/control/arm_joint_command",
            lambda msg: command(msg, "/motion/control/arm_joint_command"), qos))
        try:
            pnc_type = get_message("joint_msgs/msg/JointCommand")
            subscriptions.append(node.create_subscription(pnc_type, "/motion/control/pnc/arm_joint_command",
                lambda msg: command(msg, "/motion/control/pnc/arm_joint_command"), qos))
            state["pnc_monitor"] = True
        except Exception as exc:
            journal.write("pnc_monitor_unavailable", error=str(exc))
        until = time.monotonic()+max_seconds
        last_mode_logged = None
        while not finish.is_set() and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.005)
            now = time.monotonic_ns()
            with lock:
                mode_value = state["mode"]
            if mode_value and mode_value["received_ns"] != last_mode_logged:
                journal.write("mode_query", **mode_value)
                last_mode_logged = mode_value["received_ns"]
            if now-state["published_ns"] >= 10_000_000:
                state["published_ns"] = now
                with lock:
                    value = dict(state)
                try:
                    status.get_nowait()
                except queue.Empty:
                    pass
                try:
                    status.put_nowait(value)
                except queue.Full:
                    pass
        journal.write("recorder_end")
        mode_stop.set()
        thread.join(1.2)
    except BaseException as exc:
        try:
            status.put({"fatal": "recorder_failed: "+str(exc)}, timeout=.1)
        except Exception:
            pass
        raise
    finally:
        if node:
            node.destroy_node()
            rclpy.shutdown()
        if journal:
            journal.close()


class Experiment:
    """Shared executor with finite manual-input targets, no automatic renewal.

    Used to identify unknown hardware behaviour, not a certified safe-stop layer.
    A cut/timeout stops writes, retains uncertain authority, and requires a new
    process/session. It must never emit a synthetic confirmed handback receipt.
    """
    def __init__(self, *, bus, observation, clock_id, clock=time.monotonic_ns):
        self.clock, self.observation, self.clock_id = clock, observation, clock_id
        self.executor = ReferenceExecutor(bus, clock=clock, velocity=.1, smoothing_sec=.12)
        self.initial = self.target = None
        self.generation = 1
        self.sequence = 0
        self.cut_done = False
        self.expire_ns = None

    def context(self, snapshot):
        arm = snapshot.get("arm")
        if not arm or len(arm["names"]) != 14 or len(set(arm["names"])) != 14:
            raise ValueError("complete_arm_feedback_required")
        mapping = dict(zip(arm["names"], arm["positions"]))
        q = tuple(mapping[name] for name in JOINT_NAMES)
        if arm["source_stamp_ns"] <= 0:
            raise ValueError("arm_source_stamp_required")
        self.sequence += 1
        token = IntentToken("behavior-experiment", self.generation, 1,
            ("manual", "supported-rig", 1, 1), self.sequence, self.clock())
        return ExecutionContext(token, q, arm["received_ns"], 1, "MOTION", False, True, True)

    def start(self, snapshot, seconds):
        if self.cut_done or self.initial is not None:
            raise ValueError("one_transmission_session_per_process")
        if not math.isfinite(seconds) or not 0 < seconds <= 30:
            raise ValueError("experiment_duration_must_be_0_to_30s")
        context = self.context(snapshot)
        self.executor.arm(context)  # Actual bus checks real observations.
        self.initial = self.target = context.joints
        self.expire_ns = self.clock()+round(seconds*1e9)

    def move(self, name, offset):
        if self.initial is None or self.cut_done:
            raise ValueError("experiment_not_transmitting")
        if name not in JOINT_NAMES or not math.isfinite(offset) or not -.02 <= offset <= .02:
            raise ValueError("single_joint_offset_limit_0_02rad")
        # One joint relative to initial measured pose, never cumulative offsets.
        index = JOINT_NAMES.index(name)
        q = list(self.initial)
        q[index] += offset
        self.target = tuple(q)

    def hold(self):
        if self.initial is None or self.cut_done or not self.executor.has_emitted:
            raise ValueError("successful_output_required")
        self.target = tuple(self.executor.reference)

    def tick(self, snapshot):
        if self.initial is None or self.cut_done:
            return
        if self.clock() >= self.expire_ns:
            self.cut("finite_experiment_budget_elapsed")
            return
        context = self.context(snapshot)
        if self.executor.reference is not None and max(abs(a-b) for a, b in zip(
                context.joints, self.executor.reference)) > .1:
            self.cut("measured_reference_error_over_0_1rad")
            raise ValueError("measured_reference_error_over_0_1rad")
        self.executor.update_context(context)
        self.executor.offer(OfflineTarget(context.token, self.target,
            min(self.clock()+100_000_000, self.expire_ns), 1, MODEL_SHA256))
        self.executor.tick()
        if self.executor.state == "fault":
            self.cut_done = True

    def cut(self, reason="manual_cut"):
        self.cut_done = True
        self.executor.pause(reason)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, help="New output directory, must not exist")
    parser.add_argument("--profile", default="/work/agibot/A3/dds-profile.xml")
    parser.add_argument("--enable-output", action="store_true")
    parser.add_argument("--supported-rig", action="store_true")
    parser.add_argument("--independent-estop-operator", action="store_true")
    parser.add_argument("--motion-player-stopped", action="store_true")
    parser.add_argument("--seconds", type=float, default=10., help="Read-only duration or finite transmit budget, maximum 30s")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 30:
        parser.error("--seconds must be >0 and <=30")
    if args.enable_output and not (args.supported_rig and args.independent_estop_operator and args.motion_player_stopped):
        parser.error("output experiment requires supported rig, independent estop operator and stopped motion_player")
    directory = Path(args.output)
    directory.mkdir(parents=True, exist_ok=False)
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    frame_id = "motus_behavior_"+str(os.getpid())
    manifest = {"mode": "experimental_output" if args.enable_output else "read_only", "boot_clock_id": boot,
        "model_sha256": MODEL_SHA256, "source_model_sha256": SOURCE_MODEL_SHA256,
        "seconds": args.seconds, "frame_id": frame_id, "physical_stop_verified": False,
        "explicit_conditions": {"supported_rig": args.supported_rig,
            "independent_estop_operator": args.independent_estop_operator,
            "motion_player_stopped": args.motion_player_stopped}}
    (directory/"manifest.json").write_text(json.dumps(manifest, indent=2))
    ctx = mp.get_context("spawn")
    states, finish = ctx.Queue(maxsize=1), ctx.Event()
    observer = ctx.Process(target=recorder,
        args=(states, finish, str(directory), args.profile, frame_id, args.seconds+60))
    observer.start()
    events, commands = Journal(directory/"events.jsonl"), Journal(directory/"commands.jsonl")
    latest = None
    experiment = writer = node = None
    original_publisher = None
    summary = {"physical_stop_verified": False, "output_requested": args.enable_output,
               "error": None, "recorder_pid": observer.pid}
    started = time.monotonic()
    try:
        def state():
            nonlocal latest
            try:
                while True:
                    latest = states.get_nowait()
            except queue.Empty:
                pass
            if not observer.is_alive() or latest is None or latest.get("fatal"):
                raise ValueError((latest or {}).get("fatal") or "recorder_not_ready")
            if time.monotonic_ns()-latest["published_ns"] > 200_000_000:
                raise ValueError("recorder_snapshot_stale")
            return latest
        while time.monotonic()-started < 8:
            try:
                snapshot = state()
                if snapshot.get("arm") and snapshot.get("mode") and snapshot.get("estop"):
                    break
            except ValueError:
                pass
            time.sleep(.02)
        else:
            raise ValueError("recorder_readiness_timeout")
        if not args.enable_output:
            events.write("readonly_started")
            until = time.monotonic()+args.seconds
            while time.monotonic() < until:
                state()
                time.sleep(.02)
        else:
            # Only import/init sender ROS after explicit live experiment selection.
            robot_environment(args.profile)
            import rclpy
            from rclpy.node import Node
            from sensor_msgs.msg import JointState
            rclpy.init()
            node = Node("a3_behavior_experimental_sender")
            cache = ControlStateCache(clock_id=boot, mode_age_ns=6_000_000_000)
            def observation():
                snapshot = state()
                for group, method in (("mode", cache.update_mode), ("estop", cache.update_estop)):
                    sample = snapshot[group]
                    old = cache.samples.get(group)
                    if old is None or sample["received_ns"] > old[1]:
                        method(sample["value"], received_ns=sample["received_ns"])
                now = time.monotonic_ns()
                last_external = snapshot["last_external_command_ns"] or snapshot["recorder_started_ns"]
                quiet = now-last_external >= 1_000_000_000 and snapshot["pnc_monitor"]
                cache.update_authority(external_writer_absent=quiet, motion_player_stopped=True,
                    evidence_id="operator_player_stopped+observed_command_quiet", received_ns=now)
                return cache.observation()
            writer = RosJointReferenceWriter(node, JointState)
            original_publisher = writer.publisher
            original_publish = writer.publisher.publish
            def publish(msg):
                msg.header.frame_id = frame_id
                requested = time.monotonic_ns()
                commands.write("reference_write_requested", names=msg.name, positions=msg.position,
                               velocity=msg.velocity, effort=msg.effort)
                original_publish(msg)
                commands.write("reference_write_returned", request_ns=requested,
                    names=msg.name, positions=msg.position, velocity=msg.velocity, effort=msg.effort)
            writer.publisher = type("JournalPublisher", (), {"publish": staticmethod(publish)})()
            def unverified_stop():
                events.write("writes_cut_physical_result_unknown")
                return {"confirmed": False, "reason": "experimental_cut_not_verified_stop"}
            bus = RobotReferenceBus(publish=writer, observe=observation, stop_strategy=unverified_stop,
                clock_id=boot, lock_path="/opt/phanthy-motus/data/a3-arm-output.lock",
                max_observation_age_ns=6_000_000_000)
            experiment = Experiment(bus=bus, observation=observation, clock_id=boot)
            print("EXPERIMENT: no verified stop. Commands: START, MOVE <joint> <offset_rad>, HOLD, CUT, STATUS, QUIT.", flush=True)
            print(f"After START, writes are cut at {args.seconds}s unless CUT occurs first. Independent recorder continues.", flush=True)
            deadline = time.monotonic()+30
            next_due = time.monotonic()
            while time.monotonic() < deadline:
                readable, _, _ = select.select([sys.stdin], [], [], max(0., next_due-time.monotonic()))
                if readable:
                    line = sys.stdin.readline()
                    if not line:
                        raise ValueError("operator_terminal_closed")
                    parts = line.strip().split()
                    if not parts:
                        continue
                    events.write("operator_command", command=" ".join(parts)[:160])
                    if parts == ["START"]:
                        experiment.start(state(), args.seconds)
                        deadline = time.monotonic()+args.seconds+5
                    elif parts == ["HOLD"]:
                        experiment.hold()
                    elif parts == ["CUT"]:
                        experiment.cut()
                        deadline = time.monotonic()+5
                    elif parts == ["STATUS"]:
                        print(json.dumps(experiment.executor.status(), ensure_ascii=False), flush=True)
                    elif parts == ["QUIT"]:
                        if experiment.initial is not None and not experiment.cut_done:
                            raise ValueError("cut_required_before_quit")
                        break
                    elif len(parts) == 3 and parts[0] == "MOVE":
                        experiment.move(parts[1], float(parts[2]))
                    else:
                        print("Unknown command; no target changed.", flush=True)
                if time.monotonic() >= next_due:
                    experiment.tick(state())
                    next_due = time.monotonic()+.01
                    if experiment.cut_done:
                        break
            summary["executor"] = experiment.executor.status()
    except BaseException as exc:
        summary["error"] = type(exc).__name__+": "+str(exc)
        try:
            events.write("fault", error=summary["error"])
        except Exception:
            pass
    finally:
        if experiment and experiment.initial is not None:
            experiment.cut("experiment_exit")
            summary["executor"] = experiment.executor.status()
        # No new references during this observation tail, recorder stays alive.
        print("Writes ended/never started. Observe robot; independent recorder keeps 5s tail. Physical stop UNKNOWN.", flush=True)
        time.sleep(5)
        finish.set()
        observer.join(3)
        if observer.is_alive():
            observer.terminate()
            observer.join(2)
            summary["recorder_forced_exit"] = True
        summary["recorder_exitcode"] = observer.exitcode
        summary["latest_observation"] = latest
        if writer and original_publisher is not None:
            # Destroy the actual ROS publisher, not the journalling facade.
            writer.publisher = original_publisher
            writer.close()
        if node:
            node.destroy_node()
            rclpy.shutdown()
        events.close()
        commands.close()
        (directory/"summary.json").write_text(json.dumps(summary, indent=2))
        print("Experiment directory: "+str(directory.resolve()), flush=True)


if __name__ == "__main__":
    main()
