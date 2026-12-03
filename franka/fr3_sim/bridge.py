"""DDS-facing FR3 simulation only. The engine is reached solely via its Unix socket."""

import argparse
import json
import math
import os
import re
import signal
import threading
import time
from http.server import ThreadingHTTPServer

from common.camera_info import build as camera_info
from common.control import ControlSink, Outcome, Verdict
from common.control.descriptor import SYNC_SCHEMA
from common.control.sync_chunk import identity
from common.vendor_runtime import DriverBundle, action_schema, make_handler, start_registration, tool


PREFIX = "/fr3_sim"
INPUT = PREFIX + "/control/joint"
STATE = PREFIX + "/servo/state/joint"
READY = PREFIX + "/servo/sync/ready"
RECEIPT = PREFIX + "/servo/sync/receipt"
CAMERAS = {name: PREFIX + f"/camera/{name}/compressed" for name in ("top", "wrist")}
DRIVER_ID = "franka-fr3-sim-driver"
TOPIC = re.compile(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+")

# Mirrored from fr3/{servo,device,hardware}.py at 4e869935. Importing those
# modules would pull native/device dependencies into the isolated ROS image.
JOINT_NAMES = [*(f"fr3_joint{i}" for i in range(1, 8)), "fr3_gripper"]
LOWER = tuple(q + .01 for q in (-2.9007, -1.8361, -2.9007, -3.077, -2.8763, .4398, -3.0508))
UPPER = tuple(q - .01 for q in (2.9007, 1.8361, 2.9007, -.1169, 2.8763, 4.6216, 3.0508))
HZ, WATCHDOG_MS, ARM_SPEED = 14., 500, .5
ARM_TOLERANCE, HAND_TOLERANCE = math.radians(.1), .001
GRASP_ON, GRASP_OFF, HAND_OPEN = .35, .15, .08


def build_descriptor():
    return {
        "control_interface": "motus.control/1", "mode": "joint_position", "dof": 8,
        "joint_names": list(JOINT_NAMES),
        "units": {"angle": "rad", "gripper": "normalized", "time": "s"},
        "groups": [{"name": name, "offset": offset, "count": count,
                    "mode": "joint_position", "resource": name,
                    "unit": "rad" if name == "arm" else "normalized"}
                   for name, offset, count in (("arm", 0, 7), ("gripper", 7, 1))],
        "limits": {"lower": [*LOWER, 0.], "upper": [*UPPER, 1.],
                   "max_velocity": [ARM_SPEED] * 7 + [20.],
                   "max_delta_per_step": [.9 * ARM_SPEED / HZ] * 7 + [1.]},
        "rate": {"max_hz": HZ, "expected_hz": HZ, "watchdog_ms": WATCHDOG_MS, "max_obs_age_ms": 500},
        "force_torque": None, "urdf_ref": "model",
        "sync_chunk": {"schema": SYNC_SCHEMA, "ready_topic": READY, "receipt_topic": RECEIPT,
                       "max_infer_wait_ms": 5000, "max_state_drift": [.03] * 7 + [.05],
                       "max_exec_steps": 20, "chunk_deadline_ms": 15000},
    }


def describe():
    cameras = [camera_info(topic=topic, id=f"fr3_sim/{name}/rgb", format="image/jpeg",
                           pipeline=("franka/fr3_sim/bridge",)) for name, topic in CAMERAS.items()]
    return {
        "simulation_only": True,
        "control_interface": build_descriptor(),
        "topic_in": [{"format": "control/joint", "topic": INPUT}],
        "topic_out": [{"format": fmt, "topic": topic} for fmt, topic in (
            ("state/joint", STATE), ("sync/ready", READY), ("sync/receipt", RECEIPT),
            *(("image/jpeg", topic) for topic in CAMERAS.values()))],
        "camera_info": cameras,
        "camera_map": [{"camera_id": entry["id"], "role": role, "cam_key": key}
                       for entry, role, key in zip(cameras, ("top", "wrist"), ("cam0", "cam1"))],
    }


def _numeric(value):
    return type(value) in (int, float) and math.isfinite(value)


class ServoState:
    def __init__(self):
        self.lock = threading.Lock()
        self.paused = self.stopped = self.pause_pending = self.reset_pending = False
        self.input_topic = INPUT
        self.scene_objects = {}

    def get_tools(self):
        schema = action_schema({
            "pause": ([], "Pause FR3 simulation servo and hold position."),
            "resume": ([], "Resume accepting sync_chunk commands."),
            "reset": ([], "Cancel the active chunk and reset the simulation to home."),
        }, {"input_topic": {"type": "string"}, "input_topics": {
            "type": "array", "items": {"type": "string"}, "minItems": 1}})
        schema.update({"x-resource": ["arm", "gripper"], "x-hooks": {
            hook: {"action": "pause"} for hook in ("on_interrupt_motion", "on_interrupt_all")}})
        return [tool("servo", "actuator", "FR3 simulation joint servo", schema,
                     topic_in=[{"format": "control/joint"}], topic_out=[{"format": "state/joint"}])]

    def dispatch(self, action, args):
        if action not in ("info", "start", "stop", "pause", "resume", "reset", "config"):
            return {"state": "error", "message": "Unsupported servo action"}
        with self.lock:
            if action == "start":
                topic = args.get("input_topic", self.input_topic)
                if "input_topics" in args:
                    topics = args["input_topics"]
                    if not isinstance(topics, list) or not topics or not all(map(_valid_input, topics)):
                        return {"state": "error", "message": "Invalid input_topics"}
                    if "input_topic" in args and topic != topics[0]:
                        return {"state": "error", "message": "input_topic must match input_topics[0]"}
                    topic = topics[0]
                if not _valid_input(topic):
                    return {"state": "error", "message": "Invalid input_topic"}
                if topic != self.input_topic:
                    self.pause_pending = True
                self.input_topic = topic
            if action in ("pause", "stop"):
                self.pause_pending |= not self.paused
                self.paused = True
                self.stopped = action == "stop"
            elif action in ("resume", "start"):
                self.paused = self.stopped = False
            elif action == "reset":
                self.reset_pending = self.pause_pending = True
            lifecycle = "idle" if self.stopped else "paused" if self.paused else "ready"
            topic, objects = self.input_topic, self.scene_objects
        descriptor = build_descriptor()
        return {"state": lifecycle, "simulation_only": True, "input": topic,
                "topic_in": [{"topic": topic, "format": "control/joint"}],
                "topic_out": [{"topic": STATE, "format": "state/joint"}],
                "control_interface": descriptor, "control_descriptor": descriptor, "scene_objects": objects}


def _valid_input(topic):
    return (isinstance(topic, str) and TOPIC.fullmatch(topic) is not None
            and topic not in (STATE, READY, RECEIPT, *CAMERAS.values()))


class CameraCard:
    def get_tool(self):
        outputs = [{"topic": topic, "format": "image/jpeg"} for topic in CAMERAS.values()]
        return {**tool("cameras", "sensor", "FR3 simulation top and wrist JPEG streams",
                       topic_out=outputs), "topic_in": []}

    def dispatch(self, action, _args):
        if action not in ("info", "start", "stop", "config"):
            return {"state": "error", "message": "Unsupported cameras action"}
        metadata = describe()
        return {"state": "idle" if action == "stop" else "running", "simulation_only": True, "topic_in": [],
                "topic_out": self.get_tool()["topic_out"],
                "camera_info": metadata["camera_info"], "camera_map": metadata["camera_map"]}


def build_bundle(state=None):
    return DriverBundle([state if state is not None else ServoState(), CameraCard()])


class SimBridge:
    """Single executor thread: serialize all sink and IPC calls, no background queue."""

    def __init__(self, client, publish, *, state=None, clock_mode="realtime", steps_per_tick=20,
                 clock=lambda: time.monotonic_ns() // 1_000_000,
                 wall_clock=lambda: time.time_ns() // 1_000_000):
        self.client, self.publish = client, publish
        self.state = state if state is not None else ServoState()
        self.wall_clock = wall_clock
        self.steps_per_tick = steps_per_tick if clock_mode == "stepped" else 0
        self.descriptor = build_descriptor()
        self.points = []
        self.active = self.observed = self.token = self.hand_goal = None
        self.index, self.stamp, self.seq = 0, 0, 0
        self.hold_pending = False
        self.previous_width = None
        self.sink = ControlSink(self.descriptor, lambda values, _: self.points.append(values),
                                on_abort=self._schedule_hold, clock=clock, wall_clock=wall_clock,
                                require_live_lease=True, require_observation=True)
        client.request("set_clock_mode", mode=clock_mode)

    def _schedule_hold(self):
        self.hold_pending = True

    def submit(self, payload, *, topic=None):
        with self.state.lock:
            if self.state.paused or self.state.pause_pending:
                return Outcome(Verdict.REJECTED, "FR3 simulation servo is paused")
            if topic is not None and topic != self.state.input_topic:
                return Outcome(Verdict.REJECTED, "FR3 simulation command input changed")
            return self._submit(payload)

    def _submit(self, payload):
        if not isinstance(payload, dict) or payload.get("execution_mode") != "sync_chunk":
            return Outcome(Verdict.REJECTED, "FR3 simulation requires execution_mode=sync_chunk")
        outcome = self.sink.submit(payload)
        if outcome.applied and self.active is None:
            self.active = identity(payload)
            self.observed = tuple(payload["obs_state"])
        if outcome.sync_token is not None:
            self.token = outcome.sync_token
        return outcome

    def _setpoint(self, action):
        if self.client.request("apply_action", action=action).get("applied") is not True:
            raise RuntimeError("Simulation engine did not confirm the setpoint")
        self.previous_width = None

    def _hold(self):
        self._setpoint(None)
        self.hold_pending = False

    def tick(self):
        with self.state.lock:
            paused, stop, reset = self.state.paused, self.state.pause_pending, self.state.reset_pending
            self.state.pause_pending = self.state.reset_pending = False
        if stop:
            if self.active is not None:
                self.sink.invalidate_sync(*self.active[:3], reason=("FR3 simulation reset" if reset
                                                                    else "FR3 simulation servo held"))
            self.hold_pending = True
        # Age is steady/wall time, not model time; jumping a stepped world ahead
        # does not jump the watchdog, but a stalled bridge still expires.
        self.sink.tick()
        if reset:
            self.client.request("reset")
            self.previous_width = None
            self.hold_pending = False
        if self.hold_pending:
            self._hold()
        if self.steps_per_tick:
            self.client.request("step", steps=self.steps_per_tick)
        obs = self.client.request("read_obs")
        try:
            stamp_ns = obs["stamp_ns"]
            if type(stamp_ns) is not int or type(obs["sim_time_ns"]) is not int:
                return
            stamp = stamp_ns // 1_000_000
            q, dq, hand = obs["q"], obs["dq"], obs["hand"]
            width, closure, grasped = hand["width"], hand["closure"], hand["is_grasped"]
            images = obs["images"]
            if (len(q) != 7 or len(dq) != 7 or not all(map(_numeric, (*q, *dq, width, closure)))
                    or width < 0 or not 0 <= closure <= 1 or type(grasped) is not bool
                    or any(not isinstance(images[name], bytes) or not images[name] for name in CAMERAS)):
                return
        except (KeyError, TypeError, OverflowError):
            return
        if stamp <= self.stamp or not 0 <= self.wall_clock() - stamp < WATCHDOG_MS:
            return
        with self.state.lock:
            self.state.scene_objects = obs.get("objects", {})

        arm_still = max(map(abs, dq)) <= .02
        hand_still = self.previous_width is not None and abs(width - self.previous_width) <= HAND_TOLERANCE
        self.previous_width = width
        stationary = arm_still and hand_still
        values = [*q, closure]
        flags, dispatch = {}, False
        # A first setpoint is admitted only after a second check against the
        # fresh frame taken just before dispatch, not against an earlier ready.
        if self.token is not None and self.index == 0 and self.sink.sync_abort_token is None:
            drift = self.descriptor["sync_chunk"]["max_state_drift"]
            if not stationary or any(abs(a - b) > limit for a, b, limit in zip(values, self.observed, drift)):
                self.sink.invalidate_sync(*self.active[:3], reason="Measured state drifted before simulated execution")

        abort = self.sink.sync_abort_token
        if abort is not None:
            if stationary and not self.hold_pending:
                flags = {"token": abort, "aborted": True}
        elif self.token is not None:
            at_goal = self.index > 0 and stationary and grasped == self.hand_goal and (
                grasped or abs(width - HAND_OPEN) <= HAND_TOLERANCE) and all(
                    abs(a - b) <= ARM_TOLERANCE for a, b in zip(q, self.points[self.index - 1]))
            if at_goal and self.index == len(self.points):
                flags = {"token": self.token, "completed": True}
            else:
                flags = {"token": self.token, "progress": True}
                dispatch = self.index == 0 or at_goal
        observed_still = stationary and not flags.get("progress")
        ready = not paused and observed_still and (
            self.active is None or flags.get("completed") or flags.get("aborted"))
        feedback = self.sink.sync_feedback(
            dict(schema=SYNC_SCHEMA, kind="state", stamp_ms=stamp, values=values,
                 ready=bool(ready), stationary=observed_still, holder=None), **flags)
        if feedback is None:
            return

        self.stamp, self.seq = stamp, self.seq + 1
        state = dict(schema="motus.control/1", kind="joint_state", dof=8, joint_names=JOINT_NAMES,
                     stamp_ms=stamp, stamp_ns=stamp_ns, sim_time_ns=obs["sim_time_ns"], values=values)
        self.publish(STATE, state)
        self.publish(READY, {**feedback, "seq": self.seq})
        for name, topic in CAMERAS.items():
            self.publish(topic, (stamp_ns, images[name]))
        receipts = self.sink.drain_receipts()
        if receipts:
            self.points.clear()
            self.active = self.token = self.observed = self.hand_goal = None
            self.index = 0
            for receipt in receipts:
                self.publish(RECEIPT, receipt)
        elif dispatch and self.sink.sync_abort_token is None:
            with self.state.lock:
                if not self.state.paused and not self.state.pause_pending:
                    point = self.points[self.index]
                    self._setpoint(list(point))
                    self.hand_goal = point[7] > GRASP_OFF if grasped else point[7] >= GRASP_ON
                    self.index += 1


def main():
    from common import logsafe
    logsafe.install()

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", help="Private FR3 simulation engine Unix socket")
    parser.add_argument("--clock-mode", choices=("realtime", "stepped"), default="realtime")
    parser.add_argument("--steps-per-tick", type=int, default=20)
    parser.add_argument("--describe", action="store_true", help="Print static DDS bindings and exit")
    parser.add_argument("--mcp-port", type=int, default=15712, help="MCP HTTP port; 0 disables HTTP")
    args = parser.parse_args()
    if not 0 <= args.mcp_port <= 65535:
        parser.error("--mcp-port must be in [0, 65535]")
    if args.describe:
        print(json.dumps(describe(), indent=2, allow_nan=False))
        return
    if not args.socket or not 1 <= args.steps_per_tick <= 100:
        parser.error("--socket required; --steps-per-tick must be in [1, 100]")

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    from .ipc import Client

    rclpy.init(args=[])
    node = client = server = http_thread = None
    try:
        signal.signal(signal.SIGTERM, lambda *_: rclpy.try_shutdown())
        node = Node("fr3_sim_bridge", use_global_arguments=False)
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        receipt_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        writers = {topic: node.create_publisher(String, topic, receipt_qos if topic == RECEIPT else best_effort)
                   for topic in (STATE, READY, RECEIPT)}
        writers.update({topic: node.create_publisher(CompressedImage, topic, best_effort)
                        for topic in CAMERAS.values()})
        frames = {topic: f"fr3_sim_{name}_rgb_optical" for name, topic in CAMERAS.items()}

        def publish(topic, payload):
            if topic in frames:
                stamp, data = payload
                message = CompressedImage()
                message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
                message.header.frame_id, message.format, message.data = frames[topic], "jpeg", data
            else:
                message = String(data=json.dumps(payload, allow_nan=False, separators=(",", ":")))
            writers[topic].publish(message)

        client = Client(args.socket, timeout=.25)
        state = ServoState()
        bundle = build_bundle(state)
        bridge = SimBridge(client, publish, state=state, clock_mode=args.clock_mode,
                           steps_per_tick=args.steps_per_tick)

        def receive(message, topic):
            try:
                payload = json.loads(message.data)
            except (TypeError, ValueError, RecursionError):
                return
            bridge.submit(payload, topic=topic)

        def subscribe(topic):
            return node.create_subscription(String, topic, lambda msg: receive(msg, topic), best_effort)

        active_topic = INPUT
        subscription = subscribe(active_topic)

        def tick():
            nonlocal active_topic, subscription
            with state.lock:
                topic = state.input_topic
            if topic != active_topic:
                new_subscription = subscribe(topic)
                node.destroy_subscription(subscription)
                active_topic, subscription = topic, new_subscription
            bridge.tick()

        node.create_timer(1 / HZ, tick)
        if args.mcp_port:
            server = ThreadingHTTPServer(("0.0.0.0", args.mcp_port),
                                         make_handler(lambda: bundle, "franka-fr3-sim", DRIVER_ID))
            http_thread = threading.Thread(target=server.serve_forever, daemon=True, name="fr3-sim-mcp")
            http_thread.start()
            if os.environ.get("AGENT_CORE_URL", "").strip():
                start_registration(args.mcp_port, {"name": "Franka FR3 Simulation Driver"}, DRIVER_ID)
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass
    finally:
        try:
            if server is not None:
                if http_thread is not None and http_thread.is_alive():
                    server.shutdown()
                    http_thread.join()
                server.server_close()
        finally:
            try:
                if client is not None:
                    client.close()
            finally:
                if node is not None:
                    node.destroy_node()
                rclpy.try_shutdown()


if __name__ == "__main__":
    main()
