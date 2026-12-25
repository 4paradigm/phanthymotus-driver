"""Q1 actuator for a Core-domain continuous velocity stream."""
from copy import deepcopy
import json
import math
import os
import threading
import time

from common.control import ControlSink, parse_descriptor
from common.vendor_runtime import action_schema, tool
from servo_protocol import (FUTURE_TOLERANCE_MS, MAX_ACCEL_STEP, MAX_AGE_MS,
                            MAX_LINEAR_SPEED, MAX_OBSERVATION_AGE_MS, MAX_YAW_SPEED)

WATCHDOG_MS = MAX_AGE_MS
WATCHDOG_POLL_S = .05
PINNED_AXIS_STEP = 1e-6
MAX_PAYLOAD = 4096
ZERO = (0., 0., 0.)
CONTROL_MESSAGE_TYPE = "std_msgs/msg/String"
DESCRIPTOR = {
    "control_interface": "motus.control/1", "mode": "twist", "dof": 6,
    "joint_names": ["vx", "vy", "vz", "wx", "wy", "wz"], "frame": "base_link",
    "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
    "limits": {"lower": [-MAX_LINEAR_SPEED, -MAX_LINEAR_SPEED, 0, 0, 0, -MAX_YAW_SPEED],
               "upper": [MAX_LINEAR_SPEED, MAX_LINEAR_SPEED, 0, 0, 0, MAX_YAW_SPEED],
               "min_magnitude": [0, 0, 0, 0, 0, 0],
               "radial": [{"axes": ["vx", "vy"], "max_norm": MAX_LINEAR_SPEED}],
               "max_delta_per_step": [MAX_ACCEL_STEP, MAX_ACCEL_STEP, PINNED_AXIS_STEP,
                                      PINNED_AXIS_STEP, PINNED_AXIS_STEP, MAX_ACCEL_STEP],
               "zero_immediate": True},
    "rate": {"max_hz": 20., "expected_hz": 10., "watchdog_ms": WATCHDOG_MS,
             "max_command_ttl_ms": WATCHDOG_MS, "max_obs_age_ms": MAX_OBSERVATION_AGE_MS},
    "force_torque": None,
    "groups": [
        {"name": "base", "offset": 0, "count": 6, "resource": "base"}
    ],
}


class VelocityStream:
    """One subscription's vendor output and command admission state."""

    def __init__(self, *, clock=None, wall_clock=None, output=None, dry_run=False):
        self.clock = clock or time.monotonic
        self.wall_clock = wall_clock or time.time
        self.velocity = ZERO
        self.output = output
        self.dry_run = bool(dry_run)
        self.last = {}
        # Restarting the card must advance beyond the prior stream's sequence.
        self.vendor_seq = time.monotonic_ns()
        self.last_submitted_seq = None
        self._last_observation_stamp_ms = None
        self.sink = ControlSink(
            DESCRIPTOR, apply_with_message=self.apply_frame,
            clock=lambda: self.clock() * 1000,
            wall_clock=lambda: self.wall_clock() * 1000, require_observation=True,
            future_tolerance_ms=FUTURE_TOLERANCE_MS, min_stamp_ms=math.floor(self.wall_clock() * 1000),
            require_live_lease=True, hold_on_command_expiry=True,
            on_watchdog=self.watchdog, on_abort=self.watchdog,
        )
        self.rebase()

    def rebase(self):
        vx, vy, wz = self.velocity
        self.sink.rebase((vx, vy, 0., 0., 0., wz))

    def _emit(self, velocity, frame=None):
        # Record the upstream capture time even in dry-run mode. A later live
        # restart must not lose the last real observation merely because the
        # earlier stream was exercising the admission path without a vendor.
        source = frame if isinstance(frame, dict) else {}
        if frame is not None and source.get("obs_stamp_ms") is not None:
            self._last_observation_stamp_ms = source["obs_stamp_ms"]
        if self.dry_run or self.output is None:
            return
        wall_ms = self.wall_clock() * 1000
        self.vendor_seq = max(self.vendor_seq + 1, time.monotonic_ns())
        accepted = self.output({
            "seq": self.vendor_seq,
            "stamp_ms": source.get("stamp_ms", wall_ms),
            # Driver-generated stop frames have no new observation. Reuse the
            # last real upstream capture time, or say explicitly that none
            # exists instead of inventing a sensor timestamp.
            "obs_stamp_ms": source.get("obs_stamp_ms", self._last_observation_stamp_ms),
            "ttl_ms": min(source.get("ttl_ms", WATCHDOG_MS), WATCHDOG_MS),
            "values": list(velocity),
        })
        if accepted:
            self.last_submitted_seq = self.vendor_seq

    def watchdog(self):
        """Send zero velocity to the vendor link and reset the slew baseline."""
        self.velocity = ZERO
        self._emit(ZERO)
        self.rebase()

    def tick(self):
        return self.sink.tick()

    def apply_frame(self, values, _gripper, frame):
        vx, vy, _, _, _, wz = values
        self.velocity = (vx, vy, wz)
        self._emit(self.velocity, frame)

    def submit(self, message):
        outcome = self.sink.submit(message)
        self.last = {"verdict": outcome.verdict.value, "reason": outcome.reason}
        return self.last

    def info(self):
        stats = self.sink.stats()
        if not stats["active"]:
            state = "idle"
        elif stats["stood_down"]:
            state = "stood_down"
        elif stats["holding"]:
            state = "holding"
        else:
            state = "running"
        return {"state": state, "dry_run": self.dry_run,
                "envelope_validated_on_q1": False, "deadband_validated_on_q1": False,
                "output": list(self.velocity),
                "last_command": self.last, "holder": stats["holder"],
                "holding": stats["holding"], "stood_down": stats["stood_down"],
                "watchdog_strikes": stats["watchdog_strikes"], "counters": stats["counters"]}


class LocoServoCard:
    PREFIX = "loco_servo"

    @staticmethod
    def _is_camera_topic(topic):
        """Return whether *topic* belongs to the Q1 camera stream family.

        The camera publishes ``CompressedImage`` on ``.../camera_rgb`` while
        VOP and depth cards publish derived streams below that path.  The
        derived streams are not all the same ROS type, so checking only the
        graph type is not sufficient to prevent a bad canvas binding from
        feeding perception data into the velocity servo.
        """
        return "camera_rgb" in topic.rstrip("/").split("/")

    def __init__(self, ros, link):
        self.ros = ros
        self.link = link
        self.lock = threading.RLock()
        self.executor = ros.executor_core
        self.context = ros.ctx_core
        self.stream = self.topic = self.node = None
        self.paused = False
        self.hardware_enabled = os.environ.get("Q1_ENABLE_LIVE_SERVO", "1").strip() == "1"
        self._dropped_frames = 0
        self._dropped_frame_reasons = {}

    def _descriptor(self):
        return deepcopy(DESCRIPTOR)

    def get_tools(self):
        schema = action_schema({
            "start": ([], "Subscribe to the connected velocity stream. Live vendor output is enabled by default; set Q1_ENABLE_LIVE_SERVO=0 for dry-run."),
            "stop": ([], "Stop the stream and command zero velocity."),
            "info": ([], "Read stream state, active source, last command and output."),
            "pause": ([], "Pause the stream and send a live zero velocity while keeping the subscription."),
            "resume": ([], "Resume the paused velocity stream."),
        }, {})
        # Keep lifecycle operations in the canvas so a model cannot choose a
        # topic, stop a live stream, or re-arm hardware control unexpectedly.
        for lifecycle_action in ("start", "stop", "pause", "resume"):
            schema["x-action-params"].pop(lifecycle_action)
        schema["x-is-dangerous"] = True
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "pause"},
                             "on_interrupt_all": {"action": "pause"}}
        definition = tool(
            self.PREFIX,
            "actuator",
            "Q1 base velocity servo for continuous control. The input is a motus.control/1 twist stream; live motion is enabled by default. Set Q1_ENABLE_LIVE_SERVO=0 for dry-run.",
            schema,
            topic_in=[{
                "format": "control/velocity",
                "desc": "motus.control/1 twist [vx, vy, vz, wx, wy, wz] in base_link; Q1 uses vx, vy and wz",
            }],
        )
        definition["inputSchema"]["x-resource"] = list(parse_descriptor(DESCRIPTOR).resources)
        return [definition]

    def start(self):
        pass  # Only an explicit canvas start opens a subscription.

    def stop(self):
        self.dispatch("stop", {})

    def _subscription_node(self, topic, stream):
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy
        from std_msgs.msg import String

        node = self.ros.rclpy.create_node("primebot_q1_loco_servo", context=self.context,
                                         start_parameter_services=False)
        try:
            # A bad canvas binding can otherwise subscribe a String consumer to
            # the camera's CompressedImage topic. ROS 2 treats that as a DDS
            # topic-type collision; on some RMW implementations it can make
            # the camera publisher appear to stop even though its capture
            # thread is still alive. Reject the binding before creating the
            # subscription and keep the camera topic isolated from control.
            if self._is_camera_topic(topic):
                raise ValueError("loco_servo input_topic must be a control/velocity topic, not camera_rgb or a camera-derived topic")
            try:
                topic_types = dict(node.get_topic_names_and_types())
            except (AttributeError, TypeError, RuntimeError):
                # Some RMW versions may not expose the graph yet. The explicit
                # camera path guard above still protects the known collision;
                # an undiscovered control topic can be checked by ROS itself.
                topic_types = {}
            existing_types = set(topic_types.get(topic, ()))
            incompatible = existing_types - {CONTROL_MESSAGE_TYPE}
            if incompatible:
                names = ", ".join(sorted(incompatible))
                raise ValueError(f"input topic {topic} has incompatible ROS type(s): {names}")
            node.create_subscription(String, topic, lambda msg: self._receive(stream, msg.data),
                                     QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))
            node.create_timer(WATCHDOG_POLL_S, lambda: self._watchdog(stream),
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.executor.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        return node

    def _drop_frame(self, reason):
        self._dropped_frames += 1
        self._dropped_frame_reasons[reason] = self._dropped_frame_reasons.get(reason, 0) + 1

    def _receive(self, stream, data):
        if len(data) > MAX_PAYLOAD:
            self._drop_frame("payload_too_large")
            return
        try:
            message = json.loads(data)
        except (ValueError, RecursionError):
            self._drop_frame("invalid_json")
            return
        if not isinstance(message, dict):
            self._drop_frame("message_not_object")
            return
        # A callback from a removed subscription may still be in flight.
        # Drop it and avoid waiting on lifecycle operations in the executor.
        if not self.lock.acquire(blocking=False):
            self._drop_frame("card_busy")
            return
        try:
            if self.stream is not stream:
                self._drop_frame("stale_subscription")
            elif self.paused:
                self._drop_frame("paused")
            else:
                was_holding = stream.sink.holding
                result = stream.submit(message)
                resumed = was_holding and not stream.sink.holding
                if resumed and result["verdict"] in ("applied", "clamped"):
                    print("[loco_servo] velocity stream resumed after watchdog hold", flush=True)
        finally:
            self.lock.release()

    def _watchdog(self, stream):
        # The node owns the timer. Ignore ticks racing with stop or restart.
        if not self.lock.acquire(blocking=False):
            return
        try:
            if self.stream is stream and not self.paused:
                stream.tick()
        finally:
            self.lock.release()

    def _stop(self):
        node = self.node
        stream = self.stream
        self.node = self.topic = self.stream = None
        self.paused = False
        if stream is not None and not stream.dry_run:
            try:
                stream.watchdog()
            except Exception as exc:
                print(f"[loco_servo] zero on stop failed: {exc}", flush=True)
        if node is not None:
            try:
                self.executor.remove_node(node)
            except Exception as exc:
                print(f"[loco_servo] remove subscription node failed: {exc}", flush=True)
            try:
                node.destroy_node()
            except Exception as exc:
                print(f"[loco_servo] destroy subscription node failed: {exc}", flush=True)
        return {"state": "idle"}

    def _pause(self):
        if self.stream is None:
            return {"state": "idle", "paused": False}
        if not self.paused:
            self.paused = True
            if not self.stream.dry_run:
                try:
                    self.stream.watchdog()
                except Exception as exc:
                    print(f"[loco_servo] zero on pause failed: {exc}", flush=True)
        return {"state": "paused", "paused": True, "input_topic": self.topic}

    def _resume(self):
        if self.stream is None:
            return {"state": "idle", "paused": False}
        self.paused = False
        return {"state": "running", "paused": False, "input_topic": self.topic,
                "dry_run": self.stream.dry_run, "control_interface": self._descriptor()}

    def dispatch(self, action, args):
        with self.lock:
            if action in (self.PREFIX, "info"):
                status = self.stream.info() if self.stream else {
                    "state": "idle", "dry_run": not self.hardware_enabled,
                    "envelope_validated_on_q1": False, "deadband_validated_on_q1": False,
                }
                if self.paused:
                    status["state"] = "paused"
                status["paused"] = self.paused
                if self.stream and not self.stream.dry_run:
                    status["vendor_velocity"] = {
                        **self.link.velocity_status(),
                        "last_submitted_seq": self.stream.last_submitted_seq,
                    }
                return {**status, "hardware_enabled": self.hardware_enabled,
                        "dropped_frames": self._dropped_frames,
                        "dropped_frame_reasons": dict(self._dropped_frame_reasons),
                        "control_interface": self._descriptor(),
                        "input_topic": self.topic}
            if action == "stop":
                return self._stop()
            if action == "pause":
                return self._pause()
            if action == "resume":
                return self._resume()
            if action != "start":
                return None
            if "dry_run" in args:
                return {"state": "error", "message": 'dry_run is controlled by Q1_ENABLE_LIVE_SERVO; remove it from the lifecycle request.'}
            dry_run = not self.hardware_enabled
            topic = args.get("input_topic", self.topic)
            if not isinstance(topic, str) or not topic.startswith("/"):
                return {"state": "error", "message": 'Connect a control/velocity input or provide an absolute ROS topic name.'}
            if self.stream is not None and self.paused and topic == self.topic:
                return self._resume()
            if self.executor is None or self.context is None:
                return {"state": "error", "message": 'Core-domain ROS 2 DDS is not enabled.'}
            self._stop()
            stream = VelocityStream(output=self.link.offer_velocity, dry_run=dry_run)
            try:
                self.node = self._subscription_node(topic, stream)
            except Exception as exc:
                return {"state": "error", "message": f'Unable to subscribe to velocity stream: {exc}'}
            self.stream, self.topic = stream, topic
            self.paused = False
            return {"state": "running", "input_topic": topic, "dry_run": dry_run,
                    "control_interface": self._descriptor()}
