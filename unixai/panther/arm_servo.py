"""Panther joint-position stream. Only the input and feedback lanes use FastDDS."""

from __future__ import annotations

import math
import multiprocessing as mp
import os
import queue
import re
import threading
import time

from base_servo import _receive
from common.control import ControlSink, parse_descriptor
from contracts import (LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS,
                       finite_number, fresh, intersect_joint_limits, json_float)

INPUT_TOPIC = "/actucore/vla/cmd"
ARMS = {"left": LEFT_ARM_JOINTS, "right": RIGHT_ARM_JOINTS}
AXES = {side: (*joints, f"joint_{side[0]}f") for side, joints in ARMS.items()}
ALL_JOINTS = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
FORWARD = "dual_arm_forward_position_controller"
JTC = tuple(f"{side}_arm_joint_trajectory_position_controller" for side in ARMS)
OUTPUT_HZ = 50
MAX_HZ = 30.0
MIN_SPEED_DEG_S = 5.0
MAX_SPEED_DEG_S = 45.0
MAX_ACCEL_RAD_S2 = 3.0
FEEDBACK_AGE_S = 0.3
START_LIMIT_TOL_RAD = 0.12
ARM_OVERSHOOT_TOL_RAD = 0.12
MIN_OBS_AGE_MS = 300
MAX_OBS_AGE_MS = 5000
GRIPPER_SPEED = 2.0


def _sides(side):
    if side not in ("left", "right", "both"):
        raise ValueError("side must be left, right or both")
    return tuple(ARMS) if side == "both" else (side,)


def _obs_age_ms(value):
    if type(value) is not int or not MIN_OBS_AGE_MS <= value <= MAX_OBS_AGE_MS:
        raise ValueError(f"max_obs_age_ms must be an integer in [{MIN_OBS_AGE_MS}, {MAX_OBS_AGE_MS}]")
    return value


def _clamp(value, lo, hi):
    return min(hi, max(lo, value))


class Limiter:
    """Critically damped tracking (omega=6/s), starting at measured q, not target #1."""

    def __init__(self, measured, descriptor, speed, accel):
        self.q = list(measured)
        self.v = [0.] * len(measured)
        self.limits = tuple(zip(descriptor.lower, descriptor.upper))
        self.speed, self.accel = speed, accel

    def hold(self):
        self.v = [0.] * len(self.q)

    def step(self, target, elapsed):
        # Never make up missed ticks with a larger step or a burst of writes.
        dt = min(elapsed, 1. / OUTPUT_HZ)
        for i, (goal, (lo, hi)) in enumerate(zip(target, self.limits)):
            error = goal - self.q[i]
            if i % 9 == 8:
                delta = _clamp(error, -GRIPPER_SPEED * dt, GRIPPER_SPEED * dt)
            else:
                a = _clamp(36. * error - 12. * self.v[i], -self.accel, self.accel)
                self.v[i] = _clamp(self.v[i] + a * dt, -self.speed, self.speed)
                delta = self.v[i] * dt
            self.q[i] = _clamp(self.q[i] + delta, lo, hi)
        return self.q


class ArmServoPlugin:
    def __init__(self, device, config):
        self.device = device
        self._lock = device._arm_lock
        self._side = config.get("side", "right")
        self._sides = _sides(self._side)
        self._dry_run = config.get("dry_run", True)
        if type(self._dry_run) is not bool:
            raise ValueError("dry_run must be boolean")

        def setting(key, default, low, high):
            value = finite_number(config.get(key, default), key)
            if not low <= value <= high or value <= 0:
                raise ValueError(f"arm_servo.{key} outside configured bounds")
            return value

        # Streaming shares the teleop forward controller, not the arm_control trajectory planner.
        teleop = device._cfg["plugins"].get("teleop_control")
        self._speed_cap_deg_s = MAX_SPEED_DEG_S
        if teleop and teleop.get("enabled", True):
            cap = finite_number(teleop.get("max_joint_speed_deg_s", MAX_SPEED_DEG_S),
                                "teleop_control.max_joint_speed_deg_s")
            self._speed_cap_deg_s = min(MAX_SPEED_DEG_S, cap)
        self._speed = self._speed_rad_s(config.get("max_speed_deg_s", self._speed_cap_deg_s))
        self._accel = setting("max_accel_rad_s2", MAX_ACCEL_RAD_S2, 0., MAX_ACCEL_RAD_S2)
        self._rate = {"expected_hz": setting("expected_hz", 15., 0., MAX_HZ), "max_hz": MAX_HZ,
                      "watchdog_ms": int(setting("watchdog_ms", 300, 1, 300)),
                      "max_obs_age_ms": _obs_age_ms(config.get("max_obs_age_ms", MAX_OBS_AGE_MS))}
        self._samples = {}  # Protected by device._lock, never by the output gate in a ROS callback.
        self._state_stop = threading.Event()
        self._state_thread = None
        self._state_sent = self._state_skipped = 0
        self._state_error = ""
        self._ctx = mp.get_context("spawn")
        self._process = self._inbox = self._closing = self._thread = None
        self._input = INPUT_TOPIC
        self._paused = True
        self._restore = ()
        self._sink = self._limiter = self._target = None
        self._error = ""
        self._last_command = None
        self._holds = 0

    def _speed_rad_s(self, value):
        speed = finite_number(value, "max_speed_deg_s")
        if not MIN_SPEED_DEG_S <= speed <= self._speed_cap_deg_s:
            raise ValueError(f"max_speed_deg_s must be in [{MIN_SPEED_DEG_S}, {self._speed_cap_deg_s}]")
        return math.radians(speed)

    def _limits(self):
        model, live = self.device._model_joint_limits, self.device._joint_limits
        try:
            return intersect_joint_limits(ALL_JOINTS, model, live), True
        except ValueError:
            return model, False

    def _descriptor(self, limits):
        names, groups, bounds = [], [], []
        for side in self._sides:
            for kind, axes, unit in (("arm", ARMS[side], "rad"),
                                     ("gripper", AXES[side][-1:], "normalized")):
                name = f"{kind}_{side[0]}"
                resource = f"hand_{side[0]}" if kind == "gripper" else name
                groups.append({"name": name, "offset": len(names), "count": len(axes),
                               "unit": unit, "resource": resource})
                names.extend(axes)
            bounds.extend(limits[j] for j in ARMS[side])
            bounds.append((0., 1.))
        # Sink compares consecutive policy targets, not motor writes. Allow 25 deg chunk
        # seams. A motor-speed max_velocity here would reject even ordinary VLA targets.
        steps = ([math.radians(30.)] * 8 + [1.]) * len(self._sides)
        return {"control_interface": "motus.control/1", "mode": "joint_position",
                "dof": len(names), "joint_names": names, "groups": groups,
                "units": {"angle": "rad", "gripper": "normalized", "time": "s"},
                "limits": {"lower": [lo for lo, _ in bounds], "upper": [hi for _, hi in bounds],
                           "max_delta_per_step": steps},
                "rate": dict(self._rate), "force_torque": None, "urdf_ref": "model"}

    def get_tool(self):
        with self._lock:
            settings = {"dry_run": {"type": "boolean", "default": self._dry_run},
                        "side": {"type": "string", "enum": ["left", "right", "both"], "default": self._side},
                        "max_speed_deg_s": {"type": "number", "minimum": MIN_SPEED_DEG_S,
                                            "maximum": self._speed_cap_deg_s, "default": math.degrees(self._speed)},
                        "max_obs_age_ms": {"type": "integer", "minimum": MIN_OBS_AGE_MS,
                                           "maximum": MAX_OBS_AGE_MS, "default": self._rate["max_obs_age_ms"]}}
            actions = {"start": {"params": ["input_topic"]}, "config": {"params": list(settings)},
                       **{a: {"params": []} for a in ("stop", "pause", "resume", "info")}}
            return {"name": "arm_servo", "type": "actuator", "multiInstance": False,
                    "description": "Panther VLA arm and gripper position stream; explicit start, hold on expiry",
                    "inputSchema": {"type": "object", "required": ["action"], "additionalProperties": False,
                        "properties": {"action": {"type": "string", "enum": list(actions)},
                                       "input_topic": {"type": "string", "default": INPUT_TOPIC}, **settings},
                        "x-action-params": actions, "x-is-dangerous": True,
                        # The shared 16-axis controller also holds the unselected arm.
                        "x-resource": ["arm_l", "arm_r", *(f"hand_{s[0]}" for s in self._sides)],
                        "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                                    "on_interrupt_all": {"action": "pause"}}},
                    "configSchema": {"type": "object", "properties": settings, "additionalProperties": False},
                    "topic_in": [{"format": "control/joint", "default_topic": INPUT_TOPIC}],
                    "topic_out": [self.device.topics["arm_servo_state"]],
                    "control_interface": self._descriptor(self._limits()[0])}

    def info(self):
        with self._lock:
            limits, verified = self._limits()
            state = ("restore_unconfirmed" if self._paused and self._restore else
                     "idle" if self._process is None else "paused" if self._paused else
                     "running" if self._target is not None else "ready")
            return {"state": state, "side": self._side, "dry_run": self._dry_run,
                    "input": self._input if self._process is not None else None,
                    "paused": self._process is not None and self._paused,
                    "input_topic": self._input, "limits_verified": verified,
                    "control_interface": self._descriptor(limits), "output_target_hz": OUTPUT_HZ,
                    "max_speed_deg_s": math.degrees(self._speed), "max_accel_rad_s2": self._accel,
                    "holds": self._holds, "last_command": self._last_command, "error": self._error,
                    "restore_pending": list(self._restore), "sink": self._sink.stats() if self._sink else None,
                    "topic_out": [self.device.topics["arm_servo_state"]],
                    "feedback": {"submitted": self._state_sent, "skipped": self._state_skipped,
                                 "reason": self._state_error}}

    def record_feedback(self, key, msg, received):
        """Called under the device cache lock. Preserve receipt times even across clock steps."""
        stamp = int(time.time() * 1000)
        if key == "joints":
            self._samples[key] = (dict(zip(msg.name, msg.position)), received, stamp)
            return
        side = key.removeprefix("gripper_")
        name = AXES[side][-1]
        # The dedicated single-channel JointState can have an empty vendor name.
        index = msg.name.index(name) if name in msg.name else 0 if len(msg.position) == 1 else -1
        value = json_float(msg.position[index]) if 0 <= index < len(msg.position) else None
        if value is not None and math.isclose(value, -32.767, abs_tol=.001):
            prev = self._samples.get(side)
            prev_val = prev[0] if prev is not None else None
            if prev_val is not None and prev_val >= .15:
                return  # A possible grasp must age out, not be reported as open.
            value = 0.  # OmniPicker continuously emits this sentinel at full opening.
        if value is None or not -.1 <= value <= 1.1:
            value = None
        else:
            value = _clamp(value, 0., 1.)
        self._samples[side] = (value, received, stamp)

    def _feedback(self, sides, *, both_arms=False):
        with self.device._lock:
            samples = self._samples.copy()
        stamps = []

        def read(key):
            value, received, stamp = samples.get(key, (None, None, None))
            if value is None or not fresh(received, FEEDBACK_AGE_S):
                raise ValueError(f"missing, invalid or stale {key} feedback")
            stamps.append(stamp)
            return value

        joints = read("joints")
        for side in (ARMS if both_arms else sides):
            for name in ARMS[side]:
                finite_number(joints.get(name), name)
        values = []
        for side in sides:
            values.extend(joints[name] for name in ARMS[side])
            values.append(read(side))
        return joints, values, min(stamps)

    def _publish_state(self):
        sides = self._sides
        try:
            _, values, stamp = self._feedback(sides)
            names = [j for s in sides for j in AXES[s]]
            self.device._bridge.publish("arm_servo_state", {"names": names, "values": values, "stamp_ms": stamp})
            self._state_sent += 1
            self._state_error = ""
        except Exception as exc:
            self._state_skipped += 1
            self._state_error = str(exc)

    def _state_loop(self):
        while not self._state_stop.is_set():
            self._publish_state()
            self._state_stop.wait(.2 if self._paused or self._target is None else .05)

    def start(self):
        # Bundle startup exposes measured state for wiring; it never arms motion.
        if self._state_thread is None:
            self._state_stop.clear()
            self._state_thread = threading.Thread(target=self._state_loop, daemon=True, name="panther_arm_state")
            self._state_thread.start()

    def stop(self):
        self._state_stop.set()
        result = self.dispatch("stop", {})
        if self._state_thread is not None:
            self._state_thread.join(timeout=2)
            self._state_thread = None
        return result

    def _check_available(self):
        if self._state_stop.is_set():
            raise RuntimeError("driver is shutting down")
        if self._restore:
            raise RuntimeError("previous controller restore unconfirmed; retry stop")
        if self.device._arm_active is not None:
            raise RuntimeError("arm_control motion is active")
        if self.device._teleop_active or self.device._teleop_grippers_owned:
            raise RuntimeError("teleop_control is active")
        limits, verified = self._limits()
        if not self._dry_run and not verified:
            raise RuntimeError("live /robot_description limits are not verified for both arms")
        return limits

    def _measured_start(self, limits):
        joints, values, _ = self._feedback(self._sides, both_arms=True)
        # Gravity can carry resting elbows past the stop. Bound the hold, not the sensor cache.
        held = {}
        for name in ALL_JOINTS:
            lo, hi = limits[name]
            if not lo - START_LIMIT_TOL_RAD <= joints[name] <= hi + START_LIMIT_TOL_RAD:
                raise ValueError(f"measured {name} outside URDF limits; cannot hold")
            held[name] = _clamp(joints[name], lo, hi)
        self._arms = [held[name] for name in ALL_JOINTS]
        for i, side in enumerate(self._sides):
            values[i * 9:i * 9 + 8] = [held[name] for name in ARMS[side]]
        return values

    def _prepare_hardware(self, limits):
        dev = self.device
        states = dev.controller_states(max_cache_age_s=0.)
        dev._ensure_motion_ready()
        self._measured_start(limits)  # No controller switch on bad feedback.
        self._required = {f"{s}_unix_gripper3_controller": "active" for s in self._sides}
        dev._require_states(states, self._required)
        active = tuple(name for name in JTC if states.get(name) == "active")
        if states.get(FORWARD) == "inactive" and active:
            self._restore = active
            dev._switch_controllers_exact([FORWARD], list(active))
            states = dev.controller_states(max_cache_age_s=0.)
        self._required[FORWARD] = "active"
        self._required.update(dict.fromkeys(self._restore, "inactive"))
        dev._require_states(states, self._required)
        if any(states.get(name) == "active" for name in JTC):
            raise RuntimeError("trajectory controller still active")
        dev._ensure_motion_ready()
        if self._limits() != (limits, True):
            raise RuntimeError("arm limits changed during preparation")
        return self._measured_start(limits)  # Capture both halves after any blocking switch.

    def _restore_controllers(self):
        if not self._restore:
            return
        dev = self.device
        states = dev.controller_states(max_cache_age_s=0.)
        enable = [name for name in self._restore if states.get(name) != "active"]
        disable = [FORWARD] if states.get(FORWARD) == "active" else []
        if enable or disable:
            dev._switch_controllers_exact(enable, disable)
            states = dev.controller_states(max_cache_age_s=0.)
        dev._require_states(states, {FORWARD: "inactive", **dict.fromkeys(self._restore, "active")})
        self._restore = ()

    def _arm(self):
        limits = self._check_available()
        descriptor = parse_descriptor(self._descriptor(limits))
        if self._dry_run:
            try:
                measured = self._measured_start(limits)
            except ValueError:
                measured = None  # Validation-only, never invent a measured pose.
        else:
            measured = self._prepare_hardware(limits)
        self._live_limits = limits
        self._limiter = None
        self._armed_at = self._last_step = time.monotonic()
        self._sink = ControlSink(descriptor, self._apply, on_watchdog=self._hold,
                                 clock=lambda: time.monotonic() * 1000,
                                 wall_clock=lambda: time.time() * 1000,
                                 min_stamp_ms=time.time() * 1000, future_tolerance_ms=50,
                                 require_observation=True, require_live_lease=True)
        if measured is not None:
            self._sink.rebase(measured)
            self._limiter = Limiter(measured, descriptor, self._speed, self._accel)
            self._grip_sent = {side: (measured[i * 9 + 8], self._armed_at)
                               for i, side in enumerate(self._sides)}
        self._target = self._last_command = None
        self._next_input = self._armed_at
        self._paused = False
        self._error = ""

    def _hold(self):
        if self._target is not None:
            self._holds += 1
            self._target = None
            if self._limiter is not None:
                self._limiter.hold()
                self._sink.rebase(self._limiter.q)

    def _pause(self):
        self._paused = True
        self._hold()  # Forward-position hardware latches the last write. Never command zero.
        self._restore_controllers()

    def pause_for_explicit_command(self, sides=None):
        # Called under device._arm_lock, the same gate as every output write.
        if sides is None or any(s in self._sides for s in sides):
            self._pause()

    def _apply(self, values, _gripper):
        self._target = values

    def _accept(self, command, received):
        try:
            if received < self._armed_at:
                raise ValueError("input predates start/resume")
            deadline = received + self._rate["watchdog_ms"] / 1000
            if deadline <= time.monotonic():
                raise ValueError("input expired in receiver queue")
            # Reject large excursions before ControlSink can mask them with a step clamp.
            d = self._sink.descriptor
            values = command.get("values") if isinstance(command, dict) else None
            if isinstance(values, (list, tuple)) and len(values) == d.dof:
                command = {**command, "values": list(values)}
                for i, name in enumerate(d.joint_names):
                    value = finite_number(values[i], name)
                    tolerance = .25 if i % 9 == 8 else ARM_OVERSHOOT_TOL_RAD
                    lo, hi = d.lower[i] - tolerance, d.upper[i] + tolerance
                    if not lo <= value <= hi:
                        raise ValueError(f"{name} outside [{lo}, {hi}]")
                    command["values"][i] = _clamp(value, d.lower[i], d.upper[i])
            outcome = self._sink.submit(command)
            self._last_command = {"verdict": outcome.verdict.value, "reason": outcome.reason}
            if outcome.applied:
                self._lease_until = min(deadline, outcome.expires_at_ms / 1000)
        except (TypeError, ValueError, OverflowError) as exc:
            self._last_command = {"verdict": "rejected", "reason": str(exc)}

    def _output(self, now, dt):
        if self._limiter is None:
            return
        q = self._limiter.step(self._target, dt)
        if self._dry_run:
            return
        if not self.device._dual_arm_pub.get_subscription_count():
            raise RuntimeError("no matched forward-position controller")
        for i, side in enumerate(self._sides):
            start = 0 if side == "left" else 8
            self._arms[start:start + 8] = q[i * 9:i * 9 + 8]
        self.device._publish_arm_positions(self._arms)
        for i, side in enumerate(self._sides):
            value = _clamp(q[i * 9 + 8], 0., 1.)
            previous, sent = self._grip_sent[side]
            travel = GRIPPER_SPEED * (now - sent)
            value = _clamp(value, previous - travel, previous + travel)
            if abs(value - previous) >= .02 and now - sent >= .05:
                pub = self.device._left_gripper_pub if side == "left" else self.device._right_gripper_pub
                if not pub.get_subscription_count():
                    raise RuntimeError(f"no matched {side} gripper controller")
                self.device._publish_gripper_position(side, value)
                self._grip_sent[side] = (value, now)

    def _step(self):
        if self._paused:
            return
        if not self._process.is_alive():
            raise RuntimeError("input receiver exited; stop and start again")
        if not self._dry_run:
            self.device._ensure_motion_ready()
            states, received = self.device._get("controllers")
            if not fresh(received, 3.) or self._limits() != (self._live_limits, True):
                raise RuntimeError("stale controllers or changed arm limits")
            self.device._require_states(states, self._required)
            self._feedback(self._sides, both_arms=True)
        now = time.monotonic()
        self._sink.tick()
        # The sink's automatic expiry hook is for nonzero velocities. An all-zero
        # *position* is a real target and has exactly the same lease as any other.
        if self._target is not None and now >= self._lease_until:
            self._hold()
        if now >= self._next_input:
            try:
                self._accept(*self._inbox.get_nowait())
                # Preserve fractional periods (30 Hz input on a 50 Hz output clock).
                self._next_input = max(self._next_input, now - 1. / OUTPUT_HZ) + 1. / MAX_HZ
            except queue.Empty:
                pass
        now = time.monotonic()
        if self._target is not None:
            if now >= self._lease_until:
                self._hold()
            else:
                self._output(now, now - self._last_step)
        self._last_step = now

    def _loop(self, closing):
        delay = 1. / OUTPUT_HZ
        while not closing.wait(delay):
            started = time.monotonic()
            with self._lock:
                if closing is not self._closing:
                    return
                try:
                    self._step()
                except Exception as exc:
                    self._error = str(exc)
                    try:
                        self._pause()
                    except Exception as restore:
                        self._error += f"; controller restore failed: {restore}"
            delay = max(0., 1. / OUTPUT_HZ - (time.monotonic() - started))

    def _start(self, topic):
        if not isinstance(topic, str) or not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", topic):
            raise ValueError("input_topic must be an absolute ROS topic")
        with self._lock:
            if self._process is not None:
                if not self._paused and self._thread is not None and topic == self._input:
                    return self.info()
                raise RuntimeError("session already started; resume or stop first")
            self._check_available()
            domain = int(os.environ.get("AGENT_CORE_ROS_DOMAIN_ID", "42"))
            self._input = topic
            self._inbox = self._ctx.Queue(maxsize=1)
            self._closing, ready = self._ctx.Event(), self._ctx.Event()
            process = self._ctx.Process(target=_receive, daemon=True, args=(
                topic, domain,
                "/opt/phanthy-motus/dds-local.xml", self._inbox, ready, self._closing,
                "panther_arm_servo_input"))
            self._process = process
            self._paused = False
            try:
                process.start()
            except Exception:
                self._paused = True
                self._process = None
                self._inbox.close()
                raise
        try:
            # Do not reserve or switch hardware while FastDDS discovery starts.
            available = ready.wait(8)
            with self._lock:
                if self._process is not process or self._paused:
                    raise RuntimeError("arm_servo start cancelled")
                if not available or not process.is_alive():
                    raise RuntimeError("control input receiver did not start")
                self._arm()
                self._thread = threading.Thread(target=self._loop, args=(self._closing,),
                                                daemon=True, name="panther_arm_servo")
                self._thread.start()
                return self.info()
        except Exception:
            self._stop(process)
            raise

    def _stop(self, expected=None):
        process = None
        try:
            with self._lock:
                if expected is not None and self._process is not expected:
                    return
                process, thread, inbox = self._process, self._thread, self._inbox
                if process is not None:
                    self._closing.set()
                self._process = self._thread = self._closing = self._inbox = None
                self._pause()
        finally:
            # Even if controller restoration fails, detach the input and allow stop to retry.
            if process is not None:
                if thread is not None and thread.is_alive():
                    thread.join(timeout=2)
                process.join(timeout=2)
                if process.is_alive():
                    process.terminate()
                    process.join(timeout=2)
                inbox.close()
        return self.info()

    def dispatch(self, action, args):
        try:
            if action == "start":
                return self._start(args.get("input_topic") or INPUT_TOPIC)
            if action == "stop":
                return self._stop()
            with self._lock:
                if action == "pause":
                    self._pause()
                elif action == "resume":
                    if not self._paused or self._thread is None or not self._process.is_alive():
                        raise RuntimeError("resume needs a paused session with a live receiver")
                    try:
                        self._arm()
                    except Exception:
                        self._pause()
                        raise
                elif action == "config":
                    side = args.get("side", self._side)
                    sides = _sides(side)
                    if side != self._side and self._process is not None:
                        raise RuntimeError("stop before changing side")
                    current_age = self._rate["max_obs_age_ms"]
                    age = _obs_age_ms(args.get("max_obs_age_ms", current_age))
                    if age != current_age and self._process is not None:
                        raise RuntimeError("stop before changing max_obs_age_ms")
                    speed = self._speed
                    if "max_speed_deg_s" in args:
                        speed = self._speed_rad_s(args["max_speed_deg_s"])
                        if speed != self._speed and self._process is not None:
                            raise RuntimeError("stop before changing max_speed_deg_s")
                    dry = args.get("dry_run", self._dry_run)
                    if type(dry) is not bool:
                        raise ValueError("dry_run must be boolean")
                    if dry != self._dry_run:
                        self._pause()
                    self._side, self._sides, self._dry_run = side, sides, dry
                    self._rate["max_obs_age_ms"] = age
                    self._speed = speed
                elif action != "info":
                    raise ValueError("unknown arm_servo action")
                return self.info()
        except Exception as exc:
            return {"state": "error", "error": str(exc)}
