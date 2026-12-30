"""Kuavo 5-W cards: documented ROS 1 interfaces -> Agent Core domain 42.

Joint/head/base completion uses real feedback; approximate completion reports
its measured residual. Cartesian reach-time remains an explicit estimate.
Never use MPC targets as sensors.
"""
from __future__ import annotations

import json
import math
import os
import queue
import ssl
import threading
import time
import urllib.request
from collections import deque
from uuid import uuid4

from std_msgs.msg import String
from common.snapshot_archive import CompletionGate
import head_gesture as gestures
import arm_gesture as arm_gestures
from kuavo_sensors import KuavoSensors, SENSOR_CARDS
from peripherals import Peripherals, CARDS as PERIPHERAL_CARDS
from speaker import Speaker
from microphone import Microphones
from startup import StartupChecks
from controlled_spatial import ControlledSpatialPlugin
from spatial_map import SpatialMap
from base_servo import BaseServo
from head_servo import HeadServo
from boot_remote import BootRemote
from chassis_coordinator import ChassisCoordinator
from upper_velocity_bridge import UpperVelocityBridge
from base_limits import LINEAR_LIMIT, ANGULAR_LIMIT, SPEED_FRACTIONS


REACH = {
    "base_reach_time": "/lb_cmd_pose_reach_time",
    "leg_reach_time": "/lb_leg_joint_reach_time",
    "torso_reach_time": "/lb_torso_pose_reach_time",
    "arm_reach_time": "/lb_arm_joint_reach_time",
    "arm_ee_reach_time": "/lb_arm_ee_reach_time",
}
MODES = {0: "NoControl", 1: "ArmOnly", 2: "BaseOnly", 3: "BaseArm", 4: "ArmEeOnly"}
CARD_CONTROL_MODE = 3  # All cards share BaseArm; only base velocity ownership changes.
CONTROL_TIMEOUT_S = 2.0  # One total budget for service acceptance AND state confirmation.
DISPATCH_LOCK_TIMEOUT_S = 0.25
CHASSIS_PREPARATION_WAIT_S = 15.0  # Bounded wait, below the MCP request timeout.
ENABLE_LEASE_S = 3.0
ENABLE_PROBE_INTERVAL_S = 1.0
ENABLE_TOPIC = '/enable_control_state'
# Kuavo v63 kuavo.json has narrower yaw limits than the generic SDK (80 deg).
# Keep the 5-W card inside this conservative envelope, including held axes.
HEAD_LIMITS_DEG = (('yaw', -30, 30), ('pitch', -25, 25))


def _safe_log(value, limit=200):
    if not isinstance(value, str):
        return f'<{type(value).__name__}>'
    return value[:limit].encode('unicode_escape').decode('ascii')[:limit]


def _acp_complete(action_id: str, tool: str, status: str, result: dict) -> None:
    context = ssl.create_default_context()
    context.check_hostname = False
    context.verify_mode = ssl.CERT_NONE  # Agent Core's local self-signed certificate (README_dev).
    body = json.dumps({"action_id": action_id, "status": status, "result": result,
                       "tool": tool, "ts": time.time()}, allow_nan=False).encode()
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/")
    for attempt in range(3):
        try:
            request = urllib.request.Request(f"{url}/api/acp/complete", data=body,
                headers={"Content-Type": "application/json"}, method="POST")
            with urllib.request.urlopen(request, timeout=3, context=context):
                return
        except Exception as exc:
            print(f"[ACP] {_safe_log(action_id)} attempt {attempt + 1} failed: {_safe_log(str(exc))}", flush=True)
            if attempt < 2:
                time.sleep(0.2)


class RobotState:
    """Internal feedback stays subscribed even when the state card is stopped."""
    PREFIX = "state"

    def __init__(self, ros1, node, namespace: str, sensors, motion_enabled=True, boot_required=False):
        self.ros1 = ros1
        self.sensors = sensors
        self._topic = f"/{namespace}/state/control"
        self._pub = node.create_publisher(String, self._topic, 10)
        self._lock = threading.RLock()
        self._values = {}
        self._seen = {}
        self._wall = {}
        self._generation = -1
        self._running = False
        self.motion_blocked = False
        self.remote_resume_unresolved = False
        self.remote_mode_unresolved = False
        self.motion_send_uncertain = False
        self.motion_enabled = motion_enabled
        self._enable_verified_at = None
        self._enable_check_error = 'waiting_for_enable_check'
        self._enable_publishers = []
        self._enable_probe_thread = None
        self._enable_probe_lock = threading.Lock()
        self._enable_probe_after = 0
        self._closed = threading.Event()
        self._controller_boot = None
        self._controller_boot_at = None
        self._boot_required = boot_required
        ros1.subscribe("/mobile_manipulator/lb_mpc_control_mode", "std_msgs/Int8",
                       lambda msg: self._update("mpc_mode", msg.get("data")))
        ros1.subscribe("/enable_control_state", "std_msgs/Bool",
                       lambda msg: self._update("control_enabled", msg.get("data")))
        ros1.subscribe('/enable_vel_control_state', 'std_msgs/Bool',
                       lambda msg: self._update('upper_velocity_enabled', msg.get('data')))
        ros1.subscribe('/twist_mux_new/out/nav_source_used', 'std_msgs/String',
                       lambda msg: self._update('base_velocity_source', msg.get('data')))
        for key, topic in REACH.items():
            ros1.subscribe(topic, "std_msgs/Float32",
                           lambda msg, k=key: self._update(k, msg.get("data")))
        # Actual world-frame end-effector poses, NOT currentMpcTarget desired states.
        ros1.subscribe("/humanoid_wheel/eePoses", "std_msgs/Float64MultiArray",
                       lambda msg: self._update("ee_world_poses", msg.get("data")))
        ros1.subscribe('/kuavo5w/controller_boot_state', 'std_msgs/String', self._boot_update)
        self._timer = node.create_timer(0.2, self._publish)
        self._enable_timer = node.create_timer(0.2, self._enable_tick)

    def _sync_session(self) -> tuple[bool, int]:
        connected, generation = self.ros1.connection
        with self._lock:
            if not connected or generation != self._generation:
                self._values.clear()
                self._seen.clear()
                self._wall.clear()
                self._generation = generation
                self._enable_verified_at = None
                self._enable_check_error = 'connection_changed'
                self._enable_publishers = []
                self._controller_boot = None
                self._controller_boot_at = None
        return connected, generation

    def _boot_update(self, message):
        self._sync_session()
        raw = message.get('data')
        if not isinstance(raw, str) or len(raw) > 2048:
            return
        try:
            value = json.loads(raw)
        except (ValueError, TypeError):
            return
        if (not isinstance(value, dict) or value.get('state') not in
                ('waiting_hardware', 'initializing', 'pausing', 'complete', 'failed')
                or type(value.get('boot_pause_confirmed')) is not bool):
            return
        with self._lock:
            self._boot_required = True
            self._controller_boot = {
                'state': value['state'], 'boot_pause_confirmed': value['boot_pause_confirmed'],
                'initialization_requested': value.get('initialization_requested') is True,
                'initialization_accepted': value.get('initialization_accepted') is True,
                'initial_control_mode': 3 if type(value.get('initial_control_mode')) is int
                    and value['initial_control_mode'] == 3 else None,
                'launch_ownership': value.get('launch_ownership') if value.get('launch_ownership')
                    in ('external', 'service') else None,
                'error': _safe_log(value['error'], 100) if isinstance(value.get('error'), str) else None,
                'meaning': 'boot_result_not_current_control_state'}
            for key in ('boot_id', 'ready_age_s', 'g12_owner', 'g12_age_s', 'g12_neutral', 'g12_source_configured'):
                self._controller_boot[key] = value.get(key)
            self._controller_boot_at = time.monotonic()

    def require_boot_complete(self):
        # Optional for previously commissioned manual deployments. Once this
        # session observes a boot owner, its gate may not be bypassed by silence.
        with self._lock:
            boot = self._controller_boot
            if self._boot_required and (boot is None or boot['state'] != 'complete'
                    or not boot['boot_pause_confirmed'] or time.monotonic() - self._controller_boot_at > 3):
                raise RuntimeError('controller boot initialization/pause is not confirmed; inspect controller_boot')

    def _update(self, key: str, value) -> None:
        connected, _ = self._sync_session()
        if not connected:
            return
        if key in ('control_enabled', 'upper_velocity_enabled'):
            if not isinstance(value, bool):
                return
        elif key == 'base_velocity_source':
            if not isinstance(value, str) or len(value) > 80 or not value.isascii() or any(ord(c) < 32 for c in value):
                return
        elif key == "mpc_mode":
            if isinstance(value, bool) or not isinstance(value, int) or value not in MODES:
                return
        elif key == "ee_world_poses":
            if (not isinstance(value, list) or len(value) != 12 or
                    any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                        not math.isfinite(v) for v in value)):
                return
        elif (isinstance(value, bool) or not isinstance(value, (int, float))
              or not math.isfinite(value) or value < 0):
            return
        with self._lock:
            self._values[key] = value
            self._seen[key] = time.monotonic()
            self._wall[key] = time.time()

    def read(self, key: str):
        self._sync_session()
        with self._lock:
            return self._values.get(key), self._seen.get(key, 0)

    def snapshot(self) -> dict:
        connected, generation = self._sync_session()
        now = time.monotonic()
        with self._lock:
            fields = {key: {"value": value, "ts": self._wall[key],
                            "age_s": max(0, now - self._seen[key])}
                      for key, value in self._values.items()}
            mode_fresh = "mpc_mode" in self._seen and now - self._seen["mpc_mode"] <= 2
            return {"connected": connected, "connection_generation": generation,
                    "mode_feedback_fresh": mode_fresh,
                    "motion_blocked": self.motion_blocked, "fields": fields,
                    "motion_enabled": self.motion_enabled,
                    "remote_resume_unresolved": self.remote_resume_unresolved,
                    "remote_mode_unresolved": self.remote_mode_unresolved,
                    "motion_send_uncertain": self.motion_send_uncertain,
                    'controller_boot': None if self._controller_boot is None else {
                        **self._controller_boot, 'age_s': max(0, now - self._controller_boot_at)},
                    "enable_verification": {
                        'valid': self._enable_trusted(now), 'error': self._enable_check_error,
                        'age_s': None if self._enable_verified_at is None else max(0, now - self._enable_verified_at),
                        'publishers': list(self._enable_publishers), 'lease_s': ENABLE_LEASE_S,
                        'method': 'rosapi_publishers_and_latched_redelivery'},
                    "robot_discovery": self.sensors.health(),
                    "ee_pose_layout": "left[x,y,z,yaw,pitch,roll],right[x,y,z,yaw,pitch,roll]",
                    "ee_pose_units": "m,rad", "reach_time_units": "s",
                    "completion_basis": "per_action_see_acp_result"}

    def require_motion(self, allowed_modes=None) -> None:
        self.require_motion_enabled()
        self.sensors.require_profile()
        if not self._sync_session()[0]:
            raise ConnectionError("ROS 1 bridge disconnected; no commands were queued")
        if not self.ros1.motion_ready:
            raise RuntimeError("ROS 1 publisher connections are warming up; retry after 1s")
        enabled = self.confirmed_enable()
        mode, seen = self.read("mpc_mode")
        if self.motion_blocked or enabled is not True:
            raise RuntimeError("control is paused/unknown; action preparation or a fresh control check is required")
        if time.monotonic() - seen > 2 or mode not in MODES or mode == 0:
            raise RuntimeError("MPC mode is missing, stale or NoControl")
        if allowed_modes and mode not in allowed_modes:
            raise RuntimeError(f"current MPC mode {mode} does not support this action; control preparation must confirm a compatible mode")

    def require_motion_enabled(self):
        self.require_boot_complete()
        if not self.motion_enabled:
            raise RuntimeError("motion is disabled by configuration; set motion_enabled: true and restart the driver")

    def _enable_trusted(self, now):
        seen = self._seen.get('control_enabled')
        return (self._enable_verified_at is not None and seen is not None
                and now - self._enable_verified_at <= ENABLE_LEASE_S
                and now - seen <= ENABLE_LEASE_S)

    def confirmed_enable(self):
        return self.confirmed_enable_sample()[0]

    def confirmed_enable_sample(self):
        connected, _ = self._sync_session()
        with self._lock:
            if not connected or not self._enable_trusted(time.monotonic()):
                raise RuntimeError('control-enable verification is missing or stale; wait for read-only probe')
            return self._values.get('control_enabled'), self._seen['control_enabled']

    def _enable_tick(self):
        if self._closed.is_set() or time.monotonic() < self._enable_probe_after:
            return
        if not self._enable_probe_lock.acquire(blocking=False):
            return
        def probe():
            try:
                self.verify_enable()
            finally:
                self._enable_probe_after = time.monotonic() + ENABLE_PROBE_INTERVAL_S
                self._enable_probe_lock.release()
        self._enable_probe_thread = threading.Thread(target=probe, daemon=True, name='enable-check')
        self._enable_probe_thread.start()

    def verify_enable(self):
        """Read-only probe: a registered source AND a new latched delivery.

        Bool has no producer stamp and is event-driven, so age alone is not a
        producer heartbeat. Re-subscribe with the SAME id (no unsubscribe gap).
        Official rosbridge replays the publisher's latch on repeated subscribe.
        """
        connected, generation = self._sync_session()
        definitive_failure = False
        try:
            if not connected:
                raise ConnectionError('ROS bridge disconnected')
            response = self.ros1.call_service('/rosapi/publishers', 'rosapi/Publishers',
                                              {'topic': ENABLE_TOPIC}, 0.5)
            publishers = response.get('publishers')
            if (not isinstance(publishers, list) or len(publishers) != 1
                    or not isinstance(publishers[0], str) or not publishers[0]):
                definitive_failure = True
                raise RuntimeError('expected exactly one control-enable publisher')
            issued = time.monotonic()
            self.ros1.subscribe(ENABLE_TOPIC, 'std_msgs/Bool',
                               lambda msg: self._update('control_enabled', msg.get('data')))
            deadline = time.monotonic() + 0.5
            while not self._closed.is_set() and time.monotonic() < deadline:
                if self.ros1.connection != (True, generation):
                    raise ConnectionError('connection changed during enable verification')
                with self._lock:
                    seen = self._seen.get('control_enabled')
                    if (self._generation == generation and seen is not None and seen >= issued):
                        self._enable_verified_at = time.monotonic()
                        self._enable_publishers = publishers
                        self._enable_check_error = None
                        return
                self._closed.wait(0.01)
            raise TimeoutError('no control-enable latched delivery after read-only probe')
        except Exception as exc:
            with self._lock:
                if self._generation == generation:
                    # A missed refresh does not revoke an unexpired proof.
                    # Publisher loss is definitive; timeouts still expire at
                    # the original lease deadline, never extending it.
                    if definitive_failure or not self._enable_trusted(time.monotonic()):
                        self._enable_verified_at = None
                        self._enable_publishers = []
                    self._enable_check_error = _safe_log(str(exc))

    def close(self):
        self._closed.set()
        if self._enable_probe_thread is not None:
            self._enable_probe_thread.join(timeout=1.1)

    def _publish(self) -> None:
        if self._running:
            msg = String()
            msg.data = json.dumps(self.snapshot(), separators=(",", ":"), allow_nan=False)
            self._pub.publish(msg)

    def tool(self) -> dict:
        return {"name": self.PREFIX, "type": "sensor",
                "description": "Kuavo 5-W 连接、控制模式、软件暂停、动作到达时间估计及实测双臂世界系末端位姿；不将 MPC 目标当实测反馈。",
                "inputSchema": {"type": "object", "properties": {}},
                "topic_out": [{"topic": self._topic, "format": "data/json"}]}

    def get_tool(self):
        return self.tool()

    def start(self):
        self._running = True

    def stop(self):
        self._running = False

    def dispatch(self, action: str, _args=None) -> dict:
        if action == "start":
            self.start()
            state = "running"
        elif action == "stop":
            self.stop()
            state = "idle"
        elif action == "info":
            state = "running" if self._running else "idle"
        else:
            return {"state": "error", "error": f"unknown action: {action}"}
        result = {"state": state, "feedback": self.snapshot()}
        if action == "start" or (action == "info" and self._running):
            result["topic_out"] = self.tool()["topic_out"]
        return result


class ActionTracker:
    """The same lock serializes motion publication, cancellation and global pause."""
    def __init__(self):
        self.lock = threading.RLock()
        self._active = {}
        self._no_completion = set()
        self.responses = CompletionGate()
        self._closed = False
        self._callbacks = queue.Queue()
        self.on_completed = None
        self._worker = threading.Thread(target=self._deliver, daemon=True, name="acp-callbacks")
        self._worker.start()

    def _deliver(self):
        while True:
            item = self._callbacks.get()
            try:
                if item is None:
                    return
                # Also order a fast cancellation (including cancel_all) behind
                # an opted-in action's MCP reply. Other IDs pass immediately.
                if not self.responses.wait(item[0], 5):
                    print(f'[ACP] response timeout for {item[0]}', flush=True)
                _acp_complete(*item)
            except Exception as exc:
                print(f"[ACP] callback worker failed: {_safe_log(str(exc))}", flush=True)
            finally:
                self._callbacks.task_done()

    def begin(self, channel: str, tool: str, notify=True):
        with self.lock:
            if channel in self._active:
                raise RuntimeError(f"{channel} is busy; wait for ACP or stop it first")
            action_id, cancelled = f"kuavo_{tool}_{uuid4().hex}", threading.Event()
            self._active[channel] = (action_id, tool, cancelled)
            if not notify:
                self._no_completion.add(action_id)
            return action_id, cancelled

    def current(self, channel, action_id):
        active = self._active.get(channel)
        return active is not None and active[0] == action_id

    def admit(self, channel, action_id):
        """Turn a private reservation into an action after its worker starts."""
        with self.lock:
            if not self.current(channel, action_id):
                raise InterruptedError('motion stopped before admission')
            self.responses.open(action_id)
            self._no_completion.remove(action_id)

    def finish(self, channel, action_id, tool, status, result):
        with self.lock:
            if self.current(channel, action_id):
                active = self._active.pop(channel)
                active[2].set()
                if channel == 'base' and status == 'completed' and self.on_completed is not None:
                    self.on_completed(tool, result)
                if action_id in self._no_completion:
                    self._no_completion.discard(action_id)
                else:
                    self._callbacks.put((action_id, tool, status, result))

    def cancel(self, channel, reason, status="cancelled"):
        with self.lock:
            active = self._active.pop(channel, None)
            if active:
                aid, tool, event = active
                event.set()
                if aid in self._no_completion:
                    self._no_completion.discard(aid)
                else:
                    self._callbacks.put((aid, tool, status, {"reason": reason, "channel": channel}))

    def cancel_all(self, reason, status="cancelled"):
        with self.lock:
            for channel, (aid, tool, event) in list(self._active.items()):
                event.set()
                if aid in self._no_completion:
                    self._no_completion.discard(aid)
                else:
                    self._callbacks.put((aid, tool, status, {"reason": reason, "channel": channel}))
            self._active.clear()

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._callbacks.put(None)
        self._worker.join(timeout=3)
        if self._worker.is_alive():
            print("[ACP] shutdown callback drain timed out; remaining callbacks are best effort", flush=True)


def _number(value, name, low=None, high=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    if (low is not None and value < low) or (high is not None and value > high):
        raise ValueError(f"{name} is outside [{low}, {high}]")
    return value


def _angle_supplied(arguments, field):
    value = arguments.get(field)
    return value is not None and not (isinstance(value, str) and not value.strip())


def _vector(value, size, name):
    if not isinstance(value, list) or len(value) != size:
        raise ValueError(f"{name} must contain exactly {size} numbers")
    return [_number(v, name) for v in value]


def _array_schema(size, description):
    return {"type": "array", "items": {"type": "number"}, "minItems": size,
            "maxItems": size, "description": description}


class _UncertainMotionSend(RuntimeError):
    def __init__(self, channel, action_id, reason):
        super().__init__(_safe_log(reason))
        self.channel, self.action_id = channel, action_id


class _ChassisHandoffHeld(RuntimeError):
    """Background handoff failed, with chassis held and joint control preserved."""


class _KuavoPlugin:
    ALLOWED_MODES = (CARD_CONTROL_MODE,)

    def __init__(self, bundle):
        self.bundle = bundle
        self.ros1, self.state, self.tracker = bundle.ros1, bundle.state, bundle.tracker
        self._request_context = threading.local()

    def schema(self, description, properties, actions, resource=None, async_actions=(), stop="stop_move", required=None):
        properties = {"action": {"type": "string", "enum": list(actions)}, **properties}
        schema = {"type": "object", "properties": properties, "required": ["action"],
                  "x-action-params": {k: {"params": v[0], "description": v[1],
                                               "required": (required or {}).get(k, [])}
                                      for k, v in actions.items()}}
        if resource:
            schema["x-resource"] = resource
        if async_actions:
            schema["x-completion"] = {"actions": list(async_actions), "timeout": 125}
        schema["x-hooks"] = {"on_interrupt_motion": {"action": stop}}
        return {"name": self.PREFIX, "type": "actuator", "description": description,
                "inputSchema": schema}

    def get_tool(self):
        return self.tool()

    def start(self):
        pass  # ROS runtime belongs to the bundle, not an individual actuator card.

    def stop(self):
        pass  # Lifecycle marker; active actions remain owned by the bundle/ACP.

    def dispatch(self, action, args):
        self._request_context.stop_epoch = self.bundle._stop_epoch
        try:
            if action == "start":
                result = self.start()
                return result if isinstance(result, dict) else {"state": "ready"}
            if action == "stop":
                self.stop()
                return {"state": "idle"}
            if action == "info":
                startup = self.bundle.spatial.startup_status() if self.PREFIX == "base_drive" else {}
                return {"state": startup.get("state") if startup.get("state") in ("loading", "error") else "ready" if self.ros1.connection[0] else "disconnected",
                        "motion_enabled": self.state.motion_enabled,
                        **({"motion": self._pose_progress} if self.PREFIX == "base_drive" else {}),
                        "startup": self.bundle.spatial.startup_status() if self.PREFIX == "base_drive" else None,
                        "control_ownership": self.bundle.control_ownership(),
                        "feedback": {**self.state.snapshot(),
                                     "host_runtime": dict(self.bundle.startup_checks.status)}}
            # Control services wait outside the motion lock. Stops never take
            # the ordinary request's timed-lock/busy path.
            if action == 'stop_move':
                return self.bundle.pause('stopped_by_request')
            # Argument validation is local. Motion helpers reserve preparation,
            # wait for services outside the lock, then atomically recheck/send.
            return self._dispatch(action, args)
        except _UncertainMotionSend as exc:
            # start_motion has released the publication lock. Never
            # hold it while waiting for a pause service response.
            stopped = self.bundle.pause(str(exc), status='error', expected=(exc.channel, exc.action_id))
            return {'state': 'error', 'error': str(exc), 'action_id': exc.action_id,
                    'command_delivery': 'uncertain', 'physical_stop_confirmed': False,
                    'motion_blocked': True, 'pause': stopped}
        except Exception as exc:
            print(f"[{self.PREFIX}] {_safe_log(action)}: {type(exc).__name__}: {_safe_log(str(exc))}", flush=True)
            return {"state": "error", "error": _safe_log(str(exc))}

    def _joint_set(self, updates, card=None):
        """Named absolute angles; preserve unspecified joints at send time."""
        card = card or self.PREFIX
        offset, size, topic = (4, 14, '/kuavo_arm_traj') if card == 'arm' else (0, 4, '/lb_leg_traj')
        target = [0.] * size
        def validate():
            candidate, measured = self.bundle.sensors.resolve_joint_target(card, updates)
            target[:] = candidate
            return measured
        def publish():
            if card == 'arm':
                self.bundle.arm_position(target)
            else:
                self.ros1.publish(topic, 'sensor_msgs/JointState', {
                    'header': {'seq': 0, 'stamp': {'secs': 0, 'nsecs': 0}, 'frame_id': ''},
                    'name': [f'joint{i}' for i in range(1, size + 1)],
                    'position': [math.degrees(v) for v in target], 'velocity': [], 'effort': []})
        return self._async_reach('arm_reach_time' if card == 'arm' else 'leg_reach_time',
            publish,
            joint_target=(offset, target), joint_card=card, preflight=validate)

    def _async_reach(self, key, publish, allowed_modes=None, joint_target=None, joint_card=None, preflight=None,
                     completion_details=None):
        modes = allowed_modes or self.ALLOWED_MODES
        joint_card = joint_card or self.PREFIX
        validate = preflight or (None if joint_target is None else
            lambda: self.bundle.sensors.validate_joint_target(joint_card, joint_target[1]))
        aid, cancelled, generation, issued, preparation = self.bundle.start_motion(
            self.CHANNEL, self.PREFIX, modes, publish, validate,
            request_epoch=self._request_context.stop_epoch)

        def worker():
            # Joint trajectories do not consistently publish reach-time on
            # vendor versions (notably /kuavo_arm_traj on v63). Their
            # completion evidence is measured convergence, not an estimate.
            deadline = issued + (115 if joint_target is not None else 3)
            duration, seen_at = None, 0
            converged_since_ns = converged_since_at = None
            last_capture_ns = None
            while not cancelled.wait(0.02):
                try:
                    with self.tracker.lock:
                        if not self.tracker.current(self.CHANNEL, aid):
                            return
                        self.state.require_motion(modes)
                        if self.ros1.connection[1] != generation:
                            raise ConnectionError("connection changed during motion")
                        measured = (self.bundle.sensors.validate_joint_target(joint_card, joint_target[1])
                                    if joint_target is not None else None)
                        if joint_target is not None and time.monotonic() >= deadline:
                            raise TimeoutError('measured joint target did not converge within 115s')
                        if joint_target is None and duration is None:
                            value, seen = self.state.read(key)
                            if seen >= issued and value is not None:
                                if not 0 <= value <= 110:
                                    raise RuntimeError("vendor reach-time estimate exceeds the 110s driver limit")
                                duration, seen_at = float(value), seen
                            elif time.monotonic() >= deadline:
                                raise TimeoutError(f"no fresh {key} feedback within 3s")
                        if joint_target is not None or (duration is not None and time.monotonic() >= seen_at + duration):
                            if joint_target is not None:
                                offset, target = joint_target
                                q, measured_at, capture_ns = measured
                                # Polling a cached sample is not a new observation.
                                # Keep freshness/deadline checks active while waiting.
                                if measured_at < issued or (last_capture_ns is not None
                                                            and capture_ns <= last_capture_ns):
                                    continue
                                last_capture_ns = capture_ns
                                close = all(abs(a - b) <= 0.035
                                            for a, b in zip(q[offset:offset + len(target)], target))
                                if close:
                                    if converged_since_ns is None:
                                        converged_since_ns = capture_ns
                                        converged_since_at = measured_at
                                else:
                                    converged_since_ns = converged_since_at = None
                                if (converged_since_ns is None or capture_ns - converged_since_ns < 200_000_000
                                        or measured_at - converged_since_at < .2):
                                    continue
                            self.tracker.finish(self.CHANNEL, aid, self.PREFIX, "completed", {
                                "completion_basis": "measured_joint_convergence" if joint_target is not None else "vendor_reach_time_estimate",
                                "estimated_duration_s": duration,
                                "measured_convergence": joint_target is not None,
                                **(completion_details() if completion_details else {})})
                            return
                except Exception as exc:
                    self.bundle.pause(_safe_log(str(exc)), status="error", expected=(self.CHANNEL, aid))
                    return
        threading.Thread(target=worker, daemon=True, name=f"acp-{self.PREFIX}").start()
        return {"state": "executing", "action_id": aid,
                'control_preparation': preparation,
                "completion_basis": "measured_joint_convergence" if joint_target is not None else "vendor_reach_time_estimate",
                "measured_convergence": False}

    def _timed_velocity(self, duration, send, zero, stop_delay):
        aid, cancelled, generation, _, preparation = self.bundle.start_motion(
            self.CHANNEL, self.PREFIX, self.ALLOWED_MODES, send,
            request_epoch=self._request_context.stop_epoch, notify=duration != -1)
        deadline = float('inf') if duration == -1 else time.monotonic() + duration

        def worker():
            try:
                while not cancelled.wait(0.05):
                    with self.tracker.lock:
                        if not self.tracker.current(self.CHANNEL, aid):
                            return
                        self.bundle.require_base_control(self.PREFIX)
                        if self.ros1.connection[1] != generation:
                            raise ConnectionError("connection changed during motion")
                        if time.monotonic() >= deadline:
                            zero()
                            break
                        send()
                else:
                    return
                # Vendor watchdog delay, not measured physical stop.
                until = time.monotonic() + stop_delay
                while not cancelled.wait(0.05):
                    with self.tracker.lock:
                        if not self.tracker.current(self.CHANNEL, aid):
                            return
                        self.bundle.require_base_control(self.PREFIX)
                        if self.ros1.connection[1] != generation:
                            raise ConnectionError("connection changed during stopping")
                        # Keep the explicit zero fresh until ownership is
                        # released; a single frame falls back to MPC timeout
                        # behaviour during most of this stop window.
                        zero()
                        if time.monotonic() >= until:
                            self.tracker.finish(self.CHANNEL, aid, self.PREFIX, "completed", {
                                "duration_s": duration, "completion_basis": "command_duration_and_vendor_watchdog",
                                "stop_delay_s": stop_delay, "measured_convergence": False})
                            return
            except Exception as exc:
                self.bundle.pause(_safe_log(str(exc)), status="error", expected=(self.CHANNEL, aid))
        threading.Thread(target=worker, daemon=True, name=f"velocity-{self.PREFIX}").start()
        return {"state": "running" if duration == -1 else "executing",
                **({"continuous": True} if duration == -1 else {"action_id": aid}), "duration_s": duration,
                **({"expected_duration_s": duration + stop_delay} if duration != -1 else {}),
                'control_preparation': preparation,
                "completion_basis": "continuous_until_stop" if duration == -1 else "command_duration_and_vendor_watchdog"}


class _StableFeedback:
    """A bounded window of distinct measurements, never repeated cache reads."""
    def __init__(self, duration, linear_count=0, linear_epsilon=.002,
                 angular_epsilon=.2, angular_period=None):
        self.duration = duration
        self.linear_count, self.linear_epsilon = linear_count, linear_epsilon
        self.angular_epsilon, self.angular_period = angular_epsilon, angular_period
        self.samples = deque(maxlen=256)
        self.last_capture = self.last_received = None

    def reset(self):
        self.samples.clear()

    def update(self, values, captured, received):
        if self.last_capture is not None and captured <= self.last_capture:
            return False
        if self.last_received is not None and received-self.last_received > .35:
            self.reset()
        self.last_capture, self.last_received = captured, received
        self.samples.append((captured, received, tuple(values)))
        while (len(self.samples) > 2 and captured-self.samples[1][0] >= self.duration
               and received-self.samples[1][1] >= self.duration):
            self.samples.popleft()
        if (len(self.samples) < 3 or captured-self.samples[0][0] < self.duration
                or received-self.samples[0][1] < self.duration):
            return False
        spans = []
        for i, anchor in enumerate(self.samples[0][2]):
            values = [sample[2][i]-anchor for sample in self.samples]
            if i >= self.linear_count and self.angular_period is not None:
                period = self.angular_period
                values = [(v+period/2) % period-period/2 for v in values]
            spans.append(max(values)-min(values))
        return (math.hypot(*spans[:self.linear_count]) <= self.linear_epsilon
                and all(v <= self.angular_epsilon for v in spans[self.linear_count:]))


class _PoseServo:
    """Bounded integral correction for small-command steady-state error.

    Integrate only distinct observations near the target. Clear bias inside
    each axis group's tolerance; never raise the selected speed envelope.
    """
    POSITION_TOLERANCE = .02
    YAW_TOLERANCE = math.radians(1.)

    def __init__(self, linear, angular):
        self.linear, self.angular = linear, angular
        self.bias = [0., 0., 0.]
        self.capture = None

    def command(self, dx, dy, da, yaw, captured):
        dt = max(0., min(.1, captured-self.capture)) if self.capture is not None else 0.
        if self.capture is None or captured > self.capture:
            self.capture = captured
        distance = math.hypot(dx, dy)
        if distance <= self.POSITION_TOLERANCE or distance > .15:
            self.bias[:2] = [0., 0.]
        elif dt:
            if dx*self.bias[0]+dy*self.bias[1] < 0:
                self.bias[:2] = [0., 0.]
            candidate = [self.bias[0]+.3*dx*dt, self.bias[1]+.3*dy*dt]
            magnitude = math.hypot(*candidate)
            scale = min(1., min(.08, self.linear*.5)/magnitude) if magnitude else 1.
            candidate = [v*scale for v in candidate]
            if math.hypot(.8*dx+candidate[0], .8*dy+candidate[1]) <= self.linear:
                self.bias[:2] = candidate
        if abs(da) <= self.YAW_TOLERANCE or abs(da) > .35:
            self.bias[2] = 0.
        elif dt:
            if da*self.bias[2] < 0:
                self.bias[2] = 0.
            cap = min(.12, self.angular*.5)
            candidate = max(-cap, min(cap, self.bias[2]+.3*da*dt))
            if abs(.8*da+candidate) <= self.angular:
                self.bias[2] = candidate
        wx, wy = (.8*dx+self.bias[0], .8*dy+self.bias[1]) if distance > self.POSITION_TOLERANCE else (0., 0.)
        magnitude = math.hypot(wx, wy)
        scale = min(1., self.linear/magnitude) if magnitude else 1.
        wx, wy = wx*scale, wy*scale
        wz = max(-self.angular, min(self.angular, .8*da+self.bias[2])) if abs(da) > self.YAW_TOLERANCE else 0.
        return math.cos(yaw)*wx+math.sin(yaw)*wy, -math.sin(yaw)*wx+math.cos(yaw)*wy, wz


class BaseDrivePlugin(_KuavoPlugin):
    PREFIX, CHANNEL, ALLOWED_MODES = "base_drive", "base", (CARD_CONTROL_MODE,)

    def __init__(self, bundle):
        super().__init__(bundle)
        self._pose_progress = None

    def start(self):
        return self.bundle.spatial.start_chassis()

    def tool(self):
        tool = self.schema(f"平移≤{LINEAR_LIMIT} m/s，旋转≤{math.degrees(ANGULAR_LIMIT):.4f} deg/s；Kuavo 5-W轮式底盘，无避障，避障请用controlled_spatial。", {
            "vx": {"type": "number", "minimum": -LINEAR_LIMIT, "maximum": LINEAR_LIMIT, "description": "≤0.8 m/s（平移合速度）；本体前向速度"},
            "vy": {"type": "number", "minimum": -LINEAR_LIMIT, "maximum": LINEAR_LIMIT, "description": "≤0.8 m/s（平移合速度）；本体左向速度"},
            "vyaw": {"type": "number", "minimum": -math.degrees(ANGULAR_LIMIT), "maximum": math.degrees(ANGULAR_LIMIT), "description": "±57.2958 deg/s；逆时针角速度"},
            "duration": {"type": "number", "description": "0.1–10 s；-1持续至stop_move；运动时长", "minimum": -1, "maximum": 10},
            "speed": {"type": "string", "enum": ["low", "medium", "high"], "default": "low", "description": "low=0.24 m/s、17.19°/s；medium=0.48、34.38；high=0.8、57.30；厂商命令上限30%/60%/100%"},
            "x": {"type": "number", "description": "合位移≤5 m；相对机身X位移，米"},
            "y": {"type": "number", "description": "合位移≤5 m；相对机身Y位移，米"},
            "yaw": {"type": "number", "description": "相对偏航转角，度"},
        }, {"move": (["vx", "vy", "vyaw", "duration"], "0.1–10 s或-1持续至stop_move；本体速度运动，到时发零速度并等待1s停止窗口"),
            "move_relative": (["x", "y", "yaw", "speed"], "≤5 m；到位2cm/1°；稳定残差≤10cm/5°可近似完成并报告误差；相对机身位移/转角，米/度，无避障"),
            "stop_move": ([], "发零速并请求全身软件暂停；下一次新动作自动准备控制")},
            "base", ("move", "move_relative"),
            required={"move": ["duration"], "move_relative": ["x", "y", "yaw"]})
        return tool

    def _dispatch(self, action, args):
        if action == "move":
            vx = _number(args.get("vx", 0), "vx", -LINEAR_LIMIT, LINEAR_LIMIT)
            vy = _number(args.get("vy", 0), "vy", -LINEAR_LIMIT, LINEAR_LIMIT)
            vyaw = math.radians(_number(args.get("vyaw", 0), "vyaw", -math.degrees(ANGULAR_LIMIT), math.degrees(ANGULAR_LIMIT)))
            if math.hypot(vx, vy) > LINEAR_LIMIT + 1e-9:
                raise ValueError("planar velocity magnitude exceeds 0.8 m/s")
            duration = _number(args.get("duration"), "duration")
            if duration != -1 and not .1 <= duration <= 10:
                raise ValueError("duration must be -1 or between 0.1 and 10 seconds")
            return self._timed_velocity(duration,
                lambda: self.bundle.twist("/cmd_vel", x=vx, y=vy, yaw=vyaw),
                lambda: self.bundle.twist("/cmd_vel"), 1.0)
        if action == "move_relative":
            x, y, yaw = [_number(args.get(k), k) for k in ("x", "y", "yaw")]
            yaw = math.radians(yaw)
            speed = args.get('speed', 'low')
            if speed not in ('low', 'medium', 'high'):
                raise ValueError('speed must be low, medium or high')
            return self._pose_move(x, y, yaw, speed)
        raise ValueError(f"unknown action: {action}")

    def _pose_move(self, x, y, yaw, speed):
        fraction = SPEED_FRACTIONS[speed]
        linear, angular = LINEAR_LIMIT*fraction, ANGULAR_LIMIT*fraction
        target, frame = [], []
        def validate():
            pose, _, source = self.bundle.sensors.odom_pose()
            px, py, pa = pose
            target[:] = [px+math.cos(pa)*x-math.sin(pa)*y,
                         py+math.sin(pa)*x+math.cos(pa)*y, pa+yaw]
            frame[:] = [source]
            if math.hypot(target[0]-px, target[1]-py) > 5:
                raise ValueError('pose displacement exceeds 5m; use controlled_spatial navigation')
        aid, cancelled, generation, issued, preparation = self.bundle.start_motion(
            self.CHANNEL, self.PREFIX, self.ALLOWED_MODES,
            lambda: self.bundle.twist('/cmd_vel'), validate,
            request_epoch=self._request_context.stop_epoch)
        command_wall = time.time()
        self._pose_progress = {'state': 'executing', 'action_id': aid, 'frame_id': frame[0],
                               'target': {'x_m': target[0], 'y_m': target[1], 'yaw_deg': math.degrees(target[2])}}
        def worker():
            settled = last_capture = None
            servo = _PoseServo(linear, angular)
            best_score, last_progress = float('inf'), issued
            plateau = _StableFeedback(1., 2, angular_epsilon=math.radians(.2), angular_period=2*math.pi)
            stopped = _StableFeedback(1.1, 2, angular_epsilon=math.radians(.2), angular_period=2*math.pi)
            approximate_stop = None
            def complete(approximate):
                progress = self._pose_progress
                error = progress['error']
                result = {'completion_basis': 'measured_odometry_stable_residual' if approximate else 'measured_odometry_convergence',
                          'measured_convergence': not approximate, 'approximate': approximate,
                          'frame_id': progress['frame_id'], 'target': progress['target'], 'measured': progress['measured'], 'error': error,
                          'message': f"Completed{' approximately' if approximate else ''}; remaining distance {error['position_m']:.4f} m, yaw error {error['yaw_deg']:+.3f} deg."}
                self._pose_progress = {**progress, 'state': 'completed', 'completion': result}
                self.tracker.finish(self.CHANNEL, aid, self.PREFIX, 'completed', result)
            try:
                while not cancelled.wait(.05):
                    with self.tracker.lock:
                        if not self.tracker.current(self.CHANNEL, aid):
                            return
                        self.bundle.require_base_control(self.PREFIX)
                        if self.ros1.connection != (True, generation):
                            raise ConnectionError('connection changed during pose motion')
                        if time.monotonic()-issued > 110:
                            error = self._pose_progress.get('error', {})
                            raise TimeoutError(f"pose motion exceeded 110s; position_error_m={error.get('position_m')}; yaw_error_deg={error.get('yaw_deg')}")
                        pose, captured, source = self.bundle.sensors.odom_pose()
                        if source != frame[0]:
                            raise RuntimeError('odometry frame changed during pose motion')
                        dx, dy = target[0]-pose[0], target[1]-pose[1]
                        da = math.atan2(math.sin(target[2]-pose[2]), math.cos(target[2]-pose[2]))
                        distance = math.hypot(dx, dy)
                        self._pose_progress = {**self._pose_progress,
                            'measured': {'x_m': pose[0], 'y_m': pose[1], 'yaw_deg': math.degrees(pose[2])},
                            'error': {'position_m': round(distance, 6), 'x_m': round(dx, 6), 'y_m': round(dy, 6), 'yaw_deg': round(math.degrees(da), 6)},
                            'elapsed_s': round(time.monotonic()-issued, 3), 'capture_time_s': captured}
                        close = distance <= servo.POSITION_TOLERANCE and abs(da) <= servo.YAW_TOLERANCE
                        near = distance <= .10 and abs(da) <= math.radians(5.)
                        now = time.monotonic()
                        if approximate_stop is not None:
                            self.bundle.twist('/cmd_vel')
                            self._pose_progress = {**self._pose_progress, 'command': {'vx_m_s': 0., 'vy_m_s': 0., 'yaw_rad_s': 0.}}
                            if not near:
                                raise RuntimeError('base moved outside approximate arrival bounds while stopping')
                            if stopped.update(pose, captured, now):
                                complete(True)
                                return
                            if now-approximate_stop > 4.:
                                raise TimeoutError('approximate arrival stop not confirmed')
                            continue
                        if near and captured >= command_wall:
                            stable = plateau.update(pose, captured, now)
                        else:
                            plateau.reset()
                            stable = False
                        if stable and not close:
                            approximate_stop = now
                            self._pose_progress = {**self._pose_progress, 'state': 'stopping', 'approximate': True,
                                                   'command': {'vx_m_s': 0., 'vy_m_s': 0., 'yaw_rad_s': 0.}}
                            self.bundle.twist('/cmd_vel')
                            continue
                        score = max(distance/servo.POSITION_TOLERANCE, abs(da)/servo.YAW_TOLERANCE)
                        if score < best_score-.1:
                            best_score, last_progress = score, time.monotonic()
                        elif not close and time.monotonic()-last_progress > 8:
                            raise TimeoutError(f'pose motion stalled for 8s; position_error_m={distance:.4f}; yaw_error_deg={math.degrees(da):.3f}')
                        if close:
                            servo.command(dx, dy, da, pose[2], captured)
                            self._pose_progress = {**self._pose_progress, 'command': {'vx_m_s': 0., 'vy_m_s': 0., 'yaw_rad_s': 0.}}
                            self.bundle.twist('/cmd_vel')
                            if last_capture is None or captured > last_capture:
                                if settled is None:
                                    settled = (captured, time.monotonic())
                                elif captured-settled[0] >= .3 and time.monotonic()-settled[1] >= .3:
                                    complete(False)
                                    return
                        else:
                            settled = None
                            vx, vy, wz = servo.command(dx, dy, da, pose[2], captured)
                            self._pose_progress = {**self._pose_progress, 'command': {'vx_m_s': vx, 'vy_m_s': vy, 'yaw_rad_s': wz}}
                            self.bundle.twist('/cmd_vel', x=vx, y=vy, yaw=wz)
                        last_capture = captured
            except Exception as exc:
                self._pose_progress = {**self._pose_progress, 'state': 'error', 'reason': _safe_log(str(exc))}
                self.bundle.pause(_safe_log(str(exc)), status='error', expected=(self.CHANNEL, aid))
            finally:
                if (cancelled.is_set() and self._pose_progress.get('action_id') == aid
                        and self._pose_progress.get('state') in ('executing', 'stopping')):
                    self._pose_progress = {**self._pose_progress, 'state': 'cancelled'}
        threading.Thread(target=worker, daemon=True, name='base-pose-feedback').start()
        return {'state': 'executing', 'action_id': aid, 'control_preparation': preparation,
                'speed': speed, 'linear_limit_m_s': linear, 'angular_limit_deg_s': math.degrees(angular),
                'completion_basis': 'measured_odometry_or_stable_residual',
                'approximate_limits': {'position_m': .10, 'yaw_deg': 5., 'stable_s': 1.},
                'expected_duration_s': round(math.hypot(x,y)/linear+abs(yaw)/angular+2., 1),
                'timeout_s': 110, 'stall_timeout_s': 8}


class ArmPlugin(_KuavoPlugin):
    PREFIX, CHANNEL, ALLOWED_MODES = "arm", "arms", (CARD_CONTROL_MODE,)
    JOINTS = {f'{side}_joint_{i}': (offset + i - 1, f'{side}_joint_{i}_rad',
              f'{label}臂关节{i}（zarm_{letter}{i}_joint）')
              for side, offset, label, letter in [('left', 0, '左', 'l'), ('right', 7, '右', 'r')]
              for i in range(1, 8)}

    REVERSED = frozenset((0, 3, 6, 7, 10, 13))

    def tool(self):
        fields = {}
        try:
            bounds = self.bundle.sensors.joint_bounds('arm')
        except (RuntimeError, ValueError):
            bounds = None
        for i, field, label in self.JOINTS.values():
            description = label + '绝对角度 rad；不填保持实测位置'
            entry = {'type': 'number'}
            if bounds:
                low, high = bounds[i]
                if i in self.REVERSED:
                    low, high = -high, -low
                entry.update(minimum=low, maximum=high)
                description = f'范围[{low:.6g}, {high:.6g}] rad（[{math.degrees(low):.3f}, {math.degrees(high):.3f}]度）；' + description
            else:
                description = '范围待实时模型/控制器限位核验；未核验时拒绝执行；' + description
            fields[field] = {**entry, 'description': description}
        return self.schema('Kuavo 5-W 双臂绝对角度rad；关节1/4/7使用卡片方向，原始joint_state不变。',
            fields, {'set': (list(fields), '同时设置双臂关节；未填保持当前实测角度'),
                     'zero': ([], '全部14个手臂关节归零'),
                     'stop_move': ([], '请求全身软件暂停')}, ['arm_l', 'arm_r'], ('set', 'zero'))

    def _dispatch(self, action, args):
        if action in ('set', 'zero'):
            updates = {i: (0. if action == 'zero' else
                           (-1 if i in self.REVERSED else 1) * _number(args[field], field))
                       for i, field, _ in self.JOINTS.values()
                       if action == 'zero' or _angle_supplied(args, field)}
            if not updates:
                raise ValueError('set requires at least one absolute joint angle; omitted joints keep their measured positions')
            return self._joint_set(updates)
        # Preserve the old full-array/Cartesian wire calls for existing clients;
        # the card advertises only set and its software stop.
        if action == "move_joints":
            positions = _vector(args.get("positions"), 14, "positions")
            return self._async_reach("arm_reach_time", lambda: self.ros1.publish(
                "/kuavo_arm_traj", "sensor_msgs/JointState", {
                    "header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""},
                    "name": [f"joint{i}" for i in range(1, 15)],
                    "position": positions, "velocity": [], "effort": []}),
                joint_target=(4, [math.radians(v) for v in positions]))
        if action == "set_pose":
            if args.get("frame") not in ("world", "local"):
                raise ValueError("frame must be world or local")
            poses = {}
            for side in ("left", "right"):
                pos = _vector(args.get(f"{side}_position"), 3, f"{side}_position")
                quat = _vector(args.get(f"{side}_quaternion"), 4, f"{side}_quaternion")
                norm = math.sqrt(sum(x * x for x in quat))
                if not math.isfinite(norm) or abs(norm - 1) > 0.01:
                    raise ValueError("quaternion must be normalized (norm within 0.01 of 1)")
                poses[f"{side}_pose"] = {"pos_xyz": pos, "quat_xyzw": [x / norm for x in quat],
                                        "elbow_pos_xyz": [0.0] * 3, "joint_angles": [0.0] * 7}
            return self._async_reach("arm_ee_reach_time", lambda: self.ros1.publish(
                "/mm/two_arm_hand_pose_cmd", "kuavo_msgs/twoArmHandPoseCmd", {
                    "hand_poses": {"header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""}, **poses},
                    "frame": 1 if args["frame"] == "world" else 2,
                    "use_custom_ik_param": False, "joint_angles_as_q0": False,
                    "ik_param": {}}), allowed_modes=(CARD_CONTROL_MODE,))
        raise ValueError(f"unknown action: {action}")


def _wait_gesture_frame(cancelled, sensors, due, stamp, sampled_at, sample_budget):
    if cancelled.wait(max(0., due - time.monotonic())):
        return False
    # A callback can arrive just after the timer fires. Give it only the
    # remaining part of the existing bounded frame, outside the motion lock.
    if sampled_at is not None:
        sensors.wait_for_joint_update(stamp, sampled_at + sample_budget - time.monotonic())
    return not cancelled.is_set()


def _gesture_frame_origin(sampled_at, finished, period):
    # A slow send must not leave the next publish only a fraction of a
    # millisecond away. Keep ordinary serialization inside the period.
    return finished if finished - sampled_at >= period / 2 else sampled_at


class _AcceptedArmGesture(str):
    response_mark = 'kuavo_arm_gesture'


class ArmGesturePlugin(_KuavoPlugin):
    """Kuavo model-bound presets on the existing arm channel and wire format."""
    PREFIX, CHANNEL = 'arm_gesture', 'arms'
    # Match the arm playback interpolator on /kuavo_arm_traj.
    PERIOD = 1. / 60
    # Allow half a tick of scheduler jitter in the trajectory clock. Longer
    # stalls stretch the motion instead of advancing through the missed time.
    MAX_ADVANCE_S = 1.5 * PERIOD
    # At reduced speed allow one more tick for a slower feedback stream.
    # Never advance more than MAX_ADVANCE_S of trajectory per sample.
    MAX_SAMPLE_INTERVAL_S = MAX_ADVANCE_S + PERIOD
    SETTLE_PERIOD = PERIOD
    SETTLE_TIMEOUT = 5.
    RUN_TIMEOUT = 105.
    CONVERGENCE_RAD = .035  # Same endpoint policy as arm.set/zero.
    # Gesture-specific software budgets pending hardware commissioning.
    # Pause trajectory progress before the abort limit, including on a stall.
    MAX_COMMAND_LEAD_RAD = .12
    TRACKING_LIMIT_RAD = .20
    LEAD_WAIT_TIMEOUT_S = 1.
    MIN_PROGRESS_SCALE = .05  # Treat a near-stalled trajectory as a bounded wait.
    RECOVERY_STEP = 1. / 6  # At least six frames from hold to full phase rate.
    MOTIONS = arm_gestures.ACTIONS
    LABELS = ('Salute', 'Welcome', 'Raise arm', 'Shake hands', 'High five', 'Arms out (hold)', 'Reset')

    def __init__(self, bundle):
        super().__init__(bundle)
        self._admitting = threading.Lock()
        self._cancel_epoch = 0
        self._done = None
        self._generation = None
        self._model_sha = None
        self._motion = None
        self._last_result = None

    def tool(self):
        fields = {
            'side': {'type': 'string', 'title': 'Side', 'enum': ['right', 'left', 'both'], 'default': 'right',
                     'oneOf': [{'const': 'right', 'title': 'Right'}, {'const': 'left', 'title': 'Left'},
                               {'const': 'both', 'title': 'Both'}]},
            'salute_side': {'type': 'string', 'title': 'Salute side', 'enum': ['right', 'left'], 'default': 'right',
                            'oneOf': [{'const': 'right', 'title': 'Right'}, {'const': 'left', 'title': 'Left'}]},
            'cycles': {'type': 'integer', 'title': '次数', 'minimum': 1, 'maximum': 5,
                       'default': arm_gestures.DEFAULT_CYCLES},
            'speed': {'type': 'number', 'title': '关节峰值速度（rad/s）',
                      'minimum': arm_gestures.SPEED_MIN, 'maximum': arm_gestures.SPEED_MAX,
                      'default': arm_gestures.DEFAULT_SPEED},
            'confirm': {'type': 'boolean', 'title': '确认执行', 'default': False,
                        'description': '确认本次动作及回程空间畅通后填 true。握手和击掌仅作隔空演示。'},
            'whole_body': {'type': 'boolean', 'default': False,
                           'description': '默认只停止本卡。全身中断时传 true，同时请求暂停其他运动。'},
        }
        actions = {'start': ([], '检查连接，不发送运动指令'),
                   'info': ([], '查看状态与最近结果')}
        for action, label in zip(self.MOTIONS, self.LABELS):
            params = ['salute_side'] if action == 'salute' else [] if action == 'reset' else ['side']
            if action in ('welcome', 'shake_hands'):
                params.append('cycles')
            actions[action] = (params + ['speed', 'confirm'], label)
        actions['stop'] = (['whole_body'], '停止本卡并保持实测姿态')
        tool = self.schema('Kuavo 5-W 双臂预设动作，按本机模型计算，直接使用 arm 位置接口，无需示教或 PICO。',
            fields, actions, ['arm_l', 'arm_r'], self.MOTIONS, stop='stop',
            required={action: ['confirm'] for action in self.MOTIONS})
        tool['multiInstance'] = False
        schema = tool['inputSchema']
        schema['additionalProperties'] = False
        schema['x-is-dangerous'] = True
        schema['properties']['action']['oneOf'] = [{'const': key, 'title': spec[1]} for key, spec in actions.items()]
        # Agent Core matches interrupt bindings by tool/action, ignoring params.
        # Keep the local lifecycle stop out of the LLM's split tools so it
        # cannot be mistaken for a whole-body interrupt.
        del schema['x-action-params']['stop']
        schema['x-hooks'] = {hook: {'action': 'stop', 'params': {'whole_body': True}}
                             for hook in ('on_interrupt_motion', 'on_interrupt_all')}
        return tool

    def response_sent(self, action_id):
        if isinstance(action_id, _AcceptedArmGesture):
            self.tracker.responses.release(action_id)

    def playing(self):
        with self.tracker.lock:
            owner = self.tracker._active.get(self.CHANNEL)
            return bool(owner and owner[1] == self.PREFIX)

    def _frame_count(self, origin, target, speed):
        distance = max(abs(a-b) for a, b in zip(origin, target))
        return max(1, math.ceil(distance * arm_gestures.PEAK_INTERPOLATION_RATE / (speed * self.PERIOD)))

    def _plan(self, action, args):
        snapshot = self.bundle.sensors.teleop_snapshot()
        plan = arm_gestures.plan(action, args, snapshot=snapshot,
                                 bounds=self.bundle.sensors.joint_bounds('arm'))
        previous = snapshot['q'][4:18]
        plan['start_positions_rad'] = list(previous)
        # Only display and final targets stop for measured convergence.
        budget = self.SETTLE_TIMEOUT
        for point in plan['waypoints']:
            budget += self._frame_count(previous, point['positions_rad'], plan['speed']) * self.PERIOD
            if point['hold_s'] or point is plan['waypoints'][-1]:
                budget += self.SETTLE_PERIOD + point['hold_s']
            previous = point['positions_rad']
        if budget > self.RUN_TIMEOUT:
            raise ValueError('gesture path exceeds time budget; reduce cycles or use a nearer starting posture')
        plan['timeout_s'] = round(budget, 3)
        return plan

    def dispatch(self, action, args):
        if action == 'stop':
            whole_body = args.get('whole_body', False)
            if type(whole_body) is not bool:
                return {'state': 'error', 'error': 'whole_body_must_be_boolean'}
            return self.bundle.pause('stopped_by_request') if whole_body else self.stop()
        if action == 'info':
            with self.tracker.lock:
                status = {'state': 'executing' if self.playing() else 'ready',
                          'gesture': self._motion if self.playing() else None,
                          'gestures': list(self.MOTIONS), 'last_result': self._last_result,
                          'hardware_validated': False, 'collision_checked': False,
                          'tracking_policy': {'max_command_lead_rad': self.MAX_COMMAND_LEAD_RAD,
                                              'tracking_abort_rad': self.TRACKING_LIMIT_RAD,
                                              'lead_wait_timeout_s': self.LEAD_WAIT_TIMEOUT_S,
                                              'hardware_validated': False},
                          'control_ownership': self.bundle.control_ownership()}
                try:
                    status['measured_joint_positions_rad'] = self.bundle.sensors.joint_positions()[0][4:18]
                except (RuntimeError, ValueError, ConnectionError) as exc:
                    status['feedback_error'] = _safe_log(str(exc))
                return status
        if action == 'start':
            return super().dispatch(action, args)
        if action not in self.MOTIONS:
            return {'state': 'error', 'error': 'unknown arm gesture action'}
        self._request_context.epoch = self._cancel_epoch
        if not self._admitting.acquire(blocking=False):
            return {'state': 'error', 'error': 'arm gesture preparation is busy'}
        try:
            return super().dispatch(action, args)
        finally:
            self._admitting.release()

    def _dispatch(self, action, args):
        if args.get('confirm') is not True:
            return {'state': 'error', 'error': 'explicit_gesture_confirmation_required',
                    'message': '请先确认本次动作及回程空间畅通，CONFIRM 须为布尔值 true。'}
        allowed = {'speed', 'confirm', 'instance_id', '_trace_id', '_tool_name'}
        if action == 'salute':
            allowed.add('salute_side')
        elif action != 'reset':
            allowed.add('side')
        if action in ('welcome', 'shake_hands'):
            allowed.add('cycles')
        if args.keys() - allowed:
            raise ValueError('parameter_not_applicable_to_arm_gesture')
        selection = dict(args)
        selection.pop('confirm')
        plan = self._plan(action, selection)
        if self._request_context.epoch != self._cancel_epoch:
            raise InterruptedError('arm gesture cancelled during validation')

        current = [None]
        def validate():
            if self._request_context.epoch != self._cancel_epoch:
                raise InterruptedError('arm gesture cancelled during preparation')
            # Preparation can wait for enable/mode services. Rebuild against the
            # current start, model and limits immediately before admission.
            current[0] = self._plan(action, selection)

        def begin():
            self._generation = self.ros1.connection[1]
            self._model_sha = current[0]['runtime_urdf_sha256']
            self._motion = action
            self._done = self.tracker._active[self.CHANNEL][2]
            self._last_result = None

        aid, cancelled, generation, issued, preparation = self.bundle.start_motion(
            self.CHANNEL, self.PREFIX, self.ALLOWED_MODES, begin, validate,
            request_epoch=self._request_context.stop_epoch, notify=False)
        with self.tracker.lock:
            if cancelled.is_set():
                raise InterruptedError('arm gesture cancelled before admission')
            try:
                threading.Thread(target=self._run, name='kuavo-arm-gesture', daemon=True,
                    args=(aid, cancelled, generation, issued, current[0])).start()
                self.tracker.admit(self.CHANNEL, aid)
            except Exception:
                self.tracker.cancel(self.CHANNEL, 'worker start failed', status='error')
                raise
        return {'state': 'executing', 'action_id': _AcceptedArmGesture(aid),
                'gesture': action, 'speed': plan['speed'], 'control_preparation': preparation,
                'expected_duration_s': current[0]['timeout_s'],
                'hardware_validated': False, 'collision_checked': False}

    def _checked(self, generation, model_sha):
        self.state.require_motion(self.ALLOWED_MODES)
        if self.ros1.connection != (True, generation):
            raise ConnectionError('connection changed during arm gesture')
        snapshot = self.bundle.sensors.teleop_snapshot()
        if snapshot['model_sha256'] != model_sha:
            raise RuntimeError('arm gesture model changed')
        return snapshot

    def _send(self, target, velocity=None):
        self.bundle.sensors.validate_joint_target('arm', target)
        if velocity is not None:
            velocity = _vector(velocity, 14, 'arm gesture velocity')
            if max(map(abs, velocity)) > arm_gestures.SPEED_MAX + 1e-9:
                raise ValueError('arm gesture velocity exceeds software limit')
        try:
            if velocity is None:
                self.bundle.arm_position(target)
            else:
                self.bundle.arm_position(target, velocity_rad_s=velocity)
        except Exception:
            self.state.motion_blocked = self.state.motion_send_uncertain = True
            raise

    def stop(self):
        if not self._admitting.locked() and (self._done is None or self._done.is_set()):
            return {'state': 'idle'}
        with self.tracker.lock:
            self._cancel_epoch += 1
            pending = self.bundle._transition
            active = self.tracker._active.get(self.CHANNEL)
            if active and active[1] == self.PREFIX:
                try:
                    measured = self._checked(self._generation, self._model_sha)['q'][4:18]
                    self._send(measured)
                except Exception as exc:
                    reason = _safe_log(str(exc))
                    # Latch before dropping the publish lock. A transient
                    # feedback recovery must not resume an interrupted stream.
                    active[2].set()
                    self.state.motion_blocked = True
                    self._last_result = {'status': 'error', 'gesture': self._motion, 'reason': reason}
                else:
                    self._last_result = {'status': 'cancelled', 'gesture': self._motion,
                                         'hold_sent': True, 'physical_stop_confirmed': False}
                    self.tracker.cancel(self.CHANNEL, 'arm_gesture_cancelled')
                    return {'state': 'idle', 'hold_sent': True, 'physical_stop_confirmed': False}
            elif not pending or pending.get('tool') != self.PREFIX:
                return {'state': 'idle'}
        if active and active[1] == self.PREFIX:
            self.bundle.pause(reason, status='error', expected=(self.CHANNEL, active[0]))
            return {'state': 'error', 'error': reason, 'physical_stop_confirmed': False}
        result = self.bundle.pause('arm_gesture_preparation_cancelled', expected_transition=pending)
        return result if result.get('error') else {'state': 'idle'}

    def _run(self, aid, cancelled, generation, issued, plan):
        model_sha = plan['runtime_urdf_sha256']
        worst = 0.
        sent = None
        frames_sent = 0
        max_frame_gap = 0.
        verified_waypoints = []
        after_hold = True
        next_frame_at = time.monotonic() + self.PERIOD
        sampled_at = None
        capture_ns = None
        waiting_since = None
        velocity_active = False
        sample_budget = self.MAX_ADVANCE_S
        feedback_wait_frames = 0
        repeated_samples = 0
        rate_limited_frames = 0
        max_send_ms = 0.
        try:
            with self.tracker.lock:
                if cancelled.is_set() or not self.tracker.current(self.CHANNEL, aid):
                    return
                measured = self._checked(generation, model_sha)['q'][4:18]
                command = list(plan['start_positions_rad'])
                if max(abs(a-b) for a, b in zip(measured, command)) > self.CONVERGENCE_RAD:
                    raise RuntimeError('arm gesture starting posture changed before first frame')
            points = plan['waypoints']
            origins = [command] + [p['positions_rad'] for p in points[:-1]]
            durations = [self._frame_count(a, p['positions_rad'], plan['speed']) * self.PERIOD
                         for a, p in zip(origins, points)]
            turns = arm_gestures.turnaround_accelerations(points, durations)
            previous_scale = 1.
            for point, duration, turn in zip(points, durations, turns):
                target = point['positions_rad']
                origin = list(command)
                elapsed = 0.
                while elapsed < duration:
                    if not _wait_gesture_frame(cancelled, self.bundle.sensors, next_frame_at,
                                               capture_ns, sampled_at, sample_budget):
                        return
                    with self.tracker.lock:
                        if cancelled.is_set() or not self.tracker.current(self.CHANNEL, aid):
                            return
                        sample = self._checked(generation, model_sha)
                        error = max(abs(a-b) for a, b in zip(sample['q'][4:18], command))
                        if sent is None and error > self.CONVERGENCE_RAD:
                            raise RuntimeError('arm gesture starting posture changed before first frame')
                        if error > self.TRACKING_LIMIT_RAD:
                            raise RuntimeError(f'arm gesture tracking error {error:.4f} rad exceeds software limit')
                        now = time.monotonic()
                        if now-issued > self.RUN_TIMEOUT:
                            raise TimeoutError('arm gesture time budget exceeded')
                        # Sample by elapsed time, excluding the previous
                        # waypoint's settle/hold from both motion and metrics.
                        dt = self.PERIOD if elapsed == 0. or waiting_since is not None else now - sampled_at
                        # Slow down immediately. On recovery, use the same
                        # limited phase rate for both position and velocity.
                        lead_scale = max(0., (self.MAX_COMMAND_LEAD_RAD - error) / self.CONVERGENCE_RAD)
                        clock_scale = min(1., self.MAX_ADVANCE_S / dt)
                        rate_scale = min(clock_scale * min(1., lead_scale), previous_scale + self.RECOVERY_STEP)
                        candidate_elapsed = min(duration, elapsed + dt * rate_scale)
                        if math.isclose(candidate_elapsed, duration):
                            candidate_elapsed = duration
                            candidate = list(target)
                        else:
                            ratio = arm_gestures.motion_ratio(candidate_elapsed/duration, *turn)
                            candidate = [a+(b-a)*ratio for a, b in zip(origin, target)]
                        lead = max(abs(a-b) for a, b in zip(sample['q'][4:18], candidate))
                        repeated = capture_ns is not None and sample['capture_ns'] <= capture_ns
                        if repeated or lead > self.MAX_COMMAND_LEAD_RAD or lead_scale < self.MIN_PROGRESS_SCALE:
                            feedback_wait_frames += 1
                            repeated_samples += int(repeated)
                            previous_scale = 0.
                            if waiting_since is None:
                                waiting_since = now
                            if now - waiting_since > self.LEAD_WAIT_TIMEOUT_S:
                                raise TimeoutError(f'arm gesture feedback did not catch up: lead_rad={lead:.4f}')
                            if velocity_active:
                                # An empty wire velocity means zero to the
                                # native receiver. Never leave feedforward
                                # active while trajectory progress is frozen.
                                send_started = time.monotonic()
                                self._send(command)
                                held_at = time.monotonic()
                                max_send_ms = max(max_send_ms, (held_at - send_started) * 1000)
                                max_frame_gap = max(max_frame_gap, held_at - sent)
                                sent = held_at
                                frames_sent += 1
                                velocity_active = False
                            next_frame_at = max(now, time.monotonic()) + self.PERIOD
                            continue
                        waiting_since = None
                        previous_scale = rate_scale
                        elapsed = candidate_elapsed
                        command = candidate
                        if rate_scale < 1.:
                            rate_limited_frames += 1
                        rate = arm_gestures.motion_rate(elapsed / duration, *turn) * rate_scale / duration
                        velocity = [(b-a) * rate for a, b in zip(origin, target)]
                        send_started = time.monotonic()
                        self._send(command, velocity)
                        completed_at = time.monotonic()
                        peak_velocity = max(map(abs, velocity))
                        velocity_active = peak_velocity > 0.
                        # Limit the requested wait so velocity * interval
                        # cannot exceed one bounded step. At peak speed the
                        # deadline stays at 25 ms; slow streams need not
                        # alternate zero and nonzero velocity on every tick.
                        sample_budget = self.MAX_SAMPLE_INTERVAL_S
                        if velocity_active:
                            sample_budget = min(sample_budget, self.MAX_ADVANCE_S * plan['speed'] / peak_velocity)
                        max_send_ms = max(max_send_ms, (completed_at - send_started) * 1000)
                        sampled_at = _gesture_frame_origin(now, completed_at, self.PERIOD)
                        capture_ns = sample['capture_ns']
                        next_frame_at = sampled_at + self.PERIOD
                        if sent is not None and not after_hold:
                            max_frame_gap = max(max_frame_gap, completed_at - sent)
                        sent = completed_at
                        frames_sent += 1
                        after_hold = False
                if point['hold_s'] or point is plan['waypoints'][-1]:
                    error = self._settle(aid, cancelled, generation, model_sha, target, sent, point['hold_s'], issued)
                    if error is None:
                        return
                    worst = max(worst, error)
                    verified_waypoints.append(point['label'])
                    after_hold = True
                    next_frame_at = max(next_frame_at, time.monotonic())
            with self.tracker.lock:
                if cancelled.is_set() or not self.tracker.current(self.CHANNEL, aid):
                    return
                result = {'status': 'completed', 'gesture': plan['action'],
                          'completion_basis': 'measured_arm_display_and_final_targets',
                          'verified_waypoints': verified_waypoints, 'max_waypoint_error_rad': worst,
                          'frames_sent': frames_sent, 'max_frame_gap_ms': round(max_frame_gap * 1000, 2),
                          'repeated_feedback_frames': repeated_samples,
                          'feedback_wait_frames': feedback_wait_frames, 'rate_limited_frames': rate_limited_frames,
                          'max_send_ms': round(max_send_ms, 3), 'velocity_feedforward': True,
                          'holding_target': plan['action'] == 'arms_out',
                          'hardware_validated': False, 'collision_checked': False}
                self._last_result = result
                self.tracker.finish(self.CHANNEL, aid, self.PREFIX, 'completed', result)
        except Exception as exc:
            with self.tracker.lock:
                if cancelled.is_set() or not self.tracker.current(self.CHANNEL, aid):
                    return
                reason = _safe_log(str(exc))
                self._last_result = {'status': 'error', 'gesture': plan['action'], 'reason': reason,
                                     'frames_sent': frames_sent, 'feedback_wait_frames': feedback_wait_frames,
                                     'repeated_feedback_frames': repeated_samples,
                                     'rate_limited_frames': rate_limited_frames,
                                     'max_frame_gap_ms': round(max_frame_gap * 1000, 2),
                                     'max_send_ms': round(max_send_ms, 3), 'velocity_feedforward': True}
            self.bundle.pause(reason, status='error', expected=(self.CHANNEL, aid))

    def _settle(self, aid, cancelled, generation, model_sha, target, sent, hold, issued):
        since = previous = None
        while not cancelled.wait(self.SETTLE_PERIOD):
            with self.tracker.lock:
                if cancelled.is_set() or not self.tracker.current(self.CHANNEL, aid):
                    return
                sample = self._checked(generation, model_sha)
                now = time.monotonic()
                error = max(abs(a-b) for a, b in zip(sample['q'][4:18], target))
                if error > self.TRACKING_LIMIT_RAD:
                    raise RuntimeError(f'arm gesture tracking error {error:.4f} rad exceeds software limit')
                if now-sent > self.SETTLE_TIMEOUT+hold or now-issued > self.RUN_TIMEOUT:
                    raise TimeoutError(f'arm gesture waypoint did not converge: error_rad={error:.4f}')
                if sample['captured_at'] <= sent or (previous is not None and sample['capture_ns'] <= previous):
                    continue
                previous = sample['capture_ns']
                if error > self.CONVERGENCE_RAD:
                    since = None
                    continue
                if since is None:
                    since = (sample['capture_ns'], sample['captured_at'])
                if (sample['capture_ns']-since[0] >= hold*1e9
                        and sample['captured_at']-since[1] >= hold):
                    return error


class LowerBodyPlugin(_KuavoPlugin):
    CHANNEL, ALLOWED_MODES = "lower_body", (3,)
    FIELDS = {'knee_deg': (0, '膝关节knee_joint'), 'leg_deg': (1, '腿关节leg_joint'),
              'waist_pitch_deg': (2, '腰俯仰waist_pitch_joint'), 'waist_yaw_deg': (3, '腰偏航waist_yaw_joint')}

    def __init__(self, bundle, card="leg"):
        super().__init__(bundle)
        self.PREFIX = card

    def tool(self):
        if self.PREFIX == "leg":
            fields = {}
            try:
                bounds = self.bundle.sensors.joint_bounds('leg')
            except (RuntimeError, ValueError):
                bounds = None
            for field, (index, label) in self.FIELDS.items():
                entry = {'type': 'number'}
                if bounds:
                    low, high = [math.degrees(v) for v in bounds[index]]
                    entry.update(minimum=low, maximum=high)
                    prefix = f'[{low:.3f}, {high:.3f}]°；'
                else:
                    prefix = '范围待实时关节限位核验；未核验时拒绝执行；'
                fields[field] = {**entry, 'description': prefix+label+'绝对角度；set省略时保持实测值'}
            range_summary = ('、'.join(f'{field.removesuffix("_deg")}[{math.degrees(bounds[i][0]):.3f},{math.degrees(bounds[i][1]):.3f}]°'
                                      for field,(i,_) in self.FIELDS.items())
                             if bounds else '角度范围待实时关节限位核验')
            return self.schema(range_summary+"；动态高度范围见get_height；Kuavo 5-W 下肢含膝、腿、腰俯仰/偏航；set_height保持躯干前后位置和俯仰，协调前三关节升降。", {
                **fields,
                "height": {"type": "number", "description": "动态可达范围见get_height，单位m；waist_yaw_link原点相对base_link的Z坐标，非头顶离地高度"},
                "positions": _array_schema(4, "四个下肢关节目标角度，度")}, {
                'get_height': ([], '动态可达范围、当前腰部高度及头顶高度估计，单位m，相对base_link；头顶取实时URDF碰撞包络，非实测离地高度'),
                'set_height': (['height'], '动态可达范围见get_height，单位m；协调膝、腿、腰垂直升降，保持当前躯干x/俯仰和腰偏航'),
                'set': (list(self.FIELDS), '按名称设置部分/全部下肢关节绝对角度，度；至少填写一个'),
                'zero': ([], '四个下肢关节归零，包含腰部；需现场核验限位'),
                "move_joints": (["positions"], "设置四个下肢关节角度，需配置现场核验的关节限位"),
                "stop_move": ([], "请求全身软件暂停")}, "lower_body", ('set', 'zero', 'set_height', "move_joints"),
                required={"move_joints": ["positions"], "set_height": ["height"]})
    def _dispatch(self, action, args):
        if self.PREFIX == 'leg' and action == 'get_height':
            return {'state': 'ready', **self.bundle.sensors.height_state()}
        if self.PREFIX == 'leg' and action == 'set_height':
            height = _number(args.get('height'), 'height')
            target, torso = [0.] * 4, {}
            current_height = {}
            def validate():
                candidate, pose = self.bundle.sensors.height_target(height, with_pose=True)
                current_height.update(self.bundle.sensors.height_state())
                target[:] = candidate
                torso.update(pose)
                return self.bundle.sensors.validate_joint_target('leg', target)
            result = self._async_reach('torso_reach_time',
                lambda: self.bundle.twist('/cmd_lb_torso_pose', **torso),
                joint_target=(0, target), joint_card='leg', preflight=validate,
                completion_details=lambda: {**self.bundle.sensors.height_state(),
                                            'height_sample_phase': 'after_measured_convergence',
                                            'requested_height_m': height})
            return {**result, **current_height, 'requested_height_m': height,
                    'height_sample_phase': 'before_motion',
                    'target_head_top_height_m': (current_height['head_top_height_m']
                        + height-current_height['height_m']
                        if current_height.get('head_top_height_m') is not None else None)}
        if self.PREFIX == 'leg' and action in ('set', 'zero'):
            updates = {i: 0. if action == 'zero' else math.radians(_number(args[field], field))
                       for field, (i, _) in self.FIELDS.items() if action == 'zero' or field in args}
            if not updates:
                raise ValueError('set requires at least one named joint angle')
            return self._joint_set(updates, 'leg')
        if self.PREFIX == "leg" and action == "move_joints":
            positions = _vector(args.get("positions"), 4, "positions")
            return self._async_reach("leg_reach_time", lambda: self.ros1.publish(
                "/lb_leg_traj", "sensor_msgs/JointState", {
                    "header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": ""},
                    "name": [f"joint{i}" for i in range(1, 5)],
                    "position": positions, "velocity": [], "effort": []}),
                joint_target=(0, [math.radians(v) for v in positions]))
        raise ValueError(f"unknown action: {action}")


def _head_target(values):
    if len(values) != len(HEAD_LIMITS_DEG):
        raise ValueError('expected head yaw and pitch')
    return [_number(value, field, low, high)
            for value, (field, low, high) in zip(values, HEAD_LIMITS_DEG)]


class HeadPlugin(_KuavoPlugin):
    PREFIX, CHANNEL = "head", "head"

    def tool(self):
        return self.schema("yaw[-30,30]°、pitch[-25,25]°；Kuavo 5-W头部绝对角度。到位≤1°；残差≤5°且稳定1s可近似完成，ACP报告实测误差。", {
            'yaw': {'type': 'number', 'minimum': -30, 'maximum': 30, 'description': '[-30,30]°；偏航绝对角度，不填保持当前实测角度'},
            'pitch': {'type': 'number', 'minimum': -25, 'maximum': 25, 'description': '[-25,25]°；俯仰绝对角度，正值向上，不填保持当前实测角度'},
        }, {'move_pos': (['yaw', 'pitch'], 'yaw[-30,30]°、pitch[-25,25]°；设置绝对角度，至少填一个，未填保持当前角度'),
            'zero': ([], '头部yaw/pitch绝对角度归零'),
            'stop_move': ([], '请求全身软件暂停')}, 'head', ('move_pos', 'zero'))

    def _dispatch(self, action, args):
        if action not in ('move_pos', 'zero'):
            raise ValueError(f'unknown action: {action}; use move_pos with absolute yaw/pitch in degrees')
        updates = {i: 0. if action == 'zero' else (-1 if i == 1 else 1) * _number(args[field], field, low, high)
                   for i, (field, low, high) in enumerate(HEAD_LIMITS_DEG)
                   if action == 'zero' or _angle_supplied(args, field)}
        if not updates:
            raise ValueError('move_pos requires yaw or pitch; omitted axes keep their measured angles')
        target_deg = [0., 0.]
        def validate():
            measured = self.bundle.sensors.joint_positions()
            current = [math.degrees(v) for v in measured[0][18:20]]
            for i, value in updates.items():
                current[i] = value
            target_deg[:] = _head_target(current)
            return measured
        def publish():
            # Cancel residual velocity integration before the SDK's absolute
            # head command. Both topics are implemented by ControlDataManager.
            self.bundle.zero_head()
            self.bundle.head_position(target_deg)
        aid, cancelled, generation, issued, preparation = self.bundle.start_motion(
            self.CHANNEL, self.PREFIX, self.ALLOWED_MODES, publish,
            validate, request_epoch=self._request_context.stop_epoch)

        result = {'completion_basis': 'measured_head_or_stable_residual', 'measured_convergence': False,
                  'yaw': target_deg[0], 'pitch': -target_deg[1], 'units': 'deg',
                  'approximate_limits': {'max_error_deg': 5., 'stable_s': 1.}}
        def complete():
            exact = _StableFeedback(.3, angular_epsilon=.2)
            plateau = _StableFeedback(1., angular_epsilon=.2)
            error = None
            try:
                while not cancelled.wait(.02):
                    with self.tracker.lock:
                        if not self.tracker.current(self.CHANNEL, aid):
                            return
                        self.state.require_motion(self.ALLOWED_MODES)
                        if self.ros1.connection != (True, generation):
                            raise ConnectionError('connection changed during head motion')
                        q, measured_at, capture_ns = self.bundle.sensors.joint_positions()
                        now = time.monotonic()
                        if now-issued > 8.:
                            raise TimeoutError(f'head feedback did not settle within 8s; error_deg={error}')
                        if measured_at < issued:
                            continue
                        measured = [math.degrees(v) for v in q[18:20]]
                        error = [a-b for a,b in zip(target_deg, measured)]
                        close = max(map(abs, error)) <= 1.
                        near = max(map(abs, error)) <= 5.
                        if not close:
                            exact.reset()
                        if not near:
                            plateau.reset()
                        captured = capture_ns/1e9
                        arrived = close and exact.update(measured, captured, now)
                        approximate = near and plateau.update(measured, captured, now)
                        if not arrived and not approximate:
                            continue
                        approximate = not arrived
                        residual = {'yaw_deg': round(error[0], 6), 'pitch_deg': round(-error[1], 6)}
                        self.tracker.finish(self.CHANNEL, aid, self.PREFIX, 'completed', {
                            'completion_basis': 'measured_head_stable_residual' if approximate else 'measured_head_convergence',
                            'measured_convergence': not approximate, 'approximate': approximate,
                            'target': {'yaw_deg': target_deg[0], 'pitch_deg': -target_deg[1]},
                            'measured': {'yaw_deg': measured[0], 'pitch_deg': -measured[1]}, 'error': residual,
                            'message': f"Completed{' approximately' if approximate else ''}; remaining yaw error {residual['yaw_deg']:+.3f} deg, pitch error {residual['pitch_deg']:+.3f} deg."})
                        return
            except Exception as exc:
                self.bundle.pause(_safe_log(str(exc)), status='error', expected=(self.CHANNEL, aid))
        threading.Thread(target=complete, daemon=True, name='acp-head-feedback').start()
        return {'state': 'executing', 'action_id': aid,
                'expected_duration_s': 2., 'timeout_s': 8., 'control_preparation': preparation, **result}


class HeadGesturePlugin(_KuavoPlugin):
    PREFIX, CHANNEL = 'head_gesture', 'head'

    def __init__(self, bundle):
        super().__init__(bundle)
        self._admitting = threading.Lock()
        self._done = None
        self._cancel_epoch = 0
        self._gesture = self._generation = None
        self._cycles = 0
        self._last_result = None

    def tool(self):
        fields = {**gestures.FIELDS,
                  'confirm': {'type': 'boolean', 'default': False,
                              'description': '确认本次动作空间畅通后填 true，归中同样需要确认。'},
                  'whole_body': {'type': 'boolean', 'default': False}}
        tool = self.schema('Kuavo 5-W 头部动作。固定速度，点头、摇头和左右扫视后归中，与 head 共用头部控制权。',
                           fields, gestures.ACTIONS, self.CHANNEL, gestures.MOTIONS, stop='stop',
                           required={action: ['confirm'] for action in gestures.MOTIONS})
        schema = tool['inputSchema']
        schema['additionalProperties'] = False
        schema['x-is-dangerous'] = True
        for action in gestures.MOTIONS:
            schema['x-action-params'][action]['params'] = [*gestures.ACTIONS[action][0], 'confirm']
        schema['properties']['action']['oneOf'] = [
            {'const': key, 'title': title} for key, (_, title) in gestures.ACTIONS.items()]
        # Lifecycle stop stays out of the split LLM tools, matching arm_gesture.
        del schema['x-action-params']['stop']
        schema['x-hooks'] = {hook: {'action': 'stop', 'params': {'whole_body': True}}
                             for hook in ('on_interrupt_motion', 'on_interrupt_all')}
        tool['multiInstance'] = False
        return tool

    def _sample(self):
        q, captured, stamp = self.bundle.sensors.joint_positions()
        return _head_target([math.degrees(v) for v in q[18:20]]), captured, stamp

    def dispatch(self, action, args):
        if action == 'stop':
            whole_body = args.get('whole_body', False)
            if type(whole_body) is not bool:
                return {'state': 'error', 'error': 'whole_body_must_be_boolean'}
            return self.bundle.pause('stopped_by_request') if whole_body else self.stop()
        if action == 'cancel':  # Legacy direct callers; absent from the card.
            return self.stop()
        if action in ('start', 'stop_move'):
            return super().dispatch(action, args)
        if action == 'info':
            with self.tracker.lock:
                owner = self.tracker._active.get(self.CHANNEL)
                active = owner and owner[1] == self.PREFIX
                status = {'state': 'executing' if active else 'ready',
                          'motion_enabled': self.state.motion_enabled,
                          'peak_speed_deg_s': gestures.PEAK_SPEED_DEG_S,
                          'pitch_peak_speed_deg_s': gestures.PITCH_SPEED_DEG_S,
                          'head_owner': owner[1] if owner else None,
                          'gesture': self._gesture if active else None,
                          'cycles': self._cycles,
                          'last_result': self._last_result,
                          'limits_deg': {name: [lo, hi] for name, lo, hi in HEAD_LIMITS_DEG},
                          'gesture_validation': {
                              'hardware_validated': False,
                              'absolute_residual_limit_deg': gestures.RESIDUAL_LIMIT_DEG,
                              'relative_error_fraction': gestures.RELATIVE_ERROR_FRACTION,
                              'command_lead_limit_deg': gestures.MAX_COMMAND_LEAD_DEG,
                              'tracking_abort_deg': gestures.MAX_TRACKING_DEG,
                              'peak_stable_s': gestures.PEAK_STABLE_S,
                              'settle_timeout_s': gestures.SETTLE_TIMEOUT},
                          'control_ownership': self.bundle.control_ownership()}
                try:
                    (yaw, pitch), _, _ = self._sample()
                    status['measured_deg'] = {'yaw': yaw, 'pitch': -pitch}
                except (RuntimeError, ValueError, ConnectionError) as exc:
                    status.update(state='error', error=_safe_log(str(exc)))
                return status
        if action not in gestures.MOTIONS:
            return {'state': 'error', 'error': 'unknown head gesture action'}
        self._request_context.epoch = self._cancel_epoch
        if not self._admitting.acquire(blocking=False):
            return {'state': 'error', 'error': 'head gesture preparation is busy'}
        try:
            return super().dispatch(action, args)
        finally:
            self._admitting.release()

    def response_sent(self, action_id):
        if isinstance(action_id, gestures.AcceptedGesture):
            self.tracker.responses.release(action_id)

    def _dispatch(self, action, args):
        if args.get('confirm') is not True:
            return {'state': 'error', 'error': 'explicit_head_gesture_confirmation_required',
                    'message': '请先确认本次动作空间畅通，CONFIRM 须为布尔值 true。'}
        points = gestures.plan(action, {key: value for key, value in args.items() if key != 'confirm'})
        cycles = 0 if action == 'reset' else args.get('cycles', gestures.FIELDS['cycles']['default'])
        for target, _ in points:
            _head_target(target)
        # Same explicit takeover as head.move_pos, after checking the form
        # and measured pose. Do not automatically resume a navigation stream.
        self._sample()
        self.bundle.head_servo.preempt()

        def validate():
            # Re-read the start after any controller preparation. A local stop
            # also invalidates a request still waiting for chassis startup.
            nonlocal start
            if self._request_context.epoch != self._cancel_epoch:
                raise InterruptedError('head gesture cancelled during preparation')
            start, _, _ = self._sample()

        def begin():
            # Called after tracker.begin while the shared motion lock is held.
            self.bundle.zero_head()
            self._generation = self.ros1.connection[1]
            self._gesture = action
            self._cycles = cycles
            self._last_result = None
            self._done = self.tracker._active[self.CHANNEL][2]

        start = None
        aid, cancelled, generation, issued, preparation = self.bundle.start_motion(
            self.CHANNEL, self.PREFIX, self.ALLOWED_MODES, begin, validate,
            request_epoch=self._request_context.stop_epoch, notify=False)
        if action != 'reset' and gestures.distance(start, gestures.HOME) > 1.:
            points.insert(0, (gestures.HOME, 0.))
        # A synchronous refusal (including thread startup failure) must not
        # emit ACP for an ID the caller never received.
        with self.tracker.lock:
            if cancelled.is_set():
                raise InterruptedError('head gesture cancelled before admission')
            try:
                threading.Thread(target=self._run, name='kuavo-head-gesture', daemon=True,
                                 args=(aid, cancelled, generation, issued, action, start, points, cycles)).start()
                self.tracker.admit(self.CHANNEL, aid)
            except Exception:
                self.tracker.cancel(self.CHANNEL, 'worker start failed', status='error')
                raise
        return {'state': 'executing', 'action_id': gestures.AcceptedGesture(aid), 'gesture': action,
                'cycles': cycles,
                'speed': 'fixed', 'peak_speed_deg_s': gestures.PEAK_SPEED_DEG_S,
                'pitch_peak_speed_deg_s': gestures.PITCH_SPEED_DEG_S,
                'control_preparation': preparation}

    def _checked_pose(self, generation):
        self.state.require_motion(self.ALLOWED_MODES)
        if self.ros1.connection != (True, generation):
            raise ConnectionError('connection changed during head gesture')
        return self._sample()

    def _send(self, pose):
        try:
            self.bundle.head_position(_head_target(pose))
        except Exception:
            self.state.motion_blocked = self.state.motion_send_uncertain = True
            raise

    def stop(self):
        # Idle lifecycle calls must not wait behind another card's publish.
        if not self._admitting.locked() and (self._done is None or self._done.is_set()):
            return {'state': 'idle'}
        with self.tracker.lock:
            self._cancel_epoch += 1
            pending = self.bundle._transition
            active = self.tracker._active.get(self.CHANNEL)
            if active and active[1] == self.PREFIX:
                try:
                    measured, _, _ = self._checked_pose(self._generation)
                    self._send(measured)
                except Exception as exc:
                    reason = _safe_log(str(exc))
                    # Stop the worker before dropping the publication lock.
                    # The global pause below may have to wait for other IO.
                    active[2].set()
                    self.state.motion_blocked = True
                else:
                    self.tracker.cancel(self.CHANNEL, 'head_gesture_cancelled')
                    return {'state': 'idle', 'hold_sent': True, 'physical_stop_confirmed': False}
            elif not pending or pending.get('tool') != self.PREFIX:
                return {'state': 'idle'}
        # Only interrupt this card's own in-flight resume. Never wait for a
        # service under tracker.lock or pause a successor that won the race.
        if active and active[1] == self.PREFIX:
            self.bundle.pause(reason, status='error', expected=(self.CHANNEL, active[0]))
            return {'state': 'error', 'error': reason, 'physical_stop_confirmed': False}
        result = self.bundle.pause('gesture_preparation_cancelled', expected_transition=pending)
        return result if result.get('error') else {'state': 'idle'}

    def _run(self, aid, cancelled, generation, issued, action, command, points, cycles):
        worst = relative_worst = 0.
        center = command
        previous_measured = command
        axis = 1 if action == 'nod' else 0
        deadline = issued + gestures.RUN_TIMEOUT
        stamp = None
        sampled_at = None
        sent_at = None
        next_frame_at = time.monotonic() + gestures.PERIOD
        after_hold = True
        metrics = {'frames_sent': 0, 'max_frame_gap_ms': 0., 'max_send_ms': 0.,
                   'feedback_wait_frames': 0, 'repeated_feedback_frames': 0, 'rate_limited_frames': 0,
                   'cycles': cycles, 'completed_cycles': 0}
        try:
            for index, (target, hold) in enumerate(points):
                amplitude = max(gestures.distance(command, gestures.HOME),
                                gestures.distance(target, gestures.HOME))
                origin = command
                fast_yaw = action in ('shake', 'scan') and not (index == 0 and target == gestures.HOME)
                duration = gestures.segment_duration(origin, target, fast_yaw=fast_yaw)
                step_time = gestures.max_step_time(origin, target, duration)
                elapsed = 0.
                waiting_since = None
                while elapsed < duration:
                    if not _wait_gesture_frame(cancelled, self.bundle.sensors, next_frame_at,
                                               stamp, sampled_at, gestures.MAX_ADVANCE_S):
                        return
                    with self.tracker.lock:
                        if cancelled.is_set() or not self.tracker.current(self.CHANNEL, aid):
                            return
                        measured, _, current = self._checked_pose(generation)
                        now = time.monotonic()
                        error = gestures.tracking_error(measured, command)
                        if now > deadline:
                            raise TimeoutError('head gesture time budget exceeded')
                        advance = (gestures.PERIOD if elapsed == 0. or waiting_since is not None
                                   else min(now - sampled_at, gestures.MAX_ADVANCE_S))
                        margin = gestures.MAX_COMMAND_LEAD_DEG - gestures.RESIDUAL_LIMIT_DEG
                        rate_scale = min(1., max(0., (gestures.MAX_COMMAND_LEAD_DEG - error) / margin))
                        candidate_elapsed = gestures.paced_elapsed(elapsed, duration, advance, rate_scale, step_time)
                        if math.isclose(candidate_elapsed, duration):
                            candidate_elapsed = duration
                        frame = gestures.interpolate(origin, target, candidate_elapsed, duration)
                        lead = gestures.distance(measured, frame)
                        repeated = stamp is not None and current <= stamp
                        if repeated or lead > gestures.MAX_COMMAND_LEAD_DEG or rate_scale < .05:
                            metrics['feedback_wait_frames'] += 1
                            metrics['repeated_feedback_frames'] += int(repeated)
                            if waiting_since is None:
                                waiting_since = now
                            if now - waiting_since > gestures.SETTLE_TIMEOUT:
                                raise TimeoutError(f'head gesture feedback did not catch up: lead_deg={lead:.2f}, '
                                                   f'measured_deg={measured}, next_deg={frame}')
                            next_frame_at = now + gestures.PERIOD
                            continue
                        waiting_since = None
                        if candidate_elapsed < min(duration, elapsed + advance):
                            metrics['rate_limited_frames'] += 1
                        send_started = time.monotonic()
                        self._send(frame)
                        finished = time.monotonic()
                        metrics['frames_sent'] += 1
                        metrics['max_send_ms'] = max(metrics['max_send_ms'], (finished - send_started) * 1000)
                        if sent_at is not None and not after_hold:
                            metrics['max_frame_gap_ms'] = max(metrics['max_frame_gap_ms'], (finished - sent_at) * 1000)
                        after_hold = False
                        sampled_at = _gesture_frame_origin(now, finished, gestures.PERIOD)
                        # Do not shorten the next interval after variable
                        # feedback checks or transport serialization.
                        next_frame_at = finished + gestures.PERIOD
                        elapsed, command, stamp = candidate_elapsed, frame, current
                        sent_at = finished
                # Every peak and return still needs measured arrival. A final
                # home sample alone cannot confirm a head gesture.
                final = index == len(points) - 1
                centering = index == 0 and target == gestures.HOME
                relative_tolerance = min(gestures.RESIDUAL_LIMIT_DEG,
                                         gestures.RELATIVE_ERROR_FRACTION * amplitude)
                result = self._settle(aid, cancelled, generation, deadline, stamp, target, hold,
                    final, None if centering else center, relative_tolerance, axis, previous_measured, origin)
                if result is None:
                    return
                measured, error, relative_error, stamp = result
                if centering:
                    center = measured
                elif ((action == 'nod' and target == gestures.HOME)
                      or (action in ('shake', 'scan') and target[0] < 0.)):
                    metrics['completed_cycles'] += 1
                previous_measured = measured
                worst = max(worst, error)
                relative_worst = max(relative_worst, relative_error)
                after_hold = True
                next_frame_at = max(next_frame_at, time.monotonic())
            with self.tracker.lock:
                if cancelled.is_set() or not self.tracker.current(self.CHANNEL, aid):
                    return
                if metrics['completed_cycles'] != cycles:
                    raise RuntimeError('head gesture ended before completing the requested cycles')
                result = {
                    'status': 'completed', 'gesture': action, 'completion_basis': 'measured_head_gesture',
                    'measured_convergence': worst <= 1., 'approximate': worst > 1.,
                    'max_waypoint_error_deg': round(worst, 4),
                    'max_relative_error_deg': round(relative_worst, 4),
                    'center_measured_deg': {'yaw': center[0], 'pitch': -center[1]},
                    'measured_deg': {'yaw': measured[0], 'pitch': -measured[1]},
                    **{key: round(value, 3) if isinstance(value, float) else value for key, value in metrics.items()}}
                self._last_result = result
                self.tracker.finish(self.CHANNEL, aid, self.PREFIX, 'completed', result)
        except Exception as exc:
            reason = _safe_log(str(exc))
            with self.tracker.lock:
                if not self.tracker.current(self.CHANNEL, aid):
                    return
                self._last_result = {'status': 'error', 'gesture': action, 'reason': reason, **metrics}
            self.bundle.pause(reason, status='error', expected=(self.CHANNEL, aid))

    def _settle(self, aid, cancelled, generation, deadline, stamp, target, hold, final, center,
                relative_tolerance, axis, motion_origin, command_origin):
        sent = time.monotonic()
        exact = _StableFeedback(.3)
        # Keep the full residual observation at home/reset. Interior peaks
        # verify absolute arrival and motion from the last measured endpoint.
        plateau = _StableFeedback(1. if final or center is None else gestures.PEAK_STABLE_S)
        held_tolerance = relative_tolerance
        delta = target[axis] - command_origin[axis]
        peak = center is not None and target[axis] != 0.
        if peak:
            relative_tolerance = gestures.RELATIVE_ERROR_FRACTION * abs(delta)
        reached = None
        while not cancelled.wait(.02):
            with self.tracker.lock:
                if cancelled.is_set() or not self.tracker.current(self.CHANNEL, aid):
                    return
                measured, captured, current = self._checked_pose(generation)
                now = time.monotonic()
                error = gestures.tracking_error(measured, target)
                if now > deadline:
                    raise TimeoutError('head gesture time budget exceeded')
                if center is None:
                    relative_error = 0.
                elif peak:
                    # A direction-dependent position residual must not be
                    # added twice by comparing both peaks with one offset.
                    # Verify signed motion from the last measured endpoint.
                    progress = math.copysign(1., delta) * (measured[axis] - motion_origin[axis])
                    relative_error = max(0., abs(delta) - progress)
                else:
                    relative_error = abs(measured[axis] - center[axis])
                held_error = 0. if center is None else abs(measured[1-axis] - center[1-axis])
                relative_ok = center is None or (relative_error <= relative_tolerance
                                                and held_error <= held_tolerance)
                if now - sent > gestures.SETTLE_TIMEOUT + hold:
                    raise TimeoutError(f'head gesture missed target {target}, measured_deg={measured}, '
                        f'error_deg={error:.2f}, relative_error_deg={relative_error:.2f}, '
                        f'relative_tolerance_deg={relative_tolerance:.2f}, held_error_deg={held_error:.2f}')
                if current <= stamp or captured < sent:
                    continue
                stamp = current
                if error > 1. or not relative_ok:
                    exact.reset()
                if error > gestures.RESIDUAL_LIMIT_DEG or not relative_ok:
                    plateau.reset()
                close = relative_ok and error <= 1. and (not final or exact.update(measured, current / 1e9, now))
                near = (relative_ok and error <= gestures.RESIDUAL_LIMIT_DEG
                        and plateau.update(measured, current / 1e9, now))
                if not (close or near):
                    reached = None
                    continue
                if reached is None:
                    reached = (captured, now)
                if min(captured - reached[0], now - reached[1]) >= hold:
                    return measured, error, relative_error, stamp


class KuavoBundle:
    def __init__(self, config, namespace, ros1, ros2_node, media_factory=None):
        motion_enabled = config.get("motion_enabled", True)
        if type(motion_enabled) is not bool:
            raise ValueError("motion_enabled must be a YAML boolean")
        plugins_cfg = config.get('plugins', {})
        gesture_cfg = plugins_cfg.get('head_gesture', {})
        gesture_enabled = gesture_cfg.get('enabled', True) if isinstance(gesture_cfg, dict) else None
        if type(gesture_enabled) is not bool:
            raise ValueError('plugins.head_gesture.enabled must be a YAML boolean')
        arm_gesture_cfg = plugins_cfg.get('arm_gesture', {})
        arm_gesture_enabled = arm_gesture_cfg.get('enabled', True) if isinstance(arm_gesture_cfg, dict) else None
        if type(arm_gesture_enabled) is not bool:
            raise ValueError('plugins.arm_gesture.enabled must be a YAML boolean')
        capture_config = plugins_cfg.get('vision_capture', {})
        capture_enabled = capture_config.get('enabled', True) if isinstance(capture_config, dict) else None
        if type(capture_enabled) is not bool:
            raise ValueError('plugins.vision_capture.enabled must be a YAML boolean')
        self.ros1, self.namespace = ros1, namespace
        for topic, message_type in (
            ("/cmd_vel", "geometry_msgs/Twist"),
            ("/cmd_pose", "geometry_msgs/Twist"),
            ("/cmd_pose_world", "geometry_msgs/Twist"),
            ("/cmd_lb_torso_pose", "geometry_msgs/Twist"),
            ("/kuavo_arm_traj", "sensor_msgs/JointState"),
            ("/lb_leg_traj", "sensor_msgs/JointState"),
            ("/cmd_head_vel", "kuavo_msgs/robotHeadMotionData"),
            ("/robot_head_motion_data", "kuavo_msgs/robotHeadMotionData"),
            ("/mm/two_arm_hand_pose_cmd", "kuavo_msgs/twoArmHandPoseCmd"),
        ):
            ros1.advertise(topic, message_type)
        self.sensors = KuavoSensors(config.get('sensors', {}), namespace, ros1, ros2_node)
        self.sensors.robot_serial = config.get('robot_serial')
        self.startup_checks = StartupChecks(config.get('host_runtime', {}).get('enabled', True),
                                           config.get('provisioning', {}))
        self.peripherals = Peripherals(ros1, ros2_node, namespace, media_factory=media_factory,
            camera_ensure=self.startup_checks.ensure_camera if self.startup_checks.enabled else None,
            laser_mount=config.get('sensors', {}).get('laser_mount'))
        self.speaker = Speaker(ros2_node, media_factory,
            ensure=self.startup_checks.ensure_speaker if self.startup_checks.enabled else None)
        self.microphones = Microphones(ros2_node, namespace, self.startup_checks.provisioner,
                                       config.get('microphones', {}))
        self._auto_start = config.get('sensors', {}).get('auto_start',
            ['joints', 'imu', 'loco_state', *PERIPHERAL_CARDS])
        boot_required = config.get('host_runtime', {}).get('controller_boot_required', False)
        if type(boot_required) is not bool:
            raise ValueError('host_runtime.controller_boot_required must be a YAML boolean')
        self.state = RobotState(ros1, ros2_node, namespace, self.sensors, motion_enabled, boot_required)
        self.tracker = ActionTracker()
        self._closing = False
        self._transition = None
        self._remote_resume = None
        self._remote_mode = None
        self._stop_epoch = 0
        self._upper_route_key = None
        self.plugins = [BaseDrivePlugin(self), ArmPlugin(self), LowerBodyPlugin(self),
                        HeadPlugin(self)]
        # One recorder shared by teleop_control and kuavo5w_teaching, created on
        # first use by kuavo_teleop.teach.shared_recorder().
        self.teleop_recorder = None
        teleop_config = plugins_cfg.get('teleop_control')
        if teleop_config is None:
            # Persisted operator configs survive image upgrades. Absence must
            # never turn a newly shipped motion card on automatically.
            teleop_config = {'enabled': False}
        if not isinstance(teleop_config, dict) or type(teleop_config.get('enabled', False)) is not bool:
            raise ValueError('plugins.teleop_control.enabled must be a YAML boolean')
        self._teleop_loaded = teleop_config.get('enabled', False)
        teleop = None
        if self._teleop_loaded:
            from kuavo_teleop import KuavoTeleopPlugin
            teleop = KuavoTeleopPlugin(teleop_config, namespace, ros2_node, bundle=self)
            self.plugins.append(teleop)
        teaching_config = plugins_cfg.get('kuavo5w_teaching')
        if teaching_config is None:
            # Teaching only makes sense next to the teleop card that feeds it.
            teaching_config = {'enabled': self._teleop_loaded}
        if not isinstance(teaching_config, dict) or type(teaching_config.get('enabled', False)) is not bool:
            raise ValueError('plugins.kuavo5w_teaching.enabled must be a YAML boolean')
        self._teaching_loaded = teaching_config.get('enabled', False)
        if self._teaching_loaded:
            from kuavo_teleop.teaching import KuavoTeachingPlugin
            self.plugins.append(KuavoTeachingPlugin(teaching_config, namespace, ros2_node,
                                                   bundle=self, control=teleop))
        self.spatial = ControlledSpatialPlugin(self, config.get('controlled_spatial', {}))
        self.spatial_map = SpatialMap(ros2_node, namespace, self.spatial.archive,
                                      self.spatial.store, self.spatial.preview_pose_updates)
        self.base_servo = BaseServo(self, ros2_node, (config.get('plugins') or {}).get('base_servo'))
        self.head_servo = HeadServo(self, ros2_node, (config.get('plugins') or {}).get('head_servo'))
        self.boot_remote = BootRemote(self, config.get('host_runtime', {}).get('remote_ready_on_first_boot', False))
        self.upper_bridge = UpperVelocityBridge(self)
        self.chassis = ChassisCoordinator(self)
        self.tracker.on_completed = self.upper_bridge.request_return
        if "plugins" in config:
            plugin_config = dict(config['plugins'])
            if 'teleop_control' in plugin_config:
                plugin_config['teleop_control'] = teleop_config
            if 'kuavo5w_teaching' in plugin_config:
                plugin_config['kuavo5w_teaching'] = teaching_config
            # Preserve old deployments, but an explicit new setting wins.
            if 'base_drive' not in plugin_config and 'loco' in plugin_config:
                plugin_config['base_drive'] = plugin_config['loco']
            plugin_config.pop('loco', None)
            if ('controlled_spatial' in plugin_config
                    and plugin_config['controlled_spatial'].get('enabled', True)):
                plugin_config.setdefault('spatial_map', {'enabled': True})
            if ('head' in plugin_config
                    and (plugin_config['head'] or {}).get('enabled', True)):
                plugin_config.setdefault('head_servo', {'enabled': True})
            self._enabled = {name for name, cfg in plugin_config.items() if cfg.get('enabled', True)}
        else:
            self._enabled = {"base_drive", "base_servo", "head_servo", "controlled_spatial", "spatial_map", "arm", "leg", "head", "speaker", "ext_mic",
                             *SENSOR_CARDS, *PERIPHERAL_CARDS}
        aliases = {'loco': 'base_drive', 'camera_rgb': 'camera_left', 'camera_rgb_right': 'camera_right'}
        if self._teleop_loaded:
            self._enabled.add('teleop_control')
        if self._teaching_loaded:
            self._enabled.add('kuavo5w_teaching')
        self._enabled = {aliases.get(name, name) for name in self._enabled if name not in ('state', 'switch_mode', 'waist', 'mic')}
        # Discover gestures by default when dependencies are loaded; explicit disable wins.
        if 'head' in self._enabled and gesture_enabled:
            self.plugins.append(HeadGesturePlugin(self))
            self._enabled.add('head_gesture')
        else:
            self._enabled.discard('head_gesture')
        if 'arm' in self._enabled and arm_gesture_enabled:
            self.plugins.append(ArmGesturePlugin(self))
            self._enabled.add('arm_gesture')
        else:
            self._enabled.discard('arm_gesture')
        self._auto_start = [aliases.get(name, name) for name in self._auto_start if name not in ('state', 'switch_mode', 'waist', 'mic')]
        # Existing configurations keep their RGB allowlist. Exposing capture
        # does not start a sensor or record anything at boot. Unlike teleop,
        # this card never enables motion and only writes media on request.
        rgb = [name for name in ('camera_head', 'camera_left', 'camera_right') if name in self._enabled]
        if rgb and capture_enabled:
            from vision_capture import VisionCapturePlugin
            self.plugins.append(VisionCapturePlugin(self.peripherals, rgb))
            self._enabled.add('vision_capture')
        else:
            self._enabled.discard('vision_capture')

    def twist(self, topic, x=0.0, y=0.0, z=0.0, pitch=0.0, yaw=0.0):
        self.ros1.publish(topic, "geometry_msgs/Twist", {
            "linear": {"x": x, "y": y, "z": z},
            "angular": {"x": 0.0, "y": pitch, "z": yaw}})

    def zero_head(self):
        self.ros1.publish("/cmd_head_vel", "kuavo_msgs/robotHeadMotionData", {"joint_data": [0.0, 0.0]})

    def head_position(self, target_deg):
        self.ros1.publish('/robot_head_motion_data', 'kuavo_msgs/robotHeadMotionData',
                          {'joint_data': target_deg})

    def arm_position(self, target_rad, velocity_rad_s=None):
        """Native ROS receiver uses degrees and degrees/s in JointState."""
        velocity = ([] if velocity_rad_s is None else
                    [math.degrees(v) for v in _vector(velocity_rad_s, 14, 'arm velocity')])
        self.ros1.publish('/kuavo_arm_traj', 'sensor_msgs/JointState', {
            'header': {'seq': 0, 'stamp': {'secs': 0, 'nsecs': 0}, 'frame_id': ''},
            'name': [f'joint{i}' for i in range(1, 15)],
            'position': [math.degrees(v) for v in target_rad], 'velocity': velocity, 'effort': []})

    def _new_transition(self, action):
        # Caller holds tracker.lock. A stop may supersede any older transition.
        if self._transition is not None:
            self._transition['cancelled'].set()
        token = {'action': action, 'cancelled': threading.Event(),
                 'generation': self.ros1.connection[1], 'started_at': time.monotonic()}
        self._transition = token
        return token

    def _check_transition(self, token):
        if self._transition is not token or token['cancelled'].is_set():
            raise InterruptedError('control request superseded by stop')
        if self.ros1.connection != (True, token['generation']):
            raise ConnectionError('connection changed while confirming control state')

    def _begin_control(self, action):
        if not self.tracker.lock.acquire(timeout=DISPATCH_LOCK_TIMEOUT_S):
            raise RuntimeError('control transition is busy; query state before retrying')
        try:
            self.state.require_motion_enabled()
            if action != 'prepare_chassis':
                self.sensors.require_profile()
            if self.state.motion_send_uncertain:
                raise RuntimeError('motion command delivery is uncertain; verify controller recovery before further control')
            if self._resume_unresolved():
                raise RuntimeError('remote resume is unresolved; motion remains blocked; request pause after resolution')
            if self._mode_unresolved():
                raise RuntimeError('remote mode change is unresolved; motion remains blocked')
            base_only = action in ('prepare_chassis', 'mapping_velocity')
            if base_only and self.spatial.unresolved() and not (
                    action == 'prepare_chassis' and self.spatial.preparation_recoverable()):
                raise RuntimeError(self.spatial.motion_block_reason())
            occupied = 'base' in self.tracker._active if base_only else bool(self.tracker._active)
            if self._closing or self._transition is not None or occupied:
                raise RuntimeError('motion/control is busy; stop and await confirmation before retrying')
            enabled = self.state.confirmed_enable() if action != 'prepare_chassis' else None
            if action == 'set_mode' and enabled is not True:
                raise RuntimeError('connect and resume control before changing mode')
            was_blocked = self.state.motion_blocked
            if not base_only:
                self.state.motion_blocked = True
            return self._new_transition(action), enabled, was_blocked
        finally:
            self.tracker.lock.release()

    def _end_control(self, token):
        with self.tracker.lock:
            if self._transition is token:
                self._transition = None

    def _mode_unresolved(self):
        # The commissioned controller mutates currentMpcControlMode_ before
        # returning its service result. Retain this response after cancellation
        # so an older in-flight mode write cannot overtake a new preparation.
        request = self._remote_mode
        if request is None:
            return False
        if self.ros1.connection != (True, request['generation']) or request['pending'] is None:
            return True
        response = self.ros1.service_result(request['pending'])
        if response is not None and type(response.get(request.get('accepted_key', 'result'))) is bool:
            self._remote_mode = None
            self.state.remote_mode_unresolved = False
            return False
        return True

    def _publish_motion_locked(self, channel, tool, modes, publish, validate, preparation, notify=True):
        self.state.require_motion(modes)
        if channel == 'base':
            self.require_base_control(tool)
        if validate is not None:
            validate()
        aid, cancelled = self.tracker.begin(channel, tool, notify=notify)
        issued, generation = time.monotonic(), self.ros1.connection[1]
        try:
            publish()
        except Exception as exc:
            self.state.motion_blocked = True
            self.state.motion_send_uncertain = True
            raise _UncertainMotionSend(channel, aid, str(exc)) from exc
        return aid, cancelled, generation, issued, preparation

    def _wait_for_chassis_start(self, request_epoch):
        """Join only a live shared preflight, outside the control lock.

        Never queue behind a motion, stop, orphan task or a different transition.
        The caller revalidates the target and this stop/session fence before use.
        """
        started, waiting = time.monotonic(), False
        epoch, connection = request_epoch, None
        while True:
            if not self.tracker.lock.acquire(timeout=DISPATCH_LOCK_TIMEOUT_S):
                raise RuntimeError('control transition is busy; query state before retrying')
            try:
                if epoch is None:
                    epoch = self._stop_epoch
                if self._closing or epoch != self._stop_epoch:
                    raise InterruptedError('motion request superseded by stop')
                if waiting and self.ros1.connection != connection:
                    raise ConnectionError('connection changed while waiting for chassis preparation')
                if not self.spatial.chassis_start_in_progress():
                    if not waiting:
                        return None
                    status = self.spatial.startup_status()
                    if status['state'] != 'running':
                        raise RuntimeError('chassis preparation did not complete; no motion target sent: '
                                           + str(status.get('error', status['state'])))
                    return epoch, connection, time.monotonic() - started
                if not waiting:
                    waiting, connection = True, self.ros1.connection
                if time.monotonic() - started >= CHASSIS_PREPARATION_WAIT_S:
                    raise TimeoutError('Checking chassis status in background, please wait. '
                                       'No motion target was sent; retry after preparation finishes.')
            finally:
                self.tracker.lock.release()
            time.sleep(.02)

    def start_motion(self, channel, tool, modes, publish, validate=None, request_epoch=None, notify=True):
        """One user action owns resume -> mode -> target, interruptible at each step."""
        if tool != 'remote_control':
            deadline = time.monotonic() + CHASSIS_PREPARATION_WAIT_S
            while True:
                with self.tracker.lock:
                    transition = self._transition
                    if not transition or transition.get('tool') != 'remote_control':
                        break
                    if (self._closing or (request_epoch is not None and request_epoch != self._stop_epoch)
                            or transition['cancelled'].is_set()):
                        raise InterruptedError('motion request superseded by stop')
                    if time.monotonic() >= deadline:
                        raise TimeoutError('remote_handoff_still_preparing_no_goal_sent')
                time.sleep(.02)
        with self.tracker.lock:
            # A background return may have been queued before boot acquired
            # its transition. It must not cancel that newer boot owner.
            if tool == 'remote_control' and self.spatial.boot_remote_pending():
                raise RuntimeError('boot_remote_handoff_pending')
            if tool != 'boot_remote_ready':
                self.boot_remote.cancel('motion_requested')
        fresh_base_start = (channel == 'base' and tool != 'controlled_spatial'
                            and self.spatial.base_preparation_required and not self.spatial.mapping_active())
        if fresh_base_start:
            with self.tracker.lock:
                if request_epoch is not None and request_epoch != self._stop_epoch:
                    raise InterruptedError('motion request superseded by stop')
                self.state.require_motion_enabled()
                self.sensors.require_profile()
                if validate:
                    validate()
            prepared = self.spatial.start_chassis()
            if prepared.get('state') == 'error':
                raise RuntimeError(prepared['error'])
        joined = self._wait_for_chassis_start(request_epoch)
        self.state.require_motion_enabled()
        upper_velocity = tool != 'controlled_spatial'
        upper_fast_ready = False
        if channel == 'base' and upper_velocity:
            with self.tracker.lock:
                ukey = (self._stop_epoch, self.ros1.connection)
                uvel, _ = self.state.read('upper_velocity_enabled')
                csrc, _ = self.state.read('base_velocity_source')
                try:
                    uena = self.state.confirmed_enable()
                except RuntimeError:
                    uena = None
                upper_fast_ready = (
                    self._upper_route_key == ukey
                    and self.upper_bridge.info().get('state') == 'ready'
                    and uena is True and not self.state.motion_blocked
                    and uvel is True and csrc in (None, 'nav_mpc_move_base')
                )
        chassis_mode = 'AUTO' if upper_fast_ready else (self.spatial.motion_chassis_mode() if channel == 'base' else None)
        if not self.tracker.lock.acquire(timeout=DISPATCH_LOCK_TIMEOUT_S):
            raise RuntimeError('control transition is busy; query state before retrying')
        try:
            if request_epoch is not None and request_epoch != self._stop_epoch:
                raise InterruptedError('motion request superseded by stop')
            if joined and (joined[0] != self._stop_epoch or joined[1] != self.ros1.connection):
                raise InterruptedError('motion request superseded by stop or reconnect')
            self.state.require_motion_enabled()
            self.sensors.require_profile()
            if self._closing or self._transition is not None:
                transition = self._transition or {}
                raise RuntimeError('motion/control is busy; preparing=' + transition.get('action', 'shutdown')
                                   + '; owner=' + transition.get('tool', 'shared_control')
                                   + '; wait for preparation or stop it first')
            if self.state.motion_send_uncertain:
                raise RuntimeError('motion command delivery is uncertain; controller reconciliation is required')
            if channel == 'base' and self.spatial.startup_status().get('state') == 'loading':
                raise RuntimeError('Checking chassis status in background, please wait.')
            mapping = self.spatial.mapping_active()
            if (self.spatial.unresolved() or mapping) and not self.spatial.allows_independent_motion(channel):
                raise RuntimeError(self.spatial.motion_block_reason())
            if self._resume_unresolved():
                raise RuntimeError('remote resume is unresolved; motion remains blocked')
            if self._mode_unresolved():
                raise RuntimeError('remote mode change is unresolved; motion remains blocked')
            if channel in self.tracker._active:
                raise RuntimeError(f'{channel} is busy; wait for ACP or stop it first')
            if not self.ros1.motion_ready:
                raise RuntimeError('ROS 1 publisher connections are warming up; retry after 1s')
            # Never enable a robot for an invalid/unverified joint target.
            if validate is not None:
                validate()
            enabled = self.state.confirmed_enable()
            mode, seen = self.state.read('mpc_mode')
            compatible = mode == CARD_CONTROL_MODE and (not modes or mode in modes)
            fresh = time.monotonic() - seen <= 2
            preparation = {'automatic': True, 'resumed': False, 'mode_changed': False, 'mode': mode}
            if joined:
                preparation['waited_for_chassis_start_s'] = round(joined[2], 3)
            upper_velocity = tool != 'controlled_spatial'
            # This vendor Bool is latched and published on changes, not a
            # heartbeat. read() invalidates it on a connection-generation change.
            velocity, _ = self.state.read('upper_velocity_enabled')
            chassis_source, _ = self.state.read('base_velocity_source')
            velocity_ready = channel != 'base' or velocity is upper_velocity
            upper_route_key = (self._stop_epoch, self.ros1.connection)
            route_ready = (channel != 'base' or (chassis_mode == 'AUTO' and
                           (not upper_velocity or (self._upper_route_key == upper_route_key
                            and chassis_source in (None, 'nav_mpc_move_base')))))
            velocity_ready = velocity_ready and route_ready
            if channel == 'base' and not upper_velocity:
                self._upper_route_key = None
            if channel == 'base' and chassis_mode != 'AUTO':
                self._upper_route_key = None
            if mapping and not (enabled is True and not self.state.motion_blocked and compatible and fresh):
                raise RuntimeError('manual_mapping_disallows_shared_enable_or_mode_changes; finish mapping first')
            if (enabled is True and not self.state.motion_blocked and compatible and fresh and velocity_ready
                    and (not (channel == 'base' and upper_velocity)
                         or self.upper_bridge.info().get('state') == 'ready')):
                return self._publish_motion_locked(channel, tool, modes, publish, validate, preparation, notify=notify)
            base_handoff_only = (channel == 'base' and enabled is True and not self.state.motion_blocked
                                 and compatible and fresh and (upper_velocity or not velocity_ready))
            if self.tracker._active and not base_handoff_only:
                raise RuntimeError('control preparation needs an idle robot; another action is still running')
            target_mode = CARD_CONTROL_MODE
            token = self._new_transition('prepare_motion')
            token['tool'] = tool
            if not base_handoff_only:
                self.state.motion_blocked = True
        finally:
            self.tracker.lock.release()
        try:
            if channel == 'base' and upper_velocity:
                self.upper_bridge.ensure()
            if channel == 'base' and not velocity_ready:
                # Resuming with upper velocity still enabled can publish to
                # the competing chassis input before the native handoff.
                self.confirm_control(token, '/enable_vel_control', 'std_srvs/SetBool',
                    {'data': False}, 'success', 'upper_velocity_enabled', False)
                velocity = False
                if not upper_velocity:
                    preparation['velocity_owner'] = 'native_navigation'
            if enabled is not True:
                resume_issued = time.monotonic()
                self.confirm_control(token, '/enable_control', 'std_srvs/SetBool', {'data': True},
                                     'success', 'control_enabled', True)
                preparation['resumed'] = True
                # /enable_control belongs to the hardware node; the MPC node
                # receives enable asynchronously and rejects mode writes while
                # disabled. Wait for its resumed stream before a mode write.
                mode = self.wait_mode_feedback(token, resume_issued)
                compatible = mode == CARD_CONTROL_MODE and (not modes or mode in modes)
                fresh = True
            if not compatible or not fresh:
                self.confirm_control(token, '/mobile_manipulator_mpc_control',
                    'kuavo_msgs/changeTorsoCtrlMode', {'control_mode': target_mode},
                    'result', 'mpc_mode', target_mode)
                preparation['mode_changed'] = mode != target_mode
            if channel == 'base' and not upper_velocity and chassis_mode != 'AUTO':
                self.spatial.verify_auto_for_motion(token)
            if channel == 'base' and upper_velocity and not route_ready:
                # The upper enable flag does not select the independent
                # chassis mux. Hold/cancel old paths and verify that selection
                # before publishing a nonzero target from this card.
                with self.tracker.lock:
                    self._check_transition(token)
                    self.twist('/cmd_vel')
                handoff = self.chassis.execute_upper_handoff(token, upper_route_key, persist_preparation=True)
                velocity, _ = self.state.read('upper_velocity_enabled')
                preparation['chassis_velocity_source'] = handoff['velocity_source']
            if channel == 'base' and upper_velocity and velocity is not True:
                self.confirm_control(token, '/enable_vel_control', 'std_srvs/SetBool',
                    {'data': True}, 'success', 'upper_velocity_enabled', True)
                preparation['velocity_owner'] = 'upper_mpc'
            with self.tracker.lock:
                self._check_transition(token)
                if self._resume_unresolved() or self._mode_unresolved():
                    raise RuntimeError('remote control preparation is unresolved')
                if channel == 'base' and self.state.read('upper_velocity_enabled')[0] is not upper_velocity:
                    raise RuntimeError('base velocity ownership changed during preparation')
                self.state.confirmed_enable()
                self.state.motion_blocked = False
                preparation['mode'] = target_mode
                result = self._publish_motion_locked(channel, tool, modes, publish, validate, preparation, notify=notify)
                self._transition = None
                return result
        except _UncertainMotionSend:
            raise  # The caller owns cancellation of this already-tracked action.
        except Exception as exc:
            if channel == 'base' and self.spatial._preparation is not None:
                self.spatial.preparation_failed(exc)
            if (tool == 'remote_control' and base_handoff_only
                    and not preparation['resumed'] and not preparation['mode_changed']):
                try:
                    # A failed background chassis handoff need not disable
                    # already-enabled joints. Fence its release and leave only
                    # chassis velocity disabled, before preserving body control.
                    self.confirm_control(token, '/enable_vel_control', 'std_srvs/SetBool', {'data': False},
                                         'success', 'upper_velocity_enabled', False)
                    self.spatial.cancel_remote()
                    with self.tracker.lock:
                        self._check_transition(token)
                        if self.state.confirmed_enable() is not True:
                            raise RuntimeError('joint_enable_changed_during_chassis_recovery')
                        self._upper_route_key = None
                        self.state.motion_blocked = False
                    raise _ChassisHandoffHeld(str(exc)) from exc
                except _ChassisHandoffHeld:
                    raise
                except Exception:
                    pass  # An unconfirmed stop retains whole-body fallback.
            self.pause('automatic_control_preparation_failed', status='error', expected_transition=token)
            raise
        finally:
            self._end_control(token)

    def prewarm_upper_route(self, request_epoch=None):
        return self.chassis.prewarm_upper_route(request_epoch=request_epoch)

    def prepare_mapping_velocity(self, request_epoch):
        """Restore the factory remote's MPC route without enabling motors."""
        with self.tracker.lock:
            if request_epoch != self._stop_epoch:
                raise InterruptedError('mapping preparation superseded by stop')
            token, _, was_blocked = self._begin_control('mapping_velocity')
        try:
            self.confirm_control(token, '/enable_vel_control', 'std_srvs/SetBool',
                {'data': True}, 'success', 'upper_velocity_enabled', True)
            with self.tracker.lock:
                self._check_transition(token)
                self.state.motion_blocked = was_blocked
        except Exception:
            self.pause('mapping_velocity_preparation_failed', expected_transition=token)
            raise
        finally:
            self._end_control(token)

    def require_base_control(self, tool):
        self.state.require_motion((CARD_CONTROL_MODE,))
        if tool != 'controlled_spatial' and self.upper_bridge.thread is not None and (
                self.upper_bridge.error or not self.upper_bridge.thread.is_alive()):
            raise RuntimeError('upper_velocity_bridge_failed_stop_and_retry')
        velocity, _ = self.state.read('upper_velocity_enabled')
        if velocity is not (tool != 'controlled_spatial'):
            raise RuntimeError('base velocity ownership changed; stop and prepare the requested base controller')

    def control_ownership(self):
        """Read-only policy/feedback view; never prepare or switch a controller."""
        with self.tracker.lock:
            enabled = None
            try:
                enabled = self.state.confirmed_enable()
            except RuntimeError:
                pass
            mode, _ = self.state.read('mpc_mode')
            velocity, _ = self.state.read('upper_velocity_enabled')
            source, source_at = self.state.read('base_velocity_source')
            owners = {channel: active[1] for channel, active in self.tracker._active.items()}
            transition = self._transition
            bridge = self.upper_bridge.info()
            chassis_mode, remote_block_reason = self.chassis.mode_and_reason_locked(
                enabled, velocity, bridge, owners, transition)
            return {'mode_policy': 'BaseArm', 'required_mode': CARD_CONTROL_MODE,
                    'chassis_mode': chassis_mode.value,
                    'boot_remote': self.boot_remote.info(),
                    'measured_mode': mode, 'control_enabled': enabled,
                    'motion_blocked': self.state.motion_blocked,
                    'upper_velocity_bridge': bridge,
                    'remote_block_reason': remote_block_reason,
                    'base_velocity_route': ('upper_mpc' if velocity is True else
                                            'native_navigation' if velocity is False else 'unknown'),
                    'observed_chassis_velocity_source': source,
                    'observed_source_age_s': time.monotonic()-source_at if source is not None else None,
                    'active_resources': owners,
                    'base_exclusive': ['base_drive', 'base_servo', 'controlled_spatial', 'remote_control'],
                    'head_exclusive': ['head', 'head_servo', 'head_gesture'],
                    'transition': transition['action'] if transition is not None else None,
                    'transition_owner': transition.get('tool', 'shared_control') if transition else None,
                    'transition_age_s': max(0., time.monotonic() - transition['started_at'])
                                        if transition and 'started_at' in transition else None,
                    'stop_move_scope': 'whole_body', 'servo_pause_scope': 'base_servo_only'}

    def wait_mode_feedback(self, token, after):
        deadline = time.monotonic() + CONTROL_TIMEOUT_S
        while time.monotonic() < deadline:
            with self.tracker.lock:
                self._check_transition(token)
                self.state.require_motion_enabled()
                self.state.confirmed_enable()
                mode, seen = self.state.read('mpc_mode')
                if mode in MODES and seen >= after and time.monotonic() - seen <= 2:
                    return mode
            time.sleep(.02)
        raise TimeoutError('resumed MPC mode feedback not confirmed; motion target was not sent')

    def _resume_unresolved(self):
        """Caller holds tracker.lock. Local timeout cannot cancel ROS execution.

        Only an explicit rejection, or acceptance plus fresh terminal True,
        settles our resume. A disconnected/replaced session cannot settle it.
        Subsequent pause requests still send zero/disable immediately, but may
        not claim success while this hazard remains. No automatic enable/retry.
        """
        request = self._remote_resume
        if request is None:
            return False
        if self.ros1.connection != (True, request['generation']) or request['pending'] is None:
            return True
        response = self.ros1.service_result(request['pending'])
        if response is None:
            return True
        settled = response.get('success') is False
        if response.get('success') is True:
            try:
                enabled, seen = self.state.confirmed_enable_sample()
                settled = enabled is True and seen >= request['issued']
            except RuntimeError:
                pass
        if settled and self.ros1.connection == (True, request['generation']):
            self._remote_resume = None
            self.state.remote_resume_unresolved = False
            return False
        return True

    def confirm_control(self, token, service, service_type, args, accepted_key, key, expected):
        # Serialize only validation + SEND, never the remote response wait.
        # Thus a stop packet cannot be followed by an older resume/mode SEND.
        with self.tracker.lock:
            self._check_transition(token)
            issued = time.monotonic()
            enabling = service == '/enable_control' and args.get('data') is True
            changing_mode = service in ('/mobile_manipulator_mpc_control', '/enable_vel_control')
            if enabling:
                # Mark before SEND: even a send exception can mean partial delivery.
                self._remote_resume = {'pending': None, 'issued': issued,
                                       'generation': token['generation']}
                self.state.remote_resume_unresolved = True
            if changing_mode:
                self._remote_mode = {'pending': None, 'generation': token['generation'], 'accepted_key': accepted_key}
                self.state.remote_mode_unresolved = True
            pending = self.ros1.start_service(service, service_type, args)
            if enabling:
                self._remote_resume['pending'] = pending
                self.ros1.retain_service(pending)
            if changing_mode:
                self._remote_mode['pending'] = pending
                self.ros1.retain_service(pending)
        remaining = max(0.0, issued + CONTROL_TIMEOUT_S - time.monotonic())
        response = self.ros1.wait_service(pending, remaining, token['cancelled'])
        if changing_mode:
            with self.tracker.lock:
                self._mode_unresolved()
        if response.get(accepted_key) is not True:
            if enabling:
                with self.tracker.lock:
                    self._resume_unresolved()
            raise RuntimeError(_safe_log(response.get('message', 'control request rejected')))
        remaining = max(0.0, issued + CONTROL_TIMEOUT_S - time.monotonic())
        self.wait_state(key, expected, issued, timeout=remaining, generation=token['generation'], token=token)
        if enabling:
            with self.tracker.lock:
                self._resume_unresolved()

    def wait_state(self, key, expected, issued, timeout=CONTROL_TIMEOUT_S, generation=None, token=None):
        if generation is None:
            generation = self.ros1.connection[1]
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if token is not None:
                with self.tracker.lock:
                    self._check_transition(token)
            connected, current = self.ros1.connection
            if not connected or generation != current:
                raise ConnectionError("connection changed while confirming control state")
            value, seen = self.state.read(key)
            if seen >= issued and value == expected:
                return
            time.sleep(min(0.02, max(0, deadline - time.monotonic())))
        raise TimeoutError(f"request accepted but fresh {key}={expected} not confirmed; read state before retry")

    def pause(self, reason, status="cancelled", expected=None, expected_transition=None):
        with self.tracker.lock:
            if expected_transition is not None and self._transition is not expected_transition:
                return {'state': 'idle'}  # An old preparation cannot pause a newer action.
            if expected is not None and not self.tracker.current(*expected):
                return {'state': 'idle'}  # An old worker cannot cancel a newer action.
            self.boot_remote.cancel('software_pause_requested')
            self.base_servo.mark_paused()
            self.head_servo.mark_paused()
            self._stop_epoch += 1
            interrupted = self._transition is not None
            unresolved = self._resume_unresolved()
            uncertain_motion = self.state.motion_send_uncertain
            token = self._new_transition('pause')
            self.state.motion_blocked = True
            errors = []
            for stop in (lambda: self.twist("/cmd_vel"), self.zero_head):
                try:
                    stop()
                except Exception as exc:
                    errors.append(_safe_log(str(exc)))
            self.tracker.cancel_all(reason, status)
        try:
            try:
                enabled = self.state.confirmed_enable()
            except RuntimeError:
                enabled = None
            # Whole-body disable must not wait for a blocked chassis submit.
            # Even a fresh pre-resume False cannot bypass a superseding pause.
            if not (enabled is False and not interrupted and not unresolved and not uncertain_motion and not errors):
                try:
                    self.confirm_control(token, "/enable_control", "std_srvs/SetBool", {"data": False},
                                         "success", "control_enabled", False)
                except Exception as exc:
                    errors.append(_safe_log(str(exc)))
            # Native navigation is independent of /enable_control. Always try
            # cancellation even when the whole-body disable was unconfirmed.
            try:
                self.spatial.cancel_remote()
            except Exception:
                errors.append('native navigation cancellation/stop is unconfirmed')
            with self.tracker.lock:
                self._check_transition(token)
                # If an old resume was outstanding when disable was sent,
                # even its resolution now is too late to order THIS disable.
                # A later explicit pause must send disable after resolution.
                if unresolved or self._resume_unresolved():
                    raise RuntimeError('remote resume is unresolved; pause cannot be confirmed')
                if uncertain_motion:
                    raise RuntimeError('motion command delivery is uncertain; controller reconciliation is required')
                if errors or self.spatial.unresolved():
                    raise RuntimeError('native navigation stop is unresolved')
                return {"state": "paused", "control_enabled": False,
                        "completion_basis": "enable_control_state", "scope": "whole_body"}
        except Exception as exc:
            errors.append(_safe_log(str(exc)))
            error = _safe_log('; '.join(errors))
            print(f"[pause] physical stop unconfirmed: {error}", flush=True)
            return {"state": "error", "error": error,
                    "physical_stop_confirmed": False, "motion_blocked": True,
                    "remote_resume_unresolved": self.state.remote_resume_unresolved,
                    "motion_send_uncertain": self.state.motion_send_uncertain}
        finally:
            self._end_control(token)

    def resume(self):
        token, enabled, _ = self._begin_control('resume')
        try:
            if enabled is not True:
                self.confirm_control(token, "/enable_control", "std_srvs/SetBool", {"data": True},
                                     "success", "control_enabled", True)
            with self.tracker.lock:
                self._check_transition(token)
                if self._resume_unresolved():
                    raise RuntimeError('remote resume terminal state is not confirmed')
                self.state.motion_blocked = False
                return {"state": "ready", "control_enabled": True,
                        "completion_basis": "enable_control_state", "new_motion_command_required": True}
        finally:
            self._end_control(token)

    def set_mode(self, mode):
        token, _, was_blocked = self._begin_control('set_mode')
        try:
            self.confirm_control(token, '/mobile_manipulator_mpc_control',
                                 'kuavo_msgs/changeTorsoCtrlMode', {'control_mode': mode},
                                 'result', 'mpc_mode', mode)
            with self.tracker.lock:
                self._check_transition(token)
                self.state.motion_blocked = was_blocked
                return {'state': 'completed', 'mode': mode, 'mode_name': MODES[mode],
                        'completion_basis': 'mpc_mode_feedback'}
        finally:
            self._end_control(token)

    def get_all_tools(self):
        tools = [p.get_tool() for p in self.plugins if p.PREFIX in self._enabled]
        return (tools + [t for t in self.sensors.tools() if t['name'] in self._enabled]
                + [t for t in self.peripherals.tools() if t['name'] in self._enabled]
                + ([self.spatial.get_tool()] if 'controlled_spatial' in self._enabled else [])
                + ([self.spatial_map.tool()] if 'spatial_map' in self._enabled else [])
                + ([self.speaker.tool()] if 'speaker' in self._enabled else [])
                + [t for t in self.microphones.tools() if t['name'] in self._enabled]
                + ([self.base_servo.tool()] if 'base_servo' in self._enabled else [])
                + ([self.head_servo.tool()] if 'head_servo' in self._enabled else []))

    def start_background(self):
        self.startup_checks.start()
        self.spatial.start_background()
        self.upper_bridge.start_monitor()
        self.peripherals.start()
        if self._enabled.intersection({'mic', 'ext_mic'}):
            self.microphones.start_background()
        allowed = {'joints', 'imu', 'loco_state', *PERIPHERAL_CARDS}
        for name in self._auto_start:
            if name in allowed and name in self._enabled:
                self.dispatch(name, {'action': 'start'})
        self.boot_remote.start()

    def dispatch(self, name, args):
        args = dict(args)
        # The skeleton renderer fetches the resource with arguments={}.
        action = args.pop("action", "read" if name == "model" else "start")
        if name not in self._enabled:
            return None
        if self._closing:
            return {"state": "error", "error": "driver is shutting down"}
        if name in ('base_drive', 'base_servo', 'controlled_spatial', 'arm', 'leg', 'head', 'head_servo', 'head_gesture') and action not in (
                'start', 'info', 'get_pose', 'get_height', 'list_maps', 'list_tags', 'tag_place', 'untag_place'):
            # Cancellation is an Event/flag only; lifecycle-only head/arm/leg
            # attachment must not wait behind a motor-control transition lock.
            self.boot_remote.cancel('operator_control_requested')
        if name == 'base_drive' and action in ('move', 'move_relative'):
            try:
                self.base_servo.preempt()
            except Exception as exc:
                return {'state': 'error', 'error': _safe_log(str(exc))}
        if name == 'head' and action in ('move_pos', 'zero'):
            try:
                self.head_servo.preempt()
            except Exception as exc:
                return {'state': 'error', 'error': _safe_log(str(exc))}
        if name == 'base_servo':
            return self.base_servo.dispatch(action, args)
        if name == 'head_servo':
            return self.head_servo.dispatch(action, args)
        if name in ('mic', 'ext_mic'):
            return self.microphones.dispatch(name, action, args)
        if name == 'speaker':
            return self.speaker.dispatch(action, args)
        if name == 'spatial_map':
            return self.spatial_map.dispatch(action, args)
        if name == 'controlled_spatial':
            return self.spatial.dispatch(action, args)
        if name in PERIPHERAL_CARDS:
            return self.peripherals.dispatch(name, action)
        if name in SENSOR_CARDS:
            if name == 'imu' and action == 'start' and self.startup_checks.enabled:
                # Reuse the fixed camera service path; no motor/controller start.
                self.peripherals.dispatch('camera_depth', 'start')
            return self.sensors.dispatch(name, action)
        for plugin in self.plugins:
            if plugin.PREFIX == name:
                return plugin.dispatch(action, args)
        return None

    def control_blocker(self):
        """Why streamed arm commands may not be sent right now, or None.

        Caller holds tracker.lock. Read-only: never prepares or enables anything.
        """
        if self._closing or self._transition is not None:
            return 'robot_control_transition_or_shutdown'
        if self.state.motion_send_uncertain or self._resume_unresolved() or self._mode_unresolved():
            return 'robot_control_reconciliation_required'
        if self.spatial.unresolved():
            return 'spatial_control_busy'
        return None

    def action_response_sent(self, action_id):
        """`common.vendor_runtime.DriverBundle.action_response_sent`, with this
        bundle's sanitised logging; this driver serves MCP from its own main.py."""
        if not action_id:
            return
        for plugin in self.plugins:
            hook = getattr(plugin, 'response_sent', None)
            if hook is None:
                continue
            try:
                hook(action_id)
            except Exception as exc:
                print(f'[bundle] {type(plugin).__name__} response hook failed: {_safe_log(str(exc))}',
                      flush=True)

    def close(self):
        with self.tracker.lock:
            if self._closing:
                return
            self._closing = True
            needs_pause = (bool(self.tracker._active) or self._transition is not None
                           or self._remote_resume is not None or self._remote_mode is not None
                           or self.state.motion_send_uncertain or self.spatial.unresolved())
        if needs_pause:
            result = self.pause("driver_shutdown")
            if result.get("error"):
                print(f"[shutdown] {_safe_log(result.get('error'))}", flush=True)
        self.base_servo.close()
        self.head_servo.close()
        self.boot_remote.close()
        # Every card's `stop` is its lifecycle marker: a no-op for the plain
        # actuators, real teardown for the ones that own a stream or a thread.
        for plugin in self.plugins:
            try:
                plugin.stop()
            except Exception as exc:
                print(f'[shutdown] {plugin.PREFIX} stop failed: {_safe_log(str(exc))}', flush=True)
        self.upper_bridge.close()
        self.state.close()
        self.spatial_map.close()
        self.spatial.close()
        self.startup_checks.close()
        self.peripherals.close()
        self.microphones.close()
        audio_stop = self.speaker.close()
        if audio_stop.get('error'):
            print(f"[speaker] shutdown {_safe_log(audio_stop['error'])}", flush=True)
        with self.tracker.lock:
            self.state._running = False
            self.sensors.close()
        self.tracker.close()
