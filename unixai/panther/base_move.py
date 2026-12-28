"""Distance- and angle-bounded Panther base moves via vendor Nav2 behaviors.

The card sends one goal to the vendor behavior server that is already
running on the robot:

- ``move_by`` forward  -> ``/drive_on_heading`` (nav2_msgs/DriveOnHeading)
- ``move_by`` backward -> ``/backup`` (nav2_msgs/BackUp)
- ``rotate``           -> ``/spin`` (nav2_msgs/Spin)

``strafe`` (sideways) is driven by the card itself: Humble's behaviors accept x
only, while the Panther swerve base can translate sideways. It streams velocity
through the same device route as the fine correction below, closed loop on
``/odom``, and stops on the vendor local costmap by Nav2's own collision rule
(``costmap_guard``).

For the other moves Nav2 stops on distance/angle reached, its own collision check of the local
costmap, or the goal's time allowance. The base then coasts past the target
(about 5 cm / 20 deg on Panther). After a goal Nav2 reports as reached, the
card waits for the base to stop and creeps back toward the target at low speed
through the device's streamed-velocity route (``servo_prepare`` /
``servo_publish``, as ``base_servo``), closed loop on ``/odom`` (fine
correction). It only ever moves back over ground the base has just covered; it
never extends a move.
"""

from __future__ import annotations

import math
import threading
import time
import uuid

from contracts import fresh
from costmap_guard import CostmapGuard
from device import _notify_completion

ACTIONS = ("start", "info", "move_by", "strafe", "rotate", "cancel", "stop")
STATUS = {4: "completed", 5: "cancelled", 6: "error"}
CANCEL_AFTER_S = 10.0       # driver cancels this long after Nav2's own time allowance
COMPLETION_MARGIN_S = 5.0   # watchdog tick + completion POST
SETTLE_TICK_S = 0.05        # /odom poll period while the base coasts to a stop
SETTLE_SPEED_MPS = 0.01     # below both rates the base counts as still
SETTLE_RATE_DEG_S = 1.0
TRIM_RATE_WINDOW_S = 0.15   # /odom span used to estimate the creep speed
# Inside the 1 cm / 1.5 deg loop: at the 0.03 m/s creep 0.2 s is 6 mm unobserved.
LOOP_ODOM_MAX_AGE_S = 0.2
STALL_WINDOW_S = 1.5        # strafe: progress is judged over this span ...
STALL_FRACTION = 0.25       # ... and below this share of the commanded speed the base is stuck
DATA_WAIT_S = 3.0           # longest strafe waits for the first local costmap and footprint
RESPONSE_WAIT_S = 2.0       # longest a completion waits for its MCP response
ZERO = (0.0,) * 6
STRAFE_END = {
    "done": ("completed", "reached"),
    "cancelled": ("cancelled", "cancelled"),
    "obstacle": ("error", "stopped: obstacle or unknown space in the way"),
    "costmap_unavailable": ("error", "stopped: the vendor local costmap is unavailable"),
    "odom_unavailable": ("error", "stopped: /odom is stale"),
    "stalled": ("error", "stopped: the base is not moving; something may be blocking it"),
    "timeout": ("error", "stopped: time allowance exceeded"),
    "base_not_ready": ("error", "not started: the base controller is not ready"),
    "base_command_refused": ("error", "stopped: the base refused the velocity command"),
}


class ActionId(str):
    """An action_id the MCP runtime hands back to response_sent() once the reply is written.

    It serializes as the plain string; the class attribute is the opt-in mark
    common.vendor_runtime.marked_strings looks for."""

    __slots__ = ()
    response_mark = "base_move_action"


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _number(args: dict, key: str, default=None) -> float:
    value = args.get(key, default)
    if value is None:
        raise ValueError(f"{key} is required")
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{key} must be a finite number")
    return float(value)


class BaseMovePlugin:
    name = "base_move"

    def __init__(self, device, config: dict, executor, notify=None):
        drive = device._cfg["plugins"]["base_drive"]
        self.device = device
        self.executor = executor
        self.cfg = config
        self.max_distance = float(config.get("max_distance_m", 2.0))
        self.min_distance = float(config.get("min_distance_m", 0.02))
        # Never faster than the operator-approved base_drive caps.
        self.max_speed = min(float(config.get("max_speed_mps", 0.3)), float(drive["max_linear_mps"]))
        self.default_speed = min(float(config.get("default_speed_mps", 0.15)), self.max_speed)
        self.max_angle = float(config.get("max_angle_deg", 360.0))
        self.min_angle = float(config.get("min_angle_deg", 1.0))
        # Own cap for the vendor spin speed, separate from base_drive's 45 deg/s
        # manual-turn cap: vendor Nav2 already turns at up to 1.0 rad/s.
        self.max_spin = math.radians(float(config.get("max_spin_deg_s", 60.0)))
        self.allowance_factor = float(config.get("time_allowance_factor", 2.0))
        self.allowance_margin = float(config.get("time_allowance_margin_s", 5.0))
        self.max_time = float(config.get("max_time_s", 60.0))
        # Nav2 normally accepts within milliseconds; past this the card gives up
        # waiting for acceptance, and past result_grace_s after its own cancel
        # it gives up waiting for a terminal result.
        self.accept_timeout = float(config.get("accept_timeout_s", 10.0))
        self.result_grace = float(config.get("result_grace_s", 10.0))
        # The base keeps coasting after Nav2's terminal status (about 5 cm and
        # 15-20 deg measured on Panther). The card keeps the chassis and waits
        # until /odom has been still for settle_still_s, at most
        # settle_timeout_s, so the reported odometry is where the base stopped.
        self.settle_timeout = float(config.get("settle_timeout_s", 3.0))
        self.settle_still = float(config.get("settle_still_s", 0.3))
        # Fine correction after a reached goal: creep back at trim speed and
        # release the command trim_lead_s (the measured coast time) early.
        self.trim_enabled = bool(config.get("trim_enabled", True)) and self.settle_timeout > 0
        self.trim_tol_m = float(config.get("trim_tolerance_m", 0.01))
        self.trim_tol_rad = math.radians(float(config.get("trim_tolerance_deg", 1.5)))
        self.trim_speed_mps = min(float(config.get("trim_speed_mps", 0.03)), float(drive["max_linear_mps"]))
        self.trim_speed_rad = math.radians(min(float(config.get("trim_speed_deg_s", 8.0)),
                                               float(drive["max_angular_deg_s"])))
        self.trim_lead = float(config.get("trim_lead_s", 0.35))
        # Nav2 ends a goal at full speed and the base coasts on for about
        # speed x lead. Ask Nav2 for the target less that coast so the base
        # stops near the target; the fine correction trims what is left.
        self.drive_lead = float(config.get("nav2_lead_s", 0.34))
        self.spin_lead = float(config.get("spin_lead_s", 0.40))
        self.trim_max_m = float(config.get("trim_max_m", 0.15))
        self.trim_max_rad = math.radians(float(config.get("trim_max_deg", 45.0)))
        self.trim_passes = int(config.get("trim_passes", 2))
        self.trim_pass_timeout = float(config.get("trim_pass_timeout_s", 8.0))
        self.trim_stop_repeats = max(1, int(drive.get("stop_repetitions", 5)))
        # Sideways moves: the card's own velocity loop, checked against the
        # vendor local costmap strafe_lookahead_s ahead (Nav2's simulate_ahead_time).
        self.lookahead = float(config.get("strafe_lookahead_s", 2.0))
        self.guard = CostmapGuard(float(config.get("costmap_max_age_s", 1.5)))
        trim_budget = (self.trim_passes * (self.trim_pass_timeout + self.settle_timeout + 0.5)
                       if self.trim_enabled else 0.0)
        # Agent Core must wait at least as long as the slowest terminal path:
        # allowance <= max_time, driver cancel CANCEL_AFTER_S later, then
        # result_grace (or accept_timeout if Nav2 never accepts), then settling
        # and the fine-correction passes (each creep, zero stop and settle),
        # plus a margin for the 0.5 s watchdog tick and posting the completion.
        self.completion_timeout = (max(self.max_time + CANCEL_AFTER_S + self.result_grace,
                                       self.accept_timeout)
                                   + self.settle_timeout + trim_budget + COMPLETION_MARGIN_S)
        if not (0 < self.min_distance < self.max_distance and 0 < self.default_speed <= self.max_speed
                and 0 < self.min_angle < self.max_angle and self.max_spin > 0
                and self.accept_timeout > 0 and self.result_grace > 0
                and self.settle_timeout >= 0 and self.settle_still > 0
                and self.trim_tol_m > 0 and self.trim_tol_rad > 0 and self.trim_speed_mps > 0
                and self.trim_speed_rad > 0 and self.trim_lead >= 0 and self.trim_passes >= 0
                and self.trim_max_m > self.trim_tol_m and self.trim_max_rad > self.trim_tol_rad
                and self.trim_pass_timeout > 0 and self.drive_lead >= 0 and self.spin_lead >= 0
                and self.lookahead > self.trim_lead and self.guard.max_age_s > 0
                and self.max_time > self.allowance_margin):
            raise ValueError("base_move bounds are inconsistent")
        self.lock = threading.RLock()
        self.node = None
        self.clients = {}
        self.goal = None
        # A goal the watchdog gave up on before Nav2 confirmed it ended. Its
        # action is over, but the chassis stays reserved until Nav2 reports a
        # terminal status (or rejects the late goal).
        self.held = None
        self.last_result = None
        self.spin_speed = None
        self.generation = 0
        self._notify = notify
        self._responses = {}  # action_id -> Event set once its MCP response went out
        self._sleep = time.sleep
        self._spawn = lambda fn: threading.Thread(target=fn, name="base_move_settle", daemon=True).start()
        self._background = lambda fn: threading.Thread(target=fn, name="base_move_completion",
                                                       daemon=True).start()

    # ── card declaration ────────────────────────────────────────────────
    def get_tool(self) -> dict:
        d, v, a = self.max_distance, self.max_speed, self.max_angle
        params = {
            "move_by": {"params": ["distance_m", "speed_mps"],
                        "description": "Drive straight a set distance; +forward, -backward. Stops early on an obstacle"},
            "strafe": {"params": ["distance_m", "speed_mps"],
                       "description": "Slide sideways a set distance without turning; +left, -right. "
                                      "Stops early on an obstacle at lidar height; does not see raised arms or tabletops"},
            "rotate": {"params": ["angle_deg"],
                       "description": "Turn in place by a set angle; +left (counter-clockwise), -right"},
            "cancel": {"params": [], "description": "Cancel the active move and stop"},
            "start": {"params": [], "description": "Check the vendor Nav2 behavior server"},
            "info": {"params": [], "description": "Read limits and the last result; after start, also check Nav2 live"},
            "stop": {"params": [], "description": "Cancel any move and release the card"},
        }
        return {
            "name": self.name, "type": "actuator", "multiInstance": False,
            "description": "Panther base: drive or slide sideways a set distance, or turn a set angle (odometry-based)",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": list(ACTIONS)},
                    "distance_m": {"type": "number", "minimum": -d, "maximum": d,
                                   "description": f"[-{d:g}, {d:g}] m; move_by: +forward, -backward; "
                                                  f"strafe: +left, -right; |value| >= {self.min_distance:g}"},
                    "speed_mps": {"type": "number", "exclusiveMinimum": 0, "maximum": v,
                                  "default": self.default_speed,
                                  "description": f"(0, {v:g}] m/s; default {self.default_speed:g}"},
                    "angle_deg": {"type": "number", "minimum": -a, "maximum": a,
                                  "description": f"[-{a:g}, {a:g}] deg; +left, -right; |value| >= {self.min_angle:g}"},
                },
                "required": ["action"],
                "additionalProperties": False,
                "x-resource": "base",
                "x-action-params": params,
                "x-completion": {"actions": ["move_by", "strafe", "rotate"], "timeout": self.completion_timeout},
                "x-hooks": {"on_interrupt_motion": {"action": "cancel"},
                            "on_interrupt_all": {"action": "cancel"}},
            },
        }

    # ── lifecycle ───────────────────────────────────────────────────────
    def start(self):
        # Bundle start stays inert; the canvas start creates the ROS clients.
        return None

    def _ensure_node(self):
        with self.lock:
            if self.node is not None:
                return
            from rclpy.action import ActionClient
            from rclpy.callback_groups import ReentrantCallbackGroup
            from rclpy.node import Node
            from rclpy.qos import QoSProfile
            from geometry_msgs.msg import PolygonStamped
            from nav2_msgs.action import BackUp, DriveOnHeading, Spin
            from nav2_msgs.msg import Costmap

            node = Node("panther_base_move")
            group = ReentrantCallbackGroup()
            try:
                self.clients = {
                    kind: ActionClient(node, msg, self.cfg.get(f"{kind}_action", default), callback_group=group)
                    for kind, msg, default in (("drive_on_heading", DriveOnHeading, "/drive_on_heading"),
                                               ("backup", BackUp, "/backup"),
                                               ("spin", Spin, "/spin"))
                }
                server = self.cfg.get("behavior_server", "/behavior_server")
                if server:
                    from lifecycle_msgs.srv import GetState
                    from rcl_interfaces.srv import GetParameters
                    self.state_client = node.create_client(GetState, server + "/get_state", callback_group=group)
                    self.param_client = node.create_client(GetParameters, server + "/get_parameters",
                                                           callback_group=group)
                else:
                    self.state_client = self.param_client = None
                # Volatile matches either durability on the vendor side; both
                # topics are republished periodically.
                node.create_subscription(Costmap, self.cfg.get("costmap_topic", "/local_costmap/costmap_raw"),
                                         self.guard.on_costmap, QoSProfile(depth=1), callback_group=group)
                node.create_subscription(PolygonStamped,
                                         self.cfg.get("footprint_topic", "/local_costmap/published_footprint"),
                                         self.guard.on_footprint, QoSProfile(depth=1), callback_group=group)
                node.create_timer(0.5, self._watchdog, callback_group=group)
                self.executor.add_node(node)
            except Exception:
                node.destroy_node()
                self.clients = {}
                raise
            self.node = node

    @property
    def busy(self) -> bool:
        """Whether this card holds the chassis (an active goal or an unconfirmed one)."""
        return self.goal is not None or self.held is not None

    def stop(self):
        result = self.cancel()
        if result["state"] == "held":
            # Keep the node: the late Nav2 result arrives through it.
            return result
        if result["state"] not in ("idle",):
            # A cancel ends a correction creep at the next tick; it still waits to stop.
            deadline = time.monotonic() + 4.0 + 2 * self.settle_timeout
            while self.goal is not None and time.monotonic() < deadline:
                time.sleep(0.05)
            if self.goal is not None:
                return {**result, "error": "Waiting for Nav2 to end the move. Retry stop."}
        with self.lock:
            node, self.node = self.node, None
            clients, self.clients = self.clients, {}
            self.state_client = self.param_client = None
            self.spin_speed = None
        if node is not None:
            try:
                self.executor.remove_node(node)
            finally:
                for client in clients.values():
                    client.destroy()
                node.destroy_node()
        return {"state": "idle"}

    # ── dispatch ────────────────────────────────────────────────────────
    def dispatch(self, action, args):
        try:
            if action == "cancel":
                return self.cancel()
            if action == "stop":
                return self.stop()
            if action == "info":
                return self._live_info()
            if action == "start":
                self._ensure_node()
                self._check_server()
                return {**self.info(), "state": "ready"}
            if action in ("move_by", "strafe", "rotate"):
                return self._move(action, args)
            raise ValueError(f"unsupported base_move action: {action}")
        except Exception as exc:
            return {"state": "error", "error": f"{exc}"}

    def _live_info(self) -> dict:
        """``info`` action: cached state plus a live Nav2 check once started."""
        info = self.info()
        if self.node is None:
            info["nav2"] = {"checked": False, "reason": "not started; call start"}
            return info
        try:
            self._check_server()
            info["nav2"] = {"checked": True, "ok": True}
        except Exception as exc:
            info["nav2"] = {"checked": True, "ok": False, "error": f"{exc}"}
            if info["state"] == "ready":
                info["state"] = "unavailable"
        problem = self._costmap_problem()
        info["costmap"] = {"ok": problem is None, **({"error": problem} if problem else {})}  # strafe only
        return info

    def info(self) -> dict:
        with self.lock:
            goal, held = self.goal, self.held
            return {
                "state": "moving" if goal else "held" if held else ("ready" if self.node else "idle"),
                "active": None if goal is None else {
                    k: goal[k] for k in ("action_id", "action", "target", "state")},
                "held": None if held is None else {
                    "action_id": held["action_id"], "reason": "Nav2 has not confirmed the goal ended"},
                "last_result": self.last_result,
                "limits": {"max_distance_m": self.max_distance, "max_speed_mps": self.max_speed,
                           "max_angle_deg": self.max_angle,
                           "max_spin_deg_s": round(math.degrees(self.max_spin), 3)},
                "spin_speed_deg_s": None if self.spin_speed is None else round(math.degrees(self.spin_speed), 3),
            }

    # ── vendor checks ───────────────────────────────────────────────────
    def _call(self, client, request, timeout=3.0):
        if client is None or not client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("vendor Nav2 behavior_server service is unavailable")
        return self.device._wait_future(client.call_async(request), timeout)

    def _check_server(self, kind=None):
        if self.state_client is not None:
            from lifecycle_msgs.msg import State
            from lifecycle_msgs.srv import GetState
            state = self._call(self.state_client, GetState.Request()).current_state
            if state.id != State.PRIMARY_STATE_ACTIVE:
                raise RuntimeError(f"Nav2 behavior_server is {state.label}, not active")
        for name in ([kind] if kind else list(self.clients)):
            if not self.clients[name].wait_for_server(timeout_sec=2.0):
                raise RuntimeError(f"Nav2 {self.cfg.get(name + '_action', '/' + name)} action server is unavailable")

    def _check_spin_speed(self):
        """Spin speed is a behavior_server parameter, not part of the goal.

        Refuse to rotate if the vendor's setting exceeds ``max_spin_deg_s``.
        The card reads the value; it never changes vendor parameters.
        """
        if self.param_client is None:
            raise RuntimeError("cannot verify the vendor spin speed; set behavior_server")
        from rcl_interfaces.srv import GetParameters
        request = GetParameters.Request()
        request.names = ["max_rotational_vel"]
        value = self._call(self.param_client, request).values[0]
        speed = value.double_value if value.type == 3 else value.integer_value if value.type == 2 else None
        if speed is None or not math.isfinite(speed) or speed <= 0:
            raise RuntimeError("vendor behavior_server max_rotational_vel is unset")
        self.spin_speed = speed
        if speed > self.max_spin + 1e-6:
            raise RuntimeError(
                f"vendor spin speed {math.degrees(speed):.1f} deg/s exceeds the "
                f"{math.degrees(self.max_spin):g} deg/s max_spin_deg_s cap; rotate refused")

    @staticmethod
    def _pose(msg):
        p = msg.pose.pose
        return (p.position.x, p.position.y, _yaw(p.orientation))

    def _odom_pose(self, max_age_s=1.0):
        msg, received = self.device._get("odom")
        if msg is None or not fresh(received, max_age_s):
            return None
        return self._pose(msg)

    def _costmap_problem(self):
        msg, _received = self.device._get("odom")
        return "no /odom" if msg is None else self.guard.problem(msg.header.frame_id)

    # ── motion ──────────────────────────────────────────────────────────
    def _validate(self, action, args):
        if action in ("move_by", "strafe"):
            distance = _number(args, "distance_m")
            speed = _number(args, "speed_mps", self.default_speed)
            if not self.min_distance <= abs(distance) <= self.max_distance:
                raise ValueError(f"|distance_m| must be in [{self.min_distance:g}, {self.max_distance:g}]")
            if not 0 < speed <= self.max_speed:
                raise ValueError(f"speed_mps must be in (0, {self.max_speed:g}]")
            expected = abs(distance) / speed
            target = {"distance_m": distance, "speed_mps": speed}
            kind = "strafe" if action == "strafe" else "drive_on_heading" if distance > 0 else "backup"
        else:
            angle = _number(args, "angle_deg")
            if not self.min_angle <= abs(angle) <= self.max_angle:
                raise ValueError(f"|angle_deg| must be in [{self.min_angle:g}, {self.max_angle:g}]")
            expected = None  # depends on the vendor spin speed, read later
            target = {"angle_deg": angle}
            kind = "spin"
        return kind, target, expected

    def _allowance(self, expected_s):
        allowance = expected_s * self.allowance_factor + self.allowance_margin
        if allowance > self.max_time:
            raise ValueError(f"move would need more than {self.max_time:g} s; split it or go faster")
        return allowance

    def _move(self, action, args):
        kind, target, expected = self._validate(action, args)
        self._check_idle()  # before pausing base_servo below
        generation = self.generation
        allowance = None if expected is None else self._allowance(expected)
        self._ensure_node()
        self.device._ensure_motion_ready()
        self.device._require_controller("movebase3_drive_controller")
        if kind != "strafe":
            self._check_server(kind)
        if kind == "spin":
            self._check_spin_speed()
            allowance = self._allowance(math.radians(abs(target["angle_deg"])) / self.spin_speed)
        lead = self._lead(kind, target)
        start_pose = self._odom_pose()
        if start_pose is None:
            raise RuntimeError("fresh /odom is required; moves are measured by odometry")
        outline = self._strafe_outline(target, start_pose) if kind == "strafe" else None
        with self.device._base_gate:
            self.device.base_check_non_servo_available("base_move")
            if self.device._base_servo is not None:
                self.device._base_servo.pause_for_explicit_command()
            self.device.base_check_available("base_move")
            if kind == "strafe":
                return self._start_strafe(target, allowance, start_pose, generation, outline)
            return self._send(action, kind, target, allowance, start_pose, generation, lead)

    # ── sideways moves (the card's own loop) ────────────────────────────
    def _strafe_outline(self, target, start_pose):
        """Body-frame footprint, once the vendor data is usable and the first stretch is clear."""
        for _ in range(math.ceil(DATA_WAIT_S / SETTLE_TICK_S)):
            problem = self._costmap_problem()
            if problem is None:
                break
            self._sleep(SETTLE_TICK_S)
        else:
            raise RuntimeError(f"cannot check for obstacles: {problem}; strafe refused")
        outline = self.guard.outline(start_pose)
        distance = target["distance_m"]
        clear = self.guard.blocked(outline, start_pose, start_pose[2] + math.copysign(math.pi / 2, distance),
                                   min(abs(distance), target["speed_mps"] * self.lookahead))
        if clear is not None:
            raise RuntimeError(f"obstacle or unknown space {clear:.2f} m to the "
                               f"{'left' if distance > 0 else 'right'}; strafe refused")
        return outline

    def _start_strafe(self, target, allowance, start_pose, generation, outline):
        now = time.monotonic()
        with self.lock:
            self._check_idle()
            if generation != self.generation:
                raise RuntimeError("cancelled before the move started")
            # "lead" bounds the shortfall the fine correction may close: ground
            # the costmap check has already covered (lookahead > trim_lead).
            record = {"action_id": f"panther_base_move_{uuid.uuid4().hex[:12]}", "action": "strafe",
                      "kind": "strafe", "target": target, "state": "strafing", "handle": None,
                      "started": now, "start_pose": start_pose, "feedback": None,
                      "lead": target["speed_mps"] * self.trim_lead, "outline": outline}
            self.goal = record
            self._responses[record["action_id"]] = threading.Event()
        print(f"[base_move] {record['action_id']} strafe {target}, allowance {allowance:.1f} s", flush=True)
        try:
            self._spawn(lambda: self._run_strafe(record, allowance))
        except Exception:
            with self.lock:
                self.goal = None
                self._responses.pop(record["action_id"], None)
            raise
        return {"state": "accepted", "action_id": ActionId(record["action_id"]), "action": "strafe",
                "target": target, "time_allowance_s": round(allowance, 1)}

    def _run_strafe(self, record, allowance):
        """Drive, then settle and correct like the Nav2 moves. Always ends in _finish."""
        report = record["strafe"] = {}
        try:
            report["reason"] = self._strafe(record, allowance, report)
            status, message = STRAFE_END[report["reason"]]
        except Exception as exc:
            report.update(reason="failed", detail=f"{exc}")
            status, message = "error", f"strafe failed: {exc}; check the base"
        print(f"[base_move] {record['action_id']} strafe ended: {report}", flush=True)
        self._settle_then_finish(record, status, message)

    def _strafe(self, record, allowance, report) -> str:
        """Slide along the start pose's y axis, holding heading and line; always ends with zeros.

        Releases the command trim_lead_s of measured motion early, like the
        fine correction, because the base coasts on for that long.
        """
        device, start = self.device, record["start_pose"]
        try:
            device.servo_prepare()
        except Exception as exc:
            report["detail"] = f"{exc}"
            return "base_not_ready"
        speed = record["target"]["speed_mps"]
        direction = math.copysign(1.0, record["target"]["distance_m"])
        heading = start[2] + direction * math.pi / 2
        history = []
        try:
            for _ in range(max(1, math.ceil(allowance / SETTLE_TICK_S))):
                if record.get("stop_requested"):
                    return "cancelled"
                msg, received = device._get("odom")
                if msg is None or not fresh(received, LOOP_ODOM_MAX_AGE_S):
                    return "odom_unavailable"
                pose = self._pose(msg)
                remaining = self._remaining(record, pose) * direction
                if not history or received > history[-1][0]:
                    history.append((received, remaining))
                older = [h for h in history if received - h[0] >= TRIM_RATE_WINDOW_S]
                closing = (older[-1][1] - remaining) / (received - older[-1][0]) if older else 0.0
                if remaining <= max(closing, 0.0) * self.trim_lead:
                    return "done"
                past = [h for h in history if received - h[0] >= STALL_WINDOW_S]
                if past and past[-1][1] - remaining < STALL_FRACTION * speed * (received - past[-1][0]):
                    return "stalled"
                problem = self.guard.problem(msg.header.frame_id)
                if problem is not None:
                    report["detail"] = problem
                    return "costmap_unavailable"
                clear = self.guard.blocked(record["outline"], pose, heading,
                                           min(remaining, speed * self.lookahead))
                if clear is not None:
                    report["obstacle_m"] = round(clear, 2)
                    return "obstacle"
                # Hold the line and the heading at no more than the creep speeds.
                turned = _wrap(pose[2] - start[2])
                dx, dy = pose[0] - start[0], pose[1] - start[1]
                drift = dx * math.cos(start[2]) + dy * math.sin(start[2])
                back = max(-self.trim_speed_mps, min(self.trim_speed_mps, -drift))
                side = direction * speed
                values = list(ZERO)
                values[0] = back * math.cos(turned) + side * math.sin(turned)
                values[1] = -back * math.sin(turned) + side * math.cos(turned)
                values[5] = max(-self.trim_speed_rad, min(self.trim_speed_rad, -turned))
                try:
                    device.servo_publish(values)
                except Exception as exc:
                    report["detail"] = f"{exc}"
                    return "base_command_refused"
                self._sleep(SETTLE_TICK_S)
            return "timeout"
        finally:
            report["stop_confirmed"] = self._zero_burst()

    def _check_idle(self):
        with self.lock:
            if self.goal is not None:
                raise RuntimeError("a base_move is already active; cancel it first")
            if self.held is not None:
                raise RuntimeError("Nav2 has not confirmed that an earlier base_move ended; "
                                   "the chassis stays reserved (see info)")

    def _lead(self, kind, target) -> float:
        """Coast (m or rad) to take off the Nav2 goal; 0 when it would cut the goal below half.

        Only with the fine correction on, which closes the remaining gap either way.
        """
        if not self.trim_enabled:
            return 0.0
        if kind == "spin":
            lead, size = self.spin_speed * self.spin_lead, math.radians(abs(target["angle_deg"]))
        else:
            lead, size = target["speed_mps"] * self.drive_lead, abs(target["distance_m"])
        return lead if size >= 2 * lead else 0.0

    def _send(self, action, kind, target, allowance, start_pose, generation, lead=0.0):
        from builtin_interfaces.msg import Duration
        from nav2_msgs.action import BackUp, DriveOnHeading, Spin

        if kind == "spin":
            goal = Spin.Goal()
            goal.target_yaw = math.radians(target["angle_deg"]) - math.copysign(lead, target["angle_deg"])
        else:
            goal = (DriveOnHeading if kind == "drive_on_heading" else BackUp).Goal()
            # Signed like the request: BackUp gets a negative x (backward
            # displacement). Humble's BackUp also takes -|x| and -|speed|
            # itself, so the sign only states the intent.
            goal.target.x = target["distance_m"] - math.copysign(lead, target["distance_m"])
            goal.speed = target["speed_mps"]
        goal.time_allowance = Duration(sec=int(allowance), nanosec=int((allowance % 1) * 1e9))
        with self.lock:
            self._check_idle()
            if generation != self.generation:
                raise RuntimeError("cancelled before the goal was sent")
            record = {"action_id": f"panther_base_move_{uuid.uuid4().hex[:12]}", "action": action,
                      "kind": kind, "target": target, "state": "accepting", "handle": None,
                      "started": time.monotonic(), "deadline": time.monotonic() + allowance + CANCEL_AFTER_S,
                      "accept_deadline": time.monotonic() + self.accept_timeout,
                      "start_pose": start_pose, "feedback": None, "lead": lead}
            self.goal = record
            self._responses[record["action_id"]] = threading.Event()
            try:
                future = self.clients[kind].send_goal_async(
                    goal, feedback_callback=lambda msg: self._feedback(record, msg))
            except Exception:
                self.goal = None
                self._responses.pop(record["action_id"], None)
                raise
        shown = f"{math.degrees(lead):.1f} deg" if kind == "spin" else f"{lead:.3f} m"
        print(f"[base_move] {record['action_id']} {action} {target} sent to Nav2 {kind} "
              f"less a {shown} coast lead, allowance {allowance:.1f} s", flush=True)
        future.add_done_callback(lambda f: self._accepted(record, f))
        return {"state": "accepted", "action_id": ActionId(record["action_id"]), "action": action,
                "target": target, "time_allowance_s": round(allowance, 1), "vendor_action": kind}

    def _feedback(self, record, msg):
        fb = msg.feedback
        value = getattr(fb, "angular_distance_traveled", None)
        if value is None:
            value = getattr(fb, "distance_traveled", None)
        record["feedback"] = None if value is None else float(value)

    def _accepted(self, record, future):
        try:
            handle = future.result()
            with self.lock:
                record["handle"] = handle
                cancelled = self.goal is not record or record["state"] == "canceling"
                if handle.accepted and not cancelled:
                    record["state"] = "moving"
            if not handle.accepted:
                self._release(record, "Nav2 rejected the late goal")
                self._finish(record, "error", "Nav2 rejected the goal")
                return
            handle.get_result_async().add_done_callback(lambda r: self._result(record, r))
            if cancelled:
                handle.cancel_goal_async()
        except Exception as exc:
            self._finish(record, "error", f"{exc}")

    def _result(self, record, future):
        try:
            status = future.result().status
            outcome = STATUS.get(status, "error")
            message = {4: "reached", 5: "cancelled",
                       6: "Nav2 aborted: obstacle ahead, time allowance exceeded or lost odometry/TF"
                       }.get(status, f"Nav2 terminal status {status}")
        except Exception as exc:
            status, outcome, message = None, "error", f"{exc}"
        print(f"[base_move] {record['action_id']} Nav2 ended: {outcome} ({message})", flush=True)
        if status in STATUS:
            self._release(record, f"Nav2 reported the goal {outcome}")
        self._settle_then_finish(record, outcome, message)

    def _settle_then_finish(self, record, status, message):
        with self.lock:
            if self.goal is not record:
                return
            settle = self.settle_timeout > 0
            if settle:
                record["state"] = "settling"
        if settle:
            self._spawn(lambda: self._settle(record, status, message))
        else:
            self._finish(record, status, message)

    def _settle(self, record, status, message):
        """Hold the chassis until /odom shows the base still, correct, then finish.

        Runs on its own thread: whatever goes wrong, it must end in _finish, or
        the chassis gate stays held and the caller never gets a completion.
        """
        try:
            settled = self._wait_still()
            if settled and status == "completed" and self.trim_enabled:
                trim = self._trim(record)
                settled = trim.pop("settled")
                record["fine_correction"] = trim
                if trim["reason"] == "cancelled":
                    status, message = "cancelled", "cancelled during fine correction"
            if status == "completed" and record.get("stop_requested"):
                # Cancel accepted while settling (no correction ran, or it
                # never started): report what the caller asked for.
                status, message = "cancelled", "cancelled while settling"
            record["settled"] = settled
        except Exception as exc:
            print(f"[base_move] {record['action_id']} settle/fine correction failed: {exc}", flush=True)
            record["settled"] = False
            record.setdefault("fine_correction", {"reason": "failed", "detail": f"{exc}"})
            status, message = "error", f"fine correction failed: {exc}; check the base"
        self._finish(record, status, message)

    def _wait_still(self) -> bool:
        """True once /odom has been still for settle_still_s, within settle_timeout_s."""
        still_since, last = None, None
        try:
            for _ in range(max(1, math.ceil(self.settle_timeout / SETTLE_TICK_S))):
                msg, received = self.device._get("odom")
                if (msg is not None and fresh(received, LOOP_ODOM_MAX_AGE_S)
                        and (last is None or received > last[1])):
                    pose = self._pose(msg)
                    if last is not None:
                        dt = received - last[1]
                        speed = math.hypot(pose[0] - last[0][0], pose[1] - last[0][1]) / dt
                        rate = math.degrees(abs(_wrap(pose[2] - last[0][2]))) / dt
                        if speed < SETTLE_SPEED_MPS and rate < SETTLE_RATE_DEG_S:
                            still_since = last[1] if still_since is None else still_since
                        else:
                            still_since = None
                        if still_since is not None and received - still_since >= self.settle_still:
                            return True
                    last = (pose, received)
                self._sleep(SETTLE_TICK_S)
        except Exception:
            pass
        return False

    @staticmethod
    def _remaining(record, pose) -> float:
        """Signed metres (or radians) still to go toward the target from ``pose``."""
        start = record["start_pose"]
        if record["kind"] == "spin":
            return _wrap(start[2] + math.radians(record["target"]["angle_deg"]) - pose[2])
        dx, dy = pose[0] - start[0], pose[1] - start[1]
        if record["kind"] == "strafe":
            return record["target"]["distance_m"] - (-dx * math.sin(start[2]) + dy * math.cos(start[2]))
        return record["target"]["distance_m"] - (dx * math.cos(start[2]) + dy * math.sin(start[2]))

    def _trim(self, record) -> dict:
        """Creep to the target, closed loop on /odom, at most trim_passes times.

        An overshoot is corrected back over ground the base has just covered. A
        shortfall is corrected only within the coast lead taken off the Nav2
        goal: Nav2 (or the strafe loop) checked the costmap ahead of the base
        while it drove toward that goal. A larger shortfall is left to the caller.
        """
        spin = record["kind"] == "spin"
        tol, limit = (self.trim_tol_rad, self.trim_max_rad) if spin else (self.trim_tol_m, self.trim_max_m)
        sign = math.copysign(1.0, record["target"]["angle_deg" if spin else "distance_m"])
        passes, settled, reason = 0, True, "within_tolerance"
        while True:
            pose = self._odom_pose(LOOP_ODOM_MAX_AGE_S)
            if record.get("stop_requested"):
                reason = "cancelled"
                break
            if pose is None:
                reason, settled = "odom_unavailable", False
                break
            remaining = self._remaining(record, pose)
            if abs(remaining) <= tol:
                break
            if remaining * sign > record.get("lead", 0.0) + tol:
                reason = "short_of_target"
                break
            if abs(remaining) > limit:
                reason = "overshoot_too_large"
                break
            if passes >= self.trim_passes:
                reason = "passes_exhausted"
                break
            passes += 1
            with self.lock:
                if record.get("stop_requested"):
                    reason = "cancelled"
                    break
                record["state"] = "trimming"
            print(f"[base_move] {record['action_id']} fine correction pass {passes}: "
                  f"{(math.degrees(remaining) if spin else remaining):+.3f} {'deg' if spin else 'm'} to go",
                  flush=True)
            outcome = self._creep(record, spin)
            settled = self._wait_still()
            if outcome != "done":
                reason = outcome
                break
            if not settled:
                reason = "not_settled"
                break
        pose = self._odom_pose(LOOP_ODOM_MAX_AGE_S)
        result = {"passes": passes, "reason": reason, "settled": settled}
        if "trim_detail" in record:
            result["detail"] = record.pop("trim_detail")
        if "stop_confirmed" in record:
            # Whether the last pass's zero velocity reached the base controller;
            # cmd_vel_timeout (<= 0.5 s, checked by servo_prepare) stops it anyway.
            result["stop_confirmed"] = record.pop("stop_confirmed")
        if pose is not None:
            error = -self._remaining(record, pose)  # + means past the target
            result["error_deg" if spin else "error_m"] = round(math.degrees(error), 2) if spin else round(error, 3)
        return result

    def _creep(self, record, spin) -> str:
        """One correction pass on the device's streamed-velocity route; always ends with zeros.

        ``servo_prepare`` checks the robot state, the active base controller and
        its cmd_vel_timeout (<= 0.5 s, so the base stops by itself if this thread
        dies), and ``servo_publish`` re-checks state and controller on every
        nonzero command, as for ``base_servo``.
        """
        device = self.device
        try:
            device.servo_prepare()
        except Exception as exc:
            record["trim_detail"] = f"{exc}"
            return "base_not_ready"
        speed = self.trim_speed_rad if spin else self.trim_speed_mps
        direction, history, outcome = None, [], "timeout"
        try:
            for _ in range(max(1, math.ceil(self.trim_pass_timeout / SETTLE_TICK_S))):
                if record.get("stop_requested"):
                    outcome = "cancelled"
                    break
                msg, received = device._get("odom")
                if msg is None or not fresh(received, LOOP_ODOM_MAX_AGE_S):
                    outcome = "odom_unavailable"
                    break
                remaining = self._remaining(record, self._pose(msg))
                if direction is None:
                    direction = math.copysign(1.0, remaining)
                if not history or received > history[-1][0]:
                    history.append((received, remaining))
                older = [h for h in history if received - h[0] >= TRIM_RATE_WINDOW_S]
                closing = ((older[-1][1] - remaining) * direction / (received - older[-1][0])
                           if older else 0.0)
                # Release early by the coast the base will still make at this speed.
                if remaining * direction <= max(closing, 0.0) * self.trim_lead:
                    outcome = "done"
                    break
                values = list(ZERO)
                values[5 if spin else 1 if record["kind"] == "strafe" else 0] = direction * speed
                try:
                    device.servo_publish(values)
                except Exception as exc:
                    # Stale state, inactive controller or the subscriber gone.
                    record["trim_detail"] = f"{exc}"
                    outcome = "base_command_refused"
                    break
                self._sleep(SETTLE_TICK_S)
        finally:
            record["stop_confirmed"] = self._zero_burst()
        return outcome

    def _zero_burst(self) -> bool:
        """Send trim_stop_repeats zeros; True if at least one reached a subscriber."""
        matched = False
        for _ in range(self.trim_stop_repeats):
            try:
                matched = bool(self.device.servo_publish(ZERO)) or matched
            except Exception as exc:
                print(f"[base_move] zero velocity not sent: {exc}", flush=True)
            self._sleep(SETTLE_TICK_S)
        return matched

    def _measured(self, record):
        end = self._odom_pose()
        start = record["start_pose"]
        if end is None:
            return {"odom_available": False}
        if record["kind"] == "spin":
            # Unwrapped turn is unknown past +-180 deg; report Nav2's own value too.
            return {"odom_available": True, "odom_turn_deg": round(math.degrees(_wrap(end[2] - start[2])), 2)}
        dx, dy = end[0] - start[0], end[1] - start[1]
        along = dx * math.cos(start[2]) + dy * math.sin(start[2])
        measured = {"odom_available": True, "odom_distance_m": round(along, 3),
                    "odom_lateral_m": round(-dx * math.sin(start[2]) + dy * math.cos(start[2]), 3)}
        if record["kind"] == "strafe":  # +left in odom_lateral_m; odom_distance_m is the forward drift
            measured["odom_turn_deg"] = round(math.degrees(_wrap(end[2] - start[2])), 2)
        return measured

    def _release(self, record, why):
        with self.lock:
            if self.held is not record:
                return
            self.held = None
        print(f"[base_move] {record['action_id']} {why}; chassis released", flush=True)

    def _finish(self, record, status, message, extra=None, hold=False):
        with self.lock:
            if self.goal is not record:
                return
            if record.get("timeout") and extra is None:
                status, message = "error", "driver timeout; cancellation requested"
            self.goal = None
            if hold:
                record["state"] = "held"
                self.held = record
        traveled = record["feedback"]
        result = {"action": record["action"], "target": record["target"], "message": message,
                  "elapsed_s": round(time.monotonic() - record["started"], 2),
                  **self._measured(record), **(extra or {})}
        if "settled" in record:
            result["settled"] = record["settled"]
        if "fine_correction" in record:
            result["fine_correction"] = record["fine_correction"]
        if "strafe" in record:
            result["strafe"] = record["strafe"]
        elif record.get("lead"):
            spin = record["kind"] == "spin"
            result["nav2_lead_deg" if spin else "nav2_lead_m"] = round(
                math.degrees(record["lead"]) if spin else record["lead"], 3)
        if traveled is not None:
            key = "nav2_turned_deg" if record["kind"] == "spin" else "nav2_distance_m"
            result[key] = round(math.degrees(traveled) if record["kind"] == "spin" else traveled, 3)
        with self.lock:
            self.last_result = {"action_id": record["action_id"], "status": status, **result}
        print(f"[base_move] {record['action_id']} {status}: {message}", flush=True)
        self._deliver(record["action_id"], status, result)

    def response_sent(self, action_id):
        """MCP response hook: the caller now knows action_id, so its completion may be posted."""
        with self.lock:
            event = self._responses.get(action_id)
        if event is not None:
            event.set()

    def _deliver(self, action_id, status, result):
        """Post the completion only after the response carrying action_id went out.

        Agent Core drops completions for action ids it has not registered yet; a
        Nav2 rejection or watchdog end can beat the MCP response. Without the hook
        (an older runtime) the completion goes out after RESPONSE_WAIT_S.
        """
        notify = self._notify or _notify_completion
        with self.lock:
            event = self._responses.get(action_id)

        def post():
            if event is not None and not event.wait(RESPONSE_WAIT_S):
                print(f"[base_move] {action_id} response_sent not seen after {RESPONSE_WAIT_S:g} s; "
                      "posting completion anyway", flush=True)
            with self.lock:
                self._responses.pop(action_id, None)
            notify(action_id, status, result, self.name)

        if event is None or event.is_set():
            post()
        else:
            self._background(post)

    def cancel(self) -> dict:
        with self.lock:
            self.generation += 1
            record = self.goal
            if record is None and self.held is not None:
                record = self.held
                handle = record.get("handle")
                if handle is not None and handle.accepted:
                    handle.cancel_goal_async()  # ask again; the result releases the chassis
                return {"state": "held", "action_id": record["action_id"],
                        "error": "Nav2 has not confirmed that this goal ended, so the chassis stays "
                                 "reserved; check the base and the vendor behavior_server, or restart the driver"}
            if record is None:
                return {"state": "idle"}
            if record["state"] in ("strafing", "settling", "trimming"):
                # No Nav2 goal is running. End the card's own motion; it sends
                # zero velocity and waits for the stop.
                record["stop_requested"] = True
                print(f"[base_move] {record['action_id']} cancel during {record['state']}", flush=True)
                return {"state": record["state"], "action_id": record["action_id"]}
            record["state"] = "canceling"
            print(f"[base_move] {record['action_id']} cancel requested", flush=True)
            handle = record.get("handle")
        if handle is not None and handle.accepted:
            response = self.device._wait_future(handle.cancel_goal_async(), 5.0)
            if not response.goals_canceling and self.goal is record:
                return {"state": "error", "action_id": record["action_id"],
                        "error": "Nav2 did not acknowledge cancellation; check the base"}
        return {"state": "canceling", "action_id": record["action_id"]}

    def _watchdog(self):
        now = time.monotonic()
        with self.lock:
            record = self.goal
            if record is None or record["state"] in ("strafing", "settling", "trimming"):
                return
            handle = record.get("handle")
            if handle is None and now > record["accept_deadline"]:
                # Nav2 never answered the goal request. End the action but keep
                # the chassis: the request may still arrive. _accepted then
                # cancels it, and its terminal result releases the chassis.
                give_up = ("error", f"Nav2 did not accept the goal within {self.accept_timeout:g} s; "
                           "the chassis stays reserved until Nav2 answers; check the base")
            elif record.get("timeout") and now > record["deadline"] + self.result_grace:
                give_up = ("error", "Nav2 gave no terminal result after the driver cancelled the goal; "
                           "the chassis stays reserved until it does; check the base")
            elif record.get("timeout") or now <= record["deadline"]:
                return
            else:
                give_up = None
                record.update(timeout=True, state="canceling")
        if give_up is not None:
            self._finish(record, *give_up, extra={"base_stop_confirmed": False, "chassis_reserved": True},
                         hold=True)
            return
        if handle is not None and handle.accepted:
            handle.cancel_goal_async()
