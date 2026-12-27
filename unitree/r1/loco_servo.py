#!/usr/bin/env python3
"""Continuous chassis control for Unitree R1 — the first `twist` card in this repo.

`loco` in device.py is the call-shaped path: one `tools/call` per motion, chosen
by an LLM or a person. Right for "walk forward for two seconds", wrong for a
navigation policy, which emits a velocity ten times a second and is not waiting
for an answer to each one. Same split as `arm` versus `servo` on G1, and the
reasoning is in that file's module docstring.

This card is the stream-shaped path. The action space is `motus.control/1`'s
`twist`: six numbers, body frame, `[vx, vy, vz, wx, wy, wz]`. R1 actuates three
of them.

── twist is a velocity space, and the sink was built for position spaces ─────

`ControlSink`'s chain is the same, but two limit fields change meaning, which is
the thing to get right here and is easy to get wrong silently:

* `limits.lower/upper` bound the **velocity** — still exactly right.
* `max_delta_per_step` is the difference between consecutive commands, so here
  it is an **acceleration** cap. Also right, and the field that keeps a policy
  from kicking the chassis.
* `max_velocity` is delta over dt, which in a velocity space is **jerk**. It has
  no useful meaning, so it is deliberately **not declared** — `parse_descriptor`
  takes it as optional, so omitting it is the correct action rather than a
  workaround.

── the three axes R1 does not have ───────────────────────────────────────────

`vz`, `wx` and `wy` are pinned `lower == upper == 0` rather than left wide. A
policy that believes it is commanding vertical motion is then **rejected** by
the sink, loudly, instead of having a third of its output silently dropped. The
vector is six wide either way; what is being chosen here is whether the
disagreement is visible.

── one chassis, two cards ────────────────────────────────────────────────────

`loco` and this card hold the same `RpcProxy` and both drive the chassis
through it. Matching `x-resource` does **not** keep them apart — ACP arbitrates
its own scheduling, not two different routes to one motor. So the two are
explicitly wired together: this card refuses to start while `loco` has a motion
in flight, and `loco`'s own `move`/`stop_move` pause this one first. An explicit
instruction from a person outranks a running policy, never the other way round.
See README_dev.md
§ "x-resource is a label, not a lock".
"""

from __future__ import annotations

import json
import threading
import time

from common.control import ControlSink, parse_descriptor

# Taken from the quantities `loco`'s own tool schema declares for this chassis,
# rather than transcribed from a datasheet a second time — two copies of a limit
# is how one of them ends up wrong.
VX_LIMIT = 1.0          # m/s
VY_LIMIT = 1.0          # m/s
WZ_LIMIT = 2.0          # rad/s

# Acceleration caps, per step at `expected_hz`. Conservative and chosen here
# rather than derived from the hardware maximum: the SDK will accept a jump from
# rest to full speed, and "the chassis can survive it" is not the same statement
# as "a policy may ask for it". Same call as the arm cards make about URDF
# velocity limits.
VX_ACCEL = 0.15
VY_ACCEL = 0.15
WZ_ACCEL = 0.30

# Pinned axes still need a positive `max_delta_per_step` — parse_descriptor
# rejects zero, and their real bound is the `lower == upper == 0` above anyway.
PINNED_ACCEL = 1e-6

# Below these the robot does nothing at all — **measured standing still, one
# axis at a time**, and that phrasing is a limitation rather than a credential.
#
# A legged robot has to assemble a whole gait cycle to move, so from a standstill
# there is no "creep slowly" regime the way a wheeled base has. Commanding less
# is accepted by the SDK, returns 0, and produces no motion whatsoever.
MIN_VX = 0.4
MIN_VY = 0.4
MIN_WZ = 1.0

# **The yaw deadband collapses once the robot is already walking.** A gait cycle
# that is running can be steered a little per step; one that has to be started
# cannot. Measured on r1_sz: standing, nothing below 1.0 rad/s moves the robot
# at all; translating, a commanded 0.05 rad/s is visible. Twenty times smaller.
#
# This is why the standstill numbers above must not be treated as constants. A
# consumer that lifts every yaw command to 1.0 while the robot is mid-approach
# overshoots a 0.05 rad/s correction by a factor of twenty, then reverses, then
# overshoots again — which on r1_sz looked like the robot weaving left and right
# on its way to a target it was already facing.
#
# So the deadband is declared twice: `min_magnitude` for an axis moving on its
# own, `min_magnitude_moving` for the same axis while translation is already
# under way. vx/vy are repeated unchanged because nothing has measured whether
# *their* floor moves, and inventing a smaller one would be the same mistake in
# the other direction.
MIN_WZ_MOVING = 0.05


def _step_limit(accel: float, floor: float) -> float:
    """The acceleration cap, widened to at least the axis' deadband.

    **An acceleration cap finer than the deadband is not a cap — it is dead
    time.** The step clamp is applied to the command the policy sends, so a
    0.30 rad/s cap against a 1.0 rad/s floor ramps 0.30 → 0.60 → 0.90 → 1.0, and
    the robot executes precisely none of the first three: three ticks of
    silence, then the turn starts at full speed. That asymmetry — slow to start,
    instant to stop, because the ramp *down* crosses the floor on its first
    step — is what a lurch is made of, and neither the sink nor the SDK reports
    anything, because from their side every command was accepted.

    So the smallest meaningful step on a deadbanded axis is the deadband. Above
    the floor the configured cap is coarser than intended, which is a real cost
    and the honest one: it is the granularity the chassis has. Shaping
    acceleration below the floor is the gait controller's job, not ours.
    """
    return max(accel, floor)

# ── the space this robot occupies ────────────────────────────────────────────
#
# Declared for the same reason `min_magnitude` is: it is a fact about the robot,
# and a policy that hard-codes it is a policy that is wrong on the next chassis.
# A navigation card testing a fixed angular slice of its camera is testing a
# *different width at every distance* — at R1's numbers the slice is narrower
# than the robot below about 1.1 m, which is to say precisely where it matters —
# so the consumer needs the metric envelope to build a corridor out of.
#
# From Unitree's own spec sheet: 1230 x 357 x 190 mm (H x W x D).
#
# **This is the static envelope with the arms at rest.** A walking gait swings a
# leg past the torso box and a raised arm leaves it entirely, so a consumer is
# expected to add its own margin rather than treat these as clearances. That is
# also why `source` is declared: an estimate and a measurement should not be
# treated with equal confidence.
FOOTPRINT_HALF_WIDTH = 0.179     # m, half of 357 mm
FOOTPRINT_FRONT = 0.095          # m, half of 190 mm — torso only
FOOTPRINT_REAR = 0.095
FOOTPRINT_HEIGHT = 1.23

DEFAULT_EXPECTED_HZ = 10.0
# A legacy mount can replace the packaged YAML itself. Keep the published
# chassis source pinned even in that case, and verify both defaults in tests.
DEFAULT_VELOCITY_SOURCE = "mcp__actucore__navi"
MAX_HZ = 20.0
# Generous next to an arm's 200 ms because a chassis at 0.4 m/s travels 12 cm in
# this window, and because the upstream is a perception pipeline whose frame
# cadence is lumpier than a policy's.
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 500

# How long each velocity stays in force on the robot's own controller, s.
#
# Not `Move(..., True)`: in the H2 `LocoClient` R1 loads, that sends
# `duration=864000` — ten days. The watchdog's StopMove is then the *only* thing
# that ever stops the chassis, and a StopMove lost to an RPC timeout, a wedged
# proxy or a dead driver process leaves the robot walking at the last velocity
# with nothing on either side left to end it. A bounded duration makes the
# controller itself the backstop: the stream renews it every command, and
# silence stops the robot within this window even if no stop ever arrives.
#
# The SDK's non-continuous Move duration is an absolute ceiling. For a Navi
# frame, the earlier command or observation expiry caps it again just before
# sending, including time spent queued at RpcProxy.
COMMAND_LEASE_S = 1.0
# Conservative admission floor, not a claim about the R1 firmware. Never
# round a shorter request up: the command and observation deadlines win.
MIN_SERVO_LEASE_S = 0.15

# FSM 811 — loco_mode. Anything else and the robot is on the ground, lying down,
# or mid-transition.
STANDING_FSM = 811

# How long an FSM reading stays good for. See `_posture_problem`.
FSM_CACHE_S = 0.2

AXIS_NAMES = ["vx", "vy", "vz", "wx", "wy", "wz"]
DOF = 6


def build_descriptor(expected_hz: float = DEFAULT_EXPECTED_HZ) -> dict:
    return {
        "control_interface": "motus.control/1",
        "mode": "twist",
        "dof": DOF,
        "joint_names": list(AXIS_NAMES),
        "units": {"linear": "m/s", "angular": "rad/s", "time": "s"},
        "limits": {
            "zero_immediate": True,
            "lower": [-VX_LIMIT, -VY_LIMIT, 0.0, 0.0, 0.0, -WZ_LIMIT],
            "upper": [VX_LIMIT, VY_LIMIT, 0.0, 0.0, 0.0, WZ_LIMIT],
            # Acceleration, not velocity — see the module docstring. Never finer
            # than the deadband on the same axis; see `_step_limit`.
            "max_delta_per_step": [_step_limit(VX_ACCEL, MIN_VX),
                                   _step_limit(VY_ACCEL, MIN_VY),
                                   PINNED_ACCEL, PINNED_ACCEL, PINNED_ACCEL,
                                   _step_limit(WZ_ACCEL, MIN_WZ)],
            # The deadband, per axis, **standing still**. 0 means "no
            # threshold on this axis". Consumers should either command 0 or at
            # least this much — see MIN_VX above.
            "min_magnitude": [MIN_VX, MIN_VY, 0.0, 0.0, 0.0, MIN_WZ],
            # ...and the same thing while translation is already under way,
            # which on a legged robot is a different number entirely. See
            # MIN_WZ_MOVING.
            "min_magnitude_moving": [MIN_VX, MIN_VY, 0.0, 0.0, 0.0,
                                     MIN_WZ_MOVING],
            # no max_velocity: it would be jerk here, and a declared limit
            # nobody can interpret is worse than an absent one.
        },
        "groups": [
            {"name": "base_linear", "offset": 0, "count": 3, "unit": "m/s", "resource": "base"},
            {"name": "base_angular", "offset": 3, "count": 3, "unit": "rad/s", "resource": "base"},
        ],
        "frame": "base_link",
        "rate": {
            "max_hz": MAX_HZ,
            "expected_hz": expected_hz,
            "watchdog_ms": WATCHDOG_MS,
            "max_obs_age_ms": MAX_OBS_AGE_MS,
        },
        # The chassis reports no force-torque. Declared null rather than omitted
        # so the absent protection is visible; parse_descriptor requires it.
        "force_torque": None,
        # What this robot will hit things with. See FOOTPRINT_HALF_WIDTH.
        "footprint": {
            "shape": "box",
            "half_width": FOOTPRINT_HALF_WIDTH,
            # Derived envelope, not another measurement on the datasheet.
            "half_length": max(FOOTPRINT_FRONT, FOOTPRINT_REAR),
            "front": FOOTPRINT_FRONT,
            "rear": FOOTPRINT_REAR,
            "height": FOOTPRINT_HEIGHT,
            # "vendor-spec" | "measured" | "estimate". Provenance matters here:
            # this box is off a datasheet, not off this robot with a tape
            # measure, and it says nothing about where the arms are.
            "source": "vendor-spec",
            "arms": "at-rest",
        },
    }


def _single_topic(args):
    if not isinstance(args, dict):
        return ""
    topics = args.get("input_topics", [])
    if not isinstance(topics, list) or len(topics) > 1:
        return ""
    names = ([args["input_topic"]] if "input_topic" in args else []) + topics
    if any(not isinstance(name, str) or not name.strip() for name in names):
        return ""
    unique = {name.strip() for name in names}
    return unique.pop() if len(unique) == 1 else ""


def _lease_end_ms(command):
    """Earlier Unix deadline on a packet already screened by ControlSink."""
    return min(command["stamp_ms"] + command["ttl_ms"],
               command["obs_stamp_ms"] + MAX_OBS_AGE_MS)


def _base_target(block, source):
    """A group or descriptor echo may also declare its own target."""
    if not isinstance(block, dict):
        return False
    header = block.get("header", {})
    return (block.get("source", source) == source
            and block.get("format", "control/velocity") == "control/velocity"
            and block.get("resource", "base") == "base"
            and block.get("x-resource", "base") in ("base", ["base"])
            and block.get("frame", "base_link") == "base_link"
            and block.get("frame_id", "base_link") == "base_link"
            and isinstance(header, dict)
            and header.get("frame_id", "base_link") == "base_link")


def _wire_problem(command, source):
    """Check the configured producer and any explicit coordinate metadata."""
    if not isinstance(command, dict) or command.get("gripper") is not None:
        return "只接受底盘 twist 对象"
    sender = command.get("source")
    if sender != source:
        return "来源不匹配，请核对底盘输出及 velocity_source"
    contract = command.get("control_interface", {})
    if (not isinstance(contract, dict)
            or contract.get("control_interface", "motus.control/1") != "motus.control/1"
            or any(spec.get("joint_names", AXIS_NAMES) != AXIS_NAMES
                   or spec.get("mode", "twist") != "twist"
                   or spec.get("dof", DOF) != DOF
                   for spec in (command, contract))):
        return "底盘只接受 base_link 坐标系的标准 twist 轴序"
    for spec in (command, contract):
        groups = spec.get("groups", [])
        if (not _base_target(spec, source)
                or not isinstance(groups, list)
                or any(not _base_target(group, source) for group in groups)):
            return "底盘只接受 base 资源、base_link 坐标系的 control/velocity 指令"
        units = spec.get("units", {})
        if (not isinstance(units, dict) or units.get("linear", "m/s") != "m/s"
                or units.get("angular", "rad/s") != "rad/s" or units.get("time", "s") != "s"):
            return "底盘仅接受 m/s、rad/s 和 s"
    seq = command.get("seq")
    if type(seq) is not int or seq < 0 or seq.bit_length() > 1023:
        return "无效序号"
    return ""


class LocoServoPlugin:
    """One card, one input topic, one sink, one `SetVelocity` call per command."""

    PREFIX = "locoservo"      # no underscore — dispatch routes on partition("_")

    def __init__(self, plugin_config: dict, namespace: str, executor,
                 loco_client, loco_plugin=None):
        self._ns = namespace
        self._executor = executor
        self._client = loco_client
        self._loco = loco_plugin
        config = plugin_config or {}
        for key in self._TOGGLES:
            if key in config and not isinstance(config[key], bool):
                raise ValueError(f"loco_servo.{key} 必须是布尔值")

        self._expected_hz = float(config.get("expected_hz", DEFAULT_EXPECTED_HZ))
        if not 0 < self._expected_hz <= MAX_HZ:
            raise ValueError(f"loco_servo.expected_hz must be in (0, {MAX_HZ}]")
        # r1_sz once showed applied=33, refused=0 on an unmoving dry run.
        # Keep dry_run visible in both info and the downstream descriptor.
        self._default_dry = self._dry_run = config.get("dry_run", True)
        # Core's head stream also carries six twist values, often without an
        # interface echo. Bind one expected producer even on the first frame.
        self._source_defaulted = "velocity_source" not in config
        self._expected_source = config.get("velocity_source", DEFAULT_VELOCITY_SOURCE)
        if (not isinstance(self._expected_source, str) or not self._expected_source
                or self._expected_source.strip() != self._expected_source):
            raise ValueError("loco_servo.velocity_source 必须是非空字符串")
        # Whether a command requires the robot to be standing. Checked per
        # command rather than at start — see `_posture_problem`. Configurable
        # only because a bench with no chassis attached cannot reach FSM 811.
        self._require_standing = bool(config.get("require_standing", True))
        # Turn in place only: vx and vy are zeroed before they reach the SDK.
        #
        # A deliberate restriction of the robot, not a rejection of the policy —
        # which is why it clamps rather than refusing. Pinning vx/vy in the
        # descriptor instead would make `ControlSink` reject the *whole*
        # command whenever the policy asked to move forward, taking the yaw
        # with it, so the robot would not even turn. The point of this switch is
        # that it still turns.
        #
        # It is loud on purpose: a card that quietly drops two thirds of every
        # command is exactly the failure this file keeps warning about.
        # Off for the same reason: a chassis that silently drops two thirds of
        # every command is harder to diagnose than one that does what it was
        # told.
        self._rotate_only = bool(config.get("rotate_only", False))
        self._suppressed = 0

        self._descriptor_raw = build_descriptor(self._expected_hz)
        self._descriptor = parse_descriptor(self._descriptor_raw)

        # One writer for an explicit chassis command and a servo RPC. The
        # stateful sink also requires serialization of submit/tick/rebase.
        self._lock = getattr(loco_plugin, "base_lock", None) or threading.RLock()
        self._shutdown = False
        self._stop_fault = False
        # A nonzero servo write was acknowledged and has no confirmed brake.
        # This is command ownership, never a measurement of chassis motion.
        self._active = False
        self._since_ms = 0
        self._lease_end_ms = 0
        self._epoch = 0
        self._source = ""
        self._last_seq = None
        self._last_stamp = 0
        self._restart_pending = False
        self._command = None
        self._apply_error = ""
        self._rebase_pending = False
        self._last_twist = None
        self._sink = None
        self._sub_node = None
        self._ticker = None
        self._input_topic = ""
        self._running = False
        self._paused = False
        self._last_command = None
        self._applied = 0
        self._holds = 0
        self._refused = 0
        self._sdk_errors = 0
        self._last_ret = 0
        # StopMove the robot did not confirm. Counted apart from `sdk_errors`,
        # which resets on the next accepted command: a lost stop is the one SDK
        # failure an operator has to be able to see after the stream recovers.
        self._stop_failures = 0
        self._last_stop_ret = 0
        self._last_cleanup_error = ""
        self._fsm_problem = ""
        # -inf rather than 0: the first command must actually read the FSM.
        self._fsm_checked_at = float("-inf")

        if loco_plugin is not None and hasattr(loco_plugin, "attach_servo"):
            # Lets `loco.move` pause this card before it touches the chassis.
            loco_plugin.attach_servo(self)

    # ── tool ─────────────────────────────────────────────────────────────────

    def get_tool(self) -> dict:
        return {
            "name": "loco_servo",
            "type": "actuator",
            "multiInstance": False,
            "description": (
                "R1 底盘的连续速度控制：订阅一路 motus.control/1 twist 指令流"
                f"（6 维，≤{self._expected_hz:g} Hz）驱动底盘。"
                "普通走动用 loco 的 move，这张卡片是给导航/执行模型用的。"
            ),
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string",
                               "enum": ["start", "stop", "pause", "resume", "info"]},
                    "input_topic": {"type": "string",
                                    "description": "control/velocity 指令流话题"},
                },
                "required": ["action"],
                # `start`/`stop` are absent on purpose: agent-core expands each
                # entry into an LLM-callable function, and this card's `start`
                # needs an input topic the model does not have. A model that
                # stopped it could not start it again.
                "x-action-params": {
                    "pause": {"params": [],
                              "description": "立即停止底盘并保持订阅；resume 可继续"},
                    "resume": {"params": [], "description": "继续执行"},
                },
                "x-hooks": {"on_interrupt_motion": {"action": "pause"},
                            "on_interrupt_all": {"action": "pause"}},
                "x-is-dangerous": True,
                "x-resource": ["base"],
            },
            "topic_in": [{"format": "control/velocity",
                          "desc": "motus.control/1 twist，6 维 [vx,vy,vz,wx,wy,wz]"}],
            # Three switches that decide **how much of a command reaches the
            # motors**, and until now they existed only in `config.yaml` — so
            # changing one meant editing a file inside a container and
            # restarting the bundle. That is the wrong shape for these in
            # particular: `dry_run` is the thing an operator reaches for when a
            # policy is about to be tried on a real robot for the first time,
            # and it has to be reachable in the second before that happens, not
            # after a redeploy.
            #
            "configSchema": {
                "type": "object",
                "properties": {
                    "dry_run": {
                        "type": "boolean",
                        "default": self._default_dry,
                        "description": "空跑：照常接收、读取姿态、检查、计数，不发送运动指令。"
                                       "机器人不会动。第一次在真机上试一个新策略时"
                                       "先打开它，看它想发什么",
                    },
                    "rotate_only": {
                        "type": "boolean",
                        "default": False,
                        "description": "只转不走：vx / vy 在到达 SDK 前被清零，"
                                       "保留 vyaw。场地窄或只想验转向时用",
                    },
                    "require_standing": {
                        "type": "boolean",
                        "default": True,
                        "description": "空跑也检查站立。只在无底盘台架空跑时考虑关闭，"
                                       "实控始终要求站立。",
                    },
                },
            },
        }

    def dispatch(self, action: str, args: dict):
        with self._lock:
            return self._dispatch(action, args)

    def _dispatch(self, action: str, args: dict):
        if action == "config":
            return self._config(args)
        if action == "start":
            return self._start(args)
        if action == "stop":
            return self._stop()
        if action == "pause":
            return self._halt(True)
        if action == "resume":
            return self._halt(False)
        if action == "info":
            return self._info()
        return None

    # `configSchema` fields, and the only keys `config` is allowed to touch.
    # Named rather than "whatever arrived": `config` and `start` share an
    # argument dict on this card, so an unfiltered assignment would let a stray
    # `input_topic` or `action` become an attribute.
    _TOGGLES = ("dry_run", "rotate_only", "require_standing")

    @property
    def stop_fault(self):
        return self._stop_fault

    def _fault_reply(self):
        return {"ok": False, "state": "error", "code": "STOP_UNCONFIRMED",
                "message": "停车未确认，禁止恢复。请检查现场并手动执行 stop。",
                "last_stop_ret": self._last_stop_ret}

    def _toggle_error(self, args):
        if not isinstance(args, dict):
            return {"ok": False, "state": "error", "message": "配置必须是对象"}
        for name in self._TOGGLES:
            if name in args and not isinstance(args[name], bool):
                return {"ok": False, "state": "error", "message": f"{name} 必须是布尔值"}
        if self._stop_fault:
            return self._fault_reply()
        return None

    def _config(self, args):
        error = self._toggle_error(args)
        if error:
            return error
        changed = {k: args[k] for k in self._TOGGLES
                   if k in args and args[k] != getattr(self, "_" + k)}
        if changed:
            # dispatch and _on_message share the chassis lock. A pending write
            # finishes first, and an unconfirmed write already requests a brake
            # in _apply. _toggle_error rejects any resulting brake fault.
            if self._active and not self._hold():
                return self._fault_reply()
            for key, value in changed.items():
                setattr(self, "_" + key, value)
            self._rearm(strict_after=True)
            print(f"[loco_servo] config changed: {changed}", flush=True)
        if self._stop_fault:
            return self._fault_reply()
        return {"ok": True, "state": self._info()["state"],
                **{key: getattr(self, f"_{key}") for key in self._TOGGLES}}

    def start(self):
        """Wiring the project is what activates the subscription."""
        pass

    def stop(self):
        with self._lock:
            self._shutdown = True
            self._stop()

    def _start(self, args):
        topic = _single_topic(args)
        if not topic:
            return {"state": "error", "message": "请在画布上仅连接一路 control/velocity"}
        # Old Navi head frames can be untagged, with a perfectly legal yaw.
        # Neither an explicit mount nor a remapped topic can make them safe.
        if self._expected_source.lower().rsplit("_", 1)[-1] == "head":
            return {"state": "error", "message": "底盘 velocity_source 不能指定头部来源"}
        if "head_cmd" in topic.lower().split("/"):
            return {"state": "error", "message": "底盘不能连接头部话题 head_cmd"}
        if self._shutdown:
            return {"state": "error", "message": "驱动正在关闭"}
        if self._stop_fault:
            return self._fault_reply()
        conflict = self._chassis_conflict()
        if conflict:
            return {"state": "error", "message": conflict}
        if self._executor is None:
            return {"state": "error", "message": "没有 ROS 上下文，无法订阅"}
        if self._running:
            return {"state": "error", "message": f"已经在运行（{self._input_topic}）"}
        error = self._toggle_error(args)
        if error:
            return error
        self._sink = ControlSink(
            self._descriptor, self._apply, on_watchdog=self._watchdog, on_abort=self._watchdog,
            require_observation=True, require_live_lease=True, hold_on_command_expiry=True,
            max_ttl_ms=WATCHDOG_MS, future_tolerance_ms=0, reject_raw_bounds=True,
        )
        previous = {key: getattr(self, "_" + key) for key in self._TOGGLES}
        try:
            self._open(topic)
            configured = self._config(args)
            if not isinstance(configured, dict) or configured.get("ok") is not True:
                reason = configured.get("message") if isinstance(configured, dict) else None
                raise RuntimeError(reason or "启动配置未确认")
            self._rearm(strict_after=bool(self._input_topic) or not self._dry_run)
        except Exception as exc:
            # Never leave a rejected start subscribed or let an interrupted
            # config silently arm the following start. Keep any fault latch.
            self._epoch += 1
            self._sink = None
            for key, value in previous.items():
                setattr(self, "_" + key, value)
            message = f"启动失败: {exc}"
            cleanup_error = self._detach()
            if cleanup_error:
                message += f"，订阅清理失败: {cleanup_error}"
            return {"ok": False, "state": "error", "message": message}
        self._input_topic = topic
        self._source = ""
        self._last_seq = None
        self._restart_pending = False
        self._last_stamp = 0
        self._running = True
        self._paused = False
        self._applied = self._holds = 0
        if self._source_defaulted:
            print(f"[loco_servo] velocity_source omitted, expecting {self._expected_source}", flush=True)
        return {"state": "running", "input": topic, "dry_run": self._dry_run,
                "rotate_only": self._rotate_only, "control_interface": self._interface()}

    def _halt(self, halted):
        if self._stop_fault:
            return self._fault_reply()
        if not self._running:
            return {"state": "idle", "message": "卡片未在运行"}
        if not halted:
            conflict = self._chassis_conflict()
            if conflict:
                return {"state": "error", "message": conflict}
            if self._restart_pending:
                if self._sink.aborted:
                    return {"state": "error", "message": "控制器已中止，禁止恢复"}
                # A restart frame only requests a pause. Only explicit resume
                # can open the new sequence, strictly after the resume instant.
                self._sink.reset()
                self._last_seq = None
                self._restart_pending = False
        if self._paused != halted:
            self._paused = halted
            if halted and not self._hold():
                return self._fault_reply()
            self._rearm(strict_after=not halted)
        return {"state": "paused" if halted else "running", "input": self._input_topic}

    def _stop(self):
        if not self._running and not self._stop_fault:
            return {"state": "idle"}
        # A subscription alone does not own the chassis. An uncertain write
        # already requested a brake in _apply. Retry if that brake failed,
        # even if the first write was never acknowledged.
        must_brake = self._active or self._stop_fault
        self._running = self._paused = False
        self._restart_pending = False
        self._sink = None
        self._epoch += 1
        if must_brake and self._hold(recover_fault=self._stop_fault):
            self._stop_fault = False
        elif self._dry_run:
            self._last_twist = [0., 0., 0.]
        cleanup_error = self._detach()
        result = self._fault_reply() if self._stop_fault else {"state": "idle"}
        if cleanup_error:
            result["cleanup_error"] = cleanup_error
        return result

    def _info(self):
        with self._lock:
            loco_fault = getattr(self._loco, "stop_unconfirmed", False) is True
            return {
                "state": ("error" if self._stop_fault or loco_fault else
                          "running" if self._running and not self._paused else
                          "paused" if self._running else "idle"),
                "input": self._input_topic,
                "dry_run": self._dry_run,
                # Visible, always — an operator looking at a robot that only
                # spins needs this on the same screen as the command values.
                "rotate_only": self._rotate_only,
                # Reported for the same reason as the other two: all three are
                # now operator-settable at runtime, so "what is this card
                # actually enforcing right now" must be readable from `info`
                # rather than inferred from config.yaml.
                "require_standing": self._require_standing,
                "standing_check_active": not self._dry_run or self._require_standing,
                "suppressed_translations": self._suppressed,
                "applied": self._applied,
                "holds": self._holds,
                "refused": self._refused,
                # Rejections from the SDK. A different fact from `refused`,
                # which is us declining to send: this one is "sent, and the
                # robot would not take it".
                "sdk_errors": self._sdk_errors,
                "last_ret": self._last_ret,
                "stop_failures": self._stop_failures,
                "stop_fault": self._stop_fault,
                "loco_stop_unconfirmed": loco_fault,
                "last_cleanup_error": self._last_cleanup_error,
                "source": self._source,
                "velocity_source": self._expected_source,
                "velocity_source_defaulted": self._source_defaulted,
                "restart_pending": self._restart_pending,
                "sink": self._sink.stats() if self._sink else None,
                "last_twist": self._last_twist,
                "last_stop_ret": self._last_stop_ret,
                "command_lease_s": COMMAND_LEASE_S,
                "minimum_lease_s": MIN_SERVO_LEASE_S,
                "posture_problem": ("台架空跑跳过站立检查，姿态未核实"
                                    if self._dry_run and not self._require_standing
                                    else self._fsm_problem),
                "last": self._last_command,
                "control_interface": self._interface(),
            }

    def _interface(self) -> dict:
        """The descriptor, plus whether this chassis is currently a no-op.

        `dry_run` and `rotate_only` ride along because the card upstream has no
        other way to find out. A policy whose commands are being swallowed looks
        exactly like one that is working — same verdicts, same counters, same
        silence — and the upstream card's `degraded` list is the only place that
        difference can reach an operator.
        """
        out = dict(self._descriptor_raw)
        if self._dry_run:
            out["dry_run"] = True
        if self._rotate_only:
            out["rotate_only"] = True
        return out

    # ── arbitration with the call-shaped card ────────────────────────────────

    def _chassis_conflict(self) -> str:
        """Refuse to start while `loco` is driving the same chassis.

        Starting anyway produces two sources writing velocities at different rates,
        which reads on the robot as a stutter and in the logs as nothing at all.
        """
        if self._loco is None:
            return ""
        try:
            if getattr(self._loco, "stop_unconfirmed", False) is True:
                return "普通底盘控制停车未确认，请检查现场并手动执行 loco.stop_move"
            if self._loco.is_moving() is False:
                return ""
        except Exception:
            return "底盘控制权不可读"
        return "显式运动或姿态切换占用底盘，请等待结束或先调用 loco.stop_move"

    def _posture_problem(self) -> str:
        """Why this chassis must not be driven right now, or "".

        **Checked per command, not at start.** Starting is a wiring event: a
        project comes up when someone opens the canvas, and the robot is very
        often lying down at that moment. Refusing to start then blocks the whole
        canvas — every other card with it — over a posture that says nothing
        about whether the wiring is right. It was also, in practice, simply
        wrong about the future: by the time a command arrives the robot may well
        have stood up, and by the time it *has* started the robot may have lain
        down again. Only the moment of the command can answer this.

        Cached, because at `expected_hz` an RPC per command would put a
        round-trip to the robot's own controller in the path of every velocity.
        A transition can still go unnoticed during the cache interval; do not
        describe a successful read as evidence of settled motion.
        """
        if self._dry_run and not self._require_standing:
            self._fsm_problem = ""
            return ""

        # A float subtraction can round exactly 200 ms down, reusing the
        # previous posture for a third frame at 10 Hz.
        now = time.monotonic_ns()
        if now - self._fsm_checked_at < int(FSM_CACHE_S * 1_000_000_000):
            return self._fsm_problem

        self._fsm_checked_at = now
        try:
            if hasattr(type(self._client), "GetFsmIdForServo"):
                code, fsm = self._client.GetFsmIdForServo()
            else:
                code, fsm = self._client.GetFsmId()
        except Exception as exc:                              # noqa: BLE001
            self._fsm_problem = f"读不到 FSM 状态（{exc}）"
        else:
            if type(code) is not int or code != 0:
                # Acting on a failed read is how a "safe" call becomes a fall —
                # the same rule `switch_mode` already follows.
                self._fsm_problem = f"读不到 FSM 状态（code={code}）"
            elif type(fsm) is not int or fsm != STANDING_FSM:
                self._fsm_problem = (
                    f"机器人当前 FSM={fsm}，不是 loco_mode({STANDING_FSM})，"
                    "不执行速度指令。请检查现场，不能自动执行 lie2standup")
            else:
                self._fsm_problem = ""
        return self._fsm_problem

    def pause_for_explicit_command(self, reason: str = "") -> bool:
        """Called by `loco` before it drives the chassis itself.

        A person or the LLM saying "move" outranks a policy that is streaming.
        Returns whether this card was actually running, so the caller can say so.
        """
        with self._lock:
            if not self._running or self._paused:
                return False
            self._paused = True
            # The explicit command may itself be queued or refused. Retire
            # the last live lease before handing the chassis to its caller.
            if self._active:
                self._hold()
            self._rearm()
        print(f"[loco_servo] paused by an explicit loco command{': ' + reason if reason else ''}",
              flush=True)
        return True

    # ── wiring ───────────────────────────────────────────────────────────────

    def _open(self, topic: str):
        from rclpy.node import Node
        from std_msgs.msg import String

        node = Node(f"r1_loco_servo_{abs(hash(topic)) % 100000}")
        owner = self._sink
        ticker = None
        try:
            node.create_subscription(String, topic, lambda m: self._on_message(m, owner), 1)
            ticker = node.create_timer(0.02, lambda: self._tick(owner))
            self._executor.add_node(node)
        except Exception:
            self._close(node, ticker)
            raise
        self._sub_node, self._ticker = node, ticker

    def _detach(self):
        # The old callbacks have already lost their sink. A ROS teardown
        # failure must not hide a failed brake or skip the next plugin's stop.
        node, ticker = self._sub_node, self._ticker
        self._sub_node = self._ticker = None
        if node is None:
            return ""
        try:
            self._close(node, ticker)
            self._last_cleanup_error = ""
        except Exception as exc:
            self._last_cleanup_error = f"{type(exc).__name__}: {exc}"
            print(f"[loco_servo] ROS teardown failed: {self._last_cleanup_error}", flush=True)
        return self._last_cleanup_error

    def _close(self, node, ticker):
        try:
            if ticker is not None:
                node.destroy_timer(ticker)
        finally:
            try:
                self._executor.remove_node(node)
            finally:
                node.destroy_node()

    def _rearm(self, *, strict_after=False, expired_at_ms=None):
        self._epoch += 1
        # A packet queued just before a handover can share its Unix millisecond.
        # Never authorize it, even if the callback runs after the mode switch.
        now = int(time.time() * 1000)
        if expired_at_ms is not None:
            # A fresh packet may itself trigger expiry. Brake first, but the
            # end of the previous lease, not the end of StopMove, is the floor.
            floor = expired_at_ms
        else:
            floor = max(now, self._last_stamp) + 1 if strict_after else now
        self._since_ms = max(self._since_ms, floor)
        self._lease_end_ms = 0
        if not self._active and not self._stop_fault:
            self._last_twist = [0., 0., 0.]
        self._fsm_checked_at = float("-inf")
        self._fsm_problem = "等待下一帧核实姿态"
        if self._sink is not None:
            self._sink.rearm(min_stamp_ms=self._since_ms)
            self._sink.rebase((0.,) * DOF)
            self._rebase_pending = False

    def _on_message(self, message, owner=None):
        epoch = self._epoch
        with self._lock:
            sink = self._sink
            if (not self._running or self._paused or sink is None or self._stop_fault
                    or self._epoch != epoch or (owner is not None and owner is not sink)):
                return
            try:
                command = json.loads(message.data)
            except (ValueError, TypeError, RecursionError):
                command = None
            problem = _wire_problem(command, self._expected_source)
            if problem:
                self._reject(problem)
                return
            # A new frame can win the race with the 20 ms timer. Retire the
            # previous lease before submit can overwrite its deadline.
            sink.tick()
            if self._paused or self._stop_fault:
                return
            if (self._last_seq is not None and command["seq"] < self._last_seq
                    and type(command.get("stamp_ms")) in (float, int)
                    and command["stamp_ms"] > self._last_stamp):
                # Quarantine a possible producer restart before submit. Count
                # only the original rejection. validate never consumes a seq,
                # including the synthetic one used to check all other fields.
                rejected = sink.validate(command, record_rejection=True)
                if sink.validate({**command, "seq": self._last_seq + 1}) is None:
                    self._last_stamp = command["stamp_ms"]
                    self._paused = self._restart_pending = True
                    self._reject("序号回退，疑似上游重启。请核对接线和现场后手动恢复")
                    print("[loco_servo] source sequence restarted; explicit resume required", flush=True)
                else:
                    self._reject(rejected.reason if rejected else "无效重启帧")
                return
            if self._rebase_pending:
                sink.rebase((0.,) * DOF)
                self._rebase_pending = False
            self._apply_error = ""
            self._command = command
            try:
                outcome = sink.submit(command)
            finally:
                self._command = None
            if outcome.applied:
                self._last_seq = command["seq"]
                self._last_stamp = max(self._last_stamp, command["stamp_ms"])
            if not outcome.applied or self._apply_error:
                self._reject(self._apply_error or outcome.reason)
                return
            self._lease_end_ms = (_lease_end_ms(command) if any(command["values"])
                                  else command["stamp_ms"] + WATCHDOG_MS)
            self._source = command["source"]
            self._last_command = {"verdict": outcome.verdict.name, "reason": outcome.reason,
                                  "at": time.time(), "seq": command["seq"]}

    def _reject(self, reason):
        self._record_refusal(reason)
        self._last_command = {"verdict": "REFUSED", "reason": reason, "at": time.time()}
        if self._dry_run:
            self._last_twist = [0., 0., 0.]
        elif self._active and not self._stop_fault:
            self._hold()
        # A bare submit without command context can reject inside _apply.
        # submit still records its requested values on return, so rebase
        # outside it, before the next callback can use that slew baseline.
        self._rebase_pending = True

    def _record_refusal(self, reason):
        self._refused += 1
        if self._refused == 1 or self._refused % 100 == 0:
            print(f"[loco_servo] refused ({self._refused}): {reason}", flush=True)

    def _tick(self, owner=None):
        with self._lock:
            sink = self._sink
            if (self._running and not self._paused and sink is not None
                    and (owner is None or owner is sink)):
                sink.tick()

    def _watchdog(self, *_args):
        if self._active and not self._stop_fault:
            self._hold()
        self._rearm(expired_at_ms=self._lease_end_ms)

    def _apply(self, values, _gripper=None):
        if self._stop_fault or self._paused or self._shutdown:
            self._apply_error = "底盘已暂停或停车未确认"
            return
        cmd = self._command
        if cmd is None:
            self._apply_error = "缺少已校验的速度指令和有效期"
            self._reject(self._apply_error)
            return
        vx, vy, wz = values[0], values[1], values[5]
        if self._rotate_only and (vx or vy):
            self._suppressed += 1
            vx = vy = 0.
        if not self._dry_run and not (vx or vy or wz):
            self._hold()
            return
        check_started = time.monotonic()
        problem = self._chassis_conflict() or self._posture_problem()
        if problem:
            self._apply_error = problem
            return

        # Reading FSM and waiting on the shared RPC queue both cost time. Carry
        # the remaining command/observation lease through to the SDK process.
        now = time.time() * 1000
        left = _lease_end_ms(cmd) - now
        if now < max(cmd["stamp_ms"], cmd["obs_stamp_ms"]):
            self._apply_error = "检查期间时钟回退，拒绝下发"
            return
        if left < MIN_SERVO_LEASE_S * 1000:
            check_ms = (time.monotonic() - check_started) * 1000
            self._apply_error = (f"指令或观测剩余有效期 {left:.1f} ms，"
                                 f"要求至少 {MIN_SERVO_LEASE_S * 1000:g} ms，"
                                 f"控制权及姿态检查耗时 {check_ms:.1f} ms")
            return
        deadline = time.monotonic() + left / 1000
        if self._dry_run:
            self._refused = 0
            self._applied += 1
            self._last_twist = [vx, vy, wz]
            return
        duration = min(COMMAND_LEASE_S, left / 1000)
        args = (vx, vy, wz, duration)
        try:
            if hasattr(type(self._client), "SetVelocityBefore"):
                ret = self._client.SetVelocityBefore(
                    *args, deadline=deadline, minimum=MIN_SERVO_LEASE_S)
            else:
                ret = self._client.SetVelocity(*args)
        except Exception:
            ret = None
        self._last_ret = ret
        if type(ret) is not int or ret != 0:
            self._sdk_errors += 1
            self._apply_error = f"SetVelocity 未确认，ret={ret}"
            self._hold()
            return
        self._sdk_errors = self._refused = 0
        self._active = True
        self._last_twist = [vx, vy, wz]
        self._applied += 1

    def _hold(self, *_args, recover_fault=False):
        self._holds += 1
        if self._dry_run and not recover_fault:
            self._last_twist = [0., 0., 0.]
            return True
        try:
            # Only an explicit stop after a latched fault gets the ordinary
            # StopMove budget. Never retry a streaming brake or a shutdown.
            if recover_fault and not self._shutdown:
                ret = self._client.StopMove()
            elif hasattr(type(self._client), "StopMoveForServo"):
                ret = self._client.StopMoveForServo()
            else:
                ret = self._client.StopMove()
        except Exception:
            ret = None
        self._last_stop_ret = ret
        if type(ret) is int and ret == 0:
            self._last_twist = [0., 0., 0.]
            self._active = False
            return True
        self._stop_failures += 1
        self._stop_fault = True
        self._paused = self._running
        self._apply_error = f"StopMove 未确认，ret={ret}"
        print(f"[loco_servo] {self._apply_error} ({self._stop_failures})", flush=True)
        return False
