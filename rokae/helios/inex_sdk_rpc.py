"""Native iNex RPC acceptance, separate from feedback and motion completion."""

from dataclasses import dataclass
import math
import struct


class InexRpcError(RuntimeError):
    """An RPC failed, or its outcome could not be confirmed from its reply."""


@dataclass(frozen=True)
class MotionReply:
    mode: int
    active: bool


# PlanStatus is a native topic payload (aarch64); there are four equally
# aligned PartPlanStatus records after the header's trailing alignment pad.
_PLAN_HEADER = struct.Struct("<QI4x")
_PART_STATUS = struct.Struct("<6I2d")
_PLAN_SIZE = _PLAN_HEADER.size + 4 * _PART_STATUS.size
_PLAN_MOTION_REPLY = struct.Struct("<5Ii")
#: iNex part IDs and their PlanStatus slots. "body" is the four-axis waist group
#: (leg lift j1..j3, waist yaw j4); slot 1 is the head.
PART_IDS = {"body": 0, "left": 1, "right": 2}
#: Joint count per part. joint_controller and inex_sdk_worker both read this.
PART_AXES = {"body": 4, "left": 7, "right": 7}
# PlanStatus includes the head. Keep it out of the command-side PART_IDS.
HEAD_MOTION_PART = 3
_PLAN_SLOTS = {"body": 0, "head": 1, "left": 2, "right": 3}


@dataclass(frozen=True)
class PlanFeedback:
    sequence: int
    global_active: int
    mode: int
    planner_state: int
    last_fault: int
    waypoint_index: int
    waypoint_total: int

    @property
    def queue_is_cleared(self):
        """Use only on feedback observed after an accepted cancel."""
        return self.planner_state == 0 and self.mode == 0 and self.waypoint_total == 0


def decode_plan_feedback(raw, side):
    """Decode one part from plan/status; waypoint_total is not a resume flag."""
    part_id = HEAD_MOTION_PART if side == "head" else InexSdkRpc.part_id(side)
    if len(raw) != _PLAN_SIZE:
        raise InexRpcError(f"plan/status: expected {_PLAN_SIZE} bytes, got {len(raw)}")
    sequence, active = _PLAN_HEADER.unpack_from(raw)
    part, mode, state, fault, index, total, elapsed, duration = _PART_STATUS.unpack_from(
        raw, _PLAN_HEADER.size + _PLAN_SLOTS[side] * _PART_STATUS.size
    )
    if part != part_id or state not in range(5) or not all(
        math.isfinite(t) and t >= 0 for t in (elapsed, duration)
    ):
        raise InexRpcError(f"plan/status: invalid {side} feedback")
    return PlanFeedback(sequence, active, mode, state, fault, index, total)


def decode_plan_motion_reply(raw):
    """Decode one exact PlanMotionRep frame. The caller checks acceptance."""
    try:
        return _PLAN_MOTION_REPLY.unpack(raw)
    except (TypeError, struct.error) as exc:
        raise InexRpcError("Invalid native PlanMotionRep frame") from exc


class InexSdkRpc:
    """RPCs with published native reply layouts; caller owns the SDK session.

    A returned reply only means acceptance. It does not assert standstill,
    arrival or an empty queue. Never retry a mutating RPC on missing feedback
    or a transport failure: the first request may already have taken effect.
    """

    def __init__(self, client, wire):
        self._client = client
        self._wire = wire
        self._motion_reply = struct.Struct(wire.FMT_MOTION_REP)
        self._load_reply = struct.Struct(wire.FMT_WP_LOAD_REP)
        self._part = struct.Struct(wire.FMT_PART)
        self._halt = struct.Struct(wire.FMT_HALT)
        self._start = struct.Struct(wire.FMT_START_WP)

    @staticmethod
    def part_id(side):
        if side not in PART_IDS:
            raise ValueError("side must be left, right or body")
        return PART_IDS[side]

    def start_waypoints(self, side, *, timeout_ms=5000):
        return self.motion("robot/start_joint_waypoint_path", self._start.pack(self.part_id(side), 0),
                           timeout_ms=timeout_ms)

    def resume_waypoints(self, side, *, timeout_ms=5000):
        return self.motion("robot/resume_joint_waypoint_path", self._part.pack(self.part_id(side)),
                           timeout_ms=timeout_ms)

    def halt(self, side, *, timeout_ms=5000):
        return self.motion("robot/halt", self._halt.pack(self.part_id(side), 0), timeout_ms=timeout_ms)

    def cancel_waypoints(self, side, *, timeout_ms=5000):
        """Check native cancel acceptance; confirm the queue in a later snapshot."""
        service = "plan/cancel"
        request = self._part.pack(self.part_id(side))
        status, _, _, reject, mask, error = self._call(service, request, _PLAN_MOTION_REPLY, timeout_ms)
        if status or reject or error:
            raise InexRpcError(
                f"{service}: controller rejected request (status={status}, reject={reject}, "
                f"soft_limit_mask={mask:#x}, error_code={error})"
            )

    def query_plan(self, side, *, timeout_ms=5000):
        service = "plan/query_status"
        request = self._part.pack(self.part_id(side))
        raw = self._exchange(service, request, timeout_ms)
        return decode_plan_feedback(raw, side)

    def power(self, on, group, *, timeout_ms=8000):
        """Switch one iNex power group; the caller confirms it from feedback."""
        service = "robot/power_on" if on else "robot/power_off"
        request = struct.pack(self._wire.FMT_CODE_REQ, 0, group)
        code = self._call(service, request, struct.Struct(self._wire.FMT_CODE_REP), timeout_ms)[0]
        if code != 0:
            raise InexRpcError(f"{service}: controller rejected request (code={code})")

    def _exchange(self, service, request, timeout_ms):
        try:
            rc, raw = self._client.call_rpc(service, request, timeout_ms)
        except Exception as exc:
            detail = str(exc) or type(exc).__name__
            raise InexRpcError(f"{service}: native SDK call failed ({detail}); outcome unconfirmed") from exc
        if type(rc) is not int or rc != 0:
            raise InexRpcError(f"{service}: native SDK transport rc={rc}; outcome unconfirmed")
        return raw

    def _call(self, service, request, layout, timeout_ms):
        raw = self._exchange(service, request, timeout_ms)
        try:
            return layout.unpack_from(raw)
        except (TypeError, struct.error) as exc:
            raise InexRpcError(f"{service}: invalid native SDK reply; outcome unconfirmed") from exc

    def load_waypoints(self, request, *, timeout_ms=5000):
        service = "robot/load_joint_waypoints"
        status, reject = self._call(service, request, self._load_reply, timeout_ms)
        if status != 0 or reject != 0:
            raise InexRpcError(f"{service}: controller rejected request (status={status}, reject={reject})")

    def motion(self, service, request, *, timeout_ms=5000):
        if service not in {"robot/start_joint_waypoint_path", "robot/resume_joint_waypoint_path", "robot/halt"}:
            raise ValueError(f"unsupported native motion reply: {service}")
        mode, active, status, reject, mask = self._call(service, request, self._motion_reply, timeout_ms)
        if status != 0 or reject != 0:
            raise InexRpcError(f"{service}: controller rejected request (status={status}, reject={reject}, soft_limit_mask={mask:#x})")
        if mode not in (0, 1, 2) or active not in (0, 1):
            raise InexRpcError(f"{service}: invalid controller motion state (mode={mode}, active={active})")
        return MotionReply(mode, bool(active))
