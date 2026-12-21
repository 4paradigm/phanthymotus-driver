"""Native iNex RPCs for the four-axis body group."""

from dataclasses import dataclass
import math
import struct


class InexRpcError(RuntimeError):
    pass


_PLAN_HEADER = struct.Struct("<QI4x")
_PART_STATUS = struct.Struct("<6I2d")
_PLAN_SIZE = _PLAN_HEADER.size + 4 * _PART_STATUS.size
_PLAN_MOTION_REPLY = struct.Struct("<5Ii")
_BODY_PART = 0
_BODY_SLOT = 0


@dataclass(frozen=True)
class BodyPlanFeedback:
    sequence: int
    global_active: int
    mode: int
    planner_state: int
    last_fault: int
    waypoint_index: int
    waypoint_total: int


def decode_body_plan(raw):
    if len(raw) != _PLAN_SIZE:
        raise InexRpcError(f"plan/status: expected {_PLAN_SIZE} bytes, got {len(raw)}")
    sequence, active = _PLAN_HEADER.unpack_from(raw)
    part, mode, state, fault, index, total, elapsed, duration = _PART_STATUS.unpack_from(
        raw, _PLAN_HEADER.size + _BODY_SLOT * _PART_STATUS.size
    )
    if part != _BODY_PART or state not in range(5) or not all(
        math.isfinite(t) and t >= 0 for t in (elapsed, duration)
    ):
        raise InexRpcError("plan/status: invalid body feedback")
    return BodyPlanFeedback(sequence, active, mode, state, fault, index, total)


class InexBodyRpc:
    def __init__(self, client, wire):
        self._client = client
        self._motion_reply = struct.Struct(wire.FMT_MOTION_REP)
        self._load_reply = struct.Struct(wire.FMT_WP_LOAD_REP)
        self._part = struct.Struct(wire.FMT_PART)
        self._halt = struct.Struct(wire.FMT_HALT)
        self._start = struct.Struct(wire.FMT_START_WP)
        self._code_req = struct.Struct(wire.FMT_CODE_REQ)
        self._code_rep = struct.Struct(wire.FMT_CODE_REP)

    def _exchange(self, service, request, timeout_ms):
        try:
            rc, raw = self._client.call_rpc(service, request, timeout_ms)
        except Exception as exc:
            detail = str(exc) or type(exc).__name__
            raise InexRpcError(f"{service}: native SDK call failed ({detail})") from exc
        if type(rc) is not int or rc != 0:
            raise InexRpcError(f"{service}: native SDK transport rc={rc}")
        return raw

    def _call(self, service, request, layout, timeout_ms):
        raw = self._exchange(service, request, timeout_ms)
        try:
            return layout.unpack_from(raw)
        except (TypeError, struct.error) as exc:
            raise InexRpcError(f"{service}: invalid native SDK reply") from exc

    def power(self, group, on, timeout_ms=8000):
        service = "robot/power_on" if on else "robot/power_off"
        code = self._call(service, self._code_req.pack(0, group), self._code_rep, timeout_ms)[0]
        if code != 0:
            raise InexRpcError(f"{service}: controller rejected request (code={code})")

    def load_waypoints(self, request, timeout_ms=5000):
        status, reject = self._call("robot/load_joint_waypoints", request, self._load_reply, timeout_ms)
        if status != 0 or reject != 0:
            raise InexRpcError(f"robot/load_joint_waypoints: rejected (status={status}, reject={reject})")

    def start_waypoints(self, timeout_ms=5000):
        return self.motion("robot/start_joint_waypoint_path", self._start.pack(_BODY_PART, 0), timeout_ms)

    def halt(self, timeout_ms=5000):
        return self.motion("robot/halt", self._halt.pack(_BODY_PART, 0), timeout_ms)

    def cancel(self, timeout_ms=5000):
        request = self._part.pack(_BODY_PART)
        status, _, _, reject, mask, error = self._call(
            "plan/cancel", request, _PLAN_MOTION_REPLY, timeout_ms
        )
        if status or reject or error:
            raise InexRpcError(
                f"plan/cancel: rejected (status={status}, reject={reject}, "
                f"soft_limit_mask={mask:#x}, error_code={error})"
            )

    def query(self, timeout_ms=5000):
        return decode_body_plan(self._exchange("plan/query_status", self._part.pack(_BODY_PART), timeout_ms))

    _MOTION_SERVICES = ("robot/start_joint_waypoint_path", "robot/halt")

    def motion(self, service, request, timeout_ms):
        if service not in self._MOTION_SERVICES:
            raise InexRpcError(f"motion service not allowed: {service}")
        mode, active, status, reject, mask = self._call(service, request, self._motion_reply, timeout_ms)
        if status != 0 or reject != 0:
            raise InexRpcError(
                f"{service}: rejected (status={status}, reject={reject}, soft_limit_mask={mask:#x})"
            )
        if mode not in (0, 1, 2) or active not in (0, 1):
            raise InexRpcError(f"{service}: invalid controller motion state (mode={mode}, active={active})")
        return {"mode": mode, "motion_active": active}
