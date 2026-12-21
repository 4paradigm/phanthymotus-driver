"""Body-specific iNex operations."""

import struct

from common.inex_sdk_rpc import InexRpcError, InexTransport, PlanFeedback as BodyPlanFeedback, decode_plan

BODY_PART = 0


def decode_body_plan(raw):
    return decode_plan(raw, BODY_PART)


class InexBodyRpc(InexTransport):
    def __init__(self, client, wire):
        super().__init__(client, wire)
        self._code_req = struct.Struct(wire.FMT_CODE_REQ)
        self._code_rep = struct.Struct(wire.FMT_CODE_REP)

    def power(self, group, on, timeout_ms=8000):
        service = "robot/power_on" if on else "robot/power_off"
        code = self._call(service, self._code_req.pack(0, group), self._code_rep, timeout_ms)[0]
        if code != 0:
            raise InexRpcError(f"{service}: controller rejected request (code={code})")

    def start_waypoints(self, timeout_ms=5000):
        return self.start_part(BODY_PART, timeout_ms=timeout_ms)
