"""Head-only WebSocket transport. Arm, waist and teaching retain their own RPC contracts."""

import asyncio
import time

from .inex_sdk_rpc import InexRpcError
from .joint_controller import LEASE_RELEASE_TIMEOUT_S, PLAN, RPC_REPLY_TIMEOUT_S, TOPICS


def owns_lease(status):
    """Only a direct status response can positively confirm head ownership."""
    return status.get("mine") is True and status.get("held") is True


def checked_result(method, response):
    error = response.get("error")
    if error is not None:
        code = error.get("code") if isinstance(error, dict) else None
        suffix = f" (code {code})" if type(code) is int else ""
        raise InexRpcError(f"iNex rejected {method}{suffix}")
    result = response.get("result")
    if not isinstance(result, dict):
        raise InexRpcError(f"Invalid iNex reply to {method}")
    for field in ("status", "error_code", "reject_reason"):
        if field in result and (type(result[field]) is not int or result[field] != 0):
            raise InexRpcError(f"iNex rejected {method} ({field})")
    has_status = "status" in result or "error_code" in result
    # Power uses CodeRep.code. head_limits validates the two axes and bounds
    # on a data-only reply to the read-only soft-limit query.
    if method == "robot/power_on":
        code = result.get("code")
        if type(code) is not int:
            raise InexRpcError("iNex 上电回执缺少有效的整数 code，未确认上电，请在 HMI 核对")
        if code != 0:
            raise InexRpcError(f"iNex 上电失败 (iNex code {code})")
    elif method in ("robot/halt", "robot/start_joint_waypoint_path") and not has_status:
        # Older HMIs return MotionRep only. A halt can be acknowledged
        # while braking, so the caller still checks post-brake feedback.
        allowed = {(0, 0), (0, 1), (1, 1)} if method == "robot/halt" else {(1, 1)}
        if (result.keys() != {"motion_mode", "motion_active"}
                or any(type(value) is not int for value in result.values())
                or (result["motion_mode"], result["motion_active"]) not in allowed):
            raise InexRpcError(f"Unexpected iNex {method} motion acknowledgement")
    elif (method != "robot/get_soft_limits" and method.startswith(("robot/", "plan/"))
          and not has_status):
        fields = ", ".join(sorted(result)[:12]) or "none"
        raise InexRpcError(f"iNex {method} did not acknowledge success (result fields: {fields})")
    if method != "session/heartbeat" and result.get("ok", True) is not True:
        raise InexRpcError(f"iNex rejected {method}")
    return result


class InexSocketSession:
    """Subclasses own socket lifetime, renewal cadence and motion-specific checks."""

    rpc_timeout = 3.0
    halt_timeout = None

    def __init__(self, socket, part):
        self.socket = socket
        self.part = part
        self.serial = 0
        self.pending = {}
        self.state = {}
        self.owned = False

    def control_transferred(self):
        self.owned = False
        raise RuntimeError("cannot verify iNex control lease: lease was lost")

    def topic_data(self, topic):
        return self.state[topic][1]

    def fresh(self, topics, since):
        return all(topic in self.state and self.state[topic][0] >= since for topic in topics)

    async def receive(self, timeout):
        """Poll feedback, allowing a subclass to renew control between frames."""
        await self._receive_frame(timeout)

    async def _receive_frame(self, timeout):
        if timeout <= 0:
            raise TimeoutError("waiting for iNex reply or feedback")
        message = await self.socket.receive_json(timeout=timeout)
        if not isinstance(message, dict):
            raise RuntimeError("invalid iNex message")
        method, data = message.get("method"), message.get("params")
        # Owner broadcasts may omit mine. Only explicit loss revokes control.
        if method == "session/control" and self.owned and isinstance(data, dict) and data.get("mine") is False:
            self.control_transferred()
        if method:
            if method in TOPICS and not isinstance(data, dict):
                raise RuntimeError(f"invalid iNex {method} feedback")
            if method == PLAN and any(key in data and not isinstance(data[key], dict)
                                      for key in ("body", "head", "left_arm", "right_arm")):
                raise RuntimeError("invalid iNex plan/status partition")
            if method in TOPICS:
                self.state[method] = (time.monotonic(), data)
        # A slow command can reply during an inline heartbeat. Preserve
        # the outer reply without starting a competing socket reader.
        request_id = message.get("id")
        if type(request_id) is int and request_id in self.pending:
            self.pending[request_id] = message

    async def rpc(self, method, params, timeout=None, *, check_feedback=None):
        timeout = self.rpc_timeout if timeout is None else timeout
        self.serial += 1
        request_id = self.serial
        deadline = time.monotonic() + timeout
        request = {"jsonrpc": "2.0", "id": request_id, "method": method, "params": params}
        # On Python 3.10 wait_for can swallow cancellation if the send
        # finishes in the same turn. The servo reader must exit before halt.
        writer = asyncio.create_task(self.socket.send_json(request))
        try:
            done, _ = await asyncio.wait({writer}, timeout=min(timeout, 1.0))
            if not done:
                raise TimeoutError(f"iNex send timeout during {method}")
            writer.result()
        except (asyncio.CancelledError, TimeoutError):
            writer.cancel()
            await asyncio.gather(writer, return_exceptions=True)
            raise
        self.pending[request_id] = None
        # Session RPCs cannot recursively renew the lease. Never delay a
        # halt reply behind a heartbeat either.
        receive = self._receive_frame if method.startswith("session/") or method == "robot/halt" else self.receive
        try:
            while self.pending[request_id] is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f"iNex timeout during {method}")
                await receive(remaining)
                if check_feedback is not None:
                    check_feedback()
            return checked_result(method, self.pending[request_id])
        finally:
            del self.pending[request_id]

    async def acquire_lease(self, name, *, timeout=None):
        reply = await self.rpc("session/acquire", {"name": name, "force": False}, timeout=timeout)
        if reply.get("mine") is not True:
            raise InexRpcError("iNex control is already owned")
        self.owned = True

    async def _heartbeat(self):
        reply = await self.rpc("session/heartbeat", {})
        if reply.get("mine") is False:
            self.control_transferred()
        if reply.get("ok", True) is not True:
            raise RuntimeError("iNex 控制权续期失败")
        acknowledged = (reply.get("mine") is True if "mine" in reply
                        else reply.get("ok") is True or reply.get("status") == 0)
        if not acknowledged:
            raise RuntimeError("无法确认 iNex 控制权")

    async def release_lease(self):
        if not self.owned:
            return
        # An expected control notification may precede the release reply.
        # Disconnect alone can leave an orphaned lease on the HMI.
        self.owned = False
        await self.rpc("session/release", {}, timeout=LEASE_RELEASE_TIMEOUT_S)
        status = await self.rpc("session/status", {}, timeout=RPC_REPLY_TIMEOUT_S)
        if status.get("mine") is not False:
            raise RuntimeError("cannot confirm iNex control lease was released")

    async def request_halt(self):
        if not self.owned:
            raise RuntimeError("iNex control lease is not held")
        await self.rpc("robot/halt", {"part": self.part, "brake_level": 0}, timeout=self.halt_timeout)
