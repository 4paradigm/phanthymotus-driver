"""DH PGIA-140-80-W via the CRA controller's RS-485 port (TCP/IP V4.6.6 §2.5)."""

import re

from dobot_sdk.api.communication import Communication

if __package__:
    from .control import CommandRejected, parse_response
    from .model import resolve_model
else:
    from control import CommandRejected, parse_response
    from model import resolve_model


BAUDS = (9600, 19200, 38400, 57600, 115200)
FORMATS = ("8N1", "8E1", "8O1")
_WRITE_LIMITS = {0x0101: (20, 100), 0x0103: (0, 1000), 0x0104: (1, 100)}
_READABLE = set(_WRITE_LIMITS) | {0x0200, 0x0201, 0x0202, 0x0205, 0x0301}


class PGIAError(RuntimeError):
    """A failure safe to report without the controller address or raw replies."""


class PGIAWriteBlocked(PGIAError):
    """Local interlock failed before any register write was attempted."""


class PGIA:
    """One controller-created RTU master per operation. Never retry a write."""

    def __init__(self, control, station, baud, framing):
        if type(station) is not int or not 1 <= station <= 247:
            raise PGIAError("invalid PGIA station")
        if type(baud) is not int or baud not in BAUDS or framing not in FORMATS:
            raise PGIAError("invalid PGIA serial settings")
        self._control = control
        self._settings = (station, baud, framing[1], 8, 1)
        self._connection = None
        self._index = None
        self._monitoring = False

    def _check_controller(self, *, writing=False):
        feedback = self._control.feedback
        sample = feedback.snapshot()
        state = sample.get("data")
        if (not feedback.address or sample.get("controller_ip") != feedback.address
                or not sample.get("connected") or sample.get("stale") or state is None
                or sample.get("robot_type_code") != 113):
            raise PGIAError("fresh CR3A controller feedback is required")
        try:
            resolve_model(sample, feedback.model_name)
        except ValueError:
            raise PGIAError("controller model mismatch") from None
        if writing or self._monitoring:
            # Never take control, clear faults or enable the arm to move the fingers.
            blocked = ("error_status", "collision_state", "running_status", "drag_status",
                       "jog_status", "pause_cmd_flag", "run_queued_cmd", "arm_approach_state",
                       "j4_approach_state", "j5_approach_state", "j6_approach_state")
            if (state["robot_mode"] not in (4, 5) or any(state["brake_released"])
                    or any(state[k] for k in blocked)):
                raise PGIAError("PGIA motion requires a stationary, fault-free CR3A")

    def _request(self, name, *args):
        try:
            with self._control.gripper_channel(self._connection) as connection:
                self._connection = connection
                reply = getattr(Communication(connection), name)(*args)
                try:
                    value = parse_response(reply, name, expected_args=args)
                except CommandRejected as exc:
                    if name == "ModbusClose":
                        raise PGIAError(f"ModbusClose rejected with ErrorID={exc.code}, master release unknown") from None
                    raise
                # An unusable master handle or failed cleanup invalidates the
                # session. Never guess a handle or reuse the socket for it.
                if name == "ModbusRTUCreate" and not re.fullmatch("[0-4]", value):
                    raise PGIAError("invalid ModbusRTUCreate index, master release unknown")
                if name == "ModbusClose" and value:
                    raise PGIAError("invalid ModbusClose acknowledgement, master release unknown")
                return value
        except CommandRejected as exc:
            raise PGIAError(f"{name} rejected with ErrorID={exc.code}") from None
        except PGIAError:
            self._index = self._connection = None
            raise
        except Exception:
            # The shared channel discards an unsynchronised connection. Its
            # master index must not be used or closed on a different socket.
            self._index = self._connection = None
            raise PGIAError(f"invalid or missing Dashboard reply for {name}, master release unknown") from None

    def open(self):
        if self._index is not None:
            return
        self._check_controller()
        # Explicit parity is essential: Dobot defaults to E, PGIA to N.
        self._index = int(self._request("ModbusRTUCreate", *self._settings))
        self._monitoring = False

    def close(self):
        if self._index is None:
            return
        try:
            self._request("ModbusClose", self._index)
        finally:
            self._index = self._connection = None
            self._monitoring = False

    def read(self, address):
        if type(address) is not int or address not in _READABLE:
            raise PGIAError("unsupported PGIA read address")
        if self._index is None:
            raise PGIAError("PGIA master is closed")
        self._check_controller()
        value = self._request("GetHoldRegs", self._index, address, 1, "U16")
        if not re.fullmatch("[0-9]{1,5}", value) or int(value) > 65535:
            raise PGIAError("invalid PGIA U16 register")
        return int(value)

    def write(self, address, value):
        if type(address) is not int or address not in _WRITE_LIMITS:
            raise PGIAError("unsupported PGIA write address")
        low, high = _WRITE_LIMITS[address]
        if type(value) is not int or not low <= value <= high:
            raise PGIAError(f"invalid PGIA value for register 0x{address:04X}")
        if self._index is None:
            raise PGIAError("PGIA master is closed")
        try:
            self._check_controller(writing=True)
        except PGIAError as exc:
            raise PGIAWriteBlocked(str(exc)) from None
        # FC06 only. No fallback to SetHoldRegs (FC16) on an ambiguous failure.
        if self._request("SetSingleHoldReg", self._index, address, value):
            raise PGIAError("invalid SetSingleHoldReg acknowledgement")
        if address == 0x0103:
            self._monitoring = True
