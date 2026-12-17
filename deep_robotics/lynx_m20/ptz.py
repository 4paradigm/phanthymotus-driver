"""Opt-in M20 Pro PTZ actuator: device-timed pulses, bounded absolute positioning, fail-closed stop."""

from __future__ import annotations

import math
import threading
import time
from xml.etree import ElementTree as ET

from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.hikvision_client import Client, local_name, parse_xml, positive_id

AXES = ("pan", "tilt", "zoom")
ABS_AXES = {"pan": "azimuth", "tilt": "elevation", "zoom": "absoluteZoom"}
ALLOWED_MOTION_ARGS = frozenset((*AXES, "confirm", "duration_ms", "_tool_name", "instance_id"))
ABSOLUTE_DEADLINE_S = 2.0
ABSOLUTE_TOLERANCE = 0.1
STOP_LOCK_TIMEOUT_S = 3.0
MAX_PTZ_RESPONSE_BYTES = 65536


def response_ok(raw: bytes) -> None:
    root = parse_xml(raw, "ResponseStatus")
    fields: dict[str, str | None] = {}
    for child in root:
        name = local_name(child.tag)
        if name in fields:
            raise ValueError("duplicate response field")
        fields[name] = child.text
    sub = fields.get("subStatusCode", "ok")
    if fields.get("statusCode") not in ("0", "1") or not isinstance(sub, str) or sub.lower() != "ok":
        raise ValueError("device rejected PTZ command")


def build_xml(root_tag: str, fields: dict[str, object], duration_ms: int | None = None) -> bytes:
    node = ET.Element(root_tag, {"version": "2.0", "xmlns": "http://www.isapi.org/ver20/XMLSchema"})
    for key, value in fields.items():
        ET.SubElement(node, key).text = str(value)
    if duration_ms is not None:
        ET.SubElement(ET.SubElement(node, "Momentary"), "duration").text = str(duration_ms)
    return ET.tostring(node, encoding="utf-8")


def finite(value: object) -> float:
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("finite numeric value required")
    return float(value)


class PTZControl:
    """Safety-gated Hikvision ISAPI PTZ actuator for Lynx M20 Pro."""

    PREFIX = "ptz"

    def __init__(self, cfg: dict | None, client: Client | None = None, *, monotonic=time.monotonic):
        if cfg is not None and not isinstance(cfg, dict):
            raise ValueError("ptz config must be a mapping")
        self.cfg = dict(cfg or {})
        self.client = client or Client(self.cfg)
        self._monotonic = monotonic
        self.lock = threading.RLock()
        self.state_lock = threading.Lock()
        self.stop_unconfirmed = False
        self.stop_event = threading.Event()
        self.stopping = False
        self.active = False

    def get_tool(self) -> dict:
        schema = action_schema(
            {
                "info": ([], "Report authorization and stop-latch state without device I/O"),
                "start": ([], "Prepare PTZ lifecycle without moving"),
                "stop": ([], "Stop this card's active PTZ command"),
                "move": (["pan", "tilt", "zoom", "duration_ms", "confirm"], "Bounded device-timed PTZ speed pulse"),
                "zoom": (["zoom", "duration_ms", "confirm"], "Bounded device-timed zoom pulse"),
                "move_to": (["pan", "tilt", "zoom", "confirm"], "Bounded AbsoluteEx target in verified native units"),
                "stopmotion": ([], "Explicit zero-velocity stop; does not prove physical stop"),
            },
            {
                "pan": {"type": "number", "description": "Pan speed (integer within speed_limit) or target azimuth"},
                "tilt": {"type": "number", "description": "Tilt speed (integer within speed_limit) or target elevation"},
                "zoom": {"type": "number", "description": "Zoom speed (integer within speed_limit) or target absoluteZoom"},
                "duration_ms": {
                    "type": "integer",
                    "minimum": 100,
                    "maximum": 1000,
                    "default": 200,
                    "description": "Device-timed momentary pulse duration in milliseconds (100-1000)",
                },
                "confirm": {
                    "type": "boolean",
                    "enum": [False, True],
                    "default": False,
                    "description": "Explicit operator confirmation before moving the gimbal",
                },
            },
        )
        schema["x-action-params"]["move"]["required"] = ["confirm"]
        schema["x-action-params"]["zoom"]["required"] = ["zoom", "confirm"]
        schema["x-action-params"]["move_to"]["required"] = ["pan", "tilt", "zoom", "confirm"]
        schema["x-is-dangerous"] = True
        schema["x-resource"] = ["ptz"]
        return tool(
            self.PREFIX,
            "actuator",
            "Lynx M20 Pro opt-in Hikvision ISAPI PTZ actuator: bounded momentary pulses, bounded AbsoluteEx targeting, and fail-closed zero-velocity stop",
            schema,
        )

    def start(self) -> None:
        pass

    def _allowed(self) -> bool:
        return all(
            self.cfg.get(key) is True
            for key in (
                "enabled",
                "allow_control",
                "exclusive_control_verified",
                "installation_clearance_verified",
            )
        )

    def _timeout(self) -> float:
        value = self.cfg.get("request_timeout_s", 0.5)
        if type(value) not in (int, float) or not math.isfinite(value) or not 0.1 <= value <= 1.0:
            raise ValueError("request timeout must be in [0.1, 1] seconds")
        return float(value)

    def _base(self) -> str:
        return f"/ISAPI/PTZCtrl/channels/{positive_id(self.cfg.get('channel_id'))}"

    def _get(self, suffix: str, timeout: float | None = None) -> bytes:
        bound = self._timeout() if timeout is None else min(self._timeout(), timeout)
        return self.client.request(
            self._base() + suffix,
            max_bytes=MAX_PTZ_RESPONSE_BYTES,
            timeout=bound,
        )

    def _put(self, suffix: str, body: bytes) -> None:
        raw = self.client.request(
            self._base() + suffix,
            method="PUT",
            data=body,
            max_bytes=MAX_PTZ_RESPONSE_BYTES,
            timeout=self._timeout(),
        )
        response_ok(raw)

    def _zero(self) -> bool:
        try:
            self._put("/continuous", build_xml("PTZData", dict.fromkeys(AXES, 0)))
            with self.state_lock:
                self.stop_unconfirmed = False
            return True
        except (OSError, ValueError, TypeError, KeyError, RuntimeError):
            with self.state_lock:
                self.stop_unconfirmed = True
            return False

    def stop(self, *, explicit: bool = False) -> dict:
        # Signal before acquiring the command lock: an active pulse or absolute poll
        # wakes immediately, sends its zero command in finally, then this call confirms it.
        with self.state_lock:
            self.stopping = True
            self.stop_event.set()
            needs_stop = self.active or self.stop_unconfirmed or (explicit and self._allowed())
        if not self.lock.acquire(timeout=STOP_LOCK_TIMEOUT_S):
            with self.state_lock:
                self.stop_unconfirmed = True
            return {
                "state": "error",
                "stop_acknowledged": False,
                "physical_confirmed": False,
                "error": "command still stopping",
            }
        try:
            with self.state_lock:
                needs_stop = needs_stop or self.stop_unconfirmed
            ok = self._zero() if needs_stop else True
            return {
                "state": "idle" if ok else "error",
                "stop_acknowledged": ok if needs_stop else None,
                "physical_confirmed": False,
            }
        finally:
            self.lock.release()
            with self.state_lock:
                self.stopping = False

    def _relative(self, action: str, args: dict) -> dict:
        if self.cfg.get("momentary_verified") is not True:
            raise ValueError("device timed motion/stop not verified")
        limit = self.cfg.get("speed_limit")
        if type(limit) is not int or not 1 <= limit <= 20:
            raise ValueError("invalid verified speed limit")
        if action == "zoom" and any(args.get(axis, 0) != 0 for axis in ("pan", "tilt")):
            raise ValueError("zoom action cannot pan or tilt")
        values: dict[str, int] = {}
        for axis in AXES:
            speed = 0 if action == "zoom" and axis != "zoom" else args.get(axis, 0)
            if type(speed) is not int or abs(speed) > limit:
                raise ValueError("speed outside verified limit")
            values[axis] = speed
        duration_ms = args.get("duration_ms", 200)
        if type(duration_ms) is not int or not 100 <= duration_ms <= 1000 or not any(values.values()):
            raise ValueError("invalid bounded pulse")

        accepted = False
        interrupted = False
        try:
            if self.stop_event.is_set():
                raise ValueError("command cancelled")
            with self.state_lock:
                self.active = True
            self._put("/momentary", build_xml("PTZData", values, duration_ms))
            accepted = True
            interrupted = self.stop_event.wait(duration_ms / 1000.0)
        finally:
            stopped = self._zero()
            with self.state_lock:
                self.active = False
        return {
            "state": "accepted" if accepted and stopped and not interrupted else "error",
            "stop_acknowledged": stopped,
            "interrupted": interrupted,
            "physical_confirmed": False,
            "feedback_confirmed": False,
        }

    def _absolute(self, args: dict) -> dict:
        if self.cfg.get("absolute_stop_verified") is not True:
            raise ValueError("absolute stop and installation clearance unverified")
        target = {native: finite(args[axis]) for axis, native in ABS_AXES.items()}
        limits = self.cfg.get("absolute_limits")
        if not isinstance(limits, dict):
            raise ValueError("invalid installation limits")
        for axis, value in target.items():
            bounds = limits[axis]
            if not isinstance(bounds, (list, tuple)) or len(bounds) != 2:
                raise ValueError("invalid installation limits")
            low, high = finite(bounds[0]), finite(bounds[1])
            if not low < high or not low <= value <= high:
                raise ValueError("outside installation limits")

        deadline = self._monotonic() + ABSOLUTE_DEADLINE_S
        cap = parse_xml(self._get("/absoluteEx/capabilities"), "PTZAbsoluteEx")
        cap_fields: dict[str, ET.Element] = {}
        for node in cap:
            key = local_name(node.tag)
            if key in cap_fields:
                raise ValueError("duplicate capability")
            cap_fields[key] = node
        for axis, value in target.items():
            node = cap_fields[axis]
            if not finite(float(node.attrib["min"])) <= value <= finite(float(node.attrib["max"])):
                raise ValueError("outside live device capability")

        observed = False
        accepted = False
        interrupted = False
        try:
            if self.stop_event.is_set() or self._monotonic() >= deadline:
                raise ValueError("command cancelled or timed out")
            with self.state_lock:
                self.active = True
            self._put("/absoluteEx", build_xml("PTZAbsoluteEx", target))
            accepted = True
            while self._monotonic() < deadline and not self.stop_event.is_set():
                remaining = max(0.001, deadline - self._monotonic())
                pos = parse_xml(self._get("/absoluteEx", remaining), "PTZAbsoluteEx")
                pos_fields: dict[str, str | None] = {}
                for node in pos:
                    key = local_name(node.tag)
                    if key in pos_fields:
                        raise ValueError("duplicate position")
                    pos_fields[key] = node.text
                if all(abs(finite(float(pos_fields[axis])) - value) <= ABSOLUTE_TOLERANCE for axis, value in target.items()):
                    observed = self._monotonic() <= deadline and not self.stop_event.is_set()
                    break
                if self.stop_event.wait(0.1):
                    interrupted = True
                    break
            if self.stop_event.is_set():
                interrupted = True
        finally:
            stopped = self._zero()
            with self.state_lock:
                self.active = False
        return {
            "state": "accepted" if accepted and observed and stopped and not interrupted else "error",
            "feedback_confirmed": observed,
            "stop_acknowledged": stopped,
            "interrupted": interrupted,
            "physical_confirmed": False,
            "confirmation_scope": "reported native target only",
        }

    def dispatch(self, action: str, args: dict) -> dict:
        if action in ("info", "start"):
            with self.state_lock:
                latched = self.stop_unconfirmed
            return {
                "state": "ready" if not latched else "error",
                "allow_control": self._allowed(),
                "stop_unconfirmed": latched,
            }
        if action in ("stop", "stopmotion"):
            return self.stop(explicit=action == "stopmotion")
        if action not in ("move", "zoom", "move_to"):
            raise ValueError(f"Unsupported ptz action: {action}")
        if not self.lock.acquire(blocking=False):
            return {"state": "error", "error": "another PTZ command is active"}
        try:
            with self.state_lock:
                if (
                    self.stopping
                    or not self._allowed()
                    or self.stop_unconfirmed
                    or args.get("confirm") is not True
                ):
                    return {"state": "error", "error": "control not authorized or stop unconfirmed"}
                self.stop_event.clear()
            if any(key not in ALLOWED_MOTION_ARGS for key in args):
                return {"state": "error", "error": "unsupported argument"}
            try:
                self._timeout()
                return self._absolute(args) if action == "move_to" else self._relative(action, args)
            except (OSError, ValueError, TypeError, KeyError, RuntimeError, OverflowError):
                with self.state_lock:
                    latched = self.stop_unconfirmed
                return {
                    "state": "error",
                    "error": "invalid request or device failure",
                    "stop_unconfirmed": latched,
                    "physical_confirmed": False,
                }
        finally:
            self.lock.release()


def build(nodes, namespace, cfg) -> PTZControl:
    return PTZControl(cfg)
