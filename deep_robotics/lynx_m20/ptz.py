"""Bounded PTZ control and the read-only feedback endpoint used by the PTZ card."""

import datetime as _datetime
import math
import threading
import time
from xml.etree import ElementTree as ET

from common.vendor_runtime import action_schema, tool
from hikvision_client import Client, local_name, parse_xml, positive_id


AXES = ("pan", "tilt", "zoom")
ABS = {"pan": "azimuth", "tilt": "elevation", "zoom": "absoluteZoom"}
STATUS_OPTIONAL = {"focalLen": "focalLen", "focalLength": "focalLen", "isMoving": "moving", "moving": "moving"}


def _parse_bool(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        normalized = value.strip().lower()
        if normalized in ("true", "1", "yes"):
            return True
        if normalized in ("false", "0", "no"):
            return False
    raise ValueError("invalid PTZ moving flag")


def parse_status_details(raw):
    root = parse_xml(raw, "PTZStatus")
    values = {}
    optional = {}
    for node in root.iter():
        name = local_name(node.tag)
        if name in ABS.values():
            if name in values:
                raise ValueError("duplicate PTZ status field")
            try:
                values[name] = float(node.text)
            except (TypeError, ValueError) as exc:
                raise ValueError("invalid PTZ status field") from exc
        elif name in STATUS_OPTIONAL:
            canonical = STATUS_OPTIONAL[name]
            if canonical in optional:
                raise ValueError("duplicate PTZ optional status field")
            try:
                optional[canonical] = _parse_bool(node.text) if canonical == "moving" else float(node.text)
            except (TypeError, ValueError) as exc:
                raise ValueError("invalid PTZ optional status field") from exc
    if set(values) != set(ABS.values()) or not all(math.isfinite(value) for value in values.values()):
        raise ValueError("incomplete or non-finite PTZ status")
    if "focalLen" in optional and not math.isfinite(optional["focalLen"]):
        raise ValueError("invalid PTZ focal length")
    return {"native": values, **optional}


def parse_status(raw):
    """Return the legacy native status mapping used by existing callers."""
    return parse_status_details(raw)["native"]


def response_ok(raw):
    root = parse_xml(raw, "ResponseStatus")
    fields = {}
    for node in root:
        name = local_name(node.tag)
        if name in fields:
            raise ValueError("duplicate response field")
        fields[name] = node.text
    sub_status = fields.get("subStatusCode", "ok")
    if fields.get("statusCode") not in ("0", "1") or not isinstance(sub_status, str) or sub_status.lower() != "ok":
        raise ValueError("device rejected PTZ command")


def xml(root, fields, duration=None):
    node = ET.Element(root, {"version": "2.0", "xmlns": "http://www.isapi.org/ver20/XMLSchema"})
    for key, value in fields.items():
        ET.SubElement(node, key).text = str(value)
    if duration is not None:
        ET.SubElement(ET.SubElement(node, "Momentary"), "duration").text = str(duration)
    return ET.tostring(node, encoding="utf-8")


def finite(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("finite numeric value required")
    return float(value)


def _utc_now():
    return _datetime.datetime.now(_datetime.timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


class PTZControl:
    def __init__(self, cfg, client=None):
        self.cfg, self.client = dict(cfg or {}), client or Client(cfg or {})
        self.lock = threading.RLock()
        self.state_lock = threading.Lock()
        self.stop_unconfirmed = False
        self.stop_event = threading.Event()
        self.stopping = False
        self.active = False

    def _step_mode_ready(self):
        return (
            self.cfg.get("absolute_step_verified") is True
            and self.cfg.get("absolute_stop_verified") is True
            and self.cfg.get("angle_units_verified") is True
            and type(self.cfg.get("step_degrees")) in (int, float)
            and math.isfinite(float(self.cfg["step_degrees"]))
            and float(self.cfg["step_degrees"]) > 0
        )

    def _speed_limit(self):
        limit = self.cfg.get("speed_limit")
        return limit if type(limit) is int and 1 <= limit <= 20 else None

    def _active_axes(self):
        axes = self.cfg.get("active_axes", [])
        return [axis for axis in axes if axis in AXES] if isinstance(axes, list) else []

    def _action_unavailable(self):
        unavailable = {}
        step_ready = self._step_mode_ready()
        if self.cfg.get("momentary_verified") is not True and not step_ready:
            unavailable["move"] = "连续脉冲控制尚未完成现场验收。"
            unavailable["zoom"] = "连续变焦控制尚未完成现场验收。"
        if step_ready and self.cfg.get("zoom_step_native") is None:
            unavailable["zoom"] = "光学变焦步进尚未完成现场验收。"
        if self.cfg.get("absolute_stop_verified") is not True:
            unavailable["move_to"] = "绝对定位停止和安装限位尚未完成现场验收。"
        if step_ready is False:
            unavailable.setdefault("move", "双转盘的绝对步进映射尚未完成现场验收。")
        return unavailable

    def get_tool(self):
        schema = action_schema({
            "info": ([], "Report authorization without device I/O"),
            "start": ([], "Prepare lifecycle without moving"),
            "stop": ([], "Stop this Card's active command"),
            "status": ([], "Read the latest real PTZ position and feedback status"),
            "move": (["pan", "tilt", "zoom", "duration_ms", "confirm", "stream"], "Bounded relative PTZ speed pulse or verified absolute step"),
            "zoom": (["zoom", "duration_ms", "confirm", "stream"], "Bounded zoom pulse"),
            "move_to": (["pan", "tilt", "zoom", "confirm"], "AbsoluteEx target in verified native units; omitted axes keep their real position"),
            "stopmotion": ([], "Explicit zero velocity stop; not proof of physical stop"),
        }, {
            **{key: {"type": "number"} for key in AXES},
            "duration_ms": {"type": "integer", "minimum": 100, "maximum": 1000, "default": 200},
            "confirm": {"type": "boolean"},
            "stream": {"type": "boolean", "description": "Internal UI drag marker; it does not bypass backend safety checks"},
        })
        schema["title"] = "云台控制"
        schema["description"] = "云台控制、真实反馈和安全停止。状态查询与控制共用同一 PTZ 连接。"
        schema["x-is-dangerous"] = True
        schema["x-resource"] = ["ptz"]
        schema["x-ptz-pad"] = {
            "speedMax": self._speed_limit() or 1,
            "absoluteStep": self._step_mode_ready(),
            "repeatStep": self._step_mode_ready(),
            "activeAxes": self._active_axes(),
            "fullTurnPan": self.cfg.get("full_turn_pan") is True,
        }
        for action, reason in self._action_unavailable().items():
            schema["x-action-params"][action]["unavailableReason"] = reason
        return tool("ptz", "actuator", "Verified, bounded cloud gimbal controls with internal device feedback", schema)

    def get_status_tool(self):
        schema = action_schema({
            "info": ([], "Describe the internal PTZ feedback endpoint without device I/O"),
            "start": ([], "Prepare read-only feedback without polling"),
            "stop": ([], "Stop read-only feedback lifecycle"),
            "query": ([], "Read one real PTZ feedback sample"),
        }, {})
        schema["title"] = "云台状态查询（PTZ 卡内部）"
        schema["x-internal"] = True
        schema["x-read-only"] = True
        return tool("ptz_state", "sensor", "PTZ 卡内部只读状态兼容入口，共用同一 Driver 和设备连接", schema)

    def get_tools(self):
        return [self.get_tool(), self.get_status_tool()]

    def start(self):
        pass

    def _allowed(self):
        return all(self.cfg.get(key) is True for key in (
            "enabled", "allow_control", "exclusive_control_verified", "installation_clearance_verified"))

    def _timeout(self):
        value = self.cfg.get("request_timeout_s", 0.5)
        if type(value) not in (int, float) or not math.isfinite(value) or not 0.1 <= value <= 1:
            raise ValueError("request timeout must be in [0.1,1] seconds")
        return value

    def _get(self, suffix, timeout=None):
        return self.client.request(self._base() + suffix, max_bytes=65536,
                                   timeout=self._timeout() if timeout is None else min(self._timeout(), timeout))

    def _base(self):
        return f"/ISAPI/PTZCtrl/channels/{positive_id(self.cfg.get('channel_id'))}"

    def _status_details(self):
        return parse_status_details(self._get("/status"))

    def _status(self):
        return self._status_details()["native"]

    def _put(self, suffix, body):
        response_ok(self.client.request(self._base() + suffix, method="PUT", data=body,
                                        max_bytes=65536, timeout=self._timeout()))

    def _zero(self):
        try:
            self._put("/continuous", xml("PTZData", dict.fromkeys(AXES, 0)))
            self.stop_unconfirmed = False
            return True
        except (OSError, ValueError, TypeError, KeyError, RuntimeError):
            self.stop_unconfirmed = True
            return False

    def _zoom_ratio(self, native_zoom):
        if self.cfg.get("zoom_ratio_verified") is not True:
            return None
        mapping = self.cfg.get("zoom_ratio_map")
        if not isinstance(mapping, dict):
            return None
        keys = ("native_min", "native_max", "ratio_min", "ratio_max")
        try:
            native_min, native_max, ratio_min, ratio_max = (finite(mapping[key]) for key in keys)
        except (KeyError, TypeError, ValueError):
            return None
        if not native_min < native_max or not ratio_min < ratio_max or not native_min <= native_zoom <= native_max:
            return None
        fraction = (native_zoom - native_min) / (native_max - native_min)
        return ratio_min + fraction * (ratio_max - ratio_min)

    def _public_status(self, details):
        native = details["native"]
        scale = self.cfg.get("angle_scale_deg_per_unit")
        angle_verified = self.cfg.get("angle_units_verified") is True and type(scale) in (int, float) and math.isfinite(float(scale)) and float(scale) > 0
        pan_deg = native["azimuth"] * float(scale) if angle_verified else None
        tilt_deg = native["elevation"] * float(scale) if angle_verified else None
        zoom_ratio = self._zoom_ratio(native["absoluteZoom"])
        focal = details.get("focalLen")
        return {
            "state": "ready",
            "data_status": "fresh",
            "available": True,
            "feedback_valid": True,
            "pan_deg": pan_deg,
            "tilt_deg": tilt_deg,
            "focal_length_mm": focal,
            "zoom_ratio": zoom_ratio,
            "moving": details.get("moving"),
            "received_at": _utc_now(),
            "received_at_ms": int(time.time() * 1000),
            "error": None,
            "raw_status": native,
            "units_verified": bool(angle_verified and zoom_ratio is not None),
            "source": "ISAPI PTZStatus",
        }

    def _status_result(self):
        try:
            return self._public_status(self._status_details())
        except (OSError, ValueError, TypeError, KeyError, RuntimeError, OverflowError):
            return {
                "state": "error",
                "data_status": "unavailable",
                "available": False,
                "feedback_valid": False,
                "pan_deg": None,
                "tilt_deg": None,
                "focal_length_mm": None,
                "zoom_ratio": None,
                "moving": None,
                "received_at": None,
                "received_at_ms": None,
                "error": "source unavailable or invalid",
                "raw_status": None,
                "units_verified": False,
                "source": "ISAPI PTZStatus",
            }

    def _status_action(self):
        if not self.lock.acquire(blocking=False):
            return {
                "state": "error",
                "data_status": "unavailable",
                "available": False,
                "feedback_valid": False,
                "error": "control command is active",
                "raw_status": None,
            }
        try:
            return self._status_result()
        finally:
            self.lock.release()

    def stop(self, explicit=False):
        with self.state_lock:
            self.stopping = True
            self.stop_event.set()
            needs_stop = self.active or self.stop_unconfirmed or (explicit and self._allowed())
        if not self.lock.acquire(timeout=3):
            self.stop_unconfirmed = True
            return {"state": "error", "stop_acknowledged": False, "physical_confirmed": False,
                    "error": "command still stopping"}
        try:
            ok = self._zero() if needs_stop else True
            return {"state": "idle" if ok else "error", "stop_acknowledged": ok if needs_stop else None,
                    "physical_confirmed": False}
        finally:
            self.lock.release()
            with self.state_lock:
                self.stopping = False

    def _relative(self, action, args):
        if self._step_mode_ready() and "duration_ms" not in args:
            return self._absolute_step(action, args)
        if self.cfg.get("momentary_verified") is not True:
            raise ValueError("device timed motion/stop not verified")
        limit = self._speed_limit()
        if limit is None:
            raise ValueError("invalid verified speed limit")
        values = {}
        if action == "zoom" and any(args.get(key, 0) != 0 for key in ("pan", "tilt")):
            raise ValueError("zoom action cannot pan or tilt")
        for key in AXES:
            value = 0 if action == "zoom" and key != "zoom" else args.get(key, 0)
            if type(value) is not int or abs(value) > limit:
                raise ValueError("speed outside verified limit")
            values[key] = value
        duration = args.get("duration_ms", 200)
        if type(duration) is not int or not 100 <= duration <= 1000 or not any(values.values()):
            raise ValueError("invalid bounded pulse")
        self._status()
        accepted = False
        interrupted = False
        try:
            if self.stop_event.is_set():
                raise ValueError("command cancelled")
            self.active = True
            self._put("/momentary", xml("PTZData", values, duration))
            accepted = True
            interrupted = self.stop_event.wait(duration / 1000)
        finally:
            stopped = self._zero()
            self.active = False
        return {"state": "accepted" if accepted and stopped and not interrupted else "error",
                "stop_acknowledged": stopped, "interrupted": interrupted,
                "physical_confirmed": False, "feedback_confirmed": False}

    def _absolute_target(self, target, current, limited_axes=None):
        if self.cfg.get("absolute_stop_verified") is not True:
            raise ValueError("absolute stop and installation clearance unverified")
        limits = self.cfg.get("absolute_limits", {})
        for native, value in target.items():
            low, high = limits[native]
            if not finite(low) < finite(high) or not finite(low) <= value <= finite(high):
                raise ValueError("outside installation limits")
        deadline = time.monotonic() + 2
        cap = parse_xml(self._get("/absoluteEx/capabilities"), "PTZAbsoluteEx")
        fields = {}
        for node in cap:
            key = local_name(node.tag)
            if key in fields:
                raise ValueError("duplicate capability")
            fields[key] = node
        for native, value in target.items():
            node = fields[native]
            if not finite(float(node.attrib["min"])) <= value <= finite(float(node.attrib["max"])):
                raise ValueError("outside live device capability")
        observed = False
        accepted = False
        try:
            if self.stop_event.is_set() or time.monotonic() >= deadline:
                raise ValueError("command cancelled or timed out")
            self.active = True
            self._put("/absoluteEx", xml("PTZAbsoluteEx", target))
            accepted = True
            while time.monotonic() < deadline and not self.stop_event.is_set():
                position = parse_xml(self._get("/absoluteEx", max(0.001, deadline - time.monotonic())), "PTZAbsoluteEx")
                fields = {}
                for node in position:
                    key = local_name(node.tag)
                    if key in fields:
                        raise ValueError("duplicate position")
                    fields[key] = node.text
                if all(abs(finite(float(fields[native])) - value) <= 0.1 for native, value in target.items()):
                    observed = time.monotonic() <= deadline and not self.stop_event.is_set()
                    break
                self.stop_event.wait(0.1)
        finally:
            stopped = self._zero()
            self.active = False
        limited_axes = list(limited_axes or [])
        state = "accepted" if accepted and observed and stopped else "error"
        if state == "accepted" and limited_axes:
            state = "at_limit"
        return {"state": state, "feedback_confirmed": observed, "stop_acknowledged": stopped,
                "physical_confirmed": False, "confirmation_scope": "reported native target only",
                "limited_axes": limited_axes, "target_native": target, "current_native": current}

    def _absolute(self, args):
        limits = self.cfg.get("absolute_limits", {})
        for key, native in ABS.items():
            if key not in args:
                continue
            low, high = limits[native]
            value = finite(args[key])
            if not finite(low) < finite(high) or not finite(low) <= value <= finite(high):
                raise ValueError("outside installation limits")
        current = self._status()
        target = dict(current)
        for key, native in ABS.items():
            if key in args:
                target[native] = finite(args[key])
        return self._absolute_target(target, current)

    def _absolute_step(self, action, args):
        if action == "zoom" and any(args.get(key, 0) != 0 for key in ("pan", "tilt")):
            raise ValueError("zoom action cannot pan or tilt")
        current = self._status()
        scale = finite(self.cfg.get("angle_scale_deg_per_unit"))
        step_degrees = finite(self.cfg.get("step_degrees"))
        active_axes = self._active_axes()
        target = dict(current)
        limited = []
        for key in ("pan", "tilt"):
            delta = args.get(key, 0) if action != "zoom" else 0
            if type(delta) is not int:
                raise ValueError("absolute step must be an integer")
            if delta and key not in active_axes:
                raise ValueError("axis is not enabled for verified control")
            native_delta = delta * step_degrees / scale
            target[ABS[key]] = current[ABS[key]] + native_delta
        zoom_delta = args.get("zoom", 0) if action == "zoom" else 0
        if type(zoom_delta) is not int:
            raise ValueError("absolute zoom step must be an integer")
        if zoom_delta and "zoom" not in active_axes:
            raise ValueError("axis is not enabled for verified control")
        zoom_step = finite(self.cfg.get("zoom_step_native")) if zoom_delta else 0
        target[ABS["zoom"]] = current[ABS["zoom"]] + zoom_delta * zoom_step
        limits = self.cfg.get("absolute_limits", {})
        for key, value in tuple(target.items()):
            low, high = limits[key]
            bounded = min(max(value, finite(low)), finite(high))
            if bounded != value:
                limited.append(next(axis for axis, native in ABS.items() if native == key))
                target[key] = bounded
        if target == current:
            return {"state": "at_limit" if limited else "accepted", "feedback_confirmed": True,
                    "stop_acknowledged": None, "physical_confirmed": False,
                    "limited_axes": limited, "target_native": target, "current_native": current}
        return self._absolute_target(target, current, limited)

    def dispatch(self, action, args):
        if action in ("status", "query"):
            return self._status_action()
        if args.get("_tool_name") == "ptz_state" and action in ("info", "start", "stop"):
            return {"state": "idle" if action == "stop" else "ready", "read_only": True, "available": True}
        if action in ("info", "start"):
            return {"state": "ready" if not self.stop_unconfirmed else "error",
                    "allow_control": self._allowed(), "stop_unconfirmed": self.stop_unconfirmed}
        if action in ("stop", "stopmotion"):
            return self.stop(explicit=action == "stopmotion")
        if action not in ("move", "zoom", "move_to"):
            return None
        if not self.lock.acquire(blocking=False):
            return {"state": "error", "error": "another PTZ command is active"}
        try:
            with self.state_lock:
                if self.stopping or not self._allowed() or self.stop_unconfirmed or args.get("confirm") is not True:
                    return {"state": "error", "error": "control not authorized or stop unconfirmed"}
                self.stop_event.clear()
            allowed = (*AXES, "confirm", "duration_ms", "stream", "_tool_name")
            if any(key not in allowed for key in args):
                return {"state": "error", "error": "control not authorized or stop unconfirmed"}
            try:
                self._timeout()
                return self._absolute(args) if action == "move_to" else self._relative(action, args)
            except (OSError, ValueError, TypeError, KeyError, RuntimeError, OverflowError):
                return {"state": "error", "error": "invalid request or device failure",
                        "stop_unconfirmed": self.stop_unconfirmed, "physical_confirmed": False}
        finally:
            self.lock.release()


def build(nodes, namespace, cfg):
    return PTZControl(cfg)
