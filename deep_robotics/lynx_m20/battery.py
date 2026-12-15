"""Decode confirmed Lynx M20 BMS fields and track receipt freshness."""

from copy import deepcopy
from math import isfinite
from numbers import Integral, Real


# (vendor field, output field, minimum and maximum as encoded on the wire)
_FIELDS = (
    ("battery_level", "soc_percent", 0, 100),
    ("voltage", "voltage_v", 0, 65535),
    ("current", "current_a", -32768, 32767),
    ("remaining_capacity", "remaining_capacity_ah", 0, 65535),
    ("nominal_capacity", "nominal_capacity_ah", 0, 65535),
    ("cycles", "cycles", 0, 65535),
    ("production_date", "production_date_raw", 0, 65535),
    ("balanced_low", "balanced_low", 0, 65535),
    ("balanced_high", "balanced_high", 0, 65535),
    ("protected_state", "protected_state", 0, 65535),
    ("software_version", "software_version", 0, 255),
    ("mos_state", "mos_state", 0, 255),
    ("battery_quantity", "cell_count", 0, 255),
    ("battery_ntc", "ntc_count", 0, 255),
)
_SCALED_FIELDS = ("voltage_v", "current_a", "remaining_capacity_ah", "nominal_capacity_ah")
_LIVE_FIELDS = ("soc_percent", "voltage_v", "current_a", "remaining_capacity_ah")
_REQUIRED_FIELDS = (*_LIVE_FIELDS, "nominal_capacity_ah")
def _integer(value, low, high):
    if isinstance(value, Integral) and not isinstance(value, bool) and low <= value <= high:
        return int(value)
    return None


def _finite(value, limit=None):
    if not isinstance(value, Real) or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except OverflowError:
        return None
    if not isfinite(number) or (limit is not None and abs(number) > limit):
        return None
    return number


def _array(value):
    # ROS uses array.array for float32[] and an array of bytes for char[32].
    if isinstance(value, (str, dict)):
        return None
    try:
        return list(value)
    except TypeError:
        return None


def _serial_number(octets):
    if octets is None or len(octets) != 32:
        return None
    # Some ROS char bindings expose one-byte objects instead of integers.
    codes = [item[0] if isinstance(item, bytes) and len(item) == 1 else item for item in octets]
    if any(_integer(code, 0, 255) is None for code in codes):
        return None
    text = bytes(codes).split(b"\0", 1)[0]
    if text and all(32 <= code <= 126 for code in text):
        return text.decode("ascii").strip() or None
    return None


def _decode_slot(index, value):
    fields, issues = {}, {}
    for vendor, field, low, high in _FIELDS:
        raw = getattr(value, vendor, None)
        reading = _integer(raw, low, high)
        if reading is None and value is not None:
            issues[field] = "missing" if raw is None else "invalid_value"
        fields[field] = reading / 100 if reading is not None and field in _SCALED_FIELDS else reading
    if value is None:
        state = "missing"
    elif all(fields[field] == 0 for field in _REQUIRED_FIELDS):
        state = "placeholder"
        fields = dict.fromkeys(fields)
    else:
        for field in ("voltage_v", "nominal_capacity_ah"):
            if fields[field] == 0:
                fields[field] = None
                issues[field] = "non_positive"
        if all(fields[field] is not None for field in _REQUIRED_FIELDS):
            state = "present"
        elif any(fields[field] is not None for field in _LIVE_FIELDS):
            state = "partial"
        else:
            state = "invalid"
    return {"slot": index, "state": state, "field_issues": issues, **fields}


def _source_stamp(header):
    stamp = getattr(header, "stamp", None)
    sec = _integer(getattr(stamp, "sec", None), -2147483648, 2147483647)
    nanosec = _integer(getattr(stamp, "nanosec", None), 0, 999999999)
    if sec is None or nanosec is None or (sec == 0 and nanosec == 0):
        return None
    return {"sec": sec, "nanosec": nanosec}


def _summary(slots):
    soc = [slot["soc_percent"] for slot in slots if slot["state"] == "present"]
    voltages = [slot["voltage_v"] for slot in slots if slot["voltage_v"] is not None]
    return {
        "present_slot_count": sum(slot["state"] == "present" for slot in slots),
        "soc_difference_percent_points": abs(soc[0] - soc[1]) if len(soc) == 2 else None,
        "voltage_difference_v": round(abs(voltages[0] - voltages[1]), 2) if len(voltages) == 2 else None,
        "min_soc_percent": min(soc, default=None),
        "aggregate_soc_percent": None,
    }


class BatteryMonitor:
    """Battery cache for a single robot session. Callers serialize access."""

    def __init__(self, settings, topic):
        self.topic = topic
        self.stale_after_s = self._seconds(settings, "stale_after_s", 3.0)
        self.sample_count = 0
        self.slots = [_decode_slot(index, None) for index in range(2)]
        self.data_quality = None
        self.reported_slot_count = None
        self.slot_count_issue = None
        self.received_at_unix_s = None
        self.received_at_monotonic = None
        self.source_stamp = None

    @staticmethod
    def _seconds(settings, name, default):
        seconds = _finite(settings.get(name, default))
        if seconds is None or seconds <= 0:
            raise ValueError(f"battery.{name} must be a positive finite number")
        return seconds

    def observe(self, msg, now, wall_time):
        reported = _array(getattr(msg, "data", None))
        self.reported_slot_count = len(reported) if reported is not None else None
        self.slot_count_issue = None
        if reported is None:
            self.slot_count_issue = "invalid_slot_array"
        elif self.reported_slot_count > 2:
            self.slot_count_issue = "unsupported_slot_count"
        slots = reported or []
        self.slots = [_decode_slot(index, slots[index] if index < len(slots) else None) for index in range(2)]
        if self.reported_slot_count == 2 and all(slot["state"] == "present" for slot in self.slots):
            self.data_quality = "valid"
        elif any(slot["state"] in ("present", "partial") for slot in self.slots):
            self.data_quality = "partial"
        else:
            self.data_quality = "invalid"
        self.source_stamp = _source_stamp(getattr(msg, "header", None))
        self.received_at_monotonic = now
        self.received_at_unix_s = wall_time
        self.sample_count += 1

    def status(self, now):
        age = None if self.received_at_monotonic is None else now - self.received_at_monotonic
        fresh = age is not None and age <= self.stale_after_s
        if age is None:
            state = "no_data"
        elif not fresh:
            state = "stale"
        else:
            state = "fresh" if self.data_quality == "valid" else self.data_quality
        return {
            "state": state,
            "fresh": fresh,
            "age_s": age,
            "data_quality": self.data_quality,
            "reported_slot_count": self.reported_slot_count,
            "slot_count_issue": self.slot_count_issue,
        }

    def snapshot(self, now):
        status = self.status(now)
        slots = deepcopy(self.slots) if status["fresh"] else [
            _decode_slot(index, None) for index in range(2)
        ]
        return {
            **status,
            "source": {"kind": "dds", "topic": self.topic, "type": "drdds/msg/BatteryData"},
            "received_at_unix_s": self.received_at_unix_s,
            "received_time_source": "local_wall_clock" if self.received_at_unix_s is not None else None,
            "source_stamp": self.source_stamp.copy() if self.source_stamp is not None else None,
            "temperature_unit": None,
            "temperature_unit_verified": False,
            "slots": slots,
            "summary": _summary(slots),
        }
