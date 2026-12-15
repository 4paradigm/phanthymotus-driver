"""Decode Lynx M20 Pro BMS samples and track discharge in receipt time."""

from collections import deque
from copy import deepcopy
from math import isfinite
from numbers import Integral, Real
from statistics import fmean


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
_FLOAT32_MAX = 3.4028234663852886e38
_DISCHARGE_METRICS = (
    "discharge_power_w", "discharged_energy_wh", "average_discharge_power_w",
    "window_average_discharge_power_w", "remaining_runtime_minutes",
)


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
    raw_temperatures = getattr(value, "battery_temperature", None)
    readings = _array(raw_temperatures)
    temperatures = None if readings is None else [_finite(item, _FLOAT32_MAX) for item in readings]
    valid_temperatures = [item for item in temperatures or [] if item is not None]
    octets = _array(getattr(value, "battery_serialnum", None))

    if value is None:
        state = "missing"
    elif (all(item == 0 for item in fields.values())
          and temperatures is not None and all(item == 0.0 for item in temperatures)
          and octets is not None and len(octets) == 32 and all(item in (0, b"\0") for item in octets)):
        state = "placeholder"
        fields = dict.fromkeys(fields)
        temperatures = None
        valid_temperatures = []
    else:
        for field in ("voltage_v", "nominal_capacity_ah"):
            if fields[field] == 0:
                fields[field] = None
                issues[field] = "non_positive"
        if temperatures is None:
            issues["temperatures_c"] = "missing" if raw_temperatures is None else "invalid_array"
        elif len(valid_temperatures) < len(temperatures):
            issues["temperatures_c"] = "invalid_reading"

        if all(fields[field] is not None for field in _REQUIRED_FIELDS):
            state = "present"
        elif valid_temperatures or any(fields[field] is not None for field in _LIVE_FIELDS):
            state = "partial"
        else:
            state = "invalid"

    voltage, current = fields["voltage_v"], fields["current_a"]
    return {
        "slot": index,
        "state": state,
        "field_issues": issues,
        **fields,
        "temperatures_c": temperatures,
        "temperature_min_c": min(valid_temperatures, default=None),
        "temperature_max_c": max(valid_temperatures, default=None),
        "temperature_avg_c": fmean(valid_temperatures) if valid_temperatures else None,
        "serial_number": _serial_number(octets),
        "signed_power_w": voltage * current if None not in (voltage, current) else None,
    }


def _source_stamp(header):
    stamp = getattr(header, "stamp", None)
    sec = _integer(getattr(stamp, "sec", None), -2147483648, 2147483647)
    nanosec = _integer(getattr(stamp, "nanosec", None), 0, 999999999)
    if sec is None or nanosec is None or (sec == 0 and nanosec == 0):
        return None
    return {"sec": sec, "nanosec": nanosec}


def _summary(slots):
    soc = [slot["soc_percent"] for slot in slots if slot["soc_percent"] is not None]
    voltages = [slot["voltage_v"] for slot in slots if slot["voltage_v"] is not None]
    return {
        "present_slot_count": sum(slot["state"] == "present" for slot in slots),
        "soc_difference_percent_points": abs(soc[0] - soc[1]) if len(soc) == 2 else None,
        "voltage_difference_v": round(abs(voltages[0] - voltages[1]), 2) if len(voltages) == 2 else None,
        "min_soc_percent": min(soc, default=None),
        "average_slot_soc_percent": fmean(soc) if soc else None,
    }


class DischargeHistory:
    """Integrate net discharge using trapezoids between adjacent BMS receipts."""

    def __init__(self, max_gap_s, window_s):
        self.max_gap_s = max_gap_s
        self.window_s = window_s
        self.energy_ws = None
        self.last = None
        self.window = deque()

    def observe(self, now, power):
        if power is None:
            self.last = None
            self.window.clear()
            return
        previous, self.last = self.last, (now, power)
        dt = now - previous[0] if previous is not None else 0
        joined = 0 < dt <= self.max_gap_s
        if self.energy_ws is None:
            self.energy_ws = 0.0
        if joined:
            self.energy_ws += (previous[1] + power) * dt / 2
        if not joined or previous[1] <= 0 or power <= 0:
            self.window.clear()
        if power <= 0:
            return
        self.window.append((now, power, self.energy_ws))
        cutoff = now - self.window_s
        while len(self.window) > 1 and self.window[1][0] <= cutoff:
            self.window.popleft()

    def averages(self):
        if len(self.window) < 2:
            return 0.0, None
        end, _, end_energy = self.window[-1]
        start, start_power, start_energy = self.window[0]
        duration = end - start
        if duration >= self.window_s:
            # Remove the part of the first trapezoid outside the window.
            next_time, next_power, _ = self.window[1]
            offset = end - self.window_s - start
            cutoff_power = start_power + (next_power - start_power) * offset / (next_time - start)
            start_energy += (start_power + cutoff_power) * offset / 2
            duration = self.window_s
        return duration, (end_energy - start_energy) / duration


class BatteryMonitor:
    """Battery cache for a single robot session. Callers serialize access."""

    def __init__(self, settings, topic):
        self.topic = topic
        self.stale_after_s = self._seconds(settings, "stale_after_s", 3.0)
        max_gap = self._seconds(settings, "max_integration_gap_s", 2.5)
        window = self._seconds(settings, "average_window_s", 180.0)
        self.current_sign = settings.get("discharge_current_sign")
        if self.current_sign not in (None, "negative", "positive"):
            raise ValueError("battery.discharge_current_sign must be null, negative or positive")
        self.combine_power = settings.get("combine_pack_power", False)
        if not isinstance(self.combine_power, bool):
            raise ValueError("battery.combine_pack_power must be a boolean")
        self.energy_model = settings.get("remaining_energy_model")
        if self.energy_model not in (None, "pack_voltage_times_remaining_ah"):
            raise ValueError("battery.remaining_energy_model must be null or pack_voltage_times_remaining_ah")

        self.history = DischargeHistory(min(max_gap, self.stale_after_s), window)
        self.sample_count = 0
        self.slots = [_decode_slot(index, None) for index in range(2)]
        self.data_quality = None
        self.reported_slot_count = None
        self.slot_count_issue = None
        self.received_at_unix_s = None
        self.received_at_monotonic = None
        self.source_stamp = None
        self.power = None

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

        self.power = None
        if self._discharge_block_reason() is None:
            signed_total = sum(slot["signed_power_w"] for slot in self.slots)
            direction = -1 if self.current_sign == "negative" else 1
            self.power = max(0.0, direction * signed_total)
        self.history.observe(now, self.power)

    def _discharge_block_reason(self):
        if self.slot_count_issue:
            return self.slot_count_issue
        if self.reported_slot_count != 2:
            return "two_reported_slots_required"
        if self.data_quality != "valid":
            return "two_valid_pack_measurements_required"
        if not self.current_sign:
            return "discharge_current_sign_unverified"
        if not self.combine_power:
            return "pack_power_additivity_unverified"
        return None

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
        return {
            **status,
            "source": {"kind": "dds", "topic": self.topic, "type": "drdds/msg/BatteryData"},
            "received_at_unix_s": self.received_at_unix_s,
            "received_time_source": "local_wall_clock" if self.received_at_unix_s is not None else None,
            "source_stamp": self.source_stamp.copy() if self.source_stamp is not None else None,
            "temperature_unit": "C",
            "temperature_unit_verified": False,
            "slots": deepcopy(self.slots),
            "summary": _summary(self.slots),
            "analysis": self._analysis(status["state"]),
        }

    def _analysis(self, state):
        reason = state if state in ("no_data", "stale") else self._discharge_block_reason()
        power = duration = average = window_average = runtime = None
        if reason:
            reasons = dict.fromkeys(_DISCHARGE_METRICS, reason)
        else:
            power = self.power
            duration, average = self.history.averages()
            if duration >= self.history.window_s:
                window_average = average
            reasons = {}
            for metric, value, missing in (
                ("average_discharge_power_w", average, "consecutive_discharge_samples_required"),
                ("window_average_discharge_power_w", window_average, "continuous_discharge_window_incomplete"),
            ):
                if value is None:
                    reasons[metric] = "not_discharging" if power == 0 else missing
            runtime, runtime_reason = self._runtime(window_average)
            if runtime_reason:
                reasons["remaining_runtime_minutes"] = runtime_reason

        energy = self.history.energy_ws
        if energy is not None:
            reasons.pop("discharged_energy_wh", None)
        return {
            "discharge_power_w": power,
            "discharged_energy_wh": energy / 3600 if energy is not None else None,
            "average_discharge_power_w": average,
            "window_average_discharge_power_w": window_average,
            "remaining_runtime_minutes": runtime,
            "average_duration_s": duration,
            "average_window_s": self.history.window_s,
            "runtime_is_estimate": runtime is not None,
            "unavailable_reasons": reasons,
        }

    def _runtime(self, window_average):
        if self.energy_model is None:
            return None, "remaining_energy_model_unverified"
        if window_average is None or window_average <= 0:
            return None, "positive_full_window_average_required"
        remaining_wh = 0.0
        for slot in self.slots:
            remaining, nominal = slot["remaining_capacity_ah"], slot["nominal_capacity_ah"]
            if remaining is None or not nominal or not 0 <= remaining <= nominal:
                return None, "valid_capacity_required_for_both_packs"
            remaining_wh += slot["voltage_v"] * remaining
        minutes = remaining_wh / window_average * 60
        return (minutes, None) if isfinite(minutes) else (None, "runtime_out_of_range")
