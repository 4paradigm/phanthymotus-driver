"""Charging telemetry from the shared chassis AGVInfo stream (home card internal)."""

from __future__ import annotations

import json
import math
import time

from .chassis_battery_pb2 import UiDatagram


def _number(value, name):
    if isinstance(value, bool):
        return None
    if isinstance(value, str):
        try:
            value = float(value)
        except ValueError:
            return None
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return float(value)


def _pack_soc(value):
    if not isinstance(value, str):
        return None
    try:
        packs = json.loads(value)
    except (TypeError, ValueError):
        return None
    if not isinstance(packs, list):
        return None
    socs = []
    for pack in packs:
        if not isinstance(pack, dict):
            continue
        soc = _number(pack.get("soc"), "soc")
        if soc is not None and 0 <= soc <= 100:
            socs.append(soc)
    return sum(socs) / len(socs) if socs else None


def parse_frame(raw):
    message = UiDatagram()
    try:
        message.ParseFromString(raw)
    except Exception as exc:
        raise ValueError("invalid chassis Protobuf frame") from exc
    if not message.HasField("robot_base"):
        return None
    try:
        pool = json.loads(message.robot_base.data_pool)
    except (TypeError, ValueError) as exc:
        raise ValueError("invalid chassis data pool") from exc
    if not isinstance(pool, dict):
        raise ValueError("invalid chassis data pool")
    current = _number(pool.get("battery/current"), "current")
    voltage_mv = _number(pool.get("battery/voltage"), "voltage")
    arrive = pool.get("charge_arrive")
    on_dock = arrive in (True, 1, "1") or (isinstance(arrive, (int, float)) and arrive != 0)
    return {
        "current_ma": current,
        "voltage_v": None if voltage_mv is None else voltage_mv / 1000.0,
        "charge_arrive": arrive,
        "on_dock": bool(on_dock),
        "soc_pct": _pack_soc(pool.get("multi_battery_info")),
        "battery_charge_count": _number(pool.get("battery/charge_num"), "charge count"),
        "loc_status": pool.get("loc_status"),
        "motor_enable": pool.get("motor_enable"),
    }


class ChargerReader:
    """Charging state over a ``charger`` view of the chassis AGVInfo stream.

    The Helios driver passes the view shared with ``battery``/``loco_state``
    (one websocket); without one a private stream is opened on the same URL.
    """

    def __init__(self, config, client=None):
        self.stale_timeout_s = float(config.get("charger_stale_timeout_s", 3))
        self.charging_current_min_ma = float(config.get("charging_current_min_ma", 500))
        self.current_is_negative = bool(config.get("charging_current_negative", False))
        self.require_on_dock = bool(config.get("require_on_dock", True))
        if client is None:
            from .feedback import SharedStreamFeedback
            client = SharedStreamFeedback(
                str(config.get("charger_state_url", "ws://192.168.0.100/ws/AGVInfo")),
                {"charger": parse_frame}, binary=True, max_msg_size=8 * 1024 * 1024,
                stale_timeout_s=self.stale_timeout_s).view("charger", self.stale_timeout_s)
        self.client = client

    def start(self):
        self.client.start()

    def stop(self):
        self.client.stop()

    def snapshot(self):
        raw = self.client.snapshot()
        reading = raw.get("charger") or None
        error = raw.get("error") or None
        if not raw.get("available") or reading is None:
            state = "stale" if raw.get("state") == "stale" else "not_reported"
            return {"available": False, "state": state, "age_ms": raw.get("age_ms"), "error": error}
        reading = dict(reading)
        current = reading.get("current_ma")
        current_value = current * (-1 if self.current_is_negative else 1) if current is not None else None
        charging = current_value is not None and current_value >= self.charging_current_min_ma
        confirmed = bool(charging and (reading.get("on_dock") or not self.require_on_dock))
        soc = reading.get("soc_pct")
        reading.update({
            "available": True,
            "state": "charging" if confirmed else "current_positive" if charging else "idle",
            "charging": bool(charging),
            "charge_confirmed": confirmed,
            "full": soc is not None and soc >= 98,
            "age_ms": raw.get("age_ms"),
        })
        return reading

    def wait_charging(self, timeout=30):
        deadline = time.monotonic() + max(1.0, float(timeout))
        last = None
        while time.monotonic() < deadline:
            last = self.snapshot()
            if last.get("charge_confirmed"):
                return last
            time.sleep(0.2)
        return last or {"available": False, "state": "not_reported"}
