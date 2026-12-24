"""Read the chassis charging telemetry and expose a Motus sensor card."""

from __future__ import annotations

import asyncio
import json
import math
import threading
import time

import aiohttp

from common.vendor_runtime import action_schema, tool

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
    def __init__(self, config):
        self.url = str(config.get("charger_state_url", "ws://192.168.0.100/ws/AGVInfo"))
        self.stale_timeout_s = float(config.get("charger_stale_timeout_s", 3))
        self.charging_current_min_ma = float(config.get("charging_current_min_ma", 500))
        self.current_is_negative = bool(config.get("charging_current_negative", False))
        self.require_on_dock = bool(config.get("require_on_dock", True))
        self._latest = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._error = None

    @property
    def available(self):
        return self._thread is not None and self._thread.is_alive()

    def start(self):
        if self._thread is None or not self._thread.is_alive():
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="helios-charger", daemon=True)
            self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3)
        with self._lock:
            self._latest = None

    def snapshot(self):
        with self._lock:
            reading = dict(self._latest) if self._latest else None
            error = self._error
        if reading is None:
            return {"available": False, "state": "not_reported", "error": error}
        age_ms = round((time.monotonic() - reading.pop("_received_at")) * 1000)
        if age_ms > self.stale_timeout_s * 1000:
            return {"available": False, "state": "stale", "age_ms": age_ms,
                    "error": error, **reading}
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
            "age_ms": age_ms,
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

    async def _receive(self):
        async with aiohttp.ClientSession() as session:
            ws = await session.ws_connect(self.url, max_msg_size=8 * 1024 * 1024,
                                          timeout=4)
            while not self._stop.is_set():
                try:
                    msg = await ws.receive(timeout=2)
                except asyncio.TimeoutError:
                    # No frame yet: keep the socket; staleness is judged from
                    # the last frame's age, not by reconnecting.
                    continue
                if msg.type in (aiohttp.WSMsgType.CLOSED, aiohttp.WSMsgType.CLOSING,
                                aiohttp.WSMsgType.ERROR):
                    raise ConnectionError("AGVInfo websocket closed")
                if msg.type != aiohttp.WSMsgType.BINARY:
                    continue
                try:
                    reading = parse_frame(msg.data)
                except ValueError as exc:
                    with self._lock:
                        self._error = str(exc)
                    continue
                if reading is None:
                    continue
                reading["_received_at"] = time.monotonic()
                with self._lock:
                    self._latest = reading
                    self._error = None
            await ws.close()

    def _run(self):
        while not self._stop.is_set():
            try:
                asyncio.run(self._receive())
            except Exception as exc:
                with self._lock:
                    self._error = str(exc) or type(exc).__name__
                time.sleep(1)


class ChargerSensor:
    PREFIX = "charger"

    def __init__(self, config, reader, ros2=None):
        self.config = config
        self.reader = reader
        self.ros2 = ros2
        self.node = None
        self.publisher = None
        self.namespace = str(config.get("ros_namespace", "rokae_helios"))

    def get_tool(self):
        schema = action_schema(
            {
                "info": ([], "查看充电遥测传感器接口"),
                "start": ([], "启动充电遥测发布"),
                "stop": ([], "停止充电遥测发布"),
                "status": ([], "读取当前充电遥测快照"),
            },
            {},
        )
        return tool(
            "charger",
            "sensor",
            "Helios 充电遥测：充电电流、电压、SOC、charge_arrive、是否在桩、是否充电中、是否充满。"
            "电流符号按厂家原始值输出，充电判定由 charging_current_negative 配置决定。",
            schema,
            topic_out=[{"topic": f"/{self.namespace}/state/charger", "format": "data/json"}],
        )

    def start(self):
        if self.node is not None:
            return {"state": "running"}
        if self.ros2 is None:
            return {"state": "unavailable", "error": "ROS is not available"}
        try:
            import rclpy
            from std_msgs.msg import String
            self.node = rclpy.create_node("helios_charger_sensor", context=self.ros2.ctx_core)
            self.publisher = self.node.create_publisher(
                String, f"/{self.namespace}/state/charger", 10)
            self.node.create_timer(1.0, self._tick)
            self.ros2.executor_core.add_node(self.node)
            return {"state": "running"}
        except Exception as exc:
            print(f"[charger] ROS sensor unavailable: {exc}", flush=True)
            self.node = self.publisher = None
            return {"state": "unavailable", "error": str(exc) or type(exc).__name__}

    def _tick(self):
        if self.publisher is None:
            return
        try:
            from std_msgs.msg import String
            self.publisher.publish(String(data=json.dumps(self.reader.snapshot(),
                                                          ensure_ascii=False,
                                                          allow_nan=False)))
        except Exception:
            pass

    def stop(self):
        if self.node is not None:
            try:
                self.ros2.executor_core.remove_node(self.node)
                self.node.destroy_node()
            except Exception:
                pass
            self.node = self.publisher = None
        return {"state": "idle"}

    def status(self):
        return {
            "state": "running" if self.node is not None else "stopped",
            "reading": self.reader.snapshot(),
        }

    def dispatch(self, action, args):
        if action in ("info", "charger"):
            return self.get_tool()
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "status":
            return self.status()
        return None
