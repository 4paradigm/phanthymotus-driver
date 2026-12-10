"""Opt-in read-only interface to the installed gas-modbus UDP relay."""
import json
import math
import os
import socket
import threading
import time

from common.vendor_runtime import tool

UNITS = {"CO":"PPM", "H2S":"PPM", "O2":"%VOL", "EX":"%LEL", "CO2":"PPM", "NOX":"PPM"}
MAGIC = bytes.fromhex("22010f01")

ENV_FIELDS = {"temperature_c": "C", "humidity_pct": "%RH", "pressure_pa": "Pa",
              "instrument_fault": None, "calibration_status_raw": None}


def unknown_environment():
    return {**dict.fromkeys(ENV_FIELDS), "alarm_active": None, "alarm_semantics_verified": False}


def decode_frame(raw, verified_extensions=None):
    # The historic relay has exactly six gases. Extra names are accepted only
    # via an explicitly verified deployment mapping, never guessed registers.
    extensions = {} if verified_extensions is None else verified_extensions
    if not isinstance(extensions,dict):
        raise ValueError("invalid extension configuration")
    mapping = {}
    for field, spec in extensions.items():
        if field not in ENV_FIELDS or not isinstance(spec, dict):
            raise ValueError("invalid verified extension mapping")
        name, unit = spec.get("name"), spec.get("unit")
        if not isinstance(name,str) or not name or name in UNITS or name in mapping:
            raise ValueError("invalid extension name")
        if not isinstance(unit,str) or (ENV_FIELDS[field] is not None and unit!=ENV_FIELDS[field]):
            raise ValueError("invalid extension unit")
        mapping[name] = (field, unit)
    if len(raw) < 6 or len(raw) > 8192 or raw[:4] != MAGIC or int.from_bytes(raw[4:6], "big") != len(raw)-6:
        raise ValueError("invalid gas relay frame")
    rows = json.loads(raw[6:])
    if not isinstance(rows, list) or not len(UNITS)<=len(rows)<=len(UNITS)+len(mapping):
        raise ValueError("expected six channels")
    result = unknown_environment()
    seen = set()
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError("invalid channel")
        name = row.get("name")
        if name in mapping:
            field,unit = mapping[name]
            raw_value = row.get("value")
            if name in seen or row.get("unit") != unit or isinstance(raw_value, bool):
                raise ValueError("invalid extension")
            if field in ("instrument_fault", "calibration_status_raw"):
                # These are vendor status codes, not measurements: preserve
                # strings (including leading zeros) and integer codes verbatim.
                if type(raw_value) not in (str, int) or not str(raw_value) or len(str(raw_value)) > 128:
                    raise ValueError("invalid raw status value")
                value = raw_value
            else:
                value = float(raw_value)
                if not math.isfinite(value) or (field == "humidity_pct" and not 0 <= value <= 100) or (field == "pressure_pa" and value <= 0):
                    raise ValueError("invalid environment value")
            seen.add(name)
            result[field] = value
            continue
        if name not in UNITS or name in seen or row.get("unit") != UNITS[name]:
            raise ValueError("unexpected, duplicate or mismatched channel")
        seen.add(name)
        value = float(row["value"])
        if isinstance(row["value"], bool) or not math.isfinite(value):
            raise ValueError("nonfinite concentration")
        alarm=row["alarmStatus"]
        if type(alarm) not in (str,int) or len(str(alarm))>64:
            raise ValueError("invalid raw alarm code")
        key = name.lower()
        result.update({key: value, key+"_unit": UNITS[name], key+"_alarm": str(alarm)})
    if not set(UNITS).issubset(seen):
        raise ValueError("missing required gas channel")
    return result

class GasSensorPlugin:
    PREFIX = "gas_sensor"

    def __init__(self, nodes, namespace, cfg):
        self.nodes, self.cfg = nodes, dict(cfg)
        # Only deployment-controlled configuration can authorize receiver takeover.
        # An explicit environment setting overrides YAML; invalid values fail closed.
        override = os.environ.get("M20_GAS_RELAY_EXCLUSIVE")
        if override is not None:
            self.cfg["allow_exclusive_registration"] = override.strip().lower() == "true"
        self.exclusive_authorized = self.cfg.get("allow_exclusive_registration") is True
        self.topic = f"/{namespace}/lynx_m20/gas_sensor"
        self.lock = threading.RLock()
        self.lifecycle_lock = threading.RLock()
        self.cancel = threading.Event()
        self.worker = self.sock = self.publisher = None
        self.sample = None
        self.received_mono = self.received_at = None
        self.error = None
        self.rejected = 0

    def get_tool(self):
        return tool("gas_sensor", "sensor", "Six gas concentrations and verified optional environment fields; alarm meanings unknown, not a safety determination.", topic_out=[{"topic": self.topic, "format": "data/json"}])

    def prepare_publisher(self):
        from std_msgs.msg import String
        if self.publisher is None:
            self.publisher = self.nodes.core.create_publisher(String, self.topic, 10)

    def start(self):
        pass  # Explicit card start only: the relay has a single receiver.

    def _info(self):
        with self.lock:
            running = self.worker is not None and self.worker.is_alive() and not self.cancel.is_set()
            age = None if self.received_mono is None else time.monotonic()-self.received_mono
            fresh = running and age is not None and age <= 3
            values = {**unknown_environment(), **{k.lower(): None for k in UNITS}}
            values.update({k.lower()+"_unit": v for k,v in UNITS.items()})
            values.update({k.lower()+"_alarm": None for k in UNITS})
            if fresh:
                values.update(self.sample)
            return {**values, "state": "running" if running else "idle",
                    "fresh": fresh, "received_at": self.received_at, "age_s": age,
                    "exclusive_registration_authorized": self.exclusive_authorized,
                    "rejected_frames": self.rejected, "last_error": self.error,
                    "topic_out": self.get_tool()["topic_out"]}

    def _publish(self):
        from std_msgs.msg import String
        message = String()
        message.data = json.dumps(self._info(), allow_nan=False)
        self.publisher.publish(message)

    def _loop(self, sock):
        last_fresh = False
        while not self.cancel.is_set():
            try:
                raw = sock.recv(8193)
                sample = decode_frame(raw,self.cfg.get("verified_extensions"))
                with self.lock:
                    if self.cancel.is_set(): break
                    self.sample, self.received_mono, self.received_at = sample, time.monotonic(), time.time()
                    self.error = None
                self._publish()
                last_fresh = True
            except socket.timeout:
                if last_fresh and not self._info()["fresh"]:
                    self._publish()
                    last_fresh = False
            except (ValueError, TypeError, KeyError, OverflowError):
                with self.lock:
                    self.rejected += 1
                    self.error = "invalid relay frame"
                if last_fresh and not self._info()["fresh"]:
                    self._publish()
                    last_fresh = False
            except OSError:
                if not self.cancel.is_set():
                    with self.lock:
                        self.error = "gas relay disconnected"
                        self.sample = self.received_mono = None
                    self._publish()
                break

    def _open(self):
        with self.lock:
            if self.worker is not None and self.worker.is_alive():
                return self._info()
            if self.sock is not None:
                self.sock.close()
                self.sock = None
            # This changes the relay's destination. Never register without
            # an operator confirming exclusive use in the deployment config.
            if not self.exclusive_authorized:
                return {"state":"error", "error":"exclusive relay registration not authorized; ask the deployment operator to set M20_GAS_RELAY_EXCLUSIVE=true after confirming sole receiver use",
                        "exclusive_registration_authorized": False}
            self.prepare_publisher()
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                sock.settimeout(0.25)
                sock.connect(("127.0.0.1", 8686))
                sock.send(b"read")
            except OSError:
                sock.close()
                return {"state":"error", "error":"gas relay unavailable"}
            self.cancel.clear()
            self.sample = self.received_mono = self.received_at = self.error = None
            self.rejected = 0
            self.sock = sock
            self.worker = threading.Thread(target=self._loop, args=(sock,), daemon=True)
            self.worker.start()
            return self._info()

    def stop(self):
        with self.lifecycle_lock:
            return self._close()

    def _close(self):
        with self.lock:
            self.cancel.set()
            if self.sock:
                self.sock.close()
            worker = self.worker
        if worker:
            worker.join(1)
            if worker.is_alive():
                return {"state":"error", "error":"gas worker has not stopped"}
        with self.lock:
            self.worker = self.sock = None
            self.sample = self.received_mono = self.received_at = None
            if self.publisher is not None:
                self._publish()
            return self._info()

    def dispatch(self, action, args):
        # Serialize lifecycle calls without holding the sample lock across join.
        if action == "start":
            with self.lifecycle_lock: return self._open()
        if action == "stop": return self.stop()
        if action in ("info", "query", self.PREFIX): return self._info()
        return None
