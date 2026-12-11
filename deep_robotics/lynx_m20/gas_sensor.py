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

def decode_frame(raw):
    """Decode exactly the six verified gas concentrations; reject unverified extras."""
    if len(raw) < 6 or len(raw) > 8192 or raw[:4] != MAGIC or int.from_bytes(raw[4:6], "big") != len(raw)-6:
        raise ValueError("invalid gas relay frame")
    rows = json.loads(raw[6:])
    if not isinstance(rows, list) or len(rows) != len(UNITS):
        raise ValueError("expected six channels")
    result = {}
    seen = set()
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError("invalid channel")
        name = row.get("name")
        if name not in UNITS or name in seen or row.get("unit") != UNITS[name]:
            raise ValueError("unexpected, duplicate or mismatched channel")
        raw_value = row.get("value")
        if isinstance(raw_value, bool):
            raise ValueError("nonfinite concentration")
        value = float(raw_value)
        if not math.isfinite(value):
            raise ValueError("nonfinite concentration")
        seen.add(name)
        result[name.lower()] = value
    if seen != set(UNITS):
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
        self.received_mono = None
        self.error = None

    def get_tool(self):
        return tool("gas_sensor", "sensor", "Six verified gas concentrations only: CO, H2S, O2, EX, CO2 and NOX. Units are fixed by channel. Alarm interpretation, environment, device status and history are outside this card.", topic_out=[{"topic": self.topic, "format": "data/json"}])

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
            values = {k.lower(): None for k in UNITS}
            values.update({k.lower()+"_unit": v for k,v in UNITS.items()})
            if fresh:
                values.update(self.sample)
            state = "error" if self.error else ("running" if running else "idle")
            return {**values, "state": state, "fresh": fresh, "age_s": age,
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
                sample = decode_frame(raw)
                with self.lock:
                    if self.cancel.is_set(): break
                    self.sample, self.received_mono = sample, time.monotonic()
                    self.error = None
                self._publish()
                last_fresh = True
            except socket.timeout:
                if last_fresh and not self._info()["fresh"]:
                    self._publish()
                    last_fresh = False
            except (ValueError, TypeError, KeyError, OverflowError):
                with self.lock:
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
                return {"state":"error", "error":"exclusive relay registration not authorized; ask the deployment operator to set M20_GAS_RELAY_EXCLUSIVE=true after confirming sole receiver use"}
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
            self.sample = self.received_mono = self.error = None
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
            self.sample = self.received_mono = None
            self.error = None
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
