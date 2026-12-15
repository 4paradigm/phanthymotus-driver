"""Opt-in read-only interface to the installed gas-modbus UDP relay."""
import json
import math
import os
import socket
import threading
import time

from common.vendor_runtime import action_schema, tool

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
        self.worker = self.publisher = None
        self.sample = None
        self.received_mono = None
        self.error = None
        self._fence = None
        self._stop_pending = self._stop_needs_publish = False

    def get_tool(self):
        return tool("gas_sensor", "sensor", "Six verified gas concentrations only: CO, H2S, O2, EX, CO2 and NOX. Units are fixed by channel. Alarm interpretation, environment, device status and history are outside this card.", schema=action_schema({
            "start": ([], "Start the authorized exclusive receiver"),
            "stop": ([], "Stop receiving and release the local socket"),
            "info": ([], "Read gas stream status"),
            "query": ([], "Read fresh concentrations"),
        }, {}), topic_out=[{"topic": self.topic, "format": "data/json"}])

    def prepare_publisher(self):
        from std_msgs.msg import String
        if self.publisher is None:
            bridged = getattr(self.nodes, "core_bridge", None) is not None
            self.publisher = self.nodes.core.create_publisher(
                String, self.topic, 10, **({"drainable": True} if bridged else {}))
            self._fence = self.publisher.fence if bridged else None

    def start(self):
        pass  # Explicit card start only: the relay has a single receiver.

    def _info(self):
        with self.lock:
            running = self.worker is not None and self.worker.is_alive() and not self.cancel.is_set()
            age = None if self.received_mono is None else time.monotonic()-self.received_mono
            fresh = running and not self.error and age is not None and age <= 3
            values = {k.lower(): None for k in UNITS}
            values.update({k.lower()+"_unit": v for k,v in UNITS.items()})
            if fresh:
                values.update(self.sample)
            state = "error" if self.error or self._stop_pending else ("running" if running else "idle")
            return {**values, "state": state, "fresh": fresh, "age_s": age,
                    "topic_out": self.get_tool()["topic_out"]}

    def _publish(self, stopped=False):
        from std_msgs.msg import String
        message = String()
        sample = self._info()
        if stopped:
            sample["state"] = "idle"
        message.data = json.dumps(sample, allow_nan=False)
        self.publisher.publish(message)

    def _clear_sample(self, error=None):
        with self.lock:
            self.sample = self.received_mono = None
            self.error = error

    def _loop(self, sock):
        last_fresh = False
        try:
            while not self.cancel.is_set():
                try:
                    raw = sock.recv(8193)
                except socket.timeout:
                    if last_fresh and not self._info()["fresh"]:
                        self._publish()
                        last_fresh = False
                    continue
                except OSError:
                    if not self.cancel.is_set():
                        self._clear_sample("gas relay disconnected")
                        self._publish()
                    break

                if self.cancel.is_set():
                    break
                try:
                    sample = decode_frame(raw)
                except (ValueError, TypeError, KeyError, OverflowError):
                    self._clear_sample("invalid relay frame")
                    if last_fresh:
                        self._publish()
                    last_fresh = False
                    continue

                with self.lock:
                    self.sample, self.received_mono = sample, time.monotonic()
                    self.error = None
                self._publish()
                last_fresh = True
        except Exception:
            # A publisher failure must also release the exclusive receiver.
            self._clear_sample("gas telemetry unavailable")
        finally:
            sock.close()

    def _open(self):
        with self.lock:
            if self._stop_pending:
                return {"state": "error", "error": "gas stream drain not confirmed; retry stop"}
            if self.cfg.get("enabled", True) is not True:
                return {"state": "error", "error": "disabled"}
            if self.worker is not None and self.worker.is_alive():
                if self.cancel.is_set():
                    return {"state": "error", "error": "gas worker still stopping"}
                return self._info()
            if not self.exclusive_authorized:
                return {
                    "state": "error",
                    "error": "Exclusive relay registration requires on-site confirmation and M20_GAS_RELAY_EXCLUSIVE=true",
                }
            self.prepare_publisher()
            self._clear_sample()
            self.cancel.clear()
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            except OSError:
                return {"state": "error", "error": "gas relay unavailable"}
            try:
                sock.settimeout(0.25)
                sock.connect(("127.0.0.1", 8686))
                sock.send(b"read")
                self.worker = threading.Thread(
                    target=self._loop, args=(sock,), name="m20-gas_sensor-receiver", daemon=True)
                self.worker.start()
            except (OSError, RuntimeError):
                self.worker = None
                sock.close()
                return {"state": "error", "error": "gas relay unavailable"}
            return self._info()

    def stop(self):
        with self.lifecycle_lock:
            self.cancel.set()
            worker = self.worker
            if worker is not None:
                self._stop_pending = True
                # The receiver owns the socket. Its read timeout bounds cancellation.
                worker.join(1)
                if worker.is_alive():
                    with self.lock:
                        self.error = "gas worker has not stopped; retry stop"
                    return {"state": "error", "error": self.error}
            with self.lock:
                self.worker = None
                self._clear_sample()
                if worker is not None:
                    self._stop_pending = self._stop_needs_publish = True
                if self._stop_needs_publish:
                    try:
                        self._publish(stopped=True)
                    except Exception:
                        self.error = "gas stopped state publication failed"
                        return {**self._info(), "error": self.error}
                    self._stop_needs_publish = False
            if self._stop_pending and self._fence is not None:
                try:
                    self._fence()
                except (OSError, RuntimeError, TimeoutError):
                    with self.lock:
                        self.error = "gas stream drain not confirmed; retry stop"
                        return {**self._info(), "error": self.error}
            with self.lock:
                self._stop_pending = False
                self.error = None
                return self._info()

    def dispatch(self, action, args):
        # Serialize lifecycle calls without holding the sample lock across join.
        if action == "start":
            with self.lifecycle_lock: return self._open()
        if action == "stop": return self.stop()
        if action in ("info", "query", self.PREFIX): return self._info()
        return None
