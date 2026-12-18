"""Opt-in read-only interface to the installed gas-modbus UDP relay."""
import json
import math
import os
import socket
import threading
import time

from common.vendor_runtime import tool

UNITS = {"CO":"PPM", "H2S":"PPM", "O2":"%VOL", "EX":"%LEL", "CO2":"PPM", "NOX":"PPM"}
DISPLAY_CHANNELS = (
    ("co", "Carbon Monoxide", "ppm"),
    ("h2s", "Hydrogen Sulfide", "ppm"),
    ("o2", "Oxygen", "%VOL"),
    ("ex", "Combustible Gas", "%LEL"),
    ("co2", "Carbon Dioxide", "ppm"),
    ("nox", "Nitrogen Oxides", "ppm"),
)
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


def _format_display_value(value, unit):
    if value is None:
        return "—"
    number = float(value)
    rendered = str(int(number)) if number.is_integer() else f"{number:.3f}"
    return f"{rendered} {unit}"

class GasSensorPlugin:
    PREFIX = "gas_sensor"
    RESEND_INTERVAL_S = 15.0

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
        self._stop_pending = self._stop_needs_publish = False
        self._stop_sock = None

    def get_tool(self):
        return tool(
            "gas_sensor",
            "sensor",
            "Continuous six-gas concentrations with fixed channel units.",
            schema={"type": "object", "properties": {}},
            topic_out=[{"topic": self.topic, "format": "data/json"}],
        )

    def prepare_publisher(self):
        from std_msgs.msg import String
        if self.publisher is None:
            self.publisher = self.nodes.core.create_publisher(String, self.topic, 10)

    def start(self):
        # The bundle starts every card after publishers are registered.  The
        # relay is exclusive, so this is the only place the receiver opens.
        return self._open()

    def _refresh(self):
        """Re-register with the relay by sending read; the worker picks up the next sample."""
        if self.sock is None:
            return
        try:
            self.sock.send(b"read")
        except OSError:
            pass

    def _info(self):
        with self.lock:
            running = self.worker is not None and self.worker.is_alive() and not self.cancel.is_set()
            age = None if self.received_mono is None else time.monotonic()-self.received_mono
            fresh = running and not self.error and age is not None and age <= 3
            values = {
                label: _format_display_value(self.sample.get(key), unit) if fresh else "—"
                for key, label, unit in DISPLAY_CHANNELS
            }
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
                    # A single timeout is transient noise. Re-sync only after a
                    # real idle window proves the relay stopped talking.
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
                return {"state": "error", "error": "gas stop not confirmed; retry stop"}
            if self.cfg.get("enabled") is not True:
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
                self.sock = sock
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
                self.sock = None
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
        if action == "read":
            # Diagnose relay reachability without acquiring the exclusive receiver.
            try:
                probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                probe.settimeout(0.5)
                probe.connect(("127.0.0.1", 8686))
                probe.send(b"read")
                probe.close()
                return {"state": "ready", "reachable": True}
            except OSError:
                return {"state": "error", "error": "gas relay unreachable"}
        return None
