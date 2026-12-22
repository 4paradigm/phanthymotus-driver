"""Read-only gas telemetry with opt-in exclusive UDP relay acquisition."""

import json
import logging
import math
import os
import socket
import threading
import time

from common.vendor_runtime import tool

DISPLAY_CHANNELS = (
    ("co", "Carbon Monoxide", "ppm"),
    ("h2s", "Hydrogen Sulfide", "ppm"),
    ("o2", "Oxygen", "%VOL"),
    ("ex", "Combustible Gas", "%LEL"),
    ("co2", "Carbon Dioxide", "ppm"),
    ("nox", "Nitrogen Oxides", "ppm"),
)
UNITS = {key.upper(): unit.upper() for key, _, unit in DISPLAY_CHANNELS}
MAGIC = bytes.fromhex("22010f01")


def env_flag(name: str, default: bool) -> bool:
    """Deployment env overrides YAML; any value other than "true" fails closed."""
    value = os.environ.get(name)
    return default if value is None else value.strip().lower() == "true"


def gas_config(config: dict) -> dict:
    """Image defaults plus the deployment switch delivered through env_file."""
    section = config.get("gas_sensor")
    if section is not None and not isinstance(section, dict):
        logging.getLogger(__name__).warning("Invalid gas_sensor configuration; card disabled")
        return {"enabled": False}
    cfg = {"enabled": True, **(section or {})}
    cfg["enabled"] = env_flag("M20_GAS_SENSOR_ENABLED", cfg["enabled"] is True)
    return cfg


def decode_frame(raw: bytes) -> dict[str, float]:
    """Decode exactly the six verified gas concentrations; reject unverified extras."""
    if (
        len(raw) < 6
        or len(raw) > 8192
        or raw[:4] != MAGIC
        or int.from_bytes(raw[4:6], "big") != len(raw) - 6
    ):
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
    # Operational defaults, not vendor timing guarantees; see README.
    STALE_AFTER_S = 3.0
    RESEND_INTERVAL_S = 15.0

    def __init__(self, nodes, namespace, cfg):
        self.nodes, self.cfg = nodes, dict(cfg)
        # Only deployment-controlled configuration can authorize receiver takeover.
        # An explicit environment setting overrides YAML; invalid values fail closed.
        self.exclusive_authorized = env_flag(
            "M20_GAS_RELAY_EXCLUSIVE", self.cfg.get("allow_exclusive_registration") is True
        )
        self.topic = f"/{namespace}/lynx_m20/gas_sensor"
        self.lock = threading.RLock()
        self.lifecycle_lock = threading.RLock()
        self.cancel = threading.Event()
        self.worker = self.publisher = None
        self.sample = None
        self.received_mono = None
        self.error = None
        self._stop_pending = self._stop_needs_publish = False

    def get_tool(self):
        return tool(
            "gas_sensor",
            "sensor",
            "Continuous six-gas concentrations with fixed channel units.",
            schema={"type": "object", "properties": {}},
            topic_out=[{"topic": self.topic, "format": "data/json"}],
        )

    def prepare_publisher(self):
        if self.publisher is None:
            from std_msgs.msg import String

            self.publisher = self.nodes.core.create_publisher(String, self.topic, 10)

    def start(self):
        # DriverBundle.start_all() does not acquire the dispatch lock.
        with self.lifecycle_lock:
            return self._open()

    def _telemetry(self):
        with self.lock:
            running = (
                self.worker is not None and self.worker.is_alive() and not self.cancel.is_set()
            )
            age = None if self.received_mono is None else time.monotonic() - self.received_mono
            fresh = running and not self.error and age is not None and age <= self.STALE_AFTER_S
            values = {
                label: _format_display_value(self.sample.get(key), unit) if fresh else "—"
                for key, label, unit in DISPLAY_CHANNELS
            }
            blocked = self.cfg.get("enabled") is True and not self.exclusive_authorized
            state = (
                "error" if self.error or self._stop_pending else ("running" if running else "ready")
            )
            result = {**values, "state": state, "fresh": fresh, "age_s": age}
            if self.error:
                result["error"] = self.error
            elif blocked:
                result["error"] = (
                    "Exclusive relay registration requires on-site confirmation and M20_GAS_RELAY_EXCLUSIVE=true"
                )
            return result

    def _info(self):
        return {**self._telemetry(), "topic_out": self.get_tool()["topic_out"]}

    def _publish(self, stopped=False):
        from std_msgs.msg import String

        message = String()
        # Canvas renders each field; keep MCP topic metadata out of samples.
        sample = self._telemetry()
        if stopped:
            sample["state"] = "idle"
            sample.pop("error", None)
        message.data = json.dumps(sample, allow_nan=False)
        self.publisher.publish(message)

    def _clear_sample(self, error=None):
        with self.lock:
            self.sample = self.received_mono = None
            self.error = error

    def _loop(self, sock: socket.socket) -> None:
        last_fresh = False
        last_activity = time.monotonic()
        try:
            while not self.cancel.is_set():
                try:
                    raw = sock.recv(8193)
                except (socket.timeout, ConnectionRefusedError, ConnectionResetError):
                    # Timeouts and ICMP port-unreachable while the relay restarts
                    # are transient; values go stale and the receiver re-registers
                    # on the same socket once the relay has been silent long enough.
                    if last_fresh and not self._telemetry()["fresh"]:
                        self._publish()
                        last_fresh = False
                    if time.monotonic() - last_activity >= self.RESEND_INTERVAL_S:
                        last_activity = time.monotonic()
                        try:
                            sock.send(b"read")
                        except (ConnectionRefusedError, ConnectionResetError):
                            pass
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

                last_activity = time.monotonic()
                with self.lock:
                    self.sample, self.received_mono = sample, last_activity
                    self.error = None
                self._publish()
                last_fresh = True
        except Exception:
            # A publisher failure must also release the exclusive receiver.
            self._clear_sample("gas telemetry unavailable")
            try:
                # Best effort: revoke the last valid frame before releasing the socket.
                self._publish()
            except Exception:
                logging.getLogger(__name__).warning("Could not publish final gas invalidation")
        finally:
            sock.close()

    def _open(self):
        with self.lock:
            if self._stop_pending:
                return {"state": "error", "error": "gas stop not confirmed; retry stop"}
            # Keep resource acquisition safe even when constructed outside the bundle.
            if self.cfg.get("enabled") is not True:
                return {"state": "error", "error": "disabled"}
            if self.worker is not None and self.worker.is_alive():
                return self._info()
            blocked = not self.exclusive_authorized
        if blocked:
            # The bundle has already prepared the lane; report why it has no readings.
            self._clear_sample()
            if self.publisher is not None:
                try:
                    self._publish()
                    with self.lock:
                        self._stop_needs_publish = True
                except Exception:
                    with self.lock:
                        self.error = "gas blocked status publication failed"
                    return self._info()
            # Accept the lifecycle without claiming that acquisition is running.
            result = self._info()
            result.pop("error", None)
            return result

        # Resource acquisition and publisher creation happen outside the state lock.
        try:
            self.prepare_publisher()
        except (ImportError, OSError, RuntimeError, ValueError, TypeError):
            self._clear_sample("gas publisher unavailable")
            return {"state": "error", "error": "gas publisher unavailable"}
        self._clear_sample()
        self.cancel.clear()
        sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.settimeout(0.25)
            sock.connect((self.cfg.get("host", "127.0.0.1"), self.cfg.get("udp_port", 8686)))
            try:
                sock.send(b"read")
            except (ConnectionRefusedError, ConnectionResetError):
                # The worker retries registration after the usual silence interval.
                pass
            worker = threading.Thread(
                target=self._loop, args=(sock,), name="m20-gas_sensor-receiver", daemon=True
            )
            with self.lock:
                self.worker = worker
                start_result = self._info()
                # Report accepted lifecycle start deterministically. The worker
                # may fail immediately after this point and publish its error.
                start_result["state"] = "running"
            worker.start()
            sock = None  # The worker now owns the socket.
        except (OSError, RuntimeError, ValueError, OverflowError, TypeError):
            with self.lock:
                self.worker = None
            return {"state": "error", "error": "gas relay unavailable"}
        finally:
            if sock is not None:
                sock.close()
        return start_result

    def stop(self):
        with self.lifecycle_lock:
            self.cancel.set()
            with self.lock:
                worker = self.worker
                if worker is not None:
                    self._stop_pending = True

            # Join without the sample lock so info() and the receiver can finish.
            if worker is not None:
                worker.join(1)
                if worker.is_alive():
                    with self.lock:
                        self.error = "gas worker has not stopped; retry stop"
                    return {"state": "error", "error": self.error}

            with self.lock:
                self.worker = None
                self.sample = None
                self.received_mono = None
                needs_publish = worker is not None or self._stop_needs_publish
                self._stop_needs_publish = needs_publish

            if needs_publish:
                try:
                    self._publish(stopped=True)
                except Exception:
                    with self.lock:
                        self.error = "gas stopped state publication failed"
                        self._stop_needs_publish = True
                    return {**self._info(), "error": self.error}

            with self.lock:
                self._stop_needs_publish = False
                self._stop_pending = False
                self.error = None
            stopped = self._info()
            stopped.pop("error", None)
            return {**stopped, "state": "idle"}

    def dispatch(self, action: str, args: dict) -> dict:
        # Serialize lifecycle calls without holding the sample lock across join.
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action in ("info", self.PREFIX):
            return self._info()
        raise ValueError(f"Unsupported gas_sensor action: {action}")
