"""Read-only gas telemetry with opt-in exclusive UDP relay acquisition."""

import json
import logging
import math
import os
import socket
import threading
from time import monotonic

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
    return result


def _format_display_value(value: float | None, unit: str) -> str:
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

    def __init__(self, nodes, cfg: dict, namespace: str):
        self.nodes, self.cfg = nodes, dict(cfg)
        # Only deployment-controlled configuration can authorize receiver takeover.
        # An explicit environment setting overrides YAML; invalid values fail closed.
        self.exclusive_authorized = self.cfg.get("enabled") is True and env_flag(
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

    def get_tool(self) -> dict:
        return tool(
            "gas_sensor",
            "sensor",
            "Continuous six-gas concentrations with fixed channel units.",
            topic_out=[{"topic": self.topic, "format": "data/json"}],
        )

    def prepare_publisher(self) -> None:
        if self.publisher is None:
            try:
                from std_msgs.msg import String

                self.publisher = self.nodes.core.create_publisher(String, self.topic, 10)
            except Exception as exc:
                self._clear_sample("gas publisher unavailable")
                logging.getLogger(__name__).warning(
                    "gas_sensor registered without a publisher (%s); start will report error",
                    type(exc).__name__,
                )

    def start(self) -> dict:
        # DriverBundle.start_all() does not acquire the dispatch lock.
        with self.lifecycle_lock:
            return self._open()

    def _telemetry(self) -> dict:
        with self.lock:
            running = (
                self.worker is not None and self.worker.is_alive() and not self.cancel.is_set()
            )
            age = None if self.received_mono is None else monotonic() - self.received_mono
            fresh = running and not self.error and age is not None and age <= self.STALE_AFTER_S
            values = {
                label: _format_display_value(self.sample.get(key), unit) if fresh else "—"
                for key, label, unit in DISPLAY_CHANNELS
            }
            state = (
                "error" if self.error or self._stop_pending else ("running" if running else "ready")
            )
            result = {**values, "state": state, "fresh": fresh, "age_s": age}
            if self.error:
                result["error"] = self.error
            elif not self.exclusive_authorized:
                result["error"] = (
                    "Exclusive relay registration requires on-site confirmation and M20_GAS_RELAY_EXCLUSIVE=true"
                )
            return result

    def _info(self) -> dict:
        return {**self._telemetry(), "topic_out": self.get_tool()["topic_out"]}

    def _publish(self, stopped: bool = False) -> None:
        from std_msgs.msg import String

        message = String()
        # Canvas renders each field; keep MCP topic metadata out of samples.
        sample = self._telemetry()
        if stopped:
            sample["state"] = "idle"
            sample.pop("error", None)
        message.data = json.dumps(sample, allow_nan=False)
        self.publisher.publish(message)

    def _clear_sample(self, error: str | None = None) -> None:
        with self.lock:
            self.sample = self.received_mono = None
            self.error = error

    def _publish_sample(self) -> bool:
        # Keep the exclusive receiver on a transient DDS error. The next valid
        # datagram clears the fault, or the next timeout retries invalidation.
        try:
            self._publish()
        except Exception:
            with self.lock:
                self._clear_sample(self.error or "gas telemetry publication failed")
            return False
        return True

    def _loop(self, sock: socket.socket) -> None:
        needs_invalidation = False
        last_activity = monotonic()
        try:
            while not self.cancel.is_set():
                try:
                    raw = sock.recv(8193)
                except (socket.timeout, ConnectionRefusedError, ConnectionResetError):
                    # Timeouts and ICMP port-unreachable while the relay restarts
                    # are transient; values go stale and the receiver re-registers
                    # on the same socket once the relay has been silent long enough.
                    if self.cancel.is_set():
                        break
                    if needs_invalidation and not self._telemetry()["fresh"]:
                        needs_invalidation = not self._publish_sample()
                    if monotonic() - last_activity >= self.RESEND_INTERVAL_S:
                        last_activity = monotonic()
                        try:
                            sock.send(b"read")
                        except (ConnectionRefusedError, ConnectionResetError):
                            pass
                    continue

                if self.cancel.is_set():
                    break
                try:
                    sample = decode_frame(raw)
                except (ValueError, TypeError, KeyError, OverflowError):
                    self._clear_sample("invalid relay frame")
                    if needs_invalidation:
                        needs_invalidation = not self._publish_sample()
                    continue

                last_activity = monotonic()
                with self.lock:
                    self.sample, self.received_mono = sample, last_activity
                    self.error = None
                self._publish_sample()
                # A failed publish can leave an earlier fresh frame on Canvas.
                # Invalidate it on silence, even if this send did not succeed.
                needs_invalidation = True
        except Exception as exc:
            if not self.cancel.is_set():
                reason = (
                    "gas relay disconnected"
                    if isinstance(exc, OSError)
                    else "gas telemetry unavailable"
                )
                self._clear_sample(reason)
                # There will be no next tick. Allow one last retry before releasing the socket.
                for _ in range(2):
                    if self._publish_sample():
                        break
                else:
                    logging.getLogger(__name__).warning("Could not publish final gas invalidation")
        finally:
            sock.close()

    def _open(self) -> dict:
        with self.lock:
            if self._stop_pending:
                return {"state": "error", "error": "gas stop not confirmed; retry stop"}
            if self.worker is not None and self.worker.is_alive():
                return self._info()
        if self.publisher is None:
            self._clear_sample("gas publisher unavailable")
            return self._info()
        self._clear_sample()
        if not self.exclusive_authorized:
            try:
                self._publish()
            except Exception:
                self._clear_sample("gas blocked status publication failed")
                return self._info()
            with self.lock:
                self._stop_needs_publish = True
            return self._info()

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
                self._clear_sample("gas relay unavailable")
                self._stop_needs_publish = True
            try:
                self._publish()
            except Exception:
                logging.getLogger(__name__).warning("Could not publish gas relay failure")
            return self._info()
        finally:
            if sock is not None:
                sock.close()
        return start_result

    def stop(self) -> dict:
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
                        self._stop_pending = True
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
