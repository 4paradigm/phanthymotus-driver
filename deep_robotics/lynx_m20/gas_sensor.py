"""Opt-in read-only interface to the installed Lynx M20 gas-modbus UDP relay."""

from __future__ import annotations

import json
import math
import os
import socket
import threading
import time

from common.vendor_runtime import action_schema, tool

UNITS = {
    "CO": "PPM",
    "H2S": "PPM",
    "O2": "%VOL",
    "EX": "%LEL",
    "CO2": "PPM",
    "NOX": "PPM",
}
MAGIC = bytes.fromhex("22010f01")
HEADER_SIZE = 6
MAX_FRAME_BYTES = 8192
RELAY_HOST = "127.0.0.1"
RELAY_PORT = 8686
REGISTER_PAYLOAD = b"read"
DEFAULT_STALE_AFTER_S = 3.0
DEFAULT_RECV_TIMEOUT_S = 0.25
AUTHORIZATION_ERROR = (
    "Exclusive relay registration requires on-site confirmation "
    "and M20_GAS_RELAY_EXCLUSIVE=true"
)


def _positive_float(value, name: str, *, upper: float | None = None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"gas_sensor.{name} must be a positive number")
    result = float(value)
    if not math.isfinite(result) or result <= 0 or (upper is not None and result > upper):
        bound = f"in (0, {upper:g}]" if upper is not None else "positive"
        raise ValueError(f"gas_sensor.{name} must be {bound}")
    return result


def _port_number(value) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= 65535:
        raise ValueError("gas_sensor.port must be an integer in 1..65535")
    return value


def decode_frame(raw: bytes | bytearray | memoryview) -> dict[str, float]:
    """Decode the six verified gas concentrations; reject malformed or extra channels."""
    if not isinstance(raw, (bytes, bytearray, memoryview)):
        raise ValueError("invalid gas relay frame")
    frame = bytes(raw)
    if (
        len(frame) < HEADER_SIZE
        or len(frame) > MAX_FRAME_BYTES
        or frame[:4] != MAGIC
        or int.from_bytes(frame[4:HEADER_SIZE], "big") != len(frame) - HEADER_SIZE
    ):
        raise ValueError("invalid gas relay frame")
    rows = json.loads(frame[HEADER_SIZE:].decode("utf-8"))
    if not isinstance(rows, list) or len(rows) != len(UNITS):
        raise ValueError("expected six channels")
    result: dict[str, float] = {}
    seen: set[str] = set()
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError("invalid channel")
        name = row.get("name")
        if (
            not isinstance(name, str)
            or name not in UNITS
            or name in seen
            or row.get("unit") != UNITS[name]
        ):
            raise ValueError("unexpected, duplicate or mismatched channel")
        raw_value = row.get("value")
        if isinstance(raw_value, bool) or not isinstance(raw_value, (int, float, str)):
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

    def __init__(self, nodes, namespace, cfg, *, monotonic=time.monotonic):
        if cfg is not None and not isinstance(cfg, dict):
            raise ValueError("gas_sensor config must be a mapping")
        self.nodes = nodes
        self.cfg = dict(cfg or {})
        self._monotonic = monotonic
        self.stale_after_s = _positive_float(
            self.cfg.get("stale_after_s", DEFAULT_STALE_AFTER_S),
            "stale_after_s",
        )
        self.relay_port = _port_number(self.cfg.get("port", RELAY_PORT))
        self.recv_timeout_s = _positive_float(
            self.cfg.get("recv_timeout_s", DEFAULT_RECV_TIMEOUT_S),
            "recv_timeout_s",
            upper=5.0,
        )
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
        self.worker = None
        self.publisher = None
        self._running = False
        self.sample = None
        self.received_mono = None
        self.error = None
        self._received_samples = 0
        self._rejected_frames = 0
        self._published_messages = 0
        self._stop_pending = False
        self._stop_needs_publish = False

    def _topic_out(self) -> list[dict[str, str]]:
        return [{"topic": self.topic, "format": "data/json"}]

    def get_tool(self):
        return tool(
            self.PREFIX,
            "sensor",
            (
                "Six verified gas concentrations only: CO, H2S, O2, EX, CO2 and NOX. "
                "Units are fixed by channel. Alarm interpretation, environment, "
                "device status and history are outside this card."
            ),
            schema=action_schema(
                {
                    "start": ([], "Start the authorized exclusive receiver"),
                    "stop": ([], "Stop receiving and release the local socket"),
                    "info": ([], "Read gas stream status"),
                    "query": ([], "Read fresh concentrations"),
                },
                {},
            ),
            topic_out=self._topic_out(),
        )

    def prepare_publisher(self):
        from std_msgs.msg import String

        if self.publisher is None:
            self.publisher = self.nodes.core.create_publisher(String, self.topic, 10)

    def start(self):
        # Explicit card start only: the GOS gas-modbus UDP relay retains a single receiver.
        pass

    def _is_fresh_locked(self, now: float) -> bool:
        running = self._running and not self.cancel.is_set()
        if not running or self.error or self.received_mono is None:
            return False
        return max(0.0, now - self.received_mono) <= self.stale_after_s

    def _telemetry(self, *, stopped: bool = False) -> dict:
        with self.lock:
            now = self._monotonic()
            running = False if stopped else (self._running and not self.cancel.is_set())
            age = None if (stopped or self.received_mono is None) else max(0.0, now - self.received_mono)
            fresh = False if stopped else self._is_fresh_locked(now)
            values = {name.lower(): None for name in UNITS}
            values.update({f"{name.lower()}_unit": unit for name, unit in UNITS.items()})
            if fresh and self.sample is not None:
                values.update(self.sample)
            if stopped:
                state = "idle"
                error = None
            elif self.error or self._stop_pending:
                state = "error"
                error = self.error or "gas stop not confirmed; retry stop"
            elif running:
                state = "running"
                error = None
            else:
                state = "idle"
                error = None
            payload = {
                **values,
                "state": state,
                "fresh": fresh,
                "age_s": None if age is None else round(age, 3),
            }
            if error is not None:
                payload["error"] = error
            return payload

    def _info(self) -> dict:
        with self.lock:
            telemetry = self._telemetry()
            state = "ready" if telemetry["state"] == "idle" else telemetry["state"]
            return {
                **telemetry,
                "state": state,
                "topic_out": self._topic_out(),
                "relay_authorized": self.exclusive_authorized,
                "received_samples": self._received_samples,
                "rejected_frames": self._rejected_frames,
                "published_messages": self._published_messages,
            }

    def _publish(self, *, stopped: bool = False) -> None:
        from std_msgs.msg import String

        if self.publisher is None:
            raise RuntimeError("gas publisher is not initialized")
        # Canvas renders every top-level key on data/json streams; keep published
        # telemetry flat without duplicating topic_out metadata.
        message = String()
        message.data = json.dumps(self._telemetry(stopped=stopped), allow_nan=False)
        self.publisher.publish(message)
        with self.lock:
            self._published_messages += 1

    def _clear_sample(self, error: str | None = None) -> None:
        with self.lock:
            self.sample = None
            self.received_mono = None
            self.error = error

    def _record_invalid_frame(self, error: str) -> None:
        with self.lock:
            self.sample = None
            self.received_mono = None
            self.error = error
            self._rejected_frames += 1

    def _record_failure(self, error: str) -> None:
        with self.lock:
            self._running = False
            self.sample = None
            self.received_mono = None
            self.error = error

    def _loop(self, sock) -> None:
        last_published: tuple[str, str | None] | None = None
        try:
            while not self.cancel.is_set():
                try:
                    raw = sock.recv(MAX_FRAME_BYTES + 1)
                except socket.timeout:
                    with self.lock:
                        still_fresh = self._is_fresh_locked(self._monotonic())
                    if last_published == ("fresh", None) and not still_fresh:
                        self._publish()
                        last_published = ("stale", None)
                    continue
                except OSError:
                    if not self.cancel.is_set():
                        self._record_failure("gas relay disconnected")
                        self._publish()
                    break

                if self.cancel.is_set():
                    break

                try:
                    sample = decode_frame(raw)
                except (ValueError, TypeError, KeyError, OverflowError):
                    self._record_invalid_frame("invalid relay frame")
                    if last_published != ("error", "invalid relay frame"):
                        self._publish()
                        last_published = ("error", "invalid relay frame")
                    continue

                with self.lock:
                    if self.cancel.is_set():
                        break
                    self.sample = sample
                    self.received_mono = self._monotonic()
                    self.error = None
                    self._received_samples += 1
                self._publish()
                last_published = ("fresh", None)
        except Exception:
            # A publisher failure must also release the exclusive receiver.
            if not self.cancel.is_set():
                self._record_failure("gas telemetry unavailable")
        finally:
            with self.lock:
                if self.worker is threading.current_thread():
                    self._running = False
            sock.close()

    def _open(self) -> dict:
        with self.lock:
            if self._stop_pending:
                return {"state": "error", "error": "gas stop not confirmed; retry stop"}
            if self.cfg.get("enabled", True) is not True:
                return {"state": "error", "error": "disabled"}
            worker = self.worker
            running = self._running
            cancelling = self.cancel.is_set()
        if worker is not None and worker.is_alive():
            if cancelling:
                return {"state": "error", "error": "gas worker still stopping"}
            if running:
                return {**self._telemetry(), "topic_out": self._topic_out()}
            # Previous worker already left its receive loop (e.g. relay disconnect) and is closing its socket.
            worker.join(1.0)
            if worker.is_alive():
                with self.lock:
                    self._stop_pending = True
                    self.error = "gas worker has not stopped; retry stop"
                return {"state": "error", "error": self.error}
        with self.lock:
            if not self.exclusive_authorized:
                return {"state": "error", "error": AUTHORIZATION_ERROR}
            self.prepare_publisher()
            self.worker = None
            self._running = False
            self._clear_sample()
            self.cancel.clear()

        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        except OSError:
            with self.lock:
                self.error = "gas relay unavailable"
            return {"state": "error", "error": "gas relay unavailable"}

        try:
            sock.settimeout(self.recv_timeout_s)
            sock.connect((RELAY_HOST, self.relay_port))
            sock.send(REGISTER_PAYLOAD)
            worker = threading.Thread(
                target=self._loop,
                args=(sock,),
                name="m20-gas_sensor-receiver",
                daemon=True,
            )
            with self.lock:
                self.worker = worker
                self._running = True
                worker.start()
                return {**self._telemetry(), "topic_out": self._topic_out()}
        except (OSError, RuntimeError):
            with self.lock:
                self.worker = None
                self._running = False
                self.error = "gas relay unavailable"
            sock.close()
            return {"state": "error", "error": "gas relay unavailable"}

    def stop(self) -> dict:
        with self.lifecycle_lock:
            self.cancel.set()
            with self.lock:
                worker = self.worker
                if worker is not None:
                    self._stop_pending = True
            if worker is not None:
                # The receiver owns the socket. Its read timeout bounds cancellation.
                worker.join(1.0)
                if worker.is_alive():
                    with self.lock:
                        self.error = "gas worker has not stopped; retry stop"
                    return {"state": "error", "error": self.error}
            with self.lock:
                self.worker = None
                self._running = False
                self._clear_sample()
                if worker is not None:
                    self._stop_pending = True
                    self._stop_needs_publish = True
                needs_publish = self._stop_needs_publish
            if needs_publish:
                try:
                    self._publish(stopped=True)
                except Exception:
                    with self.lock:
                        self.error = "gas stopped state publication failed"
                        return self._telemetry()
                with self.lock:
                    self._stop_needs_publish = False
            with self.lock:
                self._stop_pending = False
                self.error = None
                return self._telemetry(stopped=True)

    def dispatch(self, action, args):
        # Serialize lifecycle calls without holding the sample lock across join.
        if action == "start":
            with self.lifecycle_lock:
                return self._open()
        if action == "stop":
            return self.stop()
        if action == "info":
            return self._info()
        if action in ("query", self.PREFIX):
            return self._telemetry()
        raise ValueError(f"Unsupported gas_sensor action: {action}")
