"""Sony DualSense PS5 Controller sensor card plugin (``teleop_device``)."""

from __future__ import annotations

import threading
import time
from typing import Callable

from common.teleop_contract import (
    COMMAND_SCHEMA,
    GAMEPAD_FORMAT,
    GAMEPAD_TOPIC,
    build_gamepad_input,
    host_clock_id,
)
from common.vendor_runtime import tool as build_tool
from evdev_reader import (
    DEFAULT_READER_WATCHDOG_MS,
    DEVICE_NAME,
    DualSenseReader,
    ZERO_AXES,
    ZERO_BUTTONS,
)
from ros2 import GamepadRosPublisher


class DualSensePlugin:
    """Single-instance ``teleop_device`` sensor card publishing at 50 Hz."""

    PREFIX = "teleop_device"

    def __init__(
        self,
        config: dict | None = None,
        *,
        reader: DualSenseReader | None = None,
        publisher: GamepadRosPublisher | None = None,
        reader_factory: Callable[[dict], DualSenseReader] | None = None,
    ) -> None:
        cfg = dict(config or {})
        self.config = cfg
        self.publish_hz = max(1.0, min(200.0, float(cfg.get("publish_hz", 50))))
        self.deadzone = float(cfg.get("deadzone", 0.08))
        self.reader_watchdog_ms = float(
            cfg.get("reader_watchdog_ms", DEFAULT_READER_WATCHDOG_MS)
        )
        self.device_path = str(cfg.get("device_path", "") or "")
        self.topic = str(cfg.get("topic", GAMEPAD_TOPIC) or GAMEPAD_TOPIC)

        if reader is not None:
            self._reader = reader
        elif reader_factory is not None:
            self._reader = reader_factory(cfg)
        else:
            self._reader = DualSenseReader(
                device_path=self.device_path,
                deadzone=self.deadzone,
                reader_watchdog_ms=self.reader_watchdog_ms,
            )

        self._publisher = publisher if publisher is not None else GamepadRosPublisher(topic=self.topic)

        self._lock = threading.Lock()
        self._clock_id = host_clock_id()
        self._running = False
        self._generation = 0
        self._stop_event: threading.Event | None = None
        self._pub_thread: threading.Thread | None = None
        self._seq = 0
        self._published_count = 0
        self._last_error: str | None = None

    @property
    def running(self) -> bool:
        with self._lock:
            return self._running

    @property
    def connected(self) -> bool:
        return self._reader.connected

    def _topic_out(self) -> list[dict]:
        return [
            {
                "port_id": "gamepad",
                "topic": self.topic,
                "format": GAMEPAD_FORMAT,
                "schema": COMMAND_SCHEMA,
            }
        ]

    def get_tools(self) -> list[dict]:
        return [self.get_tool()]

    def get_tool(self) -> dict:
        return build_tool(
            self.PREFIX,
            "sensor",
            (
                "Sony DualSense (PS5) teleop input sensor publishing "
                "motus.teleop.command/1 (data/teleop-gamepad) commands at 50 Hz over ROS2."
            ),
            schema={
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["info", "start", "stop"],
                        "description": "Lifecycle action for the gamepad sensor",
                    },
                },
                "required": ["action"],
            },
            topic_out=self._topic_out(),
        )

    def start(self) -> dict:
        with self._lock:
            if self._running:
                return self._status_locked()
            self._generation += 1
            gen = self._generation
            stop_event = threading.Event()
            self._stop_event = stop_event
            self._running = True
            self._last_error = None

        try:
            self._publisher.start()
            self._reader.start()
        except Exception as exc:
            with self._lock:
                if self._generation == gen:
                    self._running = False
                    self._stop_event = None
                    self._last_error = str(exc)
            self._reader.stop()
            self._publisher.close()
            return {"state": "error", "error": str(exc), "topic_out": self._topic_out()}

        thread = threading.Thread(
            target=self._publish_loop,
            args=(gen, stop_event),
            name=f"dualsense-pub-{gen}",
            daemon=True,
        )
        aborted = False
        cleanup_needed = False
        with self._lock:
            if self._generation != gen or not self._running:
                aborted = True
                cleanup_needed = not self._running
            else:
                self._pub_thread = thread
        if aborted:
            stop_event.set()
            if cleanup_needed:
                self._reader.stop(timeout=2.0)
                self._publisher.close()
            return self.info()
        thread.start()
        print(
            f"[dualsense] gamepad sensor started ({self.publish_hz:.0f} Hz -> {self.topic})",
            flush=True,
        )
        return self.info()

    def stop(self) -> dict:
        with self._lock:
            was_running = self._running
            self._running = False
            self._generation += 1
            stop_event = self._stop_event
            pub_thread = self._pub_thread
            self._stop_event = None
            self._pub_thread = None

        if stop_event is not None:
            stop_event.set()
        if pub_thread is not None and pub_thread.is_alive():
            pub_thread.join(timeout=2.0)

        self._reader.stop(timeout=2.0)

        if was_running:
            # Emit one final fail-safe zeroed frame before closing publisher
            try:
                self._publish_failsafe_zero()
            except Exception:
                pass
            print("[dualsense] gamepad sensor stopped", flush=True)

        self._publisher.close()
        return self.info()

    def close(self) -> None:
        self.stop()

    def info(self) -> dict:
        with self._lock:
            return self._status_locked()

    def _status_locked(self) -> dict:
        diag = self._reader.state.diagnostics()
        status = {
            "state": "running" if self._running else "idle",
            "connected": self._reader.connected,
            "device_path": self._reader.active_device_path,
            "driver_layout": self._reader.driver_layout,
            "publish_hz": self.publish_hz,
            "published_count": self._published_count,
            "topic_out": self._topic_out(),
            **diag,
        }
        if self._last_error:
            status["error"] = self._last_error
        return status

    def _next_seq(self) -> int:
        with self._lock:
            self._seq += 1
            return self._seq

    def _publish_failsafe_zero(self) -> None:
        seq = self._next_seq()
        payload = build_gamepad_input(
            instance_id=self.PREFIX,
            device_id=DEVICE_NAME,
            clock_id=self._clock_id,
            sequence=seq,
            connection_epoch=self._reader.state.connection_epoch,
            space_epoch=0,
            received_monotonic_ns=time.monotonic_ns(),
            last_event_monotonic_ns=0,
            connected=False,
            active=False,
            deadman_left=False,
            deadman_right=False,
            boost=False,
            axes=dict(ZERO_AXES),
            buttons=dict(ZERO_BUTTONS),
        )
        self._publisher.publish_payload(payload)
        with self._lock:
            self._published_count += 1

    def _publish_loop(self, gen: int, stop_event: threading.Event) -> None:
        period = 1.0 / self.publish_hz
        next_tick = time.monotonic()
        while not stop_event.is_set():
            seq = self._next_seq()
            payload = self._reader.snapshot(seq=seq)
            try:
                self._publisher.publish_payload(payload)
                with self._lock:
                    if self._generation == gen:
                        self._published_count += 1
            except Exception as exc:
                with self._lock:
                    if self._generation == gen:
                        self._last_error = str(exc)

            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                stop_event.wait(delay)
            else:
                next_tick = time.monotonic()

    def dispatch(self, action: str, args: dict | None = None) -> dict | None:
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action in ("info", self.PREFIX):
            return self.info()
        return None
