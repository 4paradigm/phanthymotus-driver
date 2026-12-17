"""Pure-Python Linux evdev reader for Sony DualSense (PS5) controllers.

Zero external dependencies: decodes native Linux ``struct input_event``
(``struct.Struct('llHHi')``) directly from ``/dev/input/event*``, auto-discovers
Sony DualSense (``054c:0ce6``) and DualSense Edge (``054c:0df2``) over both
USB-C and Bluetooth, normalizes axis ranges via ``EVIOCGABS`` with safe
fallbacks, resyncs on ``SYN_DROPPED`` via ``EVIOCGABS`` + ``EVIOCGKEY``, and
enforces level-based fail-safe zeroing on disconnect, deadman release, PS
emergency-stop latch, ``SYN_DROPPED``, or reader-thread stall.
"""

from __future__ import annotations

import math
import os
import select
import struct
import sys
import threading
import time
from pathlib import Path
from typing import Callable

try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX fallback
    fcntl = None  # type: ignore[assignment]


from common.teleop_contract import COMMAND_SCHEMA, build_gamepad_input, host_clock_id


SCHEMA_VERSION = COMMAND_SCHEMA
DEVICE_NAME = "sony_dualsense"
SONY_VENDOR_ID = "054c"
DUALSENSE_PRODUCT_IDS = frozenset({"0ce6", "0df2"})

# Native Linux struct input_event: timeval(long, long), u16 type, u16 code, s32 value
INPUT_EVENT_STRUCT = struct.Struct("llHHi")
# Linux struct input_absinfo: 6 x s32 (value, minimum, maximum, fuzz, flat, resolution)
INPUT_ABSINFO_STRUCT = struct.Struct("iiiiii")

# KEY_MAX = 0x2FF (767) -> 96 bytes covers all Linux key/button codes
KEY_BITMASK_BYTES = 96

# Default reader-thread heartbeat watchdog (ms). Linux evdev is level-based and
# emits zero EV_ABS events while a stick is held steady, so we monitor the
# reader loop's 50 ms select() heartbeat rather than raw event silence.
DEFAULT_READER_WATCHDOG_MS = 500.0

EV_SYN = 0x00
SYN_REPORT = 0x00
SYN_DROPPED = 0x03
EV_KEY = 0x01
EV_ABS = 0x03

# Linux input-event-codes.h ABS codes for DualSense (hid-playstation)
ABS_X = 0x00
ABS_Y = 0x01
ABS_Z = 0x02      # L2 analog trigger
ABS_RX = 0x03
ABS_RY = 0x04
ABS_RZ = 0x05     # R2 analog trigger
ABS_HAT0X = 0x10  # D-pad X (-1 left, +1 right)
ABS_HAT0Y = 0x11  # D-pad Y (-1 up, +1 down -> inverted to +1 up)

# Linux input-event-codes.h BTN codes for DualSense (hid-playstation)
BTN_SOUTH = 0x130   # Cross
BTN_EAST = 0x131    # Circle
BTN_NORTH = 0x133   # Triangle
BTN_WEST = 0x134    # Square
BTN_TL = 0x136      # L1
BTN_TR = 0x137      # R1
BTN_SELECT = 0x13A  # Create / Share
BTN_START = 0x13B   # Options
BTN_MODE = 0x13C    # PS
BTN_THUMBL = 0x13D  # L3
BTN_THUMBR = 0x13E  # R3

BUTTON_CODE_MAP: dict[int, str] = {
    BTN_SOUTH: "cross",
    BTN_EAST: "circle",
    BTN_NORTH: "triangle",
    BTN_WEST: "square",
    BTN_TL: "l1",
    BTN_TR: "r1",
    BTN_THUMBL: "l3",
    BTN_THUMBR: "r3",
    BTN_START: "options",
    BTN_SELECT: "create",
    BTN_MODE: "ps",
}

BUTTON_NAMES: tuple[str, ...] = (
    "cross",
    "circle",
    "triangle",
    "square",
    "l1",
    "r1",
    "l3",
    "r3",
    "options",
    "create",
    "ps",
)

STICK_AXES: tuple[int, ...] = (ABS_X, ABS_Y, ABS_RX, ABS_RY)
TRIGGER_AXES: tuple[int, ...] = (ABS_Z, ABS_RZ)
HAT_AXES: tuple[int, ...] = (ABS_HAT0X, ABS_HAT0Y)
ALL_AXES: tuple[int, ...] = STICK_AXES + TRIGGER_AXES + HAT_AXES

DEFAULT_ABS_RANGES: dict[int, tuple[int, int]] = {
    ABS_X: (0, 255),
    ABS_Y: (0, 255),
    ABS_Z: (0, 255),
    ABS_RX: (0, 255),
    ABS_RY: (0, 255),
    ABS_RZ: (0, 255),
    ABS_HAT0X: (-1, 1),
    ABS_HAT0Y: (-1, 1),
}

ZERO_AXES: dict[str, float | int] = {
    "lx": 0.0,
    "ly": 0.0,
    "rx": 0.0,
    "ry": 0.0,
    "l2": 0.0,
    "r2": 0.0,
    "dpad_x": 0,
    "dpad_y": 0,
}

ZERO_BUTTONS: dict[str, bool] = {name: False for name in BUTTON_NAMES}


def eviocgabs(axis: int) -> int:
    """Compute Linux ``EVIOCGABS(axis)`` ioctl request code (x86_64 & aarch64)."""
    return (2 << 30) | (INPUT_ABSINFO_STRUCT.size << 16) | (ord("E") << 8) | (0x40 + axis)


def eviocgkey(length: int = KEY_BITMASK_BYTES) -> int:
    """Compute Linux ``EVIOCGKEY(len)`` ioctl request code (x86_64 & aarch64)."""
    return (2 << 30) | (length << 16) | (ord("E") << 8) | 0x18


def query_abs_info(fd: int) -> tuple[dict[int, tuple[int, int]], dict[int, int]]:
    """Query axis ``(min, max)`` ranges and current values via ``EVIOCGABS``.

    Falls back cleanly to USB-C/Bluetooth defaults when ioctl is unsupported.
    """
    ranges = dict(DEFAULT_ABS_RANGES)
    current_values: dict[int, int] = {}
    if fcntl is None:
        return ranges, current_values
    for axis in ALL_AXES:
        buf = bytearray(INPUT_ABSINFO_STRUCT.size)
        try:
            fcntl.ioctl(fd, eviocgabs(axis), buf)
            value, minimum, maximum, _fuzz, _flat, _res = INPUT_ABSINFO_STRUCT.unpack(buf)
            if minimum < maximum:
                ranges[axis] = (minimum, maximum)
                current_values[axis] = value
        except OSError:
            continue
    return ranges, current_values


def query_key_states(fd: int) -> dict[str, bool] | None:
    """Query current kernel button states via ``EVIOCGKEY``.

    Returns ``None`` when ioctl is unsupported (e.g. non-evdev pipe in tests).
    """
    if fcntl is None:
        return None
    buf = bytearray(KEY_BITMASK_BYTES)
    try:
        fcntl.ioctl(fd, eviocgkey(len(buf)), buf)
    except OSError:
        return None
    states: dict[str, bool] = {}
    for code, name in BUTTON_CODE_MAP.items():
        byte_idx = code // 8
        bit_mask = 1 << (code % 8)
        states[name] = bool(byte_idx < len(buf) and (buf[byte_idx] & bit_mask))
    return states


def _has_capability_bit(cap_hex: str, bit: int, word_bits: int | None = None) -> bool:
    """Test whether ``bit`` is set in a Linux sysfs hex capability bitmask."""
    words = [w for w in cap_hex.strip().split() if w]
    if not words:
        return False
    if word_bits is None:
        word_bits = 64 if any(len(w) > 8 for w in words) or sys.maxsize > 2**32 else 32
    word_idx = bit // word_bits
    bit_in_word = bit % word_bits
    if word_idx >= len(words):
        return False
    word_val = int(words[-(word_idx + 1)], 16)
    return bool(word_val & (1 << bit_in_word))


def _event_sort_key(path: Path) -> tuple[int, str]:
    suffix = path.name.removeprefix("event")
    if suffix.isdigit():
        return (int(suffix), path.name)
    return (10**9, path.name)


def discover_dualsense_devices(
    sysfs_root: str | Path = "/sys/class/input",
    dev_root: str | Path = "/dev/input",
    *,
    verify_dev_exists: bool = True,
) -> list[str]:
    """Return all matching Sony DualSense / DualSense Edge gamepad evdev nodes.

    Results are sorted by ascending ``eventN`` index. Touchpad and Motion
    Sensors auxiliary nodes (sharing ``054c:0ce6`` / ``054c:0df2``) are
    filtered out.
    """
    sysfs = Path(sysfs_root)
    if not sysfs.is_dir():
        return []

    matches: list[str] = []
    candidates = sorted(
        (p for p in sysfs.iterdir() if p.name.startswith("event")),
        key=_event_sort_key,
    )
    for entry in candidates:
        device_dir = entry / "device"
        vendor_file = device_dir / "id" / "vendor"
        product_file = device_dir / "id" / "product"
        try:
            vendor = vendor_file.read_text(encoding="utf-8").strip().lower().zfill(4)
            product = product_file.read_text(encoding="utf-8").strip().lower().zfill(4)
        except OSError:
            continue

        if vendor != SONY_VENDOR_ID or product not in DUALSENSE_PRODUCT_IDS:
            continue

        name_file = device_dir / "name"
        if name_file.is_file():
            try:
                dev_name = name_file.read_text(encoding="utf-8").strip().lower()
                if "touchpad" in dev_name or "motion sensor" in dev_name:
                    continue
            except OSError:
                pass

        cap_key_file = device_dir / "capabilities" / "key"
        if cap_key_file.is_file():
            try:
                cap_hex = cap_key_file.read_text(encoding="utf-8").strip()
                if cap_hex and not _has_capability_bit(cap_hex, BTN_SOUTH):
                    continue
            except (OSError, ValueError):
                pass

        dev_path = Path(dev_root) / entry.name
        if verify_dev_exists and not dev_path.exists():
            continue
        matches.append(str(dev_path))

    return matches


def discover_dualsense_device(
    sysfs_root: str | Path = "/sys/class/input",
    dev_root: str | Path = "/dev/input",
    *,
    verify_dev_exists: bool = True,
) -> str | None:
    """Auto-discover the lowest-numbered Sony DualSense gamepad evdev node."""
    matches = discover_dualsense_devices(
        sysfs_root=sysfs_root,
        dev_root=dev_root,
        verify_dev_exists=verify_dev_exists,
    )
    if len(matches) > 1:
        print(
            f"[dualsense] multiple controllers found ({', '.join(matches)}); "
            f"binding lowest {matches[0]} (set config.yaml device_path to override)",
            flush=True,
        )
    return matches[0] if matches else None


def shape_stick_axis(
    raw: int,
    min_val: int,
    max_val: int,
    *,
    deadzone: float = 0.08,
    invert: bool = False,
) -> float:
    """Normalize a raw stick axis to ``[-1.0, 1.0]`` with deadzone and cubic shaping."""
    if max_val <= min_val:
        return 0.0
    center = 0.5 * (min_val + max_val)
    half_span = 0.5 * (max_val - min_val)
    norm = (raw - center) / half_span
    if invert:
        norm = -norm
    norm = max(-1.0, min(1.0, norm))

    dz = max(0.0, min(0.95, float(deadzone)))
    mag = abs(norm)
    if mag <= dz:
        return 0.0
    scaled = (mag - dz) / (1.0 - dz)
    # Smooth cubic shaping: zero slope at deadzone edge, 1.0 at full deflection
    shaped = scaled * scaled * scaled
    result = math.copysign(shaped, norm)
    return result if math.isfinite(result) else 0.0


def shape_trigger_axis(
    raw: int,
    min_val: int,
    max_val: int,
    *,
    deadzone: float = 0.08,
) -> float:
    """Normalize a raw trigger axis to ``[0.0, 1.0]`` with deadzone."""
    if max_val <= min_val:
        return 0.0
    norm = (raw - min_val) / (max_val - min_val)
    norm = max(0.0, min(1.0, norm))
    dz = max(0.0, min(0.95, float(deadzone)))
    if norm <= dz:
        return 0.0
    result = (norm - dz) / (1.0 - dz)
    return result if math.isfinite(result) else 0.0


def normalize_hat_axis(raw: int, *, invert: bool = False) -> int:
    """Normalize D-pad hat axis to ``{-1, 0, 1}``."""
    val = -raw if invert else raw
    if val < 0:
        return -1
    if val > 0:
        return 1
    return 0


class DualSenseState:
    """Thread-safe decoded DualSense state enforcing ``motus.gamepad/1`` safety.

    Linux ``evdev`` is level-based: holding a steady stick deflection emits zero
    ``EV_ABS`` events. Therefore, steady stick holds remain active as long as
    the device fd is open and the reader loop heartbeat stays within
    ``reader_watchdog_ms`` (default 500 ms). Fail-safe zeroing triggers on:
      - device disconnect / EOF / ``ENODEV``
      - reader thread stall (``now_mono - reader_alive_mono > reader_watchdog_ms``)
      - ``EV_SYN`` / ``SYN_DROPPED`` until ``SYN_REPORT`` + ioctl resync completes
      - ``PS`` emergency-stop latch (clears only after PS, L1, and R1 are all released)
      - neither ``L1`` nor ``R1`` deadman held
    """

    def __init__(
        self,
        *,
        deadzone: float = 0.08,
        reader_watchdog_ms: float = DEFAULT_READER_WATCHDOG_MS,
    ) -> None:
        self._lock = threading.Lock()
        self._deadzone = max(0.0, min(0.95, float(deadzone)))
        self._reader_watchdog_ms = max(50.0, float(reader_watchdog_ms))
        self._ranges: dict[int, tuple[int, int]] = dict(DEFAULT_ABS_RANGES)
        self._raw_axes: dict[int, int] = self._neutral_raw_axes(self._ranges)
        self._buttons: dict[str, bool] = dict(ZERO_BUTTONS)
        self._connected = False
        self._connection_epoch = 0
        self._instance_id = "teleop_device"
        self._device_id = DEVICE_NAME
        self._clock_id = host_clock_id()
        self._reader_alive_mono = 0.0
        self._last_event_mono_ns = 0
        self._syncing = False
        self._sync_report_seen = False
        self._ps_estop_latched = False

    @staticmethod
    def _neutral_raw_axes(ranges: dict[int, tuple[int, int]]) -> dict[int, int]:
        raw: dict[int, int] = {}
        for axis in STICK_AXES:
            lo, hi = ranges[axis]
            raw[axis] = (lo + hi) // 2
        for axis in TRIGGER_AXES:
            lo, _hi = ranges[axis]
            raw[axis] = lo
        for axis in HAT_AXES:
            raw[axis] = 0
        return raw

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connected

    @property
    def connection_epoch(self) -> int:
        with self._lock:
            return self._connection_epoch

    @property
    def syncing(self) -> bool:
        with self._lock:
            return self._syncing

    @property
    def needs_resync(self) -> bool:
        with self._lock:
            return self._syncing and self._sync_report_seen

    @property
    def ps_estop_latched(self) -> bool:
        with self._lock:
            return self._ps_estop_latched

    def _update_ps_latch_locked(self) -> None:
        if self._buttons.get("ps", False):
            self._ps_estop_latched = True
        elif (
            self._ps_estop_latched
            and not self._buttons.get("l1", False)
            and not self._buttons.get("r1", False)
        ):
            self._ps_estop_latched = False

    def set_abs_ranges(
        self,
        ranges: dict[int, tuple[int, int]],
        initial_values: dict[int, int] | None = None,
    ) -> None:
        with self._lock:
            merged = dict(DEFAULT_ABS_RANGES)
            for axis, bounds in ranges.items():
                if axis in ALL_AXES and len(bounds) == 2 and bounds[0] < bounds[1]:
                    merged[axis] = (int(bounds[0]), int(bounds[1]))
            self._ranges = merged
            self._raw_axes = self._neutral_raw_axes(merged)
            if initial_values:
                for axis, val in initial_values.items():
                    if axis in ALL_AXES:
                        self._raw_axes[axis] = int(val)

    def apply_resync(
        self,
        *,
        ranges: dict[int, tuple[int, int]] | None = None,
        abs_values: dict[int, int] | None = None,
        key_states: dict[str, bool] | None = None,
        now_mono: float | None = None,
    ) -> None:
        """Apply kernel ``EVIOCGABS`` + ``EVIOCGKEY`` state after ``SYN_DROPPED``."""
        ts = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            if ranges:
                merged = dict(self._ranges)
                for axis, bounds in ranges.items():
                    if axis in ALL_AXES and len(bounds) == 2 and bounds[0] < bounds[1]:
                        merged[axis] = (int(bounds[0]), int(bounds[1]))
                self._ranges = merged
            self._raw_axes = self._neutral_raw_axes(self._ranges)
            if abs_values:
                for axis, val in abs_values.items():
                    if axis in ALL_AXES:
                        self._raw_axes[axis] = int(val)
            self._buttons = dict(ZERO_BUTTONS)
            if key_states:
                for name in BUTTON_NAMES:
                    if name in key_states:
                        self._buttons[name] = bool(key_states[name])
            self._update_ps_latch_locked()
            self._syncing = False
            self._sync_report_seen = False
            self._reader_alive_mono = ts

    def touch_heartbeat(self, *, now_mono: float | None = None) -> None:
        """Refresh reader-loop liveness timestamp."""
        ts = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            if self._connected:
                self._reader_alive_mono = ts

    def mark_connected(
        self,
        connected: bool,
        *,
        now_mono: float | None = None,
        initial_keys: dict[str, bool] | None = None,
    ) -> None:
        ts = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            was_connected = self._connected
            self._connected = bool(connected)
            self._syncing = False
            self._sync_report_seen = False
            if not self._connected:
                self._raw_axes = self._neutral_raw_axes(self._ranges)
                self._buttons = dict(ZERO_BUTTONS)
                self._reader_alive_mono = 0.0
                self._ps_estop_latched = False
            else:
                if not was_connected:
                    self._connection_epoch += 1
                self._reader_alive_mono = ts
                if initial_keys:
                    self._buttons = {
                        name: bool(initial_keys.get(name, False)) for name in BUTTON_NAMES
                    }
                    self._update_ps_latch_locked()

    def _apply_event_locked(self, ev_type: int, ev_code: int, ev_value: int, ts: float) -> None:
        self._reader_alive_mono = ts
        if ev_type == EV_SYN:
            if ev_code == SYN_DROPPED:
                # Kernel dropped evdev events: immediately fail-safe zero and
                # discard partial events until SYN_REPORT + ioctl resync.
                self._raw_axes = self._neutral_raw_axes(self._ranges)
                self._buttons = dict(ZERO_BUTTONS)
                self._syncing = True
                self._sync_report_seen = False
                return
            if ev_code == SYN_REPORT:
                if self._syncing:
                    self._sync_report_seen = True
                    return
                self._last_event_mono_ns = int(ts * 1_000_000_000)
            return

        if self._syncing:
            return

        self._last_event_mono_ns = int(ts * 1_000_000_000)
        if ev_type == EV_KEY:
            name = BUTTON_CODE_MAP.get(ev_code)
            if name is not None:
                self._buttons[name] = bool(ev_value)
                self._update_ps_latch_locked()
        elif ev_type == EV_ABS:
            if ev_code in ALL_AXES:
                self._raw_axes[ev_code] = int(ev_value)

    def process_event(
        self,
        ev_type: int,
        ev_code: int,
        ev_value: int,
        *,
        now_mono: float | None = None,
    ) -> None:
        ts = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            self._apply_event_locked(ev_type, ev_code, ev_value, ts)

    def feed_bytes(self, data: bytes, *, now_mono: float | None = None) -> int:
        """Decode zero or more native Linux ``struct input_event`` records."""
        size = INPUT_EVENT_STRUCT.size
        usable = (len(data) // size) * size
        if usable == 0:
            return 0
        ts = time.monotonic() if now_mono is None else float(now_mono)
        count = 0
        with self._lock:
            for _sec, _usec, ev_type, ev_code, ev_value in INPUT_EVENT_STRUCT.iter_unpack(
                data[:usable]
            ):
                count += 1
                self._apply_event_locked(ev_type, ev_code, ev_value, ts)
        return count

    def snapshot(
        self,
        seq: int = 0,
        *,
        now_mono: float | None = None,
        now_wall_ms: int | None = None,
        instance_id: str | None = None,
        device_id: str | None = None,
        clock_id: str | None = None,
    ) -> dict:
        """Build a ``motus.teleop.command/1`` (``kind: "gamepad"``) payload with fail-safe gating."""
        mono = time.monotonic() if now_mono is None else float(now_mono)
        received_ns = time.monotonic_ns() if now_mono is None else int(mono * 1_000_000_000)

        with self._lock:
            connected = self._connected
            connection_epoch = self._connection_epoch
            alive_mono = self._reader_alive_mono
            last_event_mono_ns = self._last_event_mono_ns
            reader_stalled = (
                (not connected)
                or (alive_mono <= 0.0)
                or ((mono - alive_mono) * 1000.0 > self._reader_watchdog_ms)
            )
            if not connected or reader_stalled or self._syncing:
                buttons = dict(ZERO_BUTTONS)
                deadman_left = False
                deadman_right = False
                boost = False
                active = False
                axes = dict(ZERO_AXES)
            else:
                buttons = dict(self._buttons)
                deadman_left = bool(buttons["l1"])
                deadman_right = bool(buttons["r1"])
                boost = bool(buttons["l3"] or buttons["r3"])
                active = bool((deadman_left or deadman_right) and not self._ps_estop_latched)
                if active:
                    dz = self._deadzone
                    r = self._ranges
                    raw = self._raw_axes
                    axes = {
                        "lx": shape_stick_axis(raw[ABS_X], *r[ABS_X], deadzone=dz, invert=False),
                        "ly": shape_stick_axis(raw[ABS_Y], *r[ABS_Y], deadzone=dz, invert=True),
                        "rx": shape_stick_axis(raw[ABS_RX], *r[ABS_RX], deadzone=dz, invert=False),
                        "ry": shape_stick_axis(raw[ABS_RY], *r[ABS_RY], deadzone=dz, invert=True),
                        "l2": shape_trigger_axis(raw[ABS_Z], *r[ABS_Z], deadzone=dz),
                        "r2": shape_trigger_axis(raw[ABS_RZ], *r[ABS_RZ], deadzone=dz),
                        "dpad_x": normalize_hat_axis(raw[ABS_HAT0X], invert=False),
                        "dpad_y": normalize_hat_axis(raw[ABS_HAT0Y], invert=True),
                    }
                else:
                    axes = dict(ZERO_AXES)

        return build_gamepad_input(
            instance_id=instance_id or self._instance_id,
            device_id=device_id or self._device_id,
            clock_id=clock_id or self._clock_id,
            sequence=int(seq),
            connection_epoch=connection_epoch,
            space_epoch=0,
            received_monotonic_ns=received_ns,
            last_event_monotonic_ns=last_event_mono_ns,
            connected=connected,
            active=active,
            deadman_left=deadman_left,
            deadman_right=deadman_right,
            boost=boost,
            axes=axes,
            buttons=buttons,
        )


class DualSenseReader:
    """Background evdev reader with hotplug reconnect and clean stop semantics."""

    def __init__(
        self,
        *,
        device_path: str = "",
        deadzone: float = 0.08,
        reader_watchdog_ms: float = DEFAULT_READER_WATCHDOG_MS,
        reconnect_interval_s: float = 1.0,
        discover_fn: Callable[[], str | None] = discover_dualsense_device,
    ) -> None:
        self._configured_path = str(device_path or "").strip()
        self._reconnect_interval_s = max(0.05, float(reconnect_interval_s))
        self._discover_fn = discover_fn
        self.state = DualSenseState(
            deadzone=deadzone,
            reader_watchdog_ms=reader_watchdog_ms,
        )

        self._lock = threading.Lock()
        self._stop_event: threading.Event | None = None
        self._thread: threading.Thread | None = None
        self._active_path: str | None = None

    @property
    def active_device_path(self) -> str | None:
        with self._lock:
            return self._active_path

    @property
    def connected(self) -> bool:
        return self.state.connected

    def start(self) -> None:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            stop_event = threading.Event()
            thread = threading.Thread(
                target=self._run,
                args=(stop_event,),
                name="dualsense-evdev",
                daemon=True,
            )
            self._stop_event = stop_event
            self._thread = thread
        thread.start()

    def stop(self, timeout: float = 2.0) -> None:
        with self._lock:
            stop_event = self._stop_event
            thread = self._thread
            self._stop_event = None
            self._thread = None
            self._active_path = None
        if stop_event is not None:
            stop_event.set()
        if thread is not None and thread.is_alive():
            thread.join(timeout=timeout)
        self.state.mark_connected(False)

    def snapshot(
        self,
        seq: int = 0,
        *,
        now_mono: float | None = None,
        now_wall_ms: int | None = None,
        instance_id: str | None = None,
        device_id: str | None = None,
        clock_id: str | None = None,
    ) -> dict:
        return self.state.snapshot(
            seq=seq,
            now_mono=now_mono,
            now_wall_ms=now_wall_ms,
            instance_id=instance_id,
            device_id=device_id,
            clock_id=clock_id,
        )

    def _resolve_path(self) -> str | None:
        if self._configured_path:
            return self._configured_path if os.path.exists(self._configured_path) else None
        return self._discover_fn()

    def _run(self, stop_event: threading.Event) -> None:
        logged_waiting = False
        while not stop_event.is_set():
            path = self._resolve_path()
            if not path:
                if not logged_waiting:
                    print("[dualsense] waiting for Sony DualSense controller...", flush=True)
                    logged_waiting = True
                stop_event.wait(self._reconnect_interval_s)
                continue

            fd: int | None = None
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
                ranges, initial_values = query_abs_info(fd)
                initial_keys = query_key_states(fd)
                self.state.set_abs_ranges(ranges, initial_values)
                with self._lock:
                    self._active_path = path
                self.state.mark_connected(True, initial_keys=initial_keys)
                logged_waiting = False
                print(f"[dualsense] connected: {path}", flush=True)

                read_chunk = INPUT_EVENT_STRUCT.size * 64
                pending = b""
                while not stop_event.is_set():
                    ready, _, _ = select.select([fd], [], [], 0.05)
                    self.state.touch_heartbeat()
                    if not ready:
                        continue
                    try:
                        chunk = os.read(fd, read_chunk)
                    except BlockingIOError:
                        continue
                    except InterruptedError:
                        continue
                    if not chunk:
                        break
                    buf = pending + chunk
                    usable = (len(buf) // INPUT_EVENT_STRUCT.size) * INPUT_EVENT_STRUCT.size
                    if usable > 0:
                        self.state.feed_bytes(buf[:usable])
                        if self.state.needs_resync:
                            resync_ranges, resync_abs = query_abs_info(fd)
                            resync_keys = query_key_states(fd)
                            self.state.apply_resync(
                                ranges=resync_ranges,
                                abs_values=resync_abs,
                                key_states=resync_keys,
                            )
                            print(f"[dualsense] resynced after SYN_DROPPED on {path}", flush=True)
                    pending = buf[usable:]
            except OSError as exc:
                if not stop_event.is_set():
                    print(f"[dualsense] device error on {path}: {exc}", flush=True)
            finally:
                if fd is not None:
                    try:
                        os.close(fd)
                    except OSError:
                        pass
                was_connected = self.state.connected
                self.state.mark_connected(False)
                with self._lock:
                    self._active_path = None
                if was_connected and not stop_event.is_set():
                    print(f"[dualsense] disconnected: {path}", flush=True)

            if not stop_event.is_set():
                stop_event.wait(self._reconnect_interval_s)
