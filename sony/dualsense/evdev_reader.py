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

from collections import deque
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

# Linux input-event-codes.h BTN codes (hid-playstation vs hid-generic)
BTN_SOUTH = 0x130   # hid-playstation: Cross | hid-generic: Square
BTN_EAST = 0x131    # hid-playstation: Circle | hid-generic: Cross
BTN_C = 0x132       # hid-generic only: Circle
BTN_NORTH = 0x133   # Triangle (both)
BTN_WEST = 0x134    # hid-playstation: Square | hid-generic: L1
BTN_Z = 0x135       # hid-generic only: R1
BTN_TL = 0x136      # hid-playstation: L1 | hid-generic: L2 digital
BTN_TR = 0x137      # hid-playstation: R1 | hid-generic: R2 digital
BTN_TL2 = 0x138     # hid-generic: Create
BTN_TR2 = 0x139     # hid-generic: Options
BTN_SELECT = 0x13A  # hid-playstation: Create | hid-generic: L3
BTN_START = 0x13B   # hid-playstation: Options | hid-generic: R3
BTN_MODE = 0x13C    # PS (both)
BTN_THUMBL = 0x13D  # hid-playstation: L3 | hid-generic: Touchpad click
BTN_THUMBR = 0x13E  # hid-playstation: R3 | hid-generic: Mic mute


class AxisSpec:
    __slots__ = ("name", "kind", "invert")

    def __init__(self, name: str, kind: str, invert: bool = False) -> None:
        self.name = name
        self.kind = kind  # "stick", "trigger", or "hat"
        self.invert = invert


class DriverLayout:
    __slots__ = ("name", "axes", "buttons", "stick_axes", "trigger_axes", "hat_axes")

    def __init__(self, name: str, axes: dict[int, AxisSpec], buttons: dict[int, str]) -> None:
        self.name = name
        self.axes = axes
        self.buttons = buttons
        self.stick_axes = tuple(code for code, spec in axes.items() if spec.kind == "stick")
        self.trigger_axes = tuple(code for code, spec in axes.items() if spec.kind == "trigger")
        self.hat_axes = tuple(code for code, spec in axes.items() if spec.kind == "hat")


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

HID_GENERIC_BUTTON_CODE_MAP: dict[int, str] = {
    BTN_SOUTH: "square",    # 0x130
    BTN_EAST: "cross",      # 0x131
    BTN_C: "circle",        # 0x132
    BTN_NORTH: "triangle",  # 0x133
    BTN_WEST: "l1",         # 0x134
    BTN_Z: "r1",            # 0x135
    BTN_TL2: "create",      # 0x138
    BTN_TR2: "options",     # 0x139
    BTN_SELECT: "l3",       # 0x13A
    BTN_START: "r3",        # 0x13B
    BTN_MODE: "ps",         # 0x13C
}

LAYOUT_HID_PLAYSTATION = DriverLayout(
    name="hid-playstation",
    axes={
        ABS_X: AxisSpec("lx", "stick", False),
        ABS_Y: AxisSpec("ly", "stick", True),
        ABS_RX: AxisSpec("rx", "stick", False),
        ABS_RY: AxisSpec("ry", "stick", True),
        ABS_Z: AxisSpec("l2", "trigger", False),
        ABS_RZ: AxisSpec("r2", "trigger", False),
        ABS_HAT0X: AxisSpec("dpad_x", "hat", False),
        ABS_HAT0Y: AxisSpec("dpad_y", "hat", True),
    },
    buttons=BUTTON_CODE_MAP,
)

# Verified on Jetson 5.15.148-tegra (sh-fr3) without CONFIG_HID_PLAYSTATION:
# ABS_Z/ABS_RZ carry the right stick (~128 at rest) and ABS_RX/ABS_RY carry L2/R2 (0 at rest).
LAYOUT_HID_GENERIC = DriverLayout(
    name="hid-generic",
    axes={
        ABS_X: AxisSpec("lx", "stick", False),
        ABS_Y: AxisSpec("ly", "stick", True),
        ABS_Z: AxisSpec("rx", "stick", False),
        ABS_RZ: AxisSpec("ry", "stick", True),
        ABS_RX: AxisSpec("l2", "trigger", False),
        ABS_RY: AxisSpec("r2", "trigger", False),
        ABS_HAT0X: AxisSpec("dpad_x", "hat", False),
        ABS_HAT0Y: AxisSpec("dpad_y", "hat", True),
    },
    buttons=HID_GENERIC_BUTTON_CODE_MAP,
)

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


def eviocgbit(ev_type: int, length: int = KEY_BITMASK_BYTES) -> int:
    """Compute Linux ``EVIOCGBIT(ev, len)`` ioctl request code (x86_64 & aarch64)."""
    return (2 << 30) | (length << 16) | (ord("E") << 8) | (0x20 + ev_type)


def _bit_is_set(buf: bytes | bytearray, code: int) -> bool:
    byte_idx = code // 8
    return byte_idx < len(buf) and bool(buf[byte_idx] & (1 << (code % 8)))


def detect_layout_from_key_bits(key_bits: bytes | bytearray) -> DriverLayout:
    """Detect ``hid-generic`` vs ``hid-playstation`` from an ``EVIOCGBIT(EV_KEY)`` bitmask.

    Under ``hid-generic``, HID Button Page 0x09 usages 1..15 map contiguously to
    ``0x130..0x13e``, setting both ``BTN_C`` (0x132) and ``BTN_Z`` (0x135).
    ``hid-playstation`` leaves both unset.
    """
    if _bit_is_set(key_bits, BTN_C) and _bit_is_set(key_bits, BTN_Z):
        return LAYOUT_HID_GENERIC
    return LAYOUT_HID_PLAYSTATION


def detect_driver_layout(
    device_path: str | Path,
    fd: int | None = None,
    *,
    sysfs_root: str | Path = "/sys/class/input",
) -> DriverLayout:
    """Auto-detect ``hid-generic`` vs ``hid-playstation`` for an opened DualSense node."""
    event_name = Path(device_path).name
    if event_name.startswith("event"):
        hid_dev = Path(sysfs_root) / event_name / "device" / "device"
        uevent = hid_dev / "uevent"
        if uevent.is_file():
            try:
                for line in uevent.read_text(encoding="utf-8").splitlines():
                    if line.startswith("DRIVER="):
                        drv = line.split("=", 1)[1].strip().lower()
                        if drv == "hid-generic":
                            return LAYOUT_HID_GENERIC
                        if drv == "playstation" or "playstation" in drv:
                            return LAYOUT_HID_PLAYSTATION
            except OSError:
                pass
        driver_link = hid_dev / "driver"
        if driver_link.is_symlink():
            try:
                drv = os.path.basename(os.readlink(driver_link)).lower()
                if drv == "hid-generic":
                    return LAYOUT_HID_GENERIC
                if drv == "playstation" or "playstation" in drv:
                    return LAYOUT_HID_PLAYSTATION
            except OSError:
                pass

    if fd is not None and fcntl is not None:
        buf = bytearray(KEY_BITMASK_BYTES)
        try:
            fcntl.ioctl(fd, eviocgbit(EV_KEY, len(buf)), buf)
            return detect_layout_from_key_bits(buf)
        except OSError:
            pass

    return LAYOUT_HID_PLAYSTATION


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


def query_key_states(
    fd: int,
    *,
    layout: DriverLayout = LAYOUT_HID_PLAYSTATION,
) -> dict[str, bool] | None:
    """Query current kernel button states via ``EVIOCGKEY`` using ``layout``.

    Returns ``None`` when ioctl is unsupported (e.g. non-evdev pipe in tests).
    """
    if fcntl is None:
        return None
    buf = bytearray(KEY_BITMASK_BYTES)
    try:
        fcntl.ioctl(fd, eviocgkey(len(buf)), buf)
    except OSError:
        return None
    return {name: _bit_is_set(buf, code) for code, name in layout.buttons.items()}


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
        layout: DriverLayout = LAYOUT_HID_PLAYSTATION,
    ) -> None:
        self._lock = threading.Lock()
        self._deadzone = max(0.0, min(0.95, float(deadzone)))
        self._reader_watchdog_ms = max(50.0, float(reader_watchdog_ms))
        self._layout: DriverLayout = layout
        self._ranges: dict[int, tuple[int, int]] = dict(DEFAULT_ABS_RANGES)
        self._raw_axes: dict[int, int] = self._neutral_raw_axes(self._ranges, self._layout)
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
        self._syn_dropped_count = 0
        self._reader_stall_count = 0
        self._disconnect_count = 0
        self._was_stalled = False
        self._prev_flags = {
            "deadman_left": False,
            "deadman_right": False,
            "active": False,
            "ps_estop_latched": False,
        }
        self._last_axes: dict[str, float | int] = dict(ZERO_AXES)
        self._last_buttons: dict[str, bool] = dict(ZERO_BUTTONS)
        self._recent_events: deque[dict] = deque(maxlen=30)

    def _record_event_locked(self, kind: str, detail: str = "") -> str:
        entry = {
            "ts_ms": int(time.time() * 1000),
            "event": kind,
            **({"detail": detail} if detail else {}),
        }
        self._recent_events.append(entry)
        return f"[dualsense] {kind}" + (f" {detail}" if detail else "")

    def diagnostics(self) -> dict:
        """Return bounded edge-triggered telemetry snapshot (survives stop/disconnect)."""
        with self._lock:
            return {
                "last_axes": dict(self._last_axes),
                "last_buttons": dict(self._last_buttons),
                "deadman_left": bool(self._prev_flags["deadman_left"]),
                "deadman_right": bool(self._prev_flags["deadman_right"]),
                "active": bool(self._prev_flags["active"]),
                "ps_estop_latched": bool(self._ps_estop_latched),
                "syn_dropped_count": self._syn_dropped_count,
                "reader_stall_count": self._reader_stall_count,
                "disconnect_count": self._disconnect_count,
                "recent_events": [dict(e) for e in self._recent_events],
            }

    @staticmethod
    def _neutral_raw_axes(
        ranges: dict[int, tuple[int, int]],
        layout: DriverLayout = LAYOUT_HID_PLAYSTATION,
    ) -> dict[int, int]:
        raw: dict[int, int] = {}
        for axis in layout.stick_axes:
            lo, hi = ranges[axis]
            raw[axis] = (lo + hi) // 2
        for axis in layout.trigger_axes:
            lo, _hi = ranges[axis]
            raw[axis] = lo
        for axis in layout.hat_axes:
            raw[axis] = 0
        return raw

    @property
    def layout(self) -> DriverLayout:
        with self._lock:
            return self._layout

    def set_layout(self, layout: DriverLayout) -> None:
        with self._lock:
            self._layout = layout
            self._raw_axes = self._neutral_raw_axes(self._ranges, self._layout)
            self._buttons = dict(ZERO_BUTTONS)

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
            self._raw_axes = self._neutral_raw_axes(merged, self._layout)
            if initial_values:
                for axis, val in initial_values.items():
                    if axis in self._layout.axes:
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
            self._raw_axes = self._neutral_raw_axes(self._ranges, self._layout)
            if abs_values:
                for axis, val in abs_values.items():
                    if axis in self._layout.axes:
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
        log_line: str | None = None
        with self._lock:
            was_connected = self._connected
            self._connected = bool(connected)
            self._syncing = False
            self._sync_report_seen = False
            if not self._connected:
                self._raw_axes = self._neutral_raw_axes(self._ranges, self._layout)
                self._buttons = dict(ZERO_BUTTONS)
                self._reader_alive_mono = 0.0
                self._ps_estop_latched = False
                self._was_stalled = False
                if was_connected:
                    self._disconnect_count += 1
                    log_line = self._record_event_locked(
                        "disconnected", f"disconnect_count={self._disconnect_count}"
                    )
            else:
                if not was_connected:
                    self._connection_epoch += 1
                    log_line = self._record_event_locked(
                        "connected",
                        f"layout={self._layout.name} epoch={self._connection_epoch}",
                    )
                self._reader_alive_mono = ts
                if initial_keys:
                    self._buttons = {
                        name: bool(initial_keys.get(name, False)) for name in BUTTON_NAMES
                    }
                    self._update_ps_latch_locked()
        if log_line is not None:
            print(log_line, flush=True)

    def _apply_event_locked(self, ev_type: int, ev_code: int, ev_value: int, ts: float) -> None:
        self._reader_alive_mono = ts
        if ev_type == EV_SYN:
            if ev_code == SYN_DROPPED:
                # Kernel dropped evdev events: immediately fail-safe zero and
                # discard partial events until SYN_REPORT + ioctl resync.
                self._raw_axes = self._neutral_raw_axes(self._ranges, self._layout)
                self._buttons = dict(ZERO_BUTTONS)
                self._syncing = True
                self._sync_report_seen = False
                self._syn_dropped_count += 1
                msg = self._record_event_locked(
                    "syn_dropped", f"count={self._syn_dropped_count}"
                )
                print(msg, flush=True)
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
            name = self._layout.buttons.get(ev_code)
            if name is not None:
                self._buttons[name] = bool(ev_value)
                self._update_ps_latch_locked()
        elif ev_type == EV_ABS:
            if ev_code in self._layout.axes:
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

        edge_logs: list[str] = []
        with self._lock:
            connected = self._connected
            connection_epoch = self._connection_epoch
            alive_mono = self._reader_alive_mono
            last_event_mono_ns = self._last_event_mono_ns
            stalled_heartbeat = (
                connected
                and alive_mono > 0.0
                and ((mono - alive_mono) * 1000.0 > self._reader_watchdog_ms)
            )
            reader_stalled = (not connected) or (alive_mono <= 0.0) or stalled_heartbeat
            if stalled_heartbeat and not self._was_stalled:
                self._was_stalled = True
                self._reader_stall_count += 1
                edge_logs.append(
                    self._record_event_locked(
                        "reader_stalled", f"count={self._reader_stall_count}"
                    )
                )
            elif not stalled_heartbeat and self._was_stalled:
                self._was_stalled = False
                edge_logs.append(self._record_event_locked("reader_recovered"))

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
                    axes = dict(ZERO_AXES)
                    for code, spec in self._layout.axes.items():
                        val = raw[code]
                        if spec.kind == "stick":
                            axes[spec.name] = shape_stick_axis(
                                val, *r[code], deadzone=dz, invert=spec.invert
                            )
                        elif spec.kind == "trigger":
                            axes[spec.name] = shape_trigger_axis(
                                val, *r[code], deadzone=dz
                            )
                        elif spec.kind == "hat":
                            axes[spec.name] = normalize_hat_axis(
                                val, invert=spec.invert
                            )
                else:
                    axes = dict(ZERO_AXES)

            self._last_axes = dict(axes)
            self._last_buttons = dict(buttons)
            new_flags = {
                "deadman_left": deadman_left,
                "deadman_right": deadman_right,
                "active": active,
                "ps_estop_latched": bool(self._ps_estop_latched),
            }
            for fname, fval in new_flags.items():
                if fval != self._prev_flags[fname]:
                    self._prev_flags[fname] = fval
                    edge_logs.append(self._record_event_locked(fname, f"{fname}={fval}"))

        for line in edge_logs:
            print(line, flush=True)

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

    @property
    def driver_layout(self) -> str | None:
        if not self.state.connected:
            return None
        return self.state.layout.name

    def resync_from_kernel(self, fd: int) -> None:
        """Query current kernel ABS ranges/values and KEY states for the active layout."""
        layout = self.state.layout
        ranges, abs_values = query_abs_info(fd)
        key_states = query_key_states(fd, layout=layout)
        self.state.apply_resync(
            ranges=ranges,
            abs_values=abs_values,
            key_states=key_states,
        )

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
                layout = detect_driver_layout(path, fd)
                self.state.set_layout(layout)
                self.state.mark_connected(True)
                self.resync_from_kernel(fd)
                with self._lock:
                    self._active_path = path
                logged_waiting = False
                print(
                    f"[dualsense] connected: {path} (layout={layout.name})",
                    flush=True,
                )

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
                            self.resync_from_kernel(fd)
                            print(
                                f"[dualsense] resynced after SYN_DROPPED on {path} (layout={layout.name})",
                                flush=True,
                            )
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
