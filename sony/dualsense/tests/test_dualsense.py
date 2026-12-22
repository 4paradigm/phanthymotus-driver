"""Offline unit tests for Sony DualSense (PS5) Motus driver."""

from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
import urllib.request
from pathlib import Path

import pytest
import yaml

DRIVER_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = DRIVER_DIR.parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

# Load bare driver modules without polluting sys.path / sys.modules for other
# drivers (e.g. franka/fr3/device.py) when pytest collects multiple suites.
_DRIVER_MODS = ("evdev_reader", "ros2", "device", "main")
_saved_modules = {name: sys.modules.pop(name, None) for name in _DRIVER_MODS}
_added_driver_path = str(DRIVER_DIR) not in sys.path
if _added_driver_path:
    sys.path.insert(0, str(DRIVER_DIR))
try:
    import evdev_reader  # noqa: E402
    import ros2  # noqa: E402
    import device  # noqa: E402
    import main as driver_main  # noqa: E402
finally:
    if _added_driver_path and str(DRIVER_DIR) in sys.path:
        sys.path.remove(str(DRIVER_DIR))
    for _name in _DRIVER_MODS:
        sys.modules.pop(_name, None)
        if _saved_modules[_name] is not None:
            sys.modules[_name] = _saved_modules[_name]
from common.teleop_contract import (  # noqa: E402
    COMMAND_SCHEMA,
    GAMEPAD_AXES,
    GAMEPAD_BUTTONS,
    GAMEPAD_FORMAT,
    GAMEPAD_KIND,
    GAMEPAD_TOPIC,
    host_clock_id,
    validate_gamepad_input,
)


def pack_event(ev_type: int, ev_code: int, ev_value: int, sec: int = 1, usec: int = 0) -> bytes:
    return evdev_reader.INPUT_EVENT_STRUCT.pack(sec, usec, ev_type, ev_code, ev_value)


def _axes(payload: dict) -> dict[str, float]:
    return {k: v["value"][0] for k, v in payload["controls"]["axes"].items()}


def _buttons(payload: dict) -> dict[str, bool]:
    return {k: v["pressed"] for k, v in payload["controls"]["buttons"].items()}


def assert_contract_shape(payload: dict) -> None:
    admitted = validate_gamepad_input(
        payload,
        clock_id=payload["clock_id"],
        now_ns=payload["received_monotonic_ns"],
    )
    assert admitted["schema"] == COMMAND_SCHEMA
    assert admitted["kind"] == GAMEPAD_KIND
    assert admitted["device_id"] == "sony_dualsense"
    assert set(admitted["controls"]["axes"].keys()) == set(GAMEPAD_AXES)
    assert set(admitted["controls"]["buttons"].keys()) == set(GAMEPAD_BUTTONS)


# ---------------------------------------------------------------------------
# Binary input_event decoding, USB-C & Bluetooth axis normalization
# ---------------------------------------------------------------------------


def test_usb_binary_input_event_decode_and_y_inversion() -> None:
    state = evdev_reader.DualSenseState(deadzone=0.08, reader_watchdog_ms=500.0)
    state.mark_connected(True, now_mono=10.0)

    # Hold L1 deadman, push left stick right & up (Y=0 is up on Linux!),
    # right stick left & down (Y=255 is down), L2 half, R2 full, D-pad up-right
    blob = b"".join(
        [
            pack_event(evdev_reader.EV_KEY, evdev_reader.BTN_TL, 1),
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_X, 255),
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_Y, 0),
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_RX, 0),
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_RY, 255),
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_Z, 128),
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_RZ, 255),
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_HAT0X, 1),
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_HAT0Y, -1),
            pack_event(evdev_reader.EV_SYN, evdev_reader.SYN_REPORT, 0),
        ]
    )
    decoded = state.feed_bytes(blob, now_mono=10.05)
    assert decoded == 10

    snap = state.snapshot(seq=42, now_mono=10.08)
    assert_contract_shape(snap)
    assert snap["sequence"] == 42
    assert snap["clock_id"] == host_clock_id()
    assert snap["connection_epoch"] == 1
    assert snap["last_event_monotonic_ns"] == int(10.05 * 1_000_000_000)
    assert snap["connected"] is True
    assert snap["active"] is True
    assert snap["deadman_left"] is True
    assert snap["deadman_right"] is False
    assert snap["boost"] is False

    axes = _axes(snap)
    assert axes["lx"] == pytest.approx(1.0)
    assert axes["ly"] == pytest.approx(1.0)    # inverted from Linux Y=0
    assert axes["rx"] == pytest.approx(-1.0)
    assert axes["ry"] == pytest.approx(-1.0)   # inverted from Linux Y=255
    assert 0.4 < axes["l2"] < 0.55
    assert axes["r2"] == pytest.approx(1.0)
    assert axes["dpad_x"] == 1.0
    assert axes["dpad_y"] == 1.0                 # inverted from Linux HAT0Y=-1


def test_bluetooth_signed_16bit_abs_ranges_via_set_abs_ranges() -> None:
    state = evdev_reader.DualSenseState(deadzone=0.08, reader_watchdog_ms=500.0)
    state.set_abs_ranges(
        {
            evdev_reader.ABS_X: (-32768, 32767),
            evdev_reader.ABS_Y: (-32768, 32767),
            evdev_reader.ABS_RX: (-32768, 32767),
            evdev_reader.ABS_RY: (-32768, 32767),
            evdev_reader.ABS_Z: (0, 1023),
            evdev_reader.ABS_RZ: (0, 1023),
        }
    )
    state.mark_connected(True, now_mono=20.0)

    blob = b"".join(
        [
            pack_event(evdev_reader.EV_KEY, evdev_reader.BTN_TR, 1),
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_X, 32767),
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_Y, -32768),
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_RZ, 1023),
        ]
    )
    state.feed_bytes(blob, now_mono=20.01)
    snap = state.snapshot(seq=1, now_mono=20.02)
    assert snap["active"] is True
    assert snap["deadman_right"] is True
    assert _axes(snap)["lx"] == pytest.approx(1.0)
    assert _axes(snap)["ly"] == pytest.approx(1.0)
    assert _axes(snap)["r2"] == pytest.approx(1.0)


def test_deadzone_and_cubic_shaping() -> None:
    # Center / inside deadzone -> 0.0
    assert evdev_reader.shape_stick_axis(128, 0, 255, deadzone=0.08) == 0.0
    assert evdev_reader.shape_stick_axis(135, 0, 255, deadzone=0.08) == 0.0
    assert evdev_reader.shape_stick_axis(120, 0, 255, deadzone=0.08) == 0.0

    # Mid deflection -> strictly smaller magnitude than linear (cubic shaping)
    mid = evdev_reader.shape_stick_axis(192, 0, 255, deadzone=0.08)
    assert 0.0 < mid < 0.25

    # Odd symmetry
    mid_neg = evdev_reader.shape_stick_axis(63, 0, 255, deadzone=0.08)
    assert mid_neg == pytest.approx(-mid, abs=1e-6)

    # Full deflection -> ±1.0
    assert evdev_reader.shape_stick_axis(255, 0, 255, deadzone=0.08) == pytest.approx(1.0)
    assert evdev_reader.shape_stick_axis(0, 0, 255, deadzone=0.08) == pytest.approx(-1.0)
    assert evdev_reader.shape_stick_axis(0, 0, 255, deadzone=0.08, invert=True) == pytest.approx(1.0)

    # Trigger deadzone
    assert evdev_reader.shape_trigger_axis(10, 0, 255, deadzone=0.08) == 0.0
    assert evdev_reader.shape_trigger_axis(255, 0, 255, deadzone=0.08) == pytest.approx(1.0)


def test_all_buttons_and_boost_mapping() -> None:
    state = evdev_reader.DualSenseState()
    state.mark_connected(True, now_mono=5.0)

    for code in evdev_reader.BUTTON_CODE_MAP:
        state.process_event(evdev_reader.EV_KEY, code, 1, now_mono=5.01)
    snap = state.snapshot(seq=1, now_mono=5.02)
    assert all(_buttons(snap).values())
    assert snap["deadman_left"] is True
    assert snap["deadman_right"] is True
    assert snap["boost"] is True

    # Release L3, keep R3 -> boost stays True
    state.process_event(evdev_reader.EV_KEY, evdev_reader.BTN_THUMBL, 0, now_mono=5.03)
    snap2 = state.snapshot(seq=2, now_mono=5.04)
    assert snap2["boost"] is True

    # Release R3 -> boost becomes False
    state.process_event(evdev_reader.EV_KEY, evdev_reader.BTN_THUMBR, 0, now_mono=5.05)
    snap3 = state.snapshot(seq=3, now_mono=5.06)
    assert snap3["boost"] is False


# ---------------------------------------------------------------------------
# hid-generic vs hid-playstation auto-detection & mapping (Jetson 5.15-tegra)
# ---------------------------------------------------------------------------


def test_detect_driver_layout_from_sysfs_and_key_bits(tmp_path: Path) -> None:
    sysfs = tmp_path / "sys_input"
    (sysfs / "event8" / "device" / "device").mkdir(parents=True)
    (sysfs / "event8" / "device" / "device" / "uevent").write_text(
        "DRIVER=hid-generic\nHID_ID=0003:0000054C:00000CE6\n", encoding="utf-8"
    )
    assert (
        evdev_reader.detect_driver_layout("/dev/input/event8", sysfs_root=sysfs)
        is evdev_reader.LAYOUT_HID_GENERIC
    )

    (sysfs / "event9" / "device" / "device").mkdir(parents=True)
    (sysfs / "event9" / "device" / "device" / "uevent").write_text(
        "DRIVER=playstation\n", encoding="utf-8"
    )
    assert (
        evdev_reader.detect_driver_layout("/dev/input/event9", sysfs_root=sysfs)
        is evdev_reader.LAYOUT_HID_PLAYSTATION
    )

    # EVIOCGBIT(EV_KEY) fallback: 0x132 (BTN_C) + 0x135 (BTN_Z) both set -> hid-generic
    generic_bits = bytearray(evdev_reader.KEY_BITMASK_BYTES)
    for code in range(0x130, 0x13F):
        generic_bits[code // 8] |= 1 << (code % 8)
    assert (
        evdev_reader.detect_layout_from_key_bits(generic_bits)
        is evdev_reader.LAYOUT_HID_GENERIC
    )

    # hid-playstation leaves 0x132 and 0x135 unset
    ps_bits = bytearray(evdev_reader.KEY_BITMASK_BYTES)
    for code in evdev_reader.BUTTON_CODE_MAP:
        ps_bits[code // 8] |= 1 << (code % 8)
    assert (
        evdev_reader.detect_layout_from_key_bits(ps_bits)
        is evdev_reader.LAYOUT_HID_PLAYSTATION
    )


def test_hid_generic_rest_frame_axes_buttons_and_syn_dropped_resync() -> None:
    state = evdev_reader.DualSenseState(
        deadzone=0.08,
        reader_watchdog_ms=500.0,
        layout=evdev_reader.LAYOUT_HID_GENERIC,
    )
    state.mark_connected(True, now_mono=10.0)

    # Exact sh-fr3 rest frame: sticks near 128 (ABS_X=128, ABS_Y=128, ABS_Z=127, ABS_RZ=129),
    # triggers at 0 (ABS_RX=0, ABS_RY=0) -> MUST normalize to exact 0.0 (zero phantom motion!)
    state.apply_resync(
        abs_values={
            evdev_reader.ABS_X: 128,
            evdev_reader.ABS_Y: 128,
            evdev_reader.ABS_Z: 127,
            evdev_reader.ABS_RZ: 129,
            evdev_reader.ABS_RX: 0,
            evdev_reader.ABS_RY: 0,
            evdev_reader.ABS_HAT0X: 0,
            evdev_reader.ABS_HAT0Y: 0,
        },
        key_states={"l1": True},
        now_mono=10.01,
    )
    rest = state.snapshot(seq=1, now_mono=10.02)
    assert_contract_shape(rest)
    assert rest["active"] is True
    assert rest["deadman_left"] is True
    assert _axes(rest) == {k: 0.0 for k in GAMEPAD_AXES}

    # Verify hid-generic right stick (ABS_Z/ABS_RZ), triggers (ABS_RX/ABS_RY),
    # and all canonical buttons (0x130..0x13c)
    blob = b"".join(
        [
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_Z, 255),   # rx = +1
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_RZ, 0),    # ry = +1 (inverted)
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_RX, 255),  # l2 = +1
            pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_RY, 128),  # r2 ~ 0.46
            pack_event(evdev_reader.EV_KEY, 0x130, 1),  # square
            pack_event(evdev_reader.EV_KEY, 0x131, 1),  # cross
            pack_event(evdev_reader.EV_KEY, 0x132, 1),  # circle
            pack_event(evdev_reader.EV_KEY, 0x133, 1),  # triangle
            pack_event(evdev_reader.EV_KEY, 0x134, 1),  # l1
            pack_event(evdev_reader.EV_KEY, 0x135, 1),  # r1
            pack_event(evdev_reader.EV_KEY, 0x138, 1),  # create
            pack_event(evdev_reader.EV_KEY, 0x139, 1),  # options
            pack_event(evdev_reader.EV_KEY, 0x13A, 1),  # l3
            pack_event(evdev_reader.EV_KEY, 0x13B, 1),  # r3
            pack_event(evdev_reader.EV_SYN, evdev_reader.SYN_REPORT, 0),
        ]
    )
    state.feed_bytes(blob, now_mono=10.03)
    snap = state.snapshot(seq=2, now_mono=10.04)
    assert_contract_shape(snap)
    axes = _axes(snap)
    btns = _buttons(snap)
    assert axes["rx"] == pytest.approx(1.0)
    assert axes["ry"] == pytest.approx(1.0)
    assert axes["l2"] == pytest.approx(1.0)
    assert 0.4 < axes["r2"] < 0.55
    for name in ("square", "cross", "circle", "triangle", "l1", "r1", "create", "options", "l3", "r3"):
        assert btns[name] is True, f"hid-generic button {name} not decoded"
    assert snap["deadman_left"] is True
    assert snap["deadman_right"] is True
    assert snap["boost"] is True

    # PS (0x13c) latches safe-stop under hid-generic
    state.process_event(evdev_reader.EV_KEY, 0x13C, 1, now_mono=10.05)
    ps_snap = state.snapshot(seq=3, now_mono=10.06)
    assert _buttons(ps_snap)["ps"] is True
    assert ps_snap["active"] is False
    assert _axes(ps_snap) == {k: 0.0 for k in GAMEPAD_AXES}

    # Clear PS latch, then test SYN_DROPPED resync under hid-generic
    state.process_event(evdev_reader.EV_KEY, 0x13C, 0, now_mono=10.07)
    state.process_event(evdev_reader.EV_KEY, 0x134, 0, now_mono=10.07)
    state.process_event(evdev_reader.EV_KEY, 0x135, 0, now_mono=10.07)
    state.feed_bytes(
        pack_event(evdev_reader.EV_SYN, evdev_reader.SYN_DROPPED, 0)
        + pack_event(evdev_reader.EV_SYN, evdev_reader.SYN_REPORT, 0),
        now_mono=10.08,
    )
    assert state.needs_resync is True
    state.apply_resync(
        abs_values={evdev_reader.ABS_Z: 0, evdev_reader.ABS_RZ: 128, evdev_reader.ABS_RX: 0, evdev_reader.ABS_RY: 0},
        key_states={"r1": True},
        now_mono=10.09,
    )
    resynced = state.snapshot(seq=4, now_mono=10.10)
    assert resynced["active"] is True
    assert resynced["deadman_right"] is True
    assert _axes(resynced)["rx"] == pytest.approx(-1.0)
    assert _axes(resynced)["l2"] == 0.0


# ---------------------------------------------------------------------------
# Safety invariants: level-based hold, reader watchdog, SYN_DROPPED, PS latch
# ---------------------------------------------------------------------------


def test_deadman_release_zeroes_all_axes_immediately() -> None:
    state = evdev_reader.DualSenseState(reader_watchdog_ms=500.0)
    state.mark_connected(True, now_mono=1.0)
    state.feed_bytes(
        b"".join(
            [
                pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_X, 255),
                pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_Y, 0),
                pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_RZ, 255),
                pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_HAT0X, 1),
                pack_event(evdev_reader.EV_KEY, evdev_reader.BTN_SOUTH, 1),
            ]
        ),
        now_mono=1.01,
    )
    # Neither L1 nor R1 held
    snap = state.snapshot(seq=1, now_mono=1.02)
    assert snap["connected"] is True
    assert snap["active"] is False
    assert _axes(snap) == evdev_reader.ZERO_AXES
    # Live buttons still observable when connected & healthy
    assert _buttons(snap)["cross"] is True


def test_level_based_steady_hold_does_not_stutter_and_watchdog_catches_stall() -> None:
    state = evdev_reader.DualSenseState(reader_watchdog_ms=500.0)
    state.mark_connected(True, now_mono=100.0)
    state.feed_bytes(
        b"".join(
            [
                pack_event(evdev_reader.EV_KEY, evdev_reader.BTN_TL, 1),
                pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_Y, 0),
            ]
        ),
        now_mono=100.0,
    )
    # 1.2s later with NO new evdev events (steady stick hold), reader heartbeat stays alive
    for step in range(1, 25):
        state.touch_heartbeat(now_mono=100.0 + step * 0.05)
    steady = state.snapshot(seq=1, now_mono=101.20)
    assert steady["connected"] is True
    assert steady["active"] is True
    assert _axes(steady)["ly"] == pytest.approx(1.0)
    assert steady["last_event_monotonic_ns"] == int(100.0 * 1_000_000_000)

    # Reader thread stalls (>500ms without heartbeat) -> fail-safe zeroed
    stalled = state.snapshot(seq=2, now_mono=101.80)
    assert stalled["connected"] is True
    assert stalled["active"] is False
    assert stalled["deadman_left"] is False
    assert _axes(stalled) == evdev_reader.ZERO_AXES
    assert all(not v for v in _buttons(stalled).values())

    # Disconnect -> connected=False, active=False, all zeroed; reconnect increments connection_epoch
    state.mark_connected(False, now_mono=101.90)
    disc = state.snapshot(seq=3, now_mono=101.90)
    assert disc["connected"] is False
    assert disc["active"] is False
    assert _axes(disc) == evdev_reader.ZERO_AXES
    assert all(not v for v in _buttons(disc).values())
    state.mark_connected(True, now_mono=102.0)
    assert state.snapshot(seq=4, now_mono=102.0)["connection_epoch"] == 2


def test_syn_dropped_zeros_immediately_and_resyncs_cleanly() -> None:
    state = evdev_reader.DualSenseState(reader_watchdog_ms=500.0)
    state.mark_connected(True, now_mono=50.0)
    state.feed_bytes(
        pack_event(evdev_reader.EV_KEY, evdev_reader.BTN_TL, 1)
        + pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_Y, 0),
        now_mono=50.01,
    )
    assert state.snapshot(seq=1, now_mono=50.02)["active"] is True

    # Kernel emits SYN_DROPPED followed by a stale partial event before SYN_REPORT
    state.feed_bytes(
        pack_event(evdev_reader.EV_SYN, evdev_reader.SYN_DROPPED, 0)
        + pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_X, 255),
        now_mono=50.03,
    )
    assert state.syncing is True
    assert state.needs_resync is False
    dropped_snap = state.snapshot(seq=2, now_mono=50.04)
    assert dropped_snap["active"] is False
    assert dropped_snap["deadman_left"] is False
    assert _axes(dropped_snap) == evdev_reader.ZERO_AXES
    assert all(not v for v in _buttons(dropped_snap).values())

    # SYN_REPORT marks end of dropped frame; state stays fail-safe until ioctl resync
    state.feed_bytes(pack_event(evdev_reader.EV_SYN, evdev_reader.SYN_REPORT, 0), now_mono=50.05)
    assert state.needs_resync is True
    assert state.snapshot(seq=3, now_mono=50.06)["active"] is False

    # Resync from kernel EVIOCGABS + EVIOCGKEY (L1 still held, stick now neutral)
    state.apply_resync(
        abs_values={evdev_reader.ABS_X: 128, evdev_reader.ABS_Y: 0},
        key_states={"l1": True, "r1": False},
        now_mono=50.07,
    )
    assert state.syncing is False
    assert state.needs_resync is False
    resynced = state.snapshot(seq=4, now_mono=50.08)
    assert resynced["active"] is True
    assert resynced["deadman_left"] is True
    assert _axes(resynced)["lx"] == 0.0
    assert _axes(resynced)["ly"] == pytest.approx(1.0)


def test_ps_button_latches_safe_stop_until_ps_and_deadman_released() -> None:
    state = evdev_reader.DualSenseState(reader_watchdog_ms=500.0)
    state.mark_connected(True, now_mono=30.0)
    state.feed_bytes(
        pack_event(evdev_reader.EV_KEY, evdev_reader.BTN_TL, 1)
        + pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_Y, 0),
        now_mono=30.01,
    )
    assert state.snapshot(seq=1, now_mono=30.02)["active"] is True

    # Operator taps PS while holding L1 -> immediately latches safe-stop
    state.process_event(evdev_reader.EV_KEY, evdev_reader.BTN_MODE, 1, now_mono=30.03)
    assert state.ps_estop_latched is True
    estop_snap = state.snapshot(seq=2, now_mono=30.04)
    assert estop_snap["active"] is False
    assert _buttons(estop_snap)["ps"] is True
    assert _axes(estop_snap) == evdev_reader.ZERO_AXES

    # Releasing PS while STILL holding L1 keeps safe-stop latched!
    state.process_event(evdev_reader.EV_KEY, evdev_reader.BTN_MODE, 0, now_mono=30.05)
    assert state.ps_estop_latched is True
    still_latched = state.snapshot(seq=3, now_mono=30.06)
    assert still_latched["active"] is False
    assert _axes(still_latched) == evdev_reader.ZERO_AXES

    # Releasing L1 clears the latch
    state.process_event(evdev_reader.EV_KEY, evdev_reader.BTN_TL, 0, now_mono=30.07)
    assert state.ps_estop_latched is False

    # Next intentional L1 press resumes cleanly
    state.process_event(evdev_reader.EV_KEY, evdev_reader.BTN_TL, 1, now_mono=30.08)
    resumed = state.snapshot(seq=4, now_mono=30.09)
    assert resumed["active"] is True
    assert _axes(resumed)["ly"] == pytest.approx(1.0)


# ---------------------------------------------------------------------------
# Sysfs auto-discovery & live pipe reader
# ---------------------------------------------------------------------------


def test_discover_dualsense_filters_touchpad_motion_and_binds_lowest(tmp_path: Path) -> None:
    sysfs = tmp_path / "sys_input"
    dev_dir = tmp_path / "dev_input"
    sysfs.mkdir()
    dev_dir.mkdir()

    def make_event(
        name: str,
        vendor: str,
        product: str,
        dev_name: str,
        cap_key: str,
    ) -> None:
        d = sysfs / name / "device"
        (d / "id").mkdir(parents=True)
        (d / "capabilities").mkdir(parents=True)
        (d / "id" / "vendor").write_text(vendor + "\n")
        (d / "id" / "product").write_text(product + "\n")
        (d / "name").write_text(dev_name + "\n")
        (d / "capabilities" / "key").write_text(cap_key + "\n")
        (dev_dir / name).write_text("")

    make_event("event0", "046d", "c52b", "Logitech Keyboard", "0")
    make_event("event2", "054c", "0ce6", "Sony DualSense Wireless Controller Touchpad", "0")
    make_event("event3", "054c", "0ce6", "Sony DualSense Wireless Controller Motion Sensors", "0")
    # Bit 304 (BTN_SOUTH) = word 4 bit 48 = 1<<48
    gamepad_cap = f"{(1 << 48):x} 0 0 0 0"
    make_event("event10", "054c", "0df2", "Sony DualSense Edge Wireless Controller", gamepad_cap)
    make_event("event4", "054c", "0ce6", "Sony DualSense Wireless Controller", gamepad_cap)

    all_found = evdev_reader.discover_dualsense_devices(sysfs, dev_dir)
    assert all_found == [str(dev_dir / "event4"), str(dev_dir / "event10")]
    assert evdev_reader.discover_dualsense_device(sysfs, dev_dir) == str(dev_dir / "event4")


def test_reader_thread_reads_fifo_and_handles_disconnect(tmp_path: Path) -> None:
    fifo_path = tmp_path / "fake_dualsense"
    os.mkfifo(fifo_path)

    reader = evdev_reader.DualSenseReader(
        device_path=str(fifo_path),
        deadzone=0.08,
        reader_watchdog_ms=500.0,
        reconnect_interval_s=0.05,
    )
    writer_fd = os.open(str(fifo_path), os.O_RDWR | os.O_NONBLOCK)
    try:
        reader.start()
        deadline = time.monotonic() + 2.0
        while not reader.connected and time.monotonic() < deadline:
            time.sleep(0.01)
        assert reader.connected is True

        os.write(
            writer_fd,
            pack_event(evdev_reader.EV_KEY, evdev_reader.BTN_TL, 1)
            + pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_Y, 0),
        )

        deadline = time.monotonic() + 2.0
        snap = reader.snapshot(seq=1)
        while not snap["active"] and time.monotonic() < deadline:
            time.sleep(0.01)
            snap = reader.snapshot(seq=1)
        assert snap["active"] is True
        assert _axes(snap)["ly"] == pytest.approx(1.0)
    finally:
        os.close(writer_fd)
        reader.stop(timeout=2.0)

    assert reader.connected is False
    final_snap = reader.snapshot(seq=2)
    assert final_snap["connected"] is False
    assert final_snap["active"] is False
    assert _axes(final_snap) == evdev_reader.ZERO_AXES


# ---------------------------------------------------------------------------
# DualSensePlugin & stdlib MCP HTTP server lifecycle
# ---------------------------------------------------------------------------


def test_plugin_lifecycle_50hz_and_failsafe_stop() -> None:
    published: list[dict] = []

    def fake_publish(raw: str) -> None:
        published.append(json.loads(raw))

    reader = evdev_reader.DualSenseReader(
        device_path="/nonexistent/dualsense",
        reconnect_interval_s=0.05,
    )
    pub = ros2.GamepadRosPublisher(publish_fn=fake_publish)
    plugin = device.DualSensePlugin(
        {"publish_hz": 50, "deadzone": 0.08, "reader_watchdog_ms": 500},
        reader=reader,
        publisher=pub,
    )

    expected_topic_out = [
        {
            "port_id": "gamepad",
            "topic": GAMEPAD_TOPIC,
            "format": GAMEPAD_FORMAT,
            "schema": COMMAND_SCHEMA,
        }
    ]
    tool = plugin.get_tool()
    assert tool["name"] == "teleop_device"
    assert tool["type"] == "sensor"
    assert tool["topic_out"] == expected_topic_out

    assert plugin.dispatch("info")["state"] == "idle"
    assert plugin.dispatch("unknown_action") is None

    start_res = plugin.dispatch("start")
    assert start_res["state"] == "running"
    assert start_res["topic_out"] == expected_topic_out

    time.sleep(0.12)
    stop_res = plugin.dispatch("stop")
    assert stop_res["state"] == "idle"
    assert len(published) >= 3

    for msg in published:
        assert_contract_shape(msg)
    assert published[-1]["active"] is False
    assert published[-1]["connected"] is False
    assert _axes(published[-1]) == evdev_reader.ZERO_AXES


def test_info_exposes_edge_telemetry_counters_and_survives_stop(capsys: pytest.CaptureFixture[str]) -> None:
    reader = evdev_reader.DualSenseReader(
        device_path="/nonexistent/dualsense",
        reconnect_interval_s=0.05,
    )
    pub = ros2.GamepadRosPublisher(publish_fn=lambda _raw: None)
    plugin = device.DualSensePlugin({"publish_hz": 50}, reader=reader, publisher=pub)

    reader.state.mark_connected(True, now_mono=10.0)
    reader.state.feed_bytes(
        pack_event(evdev_reader.EV_KEY, evdev_reader.BTN_TL, 1)
        + pack_event(evdev_reader.EV_ABS, evdev_reader.ABS_Y, 0),
        now_mono=10.01,
    )
    # 20 steady-state snapshots -> edge transitions logged once, zero 50 Hz log flooding
    for i in range(20):
        reader.state.snapshot(seq=i + 1, now_mono=10.02 + i * 0.02)
    captured = capsys.readouterr().out
    assert captured.count("deadman_left=True") == 1

    # Trigger SYN_DROPPED and disconnect
    reader.state.feed_bytes(pack_event(evdev_reader.EV_SYN, evdev_reader.SYN_DROPPED, 0), now_mono=10.5)
    reader.state.mark_connected(False, now_mono=10.6)

    info = plugin.info()
    assert info["syn_dropped_count"] == 1
    assert info["disconnect_count"] == 1
    assert "last_axes" in info and "last_buttons" in info
    assert any(ev["event"] == "syn_dropped" for ev in info["recent_events"])
    assert any(ev["event"] == "disconnected" for ev in info["recent_events"])

    # Diagnostics survive stop()
    stopped = plugin.stop()
    assert stopped["syn_dropped_count"] == 1
    assert stopped["disconnect_count"] == 1
    assert any(ev["event"] == "syn_dropped" for ev in stopped["recent_events"])


def test_concurrent_stop_during_start_cleans_up_reader_and_publisher() -> None:
    entered_start = threading.Event()
    release_start = threading.Event()
    pub_closed = threading.Event()

    class SlowPublisher(ros2.GamepadRosPublisher):
        def start(self) -> None:
            entered_start.set()
            release_start.wait(timeout=2.0)
            super().start()

        def close(self) -> None:
            super().close()
            pub_closed.set()

    reader = evdev_reader.DualSenseReader(
        device_path="/nonexistent/dualsense",
        reconnect_interval_s=0.05,
    )
    pub = SlowPublisher(publish_fn=lambda _raw: None)
    plugin = device.DualSensePlugin({"publish_hz": 50}, reader=reader, publisher=pub)

    start_result: dict = {}

    def run_start() -> None:
        start_result.update(plugin.start())

    t = threading.Thread(target=run_start, daemon=True)
    t.start()
    assert entered_start.wait(timeout=2.0)

    stop_res = plugin.stop()
    assert stop_res["state"] == "idle"
    pub_closed.clear()

    release_start.set()
    t.join(timeout=2.0)
    assert not t.is_alive()

    assert start_result["state"] == "idle"
    assert plugin.running is False
    assert pub.started is False
    assert pub_closed.is_set()
    assert reader._thread is None


def test_stdlib_mcp_http_server_health_and_rpc_lifecycle() -> None:
    published: list[dict] = []
    reader = evdev_reader.DualSenseReader(
        device_path="/nonexistent/dualsense",
        reconnect_interval_s=0.05,
    )
    pub = ros2.GamepadRosPublisher(publish_fn=lambda raw: published.append(json.loads(raw)))
    plugin = device.DualSensePlugin({"publish_hz": 50}, reader=reader, publisher=pub)

    server, bundle = driver_main.create_server(plugin, host="127.0.0.1", port=0)
    port = server.server_address[1]
    srv_thread = threading.Thread(target=server.serve_forever, daemon=True)
    srv_thread.start()

    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def get_json(path: str) -> tuple[int, dict]:
        with opener.open(f"http://127.0.0.1:{port}{path}", timeout=3) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))

    def post_mcp(body: dict) -> tuple[int, dict | None]:
        req = urllib.request.Request(
            f"http://127.0.0.1:{port}/mcp",
            data=json.dumps(body).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with opener.open(req, timeout=3) as resp:
            raw = resp.read()
            return resp.status, (json.loads(raw.decode("utf-8")) if raw else None)

    try:
        # /health
        status, health = get_json("/health")
        assert status == 200
        assert health["driver"] == "sony-dualsense-driver"

        # initialize
        status, data = post_mcp({"jsonrpc": "2.0", "id": 1, "method": "initialize"})
        assert status == 200
        assert data["result"]["serverInfo"]["name"] == "sony-dualsense-driver"

        # notifications/initialized (no id -> 202)
        status, _ = post_mcp({"jsonrpc": "2.0", "method": "notifications/initialized"})
        assert status == 202

        # tools/list
        status, data = post_mcp({"jsonrpc": "2.0", "id": 2, "method": "tools/list"})
        tools = data["result"]["tools"]
        assert len(tools) == 1
        assert tools[0]["name"] == "teleop_device"
        assert tools[0]["topic_out"] == [
            {
                "port_id": "gamepad",
                "topic": GAMEPAD_TOPIC,
                "format": GAMEPAD_FORMAT,
                "schema": COMMAND_SCHEMA,
            }
        ]

        # tools/call start -> stop
        status, data = post_mcp(
            {
                "jsonrpc": "2.0",
                "id": 3,
                "method": "tools/call",
                "params": {"name": "teleop_device", "arguments": {"action": "start"}},
            }
        )
        payload = json.loads(data["result"]["content"][0]["text"])
        assert payload["state"] == "running"

        time.sleep(0.06)

        status, data = post_mcp(
            {
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {"name": "teleop_device", "arguments": {"action": "stop"}},
            }
        )
        payload = json.loads(data["result"]["content"][0]["text"])
        assert payload["state"] == "idle"

        # Unknown tool -> JSON-RPC error
        status, err = post_mcp(
            {
                "jsonrpc": "2.0",
                "id": 5,
                "method": "tools/call",
                "params": {"name": "bogus", "arguments": {"action": "info"}},
            }
        )
        assert "error" in err
    finally:
        bundle.stop_all()
        server.shutdown()
        server.server_close()
        srv_thread.join(timeout=2.0)

    assert len(published) >= 1


# ---------------------------------------------------------------------------
# Packaging & manifest contract checks
# ---------------------------------------------------------------------------


def test_driver_yaml_config_and_unique_port() -> None:
    manifest = yaml.safe_load((DRIVER_DIR / "driver.yaml").read_text(encoding="utf-8"))
    config = yaml.safe_load((DRIVER_DIR / "config.yaml").read_text(encoding="utf-8"))

    assert manifest["id"] == "sony-dualsense-driver"
    assert manifest["category"] == "driver"
    assert manifest["hardware_provider"] == "sony"
    assert manifest["hardware_model"] == "dualsense"
    assert manifest["image_name"] == "sony-dualsense"
    assert manifest["port"] == manifest["mcp_port"] == config["mcp_port"]
    assert manifest["mcp_url"] == f"http://localhost:{manifest['port']}/mcp"
    assert "../../common" in manifest["build_context_extras"]
    assert manifest["cards"] == [{"name": "teleop_device", "type": "sensor"}]

    assert config["publish_hz"] == 50
    assert config["deadzone"] == pytest.approx(0.08)
    assert config["reader_watchdog_ms"] == 500

    # Ensure port does not collide with any other driver.yaml in the repo
    other_ports: set[int] = set()
    for p in REPO_ROOT.glob("*/*/driver.yaml"):
        if p.resolve() == (DRIVER_DIR / "driver.yaml").resolve():
            continue
        other = yaml.safe_load(p.read_text(encoding="utf-8"))
        if isinstance(other, dict) and "port" in other:
            other_ports.add(int(other["port"]))
    assert int(manifest["port"]) not in other_ports


def test_requirements_dockerfile_and_service_yml() -> None:
    reqs = [
        line.strip().lower()
        for line in (DRIVER_DIR / "requirements.txt").read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.strip().startswith("#")
    ]
    assert len(reqs) == 1
    assert reqs[0].startswith("pyyaml")
    assert not any(bad in r for r in reqs for bad in ("aiohttp", "evdev", "pygame"))

    dockerfile = (DRIVER_DIR / "Dockerfile").read_text(encoding="utf-8")
    for required in (
        "common/logsafe.py",
        "common/teleop_contract.py",
        "common/vendor_runtime.py",
        "evdev_reader.py",
        "ros2.py",
        "device.py",
        "main.py",
        "config.yaml",
        "driver.yaml",
        "dds-local.xml",
        "RCUTILS_COLORIZED_OUTPUT=0",
        "PYTHONUNBUFFERED=1",
        'RUN PYTHONDONTWRITEBYTECODE=1 python3 -c "import common.logsafe, common.teleop_contract, common.vendor_runtime, evdev_reader, ros2, device, main"',
    ):
        assert required in dockerfile

    service = yaml.safe_load((DRIVER_DIR / "deploy" / "service.yml").read_text(encoding="utf-8"))
    svc = service["sony-dualsense-driver"]
    assert svc["network_mode"] == "host"
    assert svc.get("privileged") is not True
    assert "/dev/input:/dev/input:ro" in svc["volumes"]
    assert "/opt/phanthy-motus/dds-local.xml:/opt/phanthy-motus/dds-local.xml:ro" in svc["volumes"]
    assert svc["device_cgroup_rules"] == ["c 13:* r"]
    assert "ROS_DOMAIN_ID=42" in svc["environment"]
    assert svc["logging"]["driver"] == "local"
    assert svc["logging"]["options"]["max-size"] == "10m"
    assert svc["logging"]["options"]["max-file"] == "3"
    assert svc["restart"] == "always"
