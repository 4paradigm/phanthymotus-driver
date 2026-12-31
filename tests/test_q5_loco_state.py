"""Offline unit tests for RobotEra Q5 loco_state (`state/odom`, `motus.odom/1`)."""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT / "robotera" / "q5_bundle"
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.odom import axis, parse_interface  # noqa: E402


def _load_loco_state():
    sys.path.insert(0, str(BUNDLE))
    try:
        spec = importlib.util.spec_from_file_location("q5_loco_state_test", BUNDLE / "loco_state.py")
        mod = importlib.util.module_from_spec(spec)
        sys.modules["q5_loco_state_test"] = mod
        spec.loader.exec_module(mod)
        return mod
    finally:
        if str(BUNDLE) in sys.path:
            sys.path.remove(str(BUNDLE))


loco_state = _load_loco_state()


def _odom_msg(
    vx=0.0,
    vy=0.0,
    wz=0.0,
    *,
    x=0.0,
    y=0.0,
    z=0.0,
    yaw=0.0,
    stamp_s=None,
    frame_id="odom",
    child_frame_id="base_link",
):
    if stamp_s is None:
        sec, nsec = 0, 0
    else:
        sec = int(stamp_s)
        nsec = int(round((stamp_s - sec) * 1e9))
    return types.SimpleNamespace(
        header=types.SimpleNamespace(
            stamp=types.SimpleNamespace(sec=sec, nanosec=nsec),
            frame_id=frame_id,
        ),
        child_frame_id=child_frame_id,
        pose=types.SimpleNamespace(
            pose=types.SimpleNamespace(
                position=types.SimpleNamespace(x=x, y=y, z=z),
                orientation=types.SimpleNamespace(
                    x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)
                ),
            )
        ),
        twist=types.SimpleNamespace(
            twist=types.SimpleNamespace(
                linear=types.SimpleNamespace(x=vx, y=vy, z=0.0),
                angular=types.SimpleNamespace(x=0.0, y=0.0, z=wz),
            )
        ),
    )


def test_tool_and_odom_interface_conform_to_motus_odom_v1():
    client = types.SimpleNamespace(publish_loco_state=lambda s, o: True)
    plugin = loco_state.Plugin({"publish_rate_hz": 10.0}, "nvidia_desktop", None, client)

    tool = plugin.get_tool()
    assert tool["name"] == "loco_state"
    assert tool["type"] == "sensor"
    assert tool["multiInstance"] is False
    # Always-on sensor card must omit callable actions so no canvas action box appears.
    assert tool["inputSchema"] == {"type": "object", "properties": {}}
    assert tool["topic_out"] == [
        {"topic": "/nvidia_desktop/loco/state", "format": "data/json"},
        {"topic": "/nvidia_desktop/state/odom", "format": "state/odom"},
    ]

    info = plugin.dispatch("info", {})
    parsed = parse_interface(info["odom_interface"])
    assert parsed.frame == "body"
    assert parsed.usable_for_control is True
    assert parsed.provides == ("vx", "wz")
    assert parsed.has("vx") and parsed.has("wz")
    assert not parsed.has("vy") and not parsed.has("vz")
    assert parsed.rate_hz == 10.0
    assert parsed.pose_drift == "unbounded"
    assert parsed.timing == {"stamp_source": "received"}
    assert plugin.dispatch("unknown_action", {}) is None


def test_50hz_burst_averages_into_10hz_motus_odom_with_null_unmeasured_axes(monkeypatch):
    clock = types.SimpleNamespace(wall=1_798_516_600.0, mono=100.0)
    monkeypatch.setattr(loco_state.time, "time", lambda: clock.wall)
    monkeypatch.setattr(loco_state.time, "monotonic", lambda: clock.mono)

    published: list[tuple[dict, dict]] = []

    def publish_cb(state_json: str, odom_json: str) -> bool:
        published.append((json.loads(state_json), json.loads(odom_json)))
        return True

    client = types.SimpleNamespace(publish_loco_state=publish_cb)
    plugin = loco_state.Plugin({"publish_rate_hz": 10.0}, "q5", None, client)
    plugin.dispatch("start", {})

    # First callback triggers immediate publish; next four accumulate at 20 ms
    # (50 Hz) before the 100 ms (10 Hz) flush.
    plugin._on_odom(_odom_msg(vx=0.10, vy=9.9, wz=-0.20, x=0.0, y=0.0, yaw=0.0, stamp_s=clock.wall))
    assert len(published) == 1

    speeds = [(0.12, -0.10), (0.14, -0.10), (0.16, -0.30), (0.18, -0.30), (0.20, -0.20)]
    for idx, (vx, wz) in enumerate(speeds, start=1):
        clock.mono += 0.02
        clock.wall += 0.02
        plugin._on_odom(_odom_msg(vx=vx, vy=1.23, wz=wz, x=0.05 * idx, y=0.0, yaw=0.1 * idx, stamp_s=clock.wall))

    assert len(published) == 2
    state_snap, odom_sample = published[-1]

    # Mean of [0.12, 0.14, 0.16, 0.18, 0.20] = 0.16; mean wz = -0.20.
    assert odom_sample["twist"][0] == pytest.approx(0.16)
    assert odom_sample["twist"][5] == pytest.approx(-0.20)
    # Unmeasured axes MUST remain strictly None (never 0.0, never leaked vy).
    assert odom_sample["twist"][1:5] == [None, None, None, None]
    assert axis(odom_sample, "vy") is None
    assert axis(odom_sample, "vz") is None
    assert odom_sample["vendor"]["samples"] == 5
    assert odom_sample["vendor"]["stamp_source"] == "robot"
    assert odom_sample["pose"]["frame_id"] == "odom"
    assert odom_sample["pose"]["child_frame_id"] == "base_link"
    assert odom_sample["pose"]["position"]["x"] == pytest.approx(0.25)

    assert state_snap["available"] is True
    assert state_snap["motion_status"] == "moving"
    assert state_snap["displacement"]["distance"] == pytest.approx(0.25)

    info = plugin.dispatch("info", {})
    assert info["state"] == "running"
    assert info["available"] is True
    assert info["fresh"] is True
    assert info["samples"] == 6
    assert info["published"] == 2
    assert info["publish_errors"] == 0


def test_skewed_vendor_stamp_falls_back_to_received_time_and_nonfinite_values_become_none(monkeypatch):
    clock = types.SimpleNamespace(wall=1_798_516_600.0, mono=200.0)
    monkeypatch.setattr(loco_state.time, "time", lambda: clock.wall)
    monkeypatch.setattr(loco_state.time, "monotonic", lambda: clock.mono)

    published: list[dict] = []
    client = types.SimpleNamespace(publish_loco_state=lambda _s, o: published.append(json.loads(o)) or True)
    plugin = loco_state.Plugin({}, "q5", None, client)
    plugin.start()

    # Robot clock skewed 60 s in the past + NaN wz must never poison JSON or stamp freshness.
    plugin._on_odom(_odom_msg(vx=0.0, wz=float("nan"), stamp_s=clock.wall - 60.0))
    assert len(published) == 1
    sample = published[0]
    assert sample["vendor"]["stamp_source"] == "received"
    assert sample["stamp_ms"] == int(clock.wall * 1000)
    assert sample["twist"] == [0.0, None, None, None, None, None]


def test_bridge_failure_counts_publish_errors_and_stop_is_idle_ack(monkeypatch):
    clock = types.SimpleNamespace(wall=1_798_516_600.0, mono=300.0)
    monkeypatch.setattr(loco_state.time, "time", lambda: clock.wall)
    monkeypatch.setattr(loco_state.time, "monotonic", lambda: clock.mono)

    client = types.SimpleNamespace(publish_loco_state=lambda _s, _o: False)
    plugin = loco_state.Plugin({}, "q5", None, client)
    plugin.start()
    plugin._on_odom(_odom_msg(vx=0.0, wz=0.0, stamp_s=clock.wall))

    info = plugin.dispatch("info", {})
    assert info["publish_errors"] == 1
    assert "unavailable" in info["last_error"]
    assert plugin.dispatch("stop", {})["state"] == "idle"
