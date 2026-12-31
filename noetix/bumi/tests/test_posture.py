"""Unit tests for Bumi PostureEvaluator and StatePlugin posture card."""

import math
import sys
import types
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from posture import PostureEvaluator
from test_mic_card import _load_device


def test_initial_snapshot_is_unknown():
    ev = PostureEvaluator()
    snap = ev.snapshot(now=10.0)
    assert snap["status"] == "unknown"
    assert snap["posture"] == "unknown"
    assert snap["loaded"] is False
    assert snap["fresh"] is False


def test_standing_and_loaded():
    ev = PostureEvaluator(loaded_tau_nm=4.0)
    snap = ev.update([0.0, 0.0, 0.0], [0.1, 0.1], [0.3, 0.3], [6.5, 6.2], now=1.0)
    assert snap["status"] == "ok"
    assert snap["posture"] == "standing"
    assert snap["loaded"] is True
    assert snap["fresh"] is True

    snap_unloaded = ev.update([0.0, 0.0, 0.0], [0.1, 0.1], [0.3, 0.3], [1.0, 1.5], now=1.1)
    assert snap_unloaded["loaded"] is False


def test_crouched_and_squat():
    ev = PostureEvaluator(knee_extended_rad=0.6, knee_folded_rad=1.5)
    crouched = ev.update([0.0, 0.0, 0.0], [0.5, 0.5], [1.0, 1.0], [5.0, 5.0], now=1.0)
    assert crouched["posture"] == "crouched"
    squat = ev.update([0.0, 0.0, 0.0], [0.9, 0.9], [1.8, 1.8], [5.0, 5.0], now=1.1)
    assert squat["posture"] == "squat"


def test_tilt_and_fall_debounce():
    ev = PostureEvaluator(tilt_warn_deg=25.0, fall_deg=55.0, debounce_sec=0.25)
    tilt_30 = math.radians(30.0)
    fall_60 = math.radians(60.0)

    # First tilt sample starts debounce timer, still ok
    s1 = ev.update([tilt_30, 0.0, 0.0], [0.1, 0.1], [0.3, 0.3], [5.0, 5.0], now=1.0)
    assert s1["status"] == "ok"

    # After debounce_sec, becomes tilted
    s2 = ev.update([tilt_30, 0.0, 0.0], [0.1, 0.1], [0.3, 0.3], [5.0, 5.0], now=1.3)
    assert s2["status"] == "tilted"

    # Large tilt -> fallen after debounce
    s3 = ev.update([fall_60, 0.0, 0.0], [0.1, 0.1], [0.3, 0.3], [1.0, 1.0], now=1.4)
    assert s3["status"] == "tilted"
    s4 = ev.update([fall_60, 0.0, 0.0], [0.1, 0.1], [0.3, 0.3], [1.0, 1.0], now=1.7)
    assert s4["status"] == "fallen"
    assert s4["posture"] == "lying"


def test_stale_snapshot_becomes_unknown():
    ev = PostureEvaluator(stale_sec=1.0)
    ev.update([0.0, 0.0, 0.0], [0.1, 0.1], [0.3, 0.3], [5.0, 5.0], now=1.0)
    stale = ev.snapshot(now=2.5)
    assert stale["status"] == "unknown"
    assert stale["posture"] == "unknown"
    assert stale["fresh"] is False


def test_bumi_joint_indices():
    assert PostureEvaluator.HIP_PITCH_INDICES == (4, 14)
    assert PostureEvaluator.KNEE_INDICES == (7, 17)


def test_state_plugin_posture_card_and_config_fallback(monkeypatch):
    device, _ = _load_device(monkeypatch)
    executor = types.SimpleNamespace(add_node=lambda node: None)
    plugin = device.StatePlugin(
        {"enabled": True, "posture": {"tilt_warn_deg": 80.0, "fall_deg": 20.0}},  # invalid: fallback
        "bumi",
        executor,
        object(),
    )
    tools = {t["name"]: t for t in plugin.get_tools()}
    assert "posture" in tools
    assert tools["posture"]["topic_out"] == [{"topic": "/bumi/state/posture", "format": "data/json"}]

    assert plugin.dispatch("start", {"_tool_name": "posture"}) == {"state": "running"}
    assert plugin.dispatch("stop", {"_tool_name": "posture"}) == {"state": "idle"}
    info = plugin.dispatch("info", {"_tool_name": "posture"})
    assert info["state"] == "running"
    assert info["status"] == "unknown"
    direct = plugin.dispatch("posture", {"_tool_name": "posture"})
    assert direct["status"] == "unknown"


def test_bumi_manifests_declare_posture():
    bumi_dir = Path(__file__).resolve().parents[1]
    driver = yaml.safe_load((bumi_dir / "driver.yaml").read_text(encoding="utf-8"))
    config = yaml.safe_load((bumi_dir / "config.yaml").read_text(encoding="utf-8"))
    assert "posture" in {c["name"] for c in driver["cards"]}
    assert "posture" in config["plugins"]["state"]
