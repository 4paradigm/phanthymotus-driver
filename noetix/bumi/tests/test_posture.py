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
    assert snap["leg_tau_nm"] is None
    assert snap["fresh"] is False


def test_standing_and_loaded_from_real_bumi_measurements():
    ev = PostureEvaluator()
    # Real Bumi standing sample: knees nearly straight (~0.17 rad, ~1.1 N*m),
    # while hip roll (~12.9 N*m) and ankle pitch (~3.9 N*m) carry the stance load.
    snap = ev.update(
        [math.radians(-0.2), math.radians(0.3), 0.0],
        [0.03, -0.06],
        [0.168, 0.179],
        [1.06, 0.33],
        leg_taus_nm=[-2.75, 12.93, 1.06, 3.86, 2.60, -6.85, 0.33, 2.12],
        now=1.0,
    )
    assert snap["status"] == "ok"
    assert snap["posture"] == "standing"
    assert snap["loaded"] is True
    assert snap["leg_tau_nm"] == 12.93
    assert snap["fresh"] is True

    # Suspended / unloaded sample
    snap_unloaded = ev.update(
        [0.0, 0.0, 0.0],
        [0.0, 0.0],
        [0.17, 0.17],
        [0.4, 0.4],
        leg_taus_nm=[0.8, 1.2, 0.4, 0.3, 0.7, 1.1, 0.4, 0.2],
        now=1.1,
    )
    assert snap_unloaded["loaded"] is False


def test_crouched_and_squat():
    ev = PostureEvaluator(knee_extended_rad=0.6, knee_folded_rad=1.5)
    crouched = ev.update([0.0, 0.0, 0.0], [0.5, 0.5], [1.0, 1.0], [8.0, 8.0], now=1.0)
    assert crouched["posture"] == "crouched"
    squat = ev.update([0.0, 0.0, 0.0], [0.9, 0.9], [1.8, 1.8], [8.0, 8.0], now=1.1)
    assert squat["posture"] == "squat"


def test_3d_tilt_and_fall_debounce_clears_loaded():
    ev = PostureEvaluator(tilt_warn_deg=15.0, fall_deg=50.0, debounce_sec=0.25)
    # Diagonal lean: 11 deg roll + 11 deg pitch -> 3D tilt ~15.5 deg >= 15 deg
    diag = math.radians(11.0)
    fall_80 = math.radians(80.0)

    s1 = ev.update([diag, diag, 0.0], [0.0, 0.0], [0.17, 0.17], [1.0, 1.0], leg_taus_nm=[12.0], now=1.0)
    assert s1["status"] == "ok"
    assert s1["tilt_deg"] >= 15.0

    s2 = ev.update([diag, diag, 0.0], [0.0, 0.0], [0.17, 0.17], [1.0, 1.0], leg_taus_nm=[12.0], now=1.3)
    assert s2["status"] == "tilted"
    assert s2["loaded"] is True

    # Lying prone: even if a leg joint pushes against the floor at 8 N*m, fallen => loaded is False
    ev.update([0.0, fall_80, 0.0], [0.0, 0.0], [0.27, 0.27], [5.7, 5.7], leg_taus_nm=[8.0], now=1.4)
    s4 = ev.update([0.0, fall_80, 0.0], [0.0, 0.0], [0.27, 0.27], [5.7, 5.7], leg_taus_nm=[8.0], now=1.7)
    assert s4["status"] == "fallen"
    assert s4["posture"] == "lying"
    assert s4["loaded"] is False


def test_stale_snapshot_becomes_unknown():
    ev = PostureEvaluator(stale_sec=1.0)
    ev.update([0.0, 0.0, 0.0], [0.1, 0.1], [0.3, 0.3], [7.0, 7.0], now=1.0)
    stale = ev.snapshot(now=2.5)
    assert stale["status"] == "unknown"
    assert stale["posture"] == "unknown"
    assert stale["fresh"] is False


def test_bumi_joint_indices():
    assert PostureEvaluator.HIP_PITCH_INDICES == (4, 14)
    assert PostureEvaluator.KNEE_INDICES == (7, 17)
    assert PostureEvaluator.LEG_LOAD_INDICES == (4, 5, 7, 8, 14, 15, 17, 18)


def test_state_plugin_posture_card_and_config_fallback(monkeypatch):
    device, _ = _load_device(monkeypatch)
    executor = types.SimpleNamespace(add_node=lambda node: None)
    plugin = device.StatePlugin(
        {"enabled": True, "posture": {"tilt_warn_deg": 80.0, "fall_deg": 20.0}},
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
    assert info["topic_out"] == [{"topic": "/bumi/state/posture", "format": "data/json"}]
    assert info["status"] == "unknown"
    direct = plugin.dispatch("posture", {"_tool_name": "posture"})
    assert direct["status"] == "unknown"


def test_bumi_manifests_declare_posture():
    bumi_dir = Path(__file__).resolve().parents[1]
    driver = yaml.safe_load((bumi_dir / "driver.yaml").read_text(encoding="utf-8"))
    config = yaml.safe_load((bumi_dir / "config.yaml").read_text(encoding="utf-8"))
    assert "posture" in {c["name"] for c in driver["cards"]}
    assert "posture" in config["plugins"]["state"]
