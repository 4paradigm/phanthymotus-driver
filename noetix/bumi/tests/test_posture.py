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


def test_real_bumi_lying_to_standing_transition():
    ev = PostureEvaluator()
    # Real Bumi prone sample recorded on hardware (pitch ~83.6 deg, workmode 0):
    # knees ~0.275 rad (canvas) / -0.037 rad (log), prone support-leg torques <= 3.63 N*m
    # (or 5.53 N*m knee hold on floor); must report fallen / lying / loaded=False.
    lying_rpy = [math.radians(-1.0), math.radians(83.6), 0.0]
    lying_leg_taus = [2.308, -1.209, 1.648, 0.366, 3.114, -3.626, 1.575, -0.132]
    ev.update(lying_rpy, [0.083, 0.083], [0.275, 0.275], [5.53, 5.53], leg_taus_nm=lying_leg_taus, now=1.0)
    lying = ev.update(lying_rpy, [0.083, 0.083], [0.275, 0.275], [5.53, 5.53], leg_taus_nm=lying_leg_taus, now=1.3)
    assert lying["status"] == "fallen"
    assert lying["posture"] == "lying"
    assert lying["loaded"] is False
    assert lying["fresh"] is True

    # Real Bumi upright standing sample after stand_up (workmode 2):
    # roll=0.1 deg, pitch=0.4 deg, knee_rad=0.182, knee_tau=0.33 N*m, leg_tau_nm=10.73 N*m.
    stand_rpy = [math.radians(0.1), math.radians(0.4), 0.0]
    stand_leg_taus = [-2.67, 10.73, 0.33, 3.86, 2.53, -6.85, 0.33, 2.12]
    # First upright frame starts recovery debounce, still fallen until debounce_sec elapses
    mid = ev.update(stand_rpy, [-0.028, -0.028], [0.182, 0.182], [0.33, 0.33], leg_taus_nm=stand_leg_taus, now=2.0)
    assert mid["status"] == "fallen"
    stand = ev.update(stand_rpy, [-0.028, -0.028], [0.182, 0.182], [0.33, 0.33], leg_taus_nm=stand_leg_taus, now=2.3)
    assert stand["status"] == "ok"
    assert stand["posture"] == "standing"
    assert stand["loaded"] is True
    assert stand["leg_tau_nm"] == 10.73

    # Unloaded upright sample (e.g. suspended)
    unloaded = ev.update(
        [0.0, 0.0, 0.0],
        [0.0, 0.0],
        [0.17, 0.17],
        [0.4, 0.4],
        leg_taus_nm=[0.8, 1.2, 0.4, 0.3, 0.7, 1.1, 0.4, 0.2],
        now=2.4,
    )
    assert unloaded["loaded"] is False


def test_crouched_and_squat():
    ev = PostureEvaluator(knee_extended_rad=0.6, knee_folded_rad=1.5)
    crouched = ev.update([0.0, 0.0, 0.0], [0.5, 0.5], [1.0, 1.0], [8.0, 8.0], now=1.0)
    assert crouched["posture"] == "crouched"
    squat = ev.update([0.0, 0.0, 0.0], [0.9, 0.9], [1.8, 1.8], [8.0, 8.0], now=1.1)
    assert squat["posture"] == "squat"


def test_3d_tilt_and_symmetric_recovery_debounce():
    ev = PostureEvaluator(tilt_warn_deg=15.0, fall_deg=50.0, debounce_sec=0.25)
    # Diagonal lean: 11 deg roll + 11 deg pitch -> 3D tilt ~15.5 deg >= 15 deg
    diag = math.radians(11.0)

    s1 = ev.update([diag, diag, 0.0], [0.0, 0.0], [0.17, 0.17], [1.0, 1.0], leg_taus_nm=[12.0], now=1.0)
    assert s1["status"] == "ok"
    assert s1["tilt_deg"] >= 15.0

    s2 = ev.update([diag, diag, 0.0], [0.0, 0.0], [0.17, 0.17], [1.0, 1.0], leg_taus_nm=[12.0], now=1.3)
    assert s2["status"] == "tilted"

    # Single noisy sample at 14.9 deg must NOT immediately clear tilted -> ok
    noisy = ev.update([math.radians(14.9), 0.0, 0.0], [0.0, 0.0], [0.17, 0.17], [1.0, 1.0], leg_taus_nm=[12.0], now=1.4)
    assert noisy["status"] == "tilted"

    # Returning above threshold resets the recovery timer
    still_tilted = ev.update([math.radians(16.0), 0.0, 0.0], [0.0, 0.0], [0.17, 0.17], [1.0, 1.0], leg_taus_nm=[12.0], now=1.5)
    assert still_tilted["status"] == "tilted"

    # Sustained recovery below 15 deg for >= 0.25 s clears tilted -> ok
    ev.update([math.radians(2.0), 0.0, 0.0], [0.0, 0.0], [0.17, 0.17], [1.0, 1.0], leg_taus_nm=[12.0], now=2.0)
    cleared = ev.update([math.radians(2.0), 0.0, 0.0], [0.0, 0.0], [0.17, 0.17], [1.0, 1.0], leg_taus_nm=[12.0], now=2.3)
    assert cleared["status"] == "ok"


def test_stale_snapshot_becomes_unknown():
    ev = PostureEvaluator(stale_sec=1.0)
    ev.update([0.0, 0.0, 0.0], [0.1, 0.1], [0.3, 0.3], [7.0, 7.0], leg_taus_nm=[12.0], now=1.0)
    stale = ev.snapshot(now=2.5)
    assert stale["status"] == "unknown"
    assert stale["posture"] == "unknown"
    assert stale["loaded"] is False
    assert stale["fresh"] is False


def test_bumi_joint_indices():
    assert PostureEvaluator.HIP_PITCH_INDICES == (4, 14)
    assert PostureEvaluator.KNEE_INDICES == (7, 17)
    assert PostureEvaluator.LEG_LOAD_INDICES == (4, 5, 7, 8, 14, 15, 17, 18)


def test_state_plugin_per_key_config_validation_and_dispatch(monkeypatch):
    device, _ = _load_device(monkeypatch)
    executor = types.SimpleNamespace(add_node=lambda node: None)
    # Invalid tilt pair + bad stale_sec must fall back only for those keys while keeping loaded_tau_nm=9.5
    plugin = device.StatePlugin(
        {
            "enabled": True,
            "posture": {
                "tilt_warn_deg": 80.0,
                "fall_deg": 20.0,
                "loaded_tau_nm": 9.5,
                "stale_sec": "bad",
            },
        },
        "bumi",
        executor,
        object(),
    )
    ev = plugin._node._posture
    assert ev._tilt_warn_deg == 15.0
    assert ev._fall_deg == 50.0
    assert ev._loaded_tau_nm == 9.5
    assert ev._stale_sec == 1.0

    tools = {t["name"]: t for t in plugin.get_tools()}
    assert "posture" in tools
    assert tools["posture"]["topic_out"] == [{"topic": "/bumi/state/posture", "format": "data/json"}]

    assert plugin.dispatch("start", {"_tool_name": "posture"}) == {"state": "running"}
    assert plugin.dispatch("stop", {"_tool_name": "posture"}) == {"state": "idle"}
    info = plugin.dispatch("info", {"_tool_name": "posture"})
    assert info["state"] == "running"
    assert info["topic_out"] == [{"topic": "/bumi/state/posture", "format": "data/json"}]
    assert info["status"] == "unknown"
    assert plugin.dispatch("posture", {"_tool_name": "posture"}) is None


def test_bumi_manifests_declare_posture():
    bumi_dir = Path(__file__).resolve().parents[1]
    driver = yaml.safe_load((bumi_dir / "driver.yaml").read_text(encoding="utf-8"))
    config = yaml.safe_load((bumi_dir / "config.yaml").read_text(encoding="utf-8"))
    assert "posture" in {c["name"] for c in driver["cards"]}
    assert "posture" in config["plugins"]["state"]
