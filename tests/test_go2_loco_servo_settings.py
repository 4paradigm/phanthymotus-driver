"""Go2 loco_servo settings: validation and config.

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_go2_loco_servo_settings.py -q
"""

from __future__ import annotations

import pytest
import yaml

from go2_loco_servo_fakes import BUNDLE, FakeProxy, card, loco_servo, send, started


def test_dry_run_is_the_default():
    c = loco_servo.LocoServoPlugin({}, "go2", object(), FakeProxy())
    assert c.dispatch("info", {})["dry_run"] is True


def test_bundle_keys_are_not_settings():
    c = loco_servo.LocoServoPlugin({"enabled": True, "expected_hz": 10}, "go2", object(), FakeProxy())
    assert "enabled" not in c.dispatch("info", {})


@pytest.mark.parametrize("bad", [
    {"dry_run": "no"}, {"speed_preset": "turbo"}, {"min_vx": -0.1},
    {"min_vx": 0.9}, {"wz_limit": 2.0}, {"min_wz": 0.8, "wz_limit": 0.5},
    {"linear_acceleration": 0}, {"angular_acceleration": float("inf")},
    {"bogus": 1},
])
def test_invalid_settings_are_rejected(bad):
    with pytest.raises(ValueError):
        loco_servo._validated_settings(bad)


def test_config_rejects_a_bad_setting_and_keeps_the_old_one():
    c = card()
    r = c.dispatch("config", {"speed_preset": "turbo"})
    assert r["ok"] is False
    assert c.dispatch("info", {})["speed_preset"] == "normal"


@pytest.mark.parametrize("action", ["config", "start"])
def test_fast_is_rejected_without_changing_the_stream_or_settings(action):
    c = started() if action == "config" else card()
    before = c.dispatch("info", {})
    stream = c._node, c._ticker, c._sink
    result = c.dispatch(action, {"input_topic": "/t", "speed_preset": "fast", "dry_run": True})
    assert result["ok"] is False and result["code"] == "INVALID_ARGUMENT"
    if action == "start":
        assert result["state"] == "error"
    assert "slow" in result["message"] and "normal" in result["message"] and "fast" not in result["message"]
    assert c.dispatch("info", {}) == before
    assert (c._node, c._ticker, c._sink) == stream and c._proxy.stops == 0


def test_descriptor_rejects_fast():
    with pytest.raises(ValueError, match="speed_preset"):
        loco_servo.build_descriptor(settings={"speed_preset": "fast"})


def test_only_slow_and_normal_are_declared():
    prop = card().get_tool()["configSchema"]["properties"]["speed_preset"]
    assert prop["enum"] == ["slow", "normal"]
    limits = [loco_servo.build_descriptor(settings={"speed_preset": p})["limits"] for p in prop["enum"]]
    assert max(limit["upper"][0] for limit in limits) == 0.60


def test_speed_preset_changes_the_declared_limit():
    c = card()
    assert c.dispatch("config", {"speed_preset": "slow"})["ok"] is True
    assert c.dispatch("info", {})["vx_limit"] == pytest.approx(0.30)


def test_bundle_and_card_defaults_agree():
    config = yaml.safe_load((BUNDLE / "config.yaml").read_text(encoding="utf-8"))["plugins"]["loco_servo"]
    assert config["expected_hz"] == loco_servo.DEFAULT_EXPECTED_HZ
    assert {k: v for k, v in config.items() if k not in loco_servo.BUNDLE_KEYS} == loco_servo.DEFAULT_SETTINGS
    assert config["linear_acceleration"] == 2.5


def test_default_vx_limits_match_a_lower_acceleration():
    default = loco_servo.build_descriptor()["limits"]
    lower = loco_servo.build_descriptor(settings={"linear_acceleration": 0.3})["limits"]
    for key in ("lower", "upper", "min_magnitude", "max_delta_per_step"):
        assert default[key][0] == lower[key][0]
    assert default["max_delta_per_step"][0] == 0.25


@pytest.mark.parametrize("acceleration,step", [(1.0, 0.25), (2.5, 0.25), (3.0, 0.3)])
def test_acceleration_sets_the_step_per_command(acceleration, step):
    d = loco_servo.build_descriptor(10.0, {"linear_acceleration": acceleration, "angular_acceleration": 4.0})
    assert d["limits"]["max_delta_per_step"][0] == pytest.approx(step)
    assert d["limits"]["max_delta_per_step"][5] == pytest.approx(0.4)


@pytest.mark.parametrize("preset", loco_servo.SPEED_PRESETS)
@pytest.mark.parametrize("min_wz", [0., 0.4])
def test_step_covers_the_deadband_on_both_driven_axes(preset, min_wz):
    limits = loco_servo.build_descriptor(settings={"speed_preset": preset, "min_wz": min_wz})["limits"]
    for axis in (0, 5):
        assert limits["max_delta_per_step"][axis] >= limits["min_magnitude"][axis]
    assert limits["max_delta_per_step"][1] == pytest.approx(0.25)


def test_min_magnitude_is_declared_only_as_configured():
    d = loco_servo.build_descriptor(10.0, {"min_vx": 0.1, "min_wz": 0.2})
    assert d["limits"]["min_magnitude"] == [0.1, 0, 0, 0, 0, 0.2]
    assert loco_servo.build_descriptor()["limits"]["min_magnitude"] == [0.25, 0, 0, 0, 0, 0]


def test_min_vx_zero_remains_an_explicitly_valid_override():
    assert loco_servo._validated_settings({"min_vx": 0})["min_vx"] == 0.0
    limits = loco_servo.build_descriptor(settings={"min_vx": 0})["limits"]
    assert limits["min_magnitude"][0] == 0
    assert limits["max_delta_per_step"][0] == pytest.approx(0.25)


def test_rotate_only_declares_no_forward_speed():
    limits = loco_servo.build_descriptor(10.0, {"rotate_only": True})["limits"]
    assert limits["upper"][0] == limits["min_magnitude"][0] == 0
    assert limits["max_delta_per_step"][0] == pytest.approx(0.25)


def test_switching_dry_run_on_mid_stream_stops_the_chassis():
    proxy = FakeProxy()
    c = started(proxy=proxy)
    send(c, [0.02, 0, 0, 0, 0, 0])
    assert c.dispatch("config", {"dry_run": True})["ok"] is True
    assert proxy.stops == 1


def test_leaving_dry_run_mid_stream_pauses_until_resume():
    proxy = FakeProxy()
    c = started(proxy=proxy, dry_run=True)
    assert c.dispatch("config", {"dry_run": False})["state"] == "paused"
    send(c, [0.02, 0, 0, 0, 0, 0])
    assert proxy.moves == []
    c.dispatch("resume", {})
    send(c, [0.02, 0, 0, 0, 0, 0], seq=2)
    assert proxy.moves == [(0.02, 0.0, 0.0)]


def test_a_setting_change_with_an_unconfirmed_stop_is_refused():
    c = started(proxy=FakeProxy(stop_ret=3104))
    r = c.dispatch("config", {"speed_preset": "slow"})
    assert r["ok"] is False and "unchanged" in r["message"]
    assert c.dispatch("info", {})["speed_preset"] == "normal"


def test_failed_sink_reconfigure_leaves_settings_unchanged():
    c = started(dry_run=True)
    before = c.dispatch("info", {})

    def fail(_descriptor):
        raise ValueError("incompatible descriptor")

    c._sink.reconfigure = fail
    r = c.dispatch("config", {"speed_preset": "slow", "dry_run": False})
    assert r["ok"] is False and "incompatible descriptor" in r["message"]
    assert c.dispatch("info", {}) == before


def test_start_applies_settings_from_the_canvas():
    c = card()
    r = c.dispatch("start", {"input_topic": "/t", "speed_preset": "slow"})
    assert r["control_interface"]["limits"]["upper"][0] == pytest.approx(0.30)


def test_only_pause_and_resume_are_offered_to_the_model():
    c = loco_servo.LocoServoPlugin({}, "go2", object(), FakeProxy())
    tool = c.get_tool()
    schema = tool["inputSchema"]
    actions = schema["x-action-params"]
    assert set(actions) == {"pause", "resume"}
    assert all(entry["params"] == [] for entry in actions.values())
    assert set(schema["properties"]) == {"action", "input_topic"}
    assert "config" not in schema["properties"]["action"]["enum"]

    settings = tool["configSchema"]["properties"]
    assert set(settings) == set(loco_servo.DEFAULT_SETTINGS)
    assert settings["dry_run"]["default"] is True
    assert c.dispatch("config", {"dry_run": False})["ok"] is True
    assert c.dispatch("info", {})["dry_run"] is False
