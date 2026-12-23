"""Go2 loco_servo settings: validation and config.

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_go2_loco_servo_settings.py -q
"""

from __future__ import annotations

import pytest

from go2_loco_servo_fakes import FakeProxy, card, loco_servo, send, started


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


def test_speed_preset_changes_the_declared_limit():
    c = card()
    assert c.dispatch("config", {"speed_preset": "slow"})["ok"] is True
    assert c.dispatch("info", {})["vx_limit"] == pytest.approx(0.30)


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
    assert limits["max_delta_per_step"][1] == pytest.approx(0.03)


def test_min_magnitude_is_declared_only_as_configured():
    d = loco_servo.build_descriptor(10.0, {"min_vx": 0.1, "min_wz": 0.2})
    assert d["limits"]["min_magnitude"] == [0.1, 0, 0, 0, 0, 0.2]
    assert loco_servo.build_descriptor()["limits"]["min_magnitude"] == [0.25, 0, 0, 0, 0, 0]


def test_min_vx_zero_remains_an_explicitly_valid_override():
    assert loco_servo._validated_settings({"min_vx": 0})["min_vx"] == 0.0
    limits = loco_servo.build_descriptor(settings={"min_vx": 0})["limits"]
    assert limits["min_magnitude"][0] == 0
    assert limits["max_delta_per_step"][0] == pytest.approx(0.03)


def test_rotate_only_declares_no_forward_speed():
    limits = loco_servo.build_descriptor(10.0, {"rotate_only": True})["limits"]
    assert limits["upper"][0] == limits["min_magnitude"][0] == 0
    assert limits["max_delta_per_step"][0] == pytest.approx(0.03)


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


def test_start_applies_settings_from_the_canvas():
    c = card()
    r = c.dispatch("start", {"input_topic": "/t", "speed_preset": "fast"})
    assert r["control_interface"]["limits"]["upper"][0] == pytest.approx(1.0)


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
