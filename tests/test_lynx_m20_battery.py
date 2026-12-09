"""Regression tests for the M20 Battery Card's wire and lifecycle contracts."""

import json
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20 import device
from deep_robotics.lynx_m20.basic_server import BasicServerClient
from deep_robotics.lynx_m20.battery import BatteryMonitor
from deep_robotics.lynx_m20.battery_plugin import M20BatteryPlugin

DRIVER = Path(device.__file__).parent
INPUT = "/BATTERY_DATA"
OUTPUT = "/test_m20/state/battery"
DISCHARGE = {"discharge_current_sign": "negative", "combine_pack_power": True}


def sample():
    return SimpleNamespace(data=[
        SimpleNamespace(voltage=7148, current=-92, remaining_capacity=207, nominal_capacity=450,
                        battery_level=44, protected_state=0, battery_temperature=[36.1, 38.2, 33.8],
                        battery_ntc=5, battery_serialnum=bytes(32)),
        SimpleNamespace(voltage=7140, current=-94, remaining_capacity=191, nominal_capacity=450,
                        battery_level=42, protected_state=0),
    ])


def test_bms_units_signed_power_and_default_analysis_gate():
    monitor = BatteryMonitor({}, INPUT)
    monitor.observe(sample(), 0, 1)
    payload = monitor.snapshot(1)
    slot_0, slot_1 = payload["slots"]
    assert payload["state"] == "fresh" and payload["data_quality"] == "valid"
    assert payload["source_stamp"] is None and payload["temperature_unit_verified"] is False
    assert (slot_0["slot"], slot_1["slot"]) == (0, 1)
    assert (slot_0["voltage_v"], slot_0["current_a"], slot_0["soc_percent"]) == (71.48, -0.92, 44)
    assert (slot_0["remaining_capacity_ah"], slot_0["nominal_capacity_ah"]) == (2.07, 4.5)
    assert slot_0["serial_number"] is None
    assert (slot_0["ntc_count"], slot_0["temperatures_c"]) == (5, [36.1, 38.2, 33.8])
    assert slot_0["signed_power_w"] == pytest.approx(-65.7616)
    assert payload["analysis"]["discharge_power_w"] is None
    assert payload["analysis"]["unavailable_reasons"]["discharge_power_w"] == "discharge_current_sign_unverified"


@pytest.mark.parametrize("count,quality,issue", [
    (0, "invalid", None),
    (1, "partial", None),
    (3, "partial", "unsupported_slot_count"),
])
def test_slot_counts_block_whole_robot_analysis(count, quality, issue):
    monitor = BatteryMonitor(DISCHARGE, INPUT)
    msg = sample()
    msg.data = (msg.data + [msg.data[0]])[:count]
    monitor.observe(msg, 0, 1)
    payload = monitor.snapshot(0)
    assert (payload["reported_slot_count"], payload["data_quality"], payload["slot_count_issue"]) == (count, quality, issue)
    assert payload["fresh"] and payload["state"] == quality
    assert payload["analysis"]["discharge_power_w"] is None
    assert payload["analysis"]["discharged_energy_wh"] is None


def test_zero_values_and_invalid_measurements():
    monitor = BatteryMonitor(DISCHARGE, INPUT)
    msg = sample()
    msg.data[0].current = msg.data[0].battery_level = msg.data[0].remaining_capacity = 0
    msg.data[1].voltage = 0
    monitor.observe(msg, 0, 1)
    first, second = monitor.snapshot(0)["slots"]
    assert (first["state"], first["soc_percent"], first["remaining_capacity_ah"], first["signed_power_w"]) == (
        "present", 0, 0, 0,
    )
    assert (second["state"], second["voltage_v"], second["signed_power_w"]) == ("partial", None, None)
    assert second["field_issues"]["voltage_v"] == "non_positive"
    monitor.observe(SimpleNamespace(data=[SimpleNamespace(protected_state=0)]), 1, 2)
    fresh, stale = monitor.snapshot(1), monitor.snapshot(5)
    assert (fresh["state"], fresh["fresh"], fresh["data_quality"]) == ("invalid", True, "invalid")
    assert (stale["state"], stale["fresh"], stale["data_quality"]) == ("stale", False, "invalid")


def test_weighted_average_and_energy_do_not_bridge_invalid_samples():
    monitor = BatteryMonitor({**DISCHARGE, "average_window_s": 2.0}, INPUT)
    msg = sample()
    for now, watts in ((0, 100), (1, 200), (2, 400)):
        for slot in msg.data:
            slot.voltage, slot.current = 5000, -watts
        monitor.observe(msg, now, now)
    analysis = monitor.snapshot(2)["analysis"]
    assert analysis["window_average_discharge_power_w"] == 225
    assert analysis["discharged_energy_wh"] == pytest.approx(450 / 3600)
    assert analysis["remaining_runtime_minutes"] is None
    assert analysis["unavailable_reasons"]["remaining_runtime_minutes"] == "remaining_energy_model_unverified"

    monitor.observe(SimpleNamespace(data=[*msg.data, msg.data[0]]), 3, 3)
    interrupted = monitor.snapshot(3)["analysis"]
    assert interrupted["window_average_discharge_power_w"] is None
    assert interrupted["discharged_energy_wh"] == analysis["discharged_energy_wh"]
    monitor.observe(msg, 4, 4)
    recovered = monitor.snapshot(4)
    assert recovered["state"] == "fresh" and recovered["analysis"]["average_duration_s"] == 0
    monitor.observe(msg, 5, 5)
    assert monitor.snapshot(5)["analysis"]["discharged_energy_wh"] == pytest.approx(850 / 3600)


@pytest.fixture
def card(monkeypatch):
    modules = {
        "drdds.msg": SimpleNamespace(BatteryData=object),
        "std_msgs.msg": SimpleNamespace(String=SimpleNamespace),
        "rclpy.clock": SimpleNamespace(Clock=SimpleNamespace, ClockType=SimpleNamespace(STEADY_TIME=1)),
        "rclpy.qos": SimpleNamespace(QoSProfile=SimpleNamespace, DurabilityPolicy=SimpleNamespace(VOLATILE=1),
                                     ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1)),
    }
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    robot, core = Mock(), Mock()
    native = Mock(spec=BasicServerClient)
    native.snapshot.return_value = {"reports": {}}
    plugin = M20BatteryPlugin(SimpleNamespace(robot=robot, core=core, native=native), {}, "test_m20")
    bundle = DriverBundle([plugin])
    bundle.start_all()
    yield SimpleNamespace(
        bundle=bundle, robot=robot, core=core, native=native,
        receive=robot.create_subscription.call_args.args[2],
        tick=core.create_timer.call_args.args[1],
        publish=core.create_publisher.return_value.publish,
    )
    bundle.stop_all()


@pytest.mark.parametrize("reason", ["invalid_cache_structure", "cache_read_failed"])
def test_auxiliary_errors_keep_dds_readable(card, reason):
    if reason == "invalid_cache_structure":
        card.native.snapshot.return_value = {"reports": {"1002:5": []}}
    else:
        card.native.snapshot.side_effect = OSError("cache unavailable")
    card.receive(sample())
    payload = card.bundle.dispatch("battery", {})
    assert payload["slots"][0]["soc_percent"] == 44
    assert payload["native_aux"]["state"] == "error" and payload["native_aux"]["reason"] == reason
    card.native.request.assert_not_called()


def test_mcp_lifecycle_releases_only_battery_endpoints(card):
    def call(action):
        return card.bundle.dispatch("battery", {"action": action})

    card.receive(sample())
    card.tick()
    assert card.publish.call_count == 0
    assert call("start") == call("start") == {
        "state": "running", "topic_out": [{"topic": OUTPUT, "format": "data/json"}],
    }
    card.tick()
    assert json.loads(card.publish.call_args.args[0].data)["battery_0_soc_percent"] == 44
    assert call("stop") == call("stop") == {"state": "idle"}
    card.receive(sample())
    card.tick()
    assert card.publish.call_count == 1
    assert call("info")["received_samples"] == 2
    card.core.destroy_publisher.assert_not_called()
    card.bundle.stop_all()
    card.bundle.stop_all()
    card.robot.destroy_subscription.assert_called_once_with(card.robot.create_subscription.return_value)
    card.core.destroy_timer.assert_called_once_with(card.core.create_timer.return_value)
    card.core.destroy_publisher.assert_called_once_with(card.core.create_publisher.return_value)
    card.robot.destroy_node.assert_not_called()
    card.core.destroy_node.assert_not_called()
    card.native.close.assert_not_called()


def test_battery_registration_matches_manifest_and_image(monkeypatch):
    nodes = SimpleNamespace(robot=Mock(), core=Mock(), native=Mock(), is_pro=False,
                            streams={}, rtsp_streams={}, motion_event_topic="/test_m20/motion_events")
    monkeypatch.setattr(device, "M20Nodes", lambda *_: nodes)
    config = yaml.safe_load((DRIVER / "config.yaml").read_text())
    tools = DriverBundle(device.build_plugins(config, "test_m20", None)).get_all_tools()
    battery = next(tool for tool in tools if tool["name"] == "battery")
    manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text())
    entry = next(card for card in manifest["cards"] if card["name"] == "battery")
    assert {key: battery[key] for key in entry} == entry
    assert (battery["type"], battery["multiInstance"]) == ("sensor", False)
    assert battery["topic_out"] == [{"topic": OUTPUT, "format": "data/json"}]
    copy = next(line for line in (DRIVER / "Dockerfile").read_text().splitlines() if line.startswith("COPY main.py "))
    assert {"battery.py", "battery_plugin.py", "config.yaml", "driver.yaml"} <= set(copy.split()[1:-1])
