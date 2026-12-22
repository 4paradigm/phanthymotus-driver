from types import SimpleNamespace
from unittest.mock import patch

import pytest

from deep_robotics.lynx_m20.battery import BatteryMonitor
from deep_robotics.lynx_m20.battery_plugin import M20BatteryPlugin


def pack(*, voltage=7515, current=-178, level=56, remaining=258, serial=None):
    serial_bytes = [0] * 32 if serial is None else list(serial.encode("ascii")) + [0] * (32 - len(serial))
    return SimpleNamespace(
        battery_level=level,
        voltage=voltage,
        current=current,
        remaining_capacity=remaining,
        nominal_capacity=450,
        cycles=11,
        production_date=0,
        balanced_low=0,
        balanced_high=0,
        protected_state=0,
        software_version=1,
        mos_state=1,
        battery_quantity=16,
        battery_ntc=5,
        battery_temperature=[29.4, 33.1, 30.4],
        battery_serialnum=serial_bytes,
    )


def monitor(**settings):
    return BatteryMonitor(settings, "/BATTERY_DATA")


def empty_slot():
    return SimpleNamespace(
        battery_level=0, voltage=0, current=0, remaining_capacity=0,
        nominal_capacity=0, cycles=0, production_date=0, balanced_low=0,
        balanced_high=0, protected_state=0, software_version=0, mos_state=0,
        battery_quantity=0, battery_ntc=0, battery_temperature=[0.0, 0.0, 0.0],
        battery_serialnum=[0] * 32,
    )



def test_live_shape_and_current_fields():
    battery = monitor()
    header = SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=500))
    battery.observe(SimpleNamespace(data=[pack(serial="private-test-id"), empty_slot()], header=header),
                    now=1.0, wall_time=100.0)
    sample = battery.snapshot(1.0)
    assert sample["reported_slot_count"] == 2
    assert sample["data_quality"] == "partial"
    assert sample["source_stamp"] == {"sec": 10, "nanosec": 500}
    assert sample["received_at_unix_s"] == 100.0
    assert sample["slots"][0]["soc_percent"] == 56
    assert sample["slots"][0]["voltage_v"] == 75.15
    assert sample["slots"][0]["current_a"] == -1.78
    assert sample["slots"][0]["remaining_capacity_ah"] == 2.58
    assert sample["slots"][0]["nominal_capacity_ah"] == 4.50
    assert sample["slots"][1]["state"] == "placeholder"
    assert sample["slots"][1]["soc_percent"] is None
    assert "private-test-id" not in repr(sample)


def test_actual_zero_soc_is_distinct_from_placeholder_and_stale():
    battery = monitor()
    battery.observe(SimpleNamespace(data=[pack(level=0), empty_slot()]), 1, 100)
    assert battery.snapshot(2)["slots"][0]["soc_percent"] == 0
    stale = battery.snapshot(4.1)
    assert stale["state"] == "stale" and not stale["fresh"]
    assert stale["slots"][0]["soc_percent"] is None
    assert stale["summary"]["min_soc_percent"] is None
    assert stale["received_at_unix_s"] == 100


def test_invalid_wire_fields_do_not_turn_into_measurements():
    battery = monitor()
    battery.observe(SimpleNamespace(data=[pack(level=True, voltage=0, current=99999)]), 1, 100)
    sample = battery.snapshot(1)
    assert sample["state"] == "partial"
    slot = sample["slots"][0]
    assert slot["soc_percent"] is slot["voltage_v"] is slot["current_a"] is None
    assert sample["slots"][1]["state"] == "missing"


@pytest.fixture
def stream(monkeypatch):
    import sys
    from unittest.mock import Mock

    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=type("String", (), {})))
    monkeypatch.setitem(sys.modules, "drdds.msg", SimpleNamespace(BatteryData=object))
    monkeypatch.setitem(sys.modules, "rclpy.clock",
                        SimpleNamespace(Clock=Mock(), ClockType=SimpleNamespace(STEADY_TIME=1)))
    monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(
        QoSProfile=Mock(), ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1),
        DurabilityPolicy=SimpleNamespace(VOLATILE=1)))
    core, robot = Mock(), Mock()
    now = [1.0]
    plugin = M20BatteryPlugin(SimpleNamespace(core=core, core_bridge=core, robot=robot), {},
                              "test", monotonic=lambda: now[0], wall_time=lambda: 100)
    plugin.prepare_publisher()
    plugin.start()
    yield plugin, core, robot, now
    plugin.stop()


def test_canvas_stream_has_readable_battery_fields_without_nested_diagnostics(stream):
    import json

    plugin, core, robot, _ = stream
    plugin.dispatch("start", {})
    robot.create_subscription.call_args.args[2](SimpleNamespace(
        data=[pack(level=48, voltage=7545, current=0, remaining=214),
              pack(level=70, voltage=7720, current=-176, remaining=323)]))
    robot.create_timer.call_args.args[1]()
    sample = json.loads(core.create_publisher.return_value.publish.call_args.args[0].data)
    assert sample == {
        "state": "fresh", "fresh": True, "age_s": 0.0, "data_quality": "valid",
        "bat1_state": "present", "bat1_soc_percent": 48,
        "bat1_voltage_v": 75.45, "bat1_current_a": 0,
        "bat1_remaining_capacity_ah": 2.14, "bat1_nominal_capacity_ah": 4.5,
        "bat1_cycles": 11,
        "bat2_state": "present", "bat2_soc_percent": 70,
        "bat2_voltage_v": 77.2, "bat2_current_a": -1.76,
        "bat2_remaining_capacity_ah": 3.23, "bat2_nominal_capacity_ah": 4.5,
        "bat2_cycles": 11,
        "soc_difference_percent_points": 22, "voltage_difference_v": 1.75,
        "min_soc_percent": 48,
    }
    assert plugin.dispatch("query", {})["topic"] == "/BATTERY_DATA"


@pytest.mark.parametrize("kind", ["zero_soc", "placeholder", "invalid"])
def test_readable_stream_preserves_zero_missing_and_invalid_measurements(stream, kind):
    import json

    plugin, core, robot, _ = stream
    first = {"zero_soc": pack(level=0), "placeholder": empty_slot(),
             "invalid": pack(level=True, voltage=0, current=99999)}[kind]
    plugin.dispatch("start", {})
    robot.create_subscription.call_args.args[2](SimpleNamespace(data=[first, empty_slot()]))
    robot.create_timer.call_args.args[1]()
    sample = json.loads(core.create_publisher.return_value.publish.call_args.args[0].data)
    assert sample["bat2_state"] == "placeholder"
    assert sample["bat2_soc_percent"] is None
    assert "bat2_field_issues" not in sample
    if kind == "zero_soc":
        assert sample["bat1_soc_percent"] == 0
        assert sample["bat1_state"] == "present"
    elif kind == "placeholder":
        assert sample["bat1_state"] == "placeholder"
        assert sample["bat1_soc_percent"] is None
    else:
        assert sample["bat1_soc_percent"] is sample["bat1_voltage_v"] is sample["bat1_current_a"] is None
        assert sample["bat1_field_issues"]["soc_percent"] == "invalid_value"
        assert sample["data_quality"] == "partial"


def test_mcp_lifecycle_waits_for_new_data_and_recovers_after_timeout(stream):
    import json
    plugin, core, robot, now = stream
    published = core.create_publisher.return_value.publish
    receive = robot.create_subscription.call_args.args[2]
    tick = robot.create_timer.call_args.args[1]
    receive(SimpleNamespace(data=[pack(), empty_slot()]))
    assert plugin.dispatch("query", {})["slots"][0]["soc_percent"] == 56
    plugin.start()
    for _ in range(2):
        assert plugin.dispatch("start", {})["state"] == "running"
    tick()
    published.assert_not_called()

    now[0] = 2
    receive(SimpleNamespace(data=[pack(level=55), empty_slot()]))
    tick()
    assert json.loads(published.call_args.args[0].data)["bat1_soc_percent"] == 55
    now[0] = 5.1
    tick()
    stale = json.loads(published.call_args.args[0].data)
    assert stale["state"] == "stale" and stale["bat1_soc_percent"] is None
    assert stale["bat1_voltage_v"] is stale["bat1_current_a"] is None
    assert stale["min_soc_percent"] is None
    tick()
    assert published.call_count == 2

    now[0] = 6
    receive(SimpleNamespace(data=[pack(level=54), empty_slot()]))
    tick()
    assert json.loads(published.call_args.args[0].data)["bat1_soc_percent"] == 54
    assert plugin.dispatch("stop", {})["state"] == "idle"
    assert plugin.dispatch("stop", {})["state"] == "idle"
    tick()
    assert published.call_count == 3
    assert plugin.dispatch("start", {})["state"] == "running"
    tick()
    assert published.call_count == 3
    receive(SimpleNamespace(data=[pack(level=53), empty_slot()]))
    tick()
    assert json.loads(published.call_args.args[0].data)["bat1_soc_percent"] == 53
    core.create_publisher.assert_called_once()
    robot.create_subscription.assert_called_once()
    robot.create_timer.assert_called_once()
    core.destroy_node.assert_not_called()


def test_control_feedback_uses_idle_subscription_and_expires_independently(stream):
    plugin, core, robot, now = stream
    robot.count_publishers.return_value = 1
    with pytest.raises(ValueError, match="无电量"):
        plugin.motion_feedback()
    receive = robot.create_subscription.call_args.args[2]
    receive(SimpleNamespace(data=[pack(level=75), pack(level=21)]))
    with patch.object(plugin, "_lock", None):  # Reading cannot wait for Canvas publication.
        assert plugin.motion_feedback() == {"topic": "/BATTERY_DATA", "min_soc_percent": 21, "age_ms": 0}
    now[0] = 3.9
    assert plugin.motion_feedback()["min_soc_percent"] == 21
    now[0] = 4.
    with pytest.raises(ValueError, match="过期"):
        plugin.motion_feedback()
    now[0] = 5.
    receive(SimpleNamespace(data=[pack(level=0), pack(level=99)]))
    assert plugin.motion_feedback()["min_soc_percent"] == 0
    plugin.stop()
    with pytest.raises(ValueError, match="无电量"):
        plugin.motion_feedback()
    assert robot.create_subscription.call_count == 1
    core.create_publisher.return_value.publish.assert_not_called()


@pytest.mark.parametrize("bad", [[], [pack()], [empty_slot(), pack()],
                                 [pack(), pack(level=True)], [pack(), pack(), pack()]])
def test_power_requires_both_verified_slots(stream, bad):
    plugin, _, robot, _ = stream
    robot.count_publishers.return_value = 1
    receive = robot.create_subscription.call_args.args[2]
    receive(SimpleNamespace(data=[pack(), pack()]))
    receive(SimpleNamespace(data=bad))
    with pytest.raises(ValueError, match="双槽"):
        plugin.motion_feedback()


@pytest.mark.parametrize("stamp", [None, 0, 6, 7])
def test_power_rejects_missing_repeated_or_older_source_stamps(stream, stamp):
    plugin, _, robot, now = stream
    robot.count_publishers.return_value = 1
    receive = robot.create_subscription.call_args.args[2]

    def update(sec):
        header = SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=0)) if sec is not None else None
        receive(SimpleNamespace(data=[pack(), pack()], header=header))

    update(7)  # Source epoch need not be the wall clock.
    assert plugin.motion_feedback()["min_soc_percent"] == 56
    now[0] += 1.
    update(stamp)
    with pytest.raises(ValueError, match="源时间"):
        plugin.motion_feedback()
    update(8)
    assert plugin.motion_feedback()["min_soc_percent"] == 56


@pytest.mark.parametrize("count", [0, 2])
def test_power_disallows_missing_or_ambiguous_bms_publisher(stream, count):
    plugin, _, robot, _ = stream
    robot.count_publishers.return_value = count
    robot.create_subscription.call_args.args[2](SimpleNamespace(data=[pack(), pack()]))
    with pytest.raises(ValueError, match="电量来源"):
        plugin.motion_feedback()
    robot.count_publishers.return_value = 1
    with pytest.raises(ValueError, match="电量"):
        plugin.motion_feedback()
    plugin._receive(SimpleNamespace(data=[pack(level=10), pack()]))
    assert plugin.motion_feedback()["min_soc_percent"] == 10


@pytest.mark.parametrize("configured,elapsed", [(.7, .71), (9., 3.01), (3., -.01)])
def test_control_battery_uses_stricter_freshness_and_configured_topic(stream, configured, elapsed):
    _, core, robot, now = stream
    robot.count_publishers.return_value = 1
    plugin = M20BatteryPlugin(SimpleNamespace(core=core, robot=robot),
                              {"topics": {"battery": "/test/bms"}, "battery": {"stale_after_s": configured}},
                              "test", monotonic=lambda: now[0])
    plugin._receive(SimpleNamespace(data=[pack(), pack()]))
    assert plugin.motion_feedback()["topic"] == "/test/bms"
    robot.count_publishers.assert_called_with("/test/bms")
    now[0] += elapsed
    with pytest.raises(ValueError, match="时间"):
        plugin.motion_feedback()


def test_control_discards_sample_collected_during_source_conflict(stream):
    plugin, _, robot, _ = stream
    robot.count_publishers.return_value = 2
    plugin._receive(SimpleNamespace(data=[pack(), pack()]))
    robot.count_publishers.return_value = 1
    with pytest.raises(ValueError, match="电量"):
        plugin.motion_feedback()
