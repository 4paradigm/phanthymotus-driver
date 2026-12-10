import math
import sys
import threading
import types
from unittest.mock import patch

import pytest

sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1]))

from device import BunkerMiniDevice, _validate_move_duration


class FakeCAN:
    def __init__(self):
        self.targets = []
        self.stops = 0
        self.target_validation = None
        self.mode_requests = 0

    def request_control_mode(self, mode):
        self.mode_requests += 1
        return {"changed": False, "control_mode": mode}

    def validate_target(self, linear, angular):
        self.target_validation = (linear, angular)
        return float(linear), float(angular)

    def set_target(self, linear, angular, lease_s):
        self.targets.append((linear, angular, lease_s))

    def snapshot(self):
        return {"last_tx_error": ""}

    def target_status(self):
        return {"active": True, "cancel_reason": None, "last_tx_error": ""}

    def stop_motion(self):
        self.stops += 1
        return {"state": "stopped"}


def _bare_device():
    device = BunkerMiniDevice.__new__(BunkerMiniDevice)
    device._motion_enabled = True
    device._motion_lock = threading.Lock()
    device._active_move_id = None
    device._active_move_stop = None
    device._direct_until = 0.0
    device._relative_worker = None
    device._relative_faulted = False
    device._relative_last_result = None
    device.bridge = types.SimpleNamespace(
        _state_topic="/bunker_mini/state/motor_state",
        _battery_topic="/bunker_mini/state/battery",
        _remote_controller_topic="/bunker_mini/state/remote_controller",
        _odom_topic="/bunker_mini/state/odom",
        _odom_summary_topic="/bunker_mini/state/odom_summary",
        publish_odom_summary=lambda value: None,
    )
    device._last_odom_summary = None
    device._last_odom_summary_publish = 0.0
    device._odom_summary_state = {
        "seq": None, "left_m": None, "right_m": None, "at": 0.0,
        "distance_m": 0.0, "yaw_rad": 0.0, "rebases": 0,
        "rate_m_s": None, "yaw_rate_rad_s": None,
    }
    device.config = {}
    device.can = FakeCAN()
    from bunker_servo import BunkerServo
    device.servo = BunkerServo(device)
    return device


@pytest.mark.parametrize("value", [True, "1", float("nan"), float("inf"), 0, 10.1])
def test_invalid_move_duration_is_rejected_before_motion_state_changes(value):
    device = _bare_device()
    with pytest.raises(ValueError):
        device.dispatch("move", {"duration_s": value, "vx": 0.1, "vyaw": 0})
    assert device.can.stops == 0
    assert device._active_move_id is None
    assert device._direct_until == 0.0


def test_move_duration_accepts_finite_values():
    assert _validate_move_duration(0.05) == 0.05
    assert _validate_move_duration(10) == 10.0


def test_cancel_before_worker_starts_never_sets_motion_target():
    device = _bare_device()
    event = threading.Event()
    event.set()
    with patch("device._acp_notify") as notify:
        device._run_move("action-1", event, 0.1, 0.0, 1.0)
    assert device.can.targets == []
    assert device.can.stops == 0
    notify.assert_called_once_with("action-1", "cancelled", {})


def test_move_worker_sets_target_and_reports_completion():
    device = _bare_device()
    with patch("device._acp_notify") as notify:
        device._run_move("action-2", threading.Event(), 0.1, -0.1, 0.05)
    assert device.can.targets == [(0.1, -0.1, 0.05)]
    assert device.can.stops == 1
    notify.assert_called_once_with("action-2", "completed", {"state": "stopped"})


@pytest.mark.parametrize("reason", ["chassis feedback became stale",
                                     "critical chassis fault appeared"])
def test_move_worker_reports_safety_cancellation_as_error(reason):
    device = _bare_device()
    device.can.target_status = lambda: {
        "active": False, "cancel_reason": reason, "last_tx_error": ""}
    with patch("device._acp_notify") as notify:
        device._run_move("action-safety", threading.Event(), 0.1, 0.0, 1.0)
    notify.assert_called_once_with("action-safety", "error", {
        "error": "MotionSafetyCancellation", "message": reason})


def test_move_advertises_async_completion_contract():
    device = _bare_device()
    schema = next(item["inputSchema"] for item in device.get_tools()
                  if item["name"] == "base_drive")
    assert schema["x-completion"] == {"actions": ["move"], "timeout": 20}
    assert schema["properties"]["action"]["enum"] == ["move"]
    assert schema["properties"]["vyaw"]["description"].endswith("degrees/s")
    assert all("topic_in" not in card for card in device.get_tools()
               if card["name"] != "bunker_servo")


def test_base_drive_uses_degrees_per_second_and_requests_can_mode_internally():
    device = _bare_device()

    class DeferredThread:
        def __init__(self, target, args, **_kwargs):
            self.target, self.args = target, args
        def start(self):
            pass

    with patch("device.threading.Thread", DeferredThread):
        result = device.dispatch("move", {
            "_tool_name": "base_drive", "vx": 0.1, "vyaw": 20, "duration_s": 1})
    assert device.can.target_validation == pytest.approx((0.1, 0.3490658504))
    assert result["state"] == "running"
    assert result["vyaw_deg_s"] == 20
    assert device.can.mode_requests == 1


@pytest.mark.parametrize("vx", [None, "bad", True, float("nan"), float("inf"), 1.01, -1.01])
def test_invalid_linear_velocity_is_rejected_before_requesting_can_mode(vx):
    device = _bare_device()

    with pytest.raises(ValueError):
        device.dispatch("move", {
            "_tool_name": "base_drive", "vx": vx, "vyaw": 0, "duration_s": 1})

    assert device.can.mode_requests == 0
    assert device.can.stops == 0
    assert device._active_move_id is None


def test_missing_motion_velocities_default_to_zero_and_schema_limits_match_config():
    device = _bare_device()
    device.config = {"max_linear_m_s": 1.0, "max_angular_deg_s": 60}
    schema = next(item["inputSchema"] for item in device.get_tools()
                  if item["name"] == "base_drive")
    assert schema["properties"]["vx"]["maximum"] == 1.0
    assert schema["properties"]["vyaw"]["maximum"] == 60
    assert schema["properties"]["vx"]["default"] == 0
    assert schema["properties"]["vyaw"]["default"] == 0

    class DeferredThread:
        def __init__(self, target, args, **_kwargs):
            self.target, self.args = target, args
        def start(self):
            pass

    with patch("device.threading.Thread", DeferredThread):
        result = device.dispatch("move", {
            "_tool_name": "base_drive", "duration_s": 1})
    assert device.can.target_validation == (0.0, 0.0)
    assert result["vyaw_deg_s"] == 0.0
    assert device.can.mode_requests == 1


def test_base_drive_accepts_configured_velocity_limits():
    device = _bare_device()
    device.config = {"max_linear_m_s": 1.0, "max_angular_deg_s": 60}

    class DeferredThread:
        def __init__(self, target, args, **_kwargs):
            self.target, self.args = target, args
        def start(self):
            pass

    with patch("device.threading.Thread", DeferredThread):
        result = device.dispatch("move", {
            "_tool_name": "base_drive", "vx": 1.0, "vyaw": 60, "duration_s": 1})
    assert device.can.target_validation == pytest.approx((1.0, 1.0471975512))
    assert result["vyaw_deg_s"] == 60


def test_sensor_cards_expose_one_navi_compatible_odometry_port():
    cards = {card["name"]: card for card in _bare_device().get_tools()}
    assert set(cards) == {"motor_state", "battery", "remote_controller", "odom", "base_drive",
                          "loco_relative_move", "bunker_servo"}
    odom_ports = cards["odom"]["topic_out"]
    assert odom_ports[0] == {"topic": "/bunker_mini/state/odom", "format": "state/odom",
                             "desc": "motus.odom/1 stream for navigation consumers"}
    assert odom_ports[1]["topic"] == "/bunker_mini/state/odom_summary"
    assert odom_ports[1]["format"] == "data/json"


def _odom_snapshot(left_mm, right_mm, seq, rebases=0, age_ms=10, speed=0.0,
                   motion_age_ms=12):
    return {
        "wheel_odometry_raw": {"left_wheel_mm": left_mm, "right_wheel_mm": right_mm},
        "wheel_odometry_age_ms": age_ms,
        "wheel_odometry_seq": seq,
        "wheel_pulse_rebases": rebases,
        "odometry_source": "pulse",
        "motion_state": {"linear_velocity_m_s": speed, "steering_angle_deg": 2.5},
        "motion_state_age_ms": motion_age_ms,
    }


def test_odom_summary_is_flat_and_tracks_speed_distance_heading():
    device = _bare_device()
    device.config = {"loco_relative_move": {"wheel_track_m": 0.5}}
    first = device._odom_summary(_odom_snapshot(0, 0, seq=1, speed=0.3), now=10.0)
    assert first["speed_m_s"] == 0.3 and first["fresh"] is True
    assert first["distance_m"] == 0.0 and first["heading_deg"] == 0.0
    assert first["steering_deg"] == 2.5 and first["source"] == "pulse"
    assert set(first) == {"source", "fresh", "speed_m_s", "yaw_rate_deg_s",
                          "distance_m", "heading_deg", "steering_deg",
                          "left_m", "right_m", "resets", "odom_age_ms"}

    second = device._odom_summary(_odom_snapshot(100, 300, seq=2, speed=0.2), now=10.2)
    # 0.1 m left + 0.3 m right: 0.2 m forward, 0.2 m differential on a 0.5 m track.
    assert second["distance_m"] == pytest.approx(0.2)
    assert second["heading_deg"] == pytest.approx(math.degrees(0.4), abs=0.05)
    assert second["left_m"] == pytest.approx(0.1)
    assert second["right_m"] == pytest.approx(0.3)


def test_odom_summary_restarts_on_counter_reset_and_marks_stale_feedback():
    device = _bare_device()
    device.config = {"loco_relative_move": {"wheel_track_m": 0.5}}
    device._odom_summary(_odom_snapshot(0, 0, seq=1), now=10.0)
    device._odom_summary(_odom_snapshot(1000, 1000, seq=2), now=10.2)
    reset = device._odom_summary(_odom_snapshot(0, 0, seq=3, rebases=1), now=10.4)
    assert reset["distance_m"] == 0.0 and reset["heading_deg"] == 0.0
    assert reset["resets"] == 1

    stale = device._odom_summary(_odom_snapshot(0, 0, seq=3, rebases=1, age_ms=900,
                                                motion_age_ms=900), now=10.6)
    assert stale["fresh"] is False
    assert stale["speed_m_s"] is None and stale["left_m"] is None


def test_motor_state_fields_are_flat_and_freshness_aware():
    snapshot = {
        "connected": True,
        "system_state": {"vehicle_state": 0, "control_mode": 1, "error_flags": 0x85},
        "system_state_age_ms": 20,
        "motion_state": {"linear_velocity_m_s": 0.2, "steering_angle_deg": 12.5},
        "motion_state_age_ms": 25,
        "motor_state": {2: {"speed_rpm": 100, "motor_temperature_c": 40}, 3: {}},
        "motor_state_age_ms": {2: 10, 3: None},
    }
    state = BunkerMiniDevice._motor_state(snapshot)
    assert state["vehicle_state"] == "normal"
    assert state["control_mode"] == "can"
    assert "remote_lost" in state["active_faults"]
    assert "emergency_stop" in state["active_faults"]
    assert "remote_lost" not in state
    assert state["motor_2_speed_rpm"] == 100
    assert state["motor_3_speed_rpm"] is None


def test_battery_and_remote_fields_are_flat():
    battery = BunkerMiniDevice._battery_state({
        "battery_state": {"soc_percent": 95, "voltage_v": 48.2},
        "battery_state_age_ms": 400,
        "battery_alarm": {"alarm_status_1": 4, "alarm_status_2": 1},
        "battery_alarm_age_ms": 500,
    })
    assert battery["soc_percent"] == 95
    assert battery["alarm_undervoltage"] is True
    assert battery["alarm_charge_overcurrent"] is True
    assert BunkerMiniDevice._remote_controller_state({
        "remote_controller": {"swa": 2, "left_stick_x": -15},
        "remote_controller_age_ms": 20}) == {
            "swa": 2, "left_stick_x": -15, "feedback_age_ms": 20}
    assert BunkerMiniDevice._remote_controller_state({
        "remote_controller": {"swa": 2, "left_stick_x": -15},
        "remote_controller_age_ms": 501}) is None


def test_publish_loop_drops_stale_remote_and_keeps_odom_receive_timestamp():
    device = _bare_device()
    device._enabled_sensors = {"remote_controller", "odom"}
    device._stop = threading.Event()
    device._state_thread = None
    device._last_battery_publish = 0.0
    snapshot = {
        "remote_controller": {"swa": 2, "left_stick_x": -15},
        "remote_controller_age_ms": 501,
        "wheel_odometry_raw": {},
        "motion_state": {},
    }
    device.can.snapshot = lambda: snapshot
    device.can.odometry_window = lambda: (
        [(1_800_000_000_123, [0.15, None, None, None, None, None])], None)
    published_remote = []
    published_odom = []
    device.bridge.publish_remote_controller = published_remote.append
    device.bridge.publish_odom = published_odom.append

    class OnePublish:
        calls = 0
        def wait(self, _timeout):
            self.calls += 1
            return self.calls > 1

    device._stop = OnePublish()
    device._publish_loop()

    assert published_remote == []
    assert published_odom[0]["stamp_ms"] == 1_800_000_000_123
    assert published_odom[0]["twist"][0] == 0.15


def test_actuator_start_and_stop_follow_lifecycle_contract():
    device = _bare_device()
    calls = []
    assert device.dispatch("start", {"_tool_name": "base_drive"}) == {"state": "ready"}
    assert device.dispatch("stop", {"_tool_name": "base_drive"}) == {
        "state": "idle"}
    assert device.dispatch("stop", {}) == {"state": "idle"}


def test_dds_bridge_binds_forwards_and_closes_entities():
    events = []

    class String:
        data = ""

    class Node:
        def __init__(self, name, context=None):
            self.name, self.context = name, context
            self.subscriptions = []
        def create_publisher(self, _type, topic, _depth):
            return types.SimpleNamespace(topic=topic, messages=[], publish=lambda msg: events.append((topic, msg.data)))
        def create_subscription(self, _type, topic, callback, _depth):
            handle = types.SimpleNamespace(topic=topic, callback=callback)
            self.subscriptions.append(handle)
            return handle
        def destroy_subscription(self, handle):
            events.append(("destroy_subscription", handle.topic))
        def destroy_node(self):
            events.append(("destroy_node", self.name))

    class Executor:
        def add_node(self, node): events.append(("add_node", node.name))
        def remove_node(self, node): events.append(("remove_node", node.name))

    node_module = types.ModuleType("rclpy.node")
    node_module.Node = Node
    qos_module = types.ModuleType("rclpy.qos")
    qos_module.QoSProfile = lambda **kwargs: types.SimpleNamespace(**kwargs)
    qos_module.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT="best_effort")
    qos_module.HistoryPolicy = types.SimpleNamespace(KEEP_LAST="keep_last")
    qos_module.DurabilityPolicy = types.SimpleNamespace(VOLATILE="volatile")
    std_msgs = types.ModuleType("std_msgs.msg")
    std_msgs.String = String
    with patch.dict(sys.modules, {"rclpy": types.ModuleType("rclpy"),
                                  "rclpy.node": node_module,
                                  "rclpy.qos": qos_module,
                                  "std_msgs": types.ModuleType("std_msgs"),
                                  "std_msgs.msg": std_msgs}):
        from dds_bridge import BunkerDDSBridge
        ros = types.SimpleNamespace(ctx_robot=object(), ctx_core=object(),
                                    executor_robot=Executor(), executor_core=Executor())
        bridge = BunkerDDSBridge(ros, "bunker")
        callback = lambda message: None
        subscription = bridge.bind_control("/actucore/navi/cmd", callback)
        assert subscription in bridge._core.subscriptions
        assert subscription not in bridge._robot.subscriptions
        bridge.unbind_control(subscription)
        bridge.publish_battery({"voltage_v": 51.0})
        bridge.publish_remote_controller({"swa": 2})
        bridge.publish_odom({"twist": [0.1, None, None, None, None, None]})
        bridge._robot_state_sub.callback(types.SimpleNamespace(data='{"ok":true}'))
        bridge.close()
    assert ("/bunker/state/battery", '{"voltage_v":51.0}') in events
    assert ("/bunker/state/remote_controller", '{"swa":2}') in events
    assert ("/bunker/state/odom", '{"twist":[0.1,null,null,null,null,null]}') in events
    assert not any(event[0].startswith("/bunker/state/odom/") for event in events)
    assert ("/bunker/state/motor_state", '{"ok":true}') in events
    assert ("destroy_node", "bunker_mini_core_bridge") in events
    assert ("destroy_node", "bunker_mini_robot_bridge") in events
    assert ("destroy_subscription", "/actucore/navi/cmd") in events


def test_battery_fallback_only_reports_available_measurements():
    state = BunkerMiniDevice._battery_state({
        "system_state": {"battery_voltage_v": 48.2}, "system_state_age_ms": 20})
    assert state == {"voltage_v": 48.2, "source": "chassis_voltage", "feedback_age_ms": 20}
