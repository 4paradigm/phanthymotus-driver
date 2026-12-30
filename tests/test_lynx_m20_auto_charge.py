"""Exercise both charging cards through the SDK with a simulated robot."""
import json
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

import pytest
import yaml

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20 import basic_server, device
from deep_robotics.lynx_m20.auto_charge import AutoCharge, ChargingController
from deep_robotics.lynx_m20.basic_server import BasicServerClient, decode_frame, encode_frame

DOCK = call(2, 24, {"Charge": 1})
EXIT = call(2, 24, {"Charge": 0})


class TestDirectDock:
    @pytest.fixture(autouse=True)
    def robot(self, monkeypatch):
        self.now = 10.0
        self.basic = dict(Version="PRO", MotionState=17, HES=0, Sleep=0, ControlUsageMode=0, Charge=0)
        self.nav = 0
        self.nodes = object.__new__(device.M20Nodes)
        self.nodes.chassis_command_lock = threading.Lock()
        self.nodes.sleep_state_known, self.nodes.sleep_interlock = True, False
        self.nodes._motion_command = self.nodes._active_motion = None
        self.nodes._motion_condition = threading.Condition()
        self.nodes.native = BasicServerClient({})
        self.request = Mock(return_value={"ErrorCode": 0})
        tcp = Mock()
        monkeypatch.setattr(basic_server, "time", SimpleNamespace(monotonic=lambda: self.now))
        monkeypatch.setattr("socket.create_connection", lambda *a, **kw: tcp)

        def reply(size):
            mid, payload = decode_frame(tcp.sendall.call_args.args[0])
            body = payload["PatrolDevice"]
            typ, cmd = body["Type"], body["Command"]
            if typ == 100:
                return (encode_frame(mid, 100, 100)
                        + encode_frame(0, 1002, 6, {"BasicStatus": self.basic})
                        + encode_frame(0, 1002, 7, {"NavStatus": {"Status": self.nav}}))
            return encode_frame(mid, typ, cmd, self.request(typ, cmd, body["Items"]))

        tcp.recv.side_effect = reply
        self.bms = Mock(subscribed=True, stale_after_s=3)
        settings = yaml.safe_load(Path(device.__file__).with_name("config.yaml").read_text(encoding="utf8"))
        self.defaults = settings["auto_charge"]
        self.configure_cards({"enabled": True, "current_sign": 1}, self.bms)
        self.nodes.publish_motion_event, self.nodes.stop_velocity = Mock(), Mock()
        self.nodes.native.request(100, 100)
        yield
        self.nodes.native.close()

    def configure_cards(self, config, battery=None):
        self.controller = ChargingController(self.nodes, config, clock=lambda: self.now, battery=battery)
        self.nodes.charging = self.controller
        self.plugin = AutoCharge(self.controller, "test")
        self.controller.ready = battery is not None
        self.bundle = DriverBundle([self.plugin, device.M20ChargePlugin(self.nodes, self.controller),
                                    device.M20MotionPlugin(self.nodes),
                                    device.M20ProNavigationPlugin(self.nodes), device.M20HibernatePlugin(self.nodes)])

    def run(self, action, **args):
        if action in ("dock", "cancel", "legacy_reset"):
            self.nodes.native.request(100, 100)
            args.setdefault("confirm", True)
        if action == "legacy_reset":
            return self.bundle.dispatch("charging", {"action": "reset", **args})
        return self.bundle.dispatch("auto_charge", {"action": action, **args})

    def update(self, charge):
        self.now += 1
        self.basic["Charge"] = charge
        self.nodes.native.request(100, 100)
        return self.controller.tick()

    @pytest.mark.parametrize("enabled", [False, True])
    @pytest.mark.parametrize("charge", [1, 2, 3])
    def test_external_charge_blocks_base_writes_but_never_stops_or_queries(self, charge, enabled):
        if not enabled:
            self.configure_cards({"enabled": False, "current_sign": 0})
        self.basic["Charge"] = charge
        self.nodes.native.request(100, 100)  # No timer tick yet.
        for card, action in (("motion", "stand"), ("navigation", "goal"), ("navigation", "localize"),
                             ("charging", "start_charging"), ("hibernation", "hibernate")):
            result = self.bundle.dispatch(card, dict(action=action, x=0, y=0, yaw=0))
            assert result["reason"] == "charging"
            if card == "hibernation":
                assert result["sleep_ready"] is False and result["physical_state_confirmed"] is False
        self.request.assert_not_called()
        assert self.bundle.dispatch("motion", {"action": "stopmotion"})["state"] == "stopped"
        for card, action in (("navigation", "status"), ("navigation", "cancel"), ("motion", "soft_estop")):
            self.bundle.dispatch(card, {"action": action})
        assert self.request.call_args_list == [call(1007, 1, {}), call(1004, 1, {}), call(2, 22, {"MotionParam": 2})]

    @pytest.mark.parametrize("action,transport", [("axis", "native"), ("velocity", "native"), ("velocity", "ros2")])
    @pytest.mark.parametrize("enabled", [True, False])
    def test_external_dock_stops_a_running_stream(self, action, transport, enabled):
        if not enabled:
            self.configure_cards({"enabled": False, "current_sign": 0})
        self.nodes.config = {"topics": {"nav_cmd": "/NAV_CMD"}}
        self.nodes._motion_shutdown = False
        frames = []
        self.nodes.native.send_velocity = lambda cmd, data: frames.append(data["X"]) or {}
        self.nodes._publish_nav_cmd = lambda values: frames.append(values[0])
        self.bundle.dispatch("motion", dict(action=action, transport=transport, x=0.1, duration=0))
        self.basic["Charge"] = 1
        self.nodes.native.request(100, 100)

        # Run the next scheduled frame only after the external dock push has arrived.
        stopped = threading.Event()
        self.nodes.publish_motion_event.side_effect = lambda *a, **kw: stopped.set()
        worker = threading.Thread(target=self.nodes._motion_stream_loop, daemon=True)
        worker.start()
        try:
            assert stopped.wait(1)
            assert frames == [0.1, 0, 0, 0]
            assert not self.nodes.motion_active()
            assert self.nodes.publish_motion_event.call_args.kwargs["reason"] == "charging"
        finally:
            with self.nodes._motion_condition:
                self.nodes._motion_shutdown = True
                self.nodes._motion_condition.notify_all()
            worker.join(1)

    @pytest.mark.parametrize("transport", ["native", "ros2"])
    def test_disabled_pro_legacy_exit_requires_fresh_feedback_without_a_timer(self, transport):
        self.configure_cards({"enabled": False, "current_sign": 0})
        self.nodes.config = {"topics": {"charge": "/CHARGE"}}
        self.nodes.charge_pub = Mock()
        self.basic["Charge"] = 2
        self.nodes.native.request(100, 100)
        self.nodes.native.close()
        args = {"action": "stop_charging", "transport": transport}
        assert self.bundle.dispatch("motion", {"action": "stand"})["reason"] == "charging"
        with pytest.raises(RuntimeError, match="stale"):
            self.bundle.dispatch("charging", args)
        self.request.assert_not_called()
        self.nodes.charge_pub.publish.assert_not_called()
        self.nodes.native.request(100, 100)
        with patch.dict("sys.modules", {"drdds.msg": SimpleNamespace(StdMsgInt32=SimpleNamespace)}):
            self.bundle.dispatch("charging", args)
            with pytest.raises(RuntimeError, match="新状态"):
                self.bundle.dispatch("charging", args)
        assert self.controller.busy
        self.now += 1
        self.basic["Charge"] = 3
        self.nodes.native.request(100, 100)
        with pytest.raises(RuntimeError, match="未重复"):
            self.bundle.dispatch("charging", args)
        assert self.controller.busy
        self.basic["Charge"] = 0
        self.nodes.native.request(100, 100)
        assert not self.controller.busy
        if transport == "native":
            self.request.assert_called_once_with(2, 24, {"Charge": 0})
        else:
            self.nodes.charge_pub.publish.assert_called_once()
            assert self.nodes.charge_pub.publish.call_args.args[0].value == 0
            self.request.assert_not_called()

    def test_legacy_ros_exit_does_not_send_a_native_command(self):
        self.update(2)
        self.nodes.config = {"topics": {"charge": "/CHARGE"}}
        self.nodes.charge_pub = Mock()
        locked = []
        self.nodes.charge_pub.publish.side_effect = lambda msg: locked.append(self.controller._stop_lock.locked())
        with patch.dict("sys.modules", {"drdds.msg": SimpleNamespace(StdMsgInt32=SimpleNamespace)}):
            result = self.bundle.dispatch("charging", {"action": "stop_charging", "transport": "ros2"})
        assert result == {"state": "published", "topic": "/CHARGE", "value": 0}
        assert locked == [True]
        assert self.nodes.charge_pub.publish.call_args.args[0].value == 0
        assert self.update(3)["busy"] and not self.update(0)["busy"]
        self.request.assert_not_called()

    def test_legacy_exit_requires_robot_feedback_but_not_battery_current(self):
        self.nodes.robot = Mock()
        self.bms.subscribed = False
        with patch.dict("sys.modules", {"rclpy.clock": Mock()}):
            self.plugin.start()
        assert not self.controller.ready
        self.update(2)
        self.bundle.dispatch("charging", {"action": "stop_charging"})
        idle = self.update(0)
        assert not idle["busy"] and "BMS" in idle["error"]
        self.request.assert_called_once_with(2, 24, {"Charge": 0})
        self.plugin.stop()

    def test_two_action_contract(self):
        self.configure_cards(self.defaults, self.bms)
        schema = self.plugin.get_tool()["inputSchema"]
        assert schema["properties"]["action"]["enum"] == ["dock", "cancel"]
        assert schema["properties"]["confirm"]["type"] == "boolean"
        for action in ("dock", "cancel"):
            assert schema["x-action-params"][action]["required"] == ["confirm"]
            for value in (False, 1, "True", "Q", None):
                with pytest.raises(ValueError):
                    self.plugin.dispatch(action, {"confirm": value})
            with pytest.raises(ValueError):
                self.plugin.dispatch(action, {})
        for action in ("status", "configure", "rearm", "reset", "stand"):
            with pytest.raises(ValueError):
                self.plugin.dispatch(action, {"confirm": True})
        self.request.assert_not_called()
        self.plugin.dispatch("dock", {"confirm": True})
        assert self.request.call_args_list == [DOCK]

    @pytest.mark.parametrize("sign", [-1, 1])
    def test_stream_learns_current_direction(self, sign):
        self.configure_cards(self.defaults, self.bms)
        self.controller.start_monitoring()
        self.run("dock")
        for capacity, current, phase in [(10, sign, "verifying"), (10, sign, "verifying"),
                                         (10.1, sign, "charging"), (10.1, -sign, "evidence_lost")]:
            self.bms.snapshot.return_value = dict(age_s=0, received_at_monotonic=self.now+1,
                slot_count_issue=None, reported_slot_count=1,
                slots=[dict(state="present", current_a=current, remaining_capacity_ah=capacity)])
            assert self.update(2)["phase"] == phase

    def test_cancel_after_estop_checks_new_reports_without_standing(self):
        self.configure_cards(self.defaults, self.bms)
        self.run("dock")
        self.update(1)
        self.controller.latch_estop()
        with pytest.raises(RuntimeError, match="E-stop"):
            self.run("cancel")
        assert self.controller.estop.is_set()
        self.now += 1
        self.run("cancel")
        assert self.request.call_args_list == [DOCK, EXIT]
        assert not self.controller.estop.is_set()
        assert not self.update(0)["busy"]

    def test_explicit_deployment_disable_is_respected(self):
        self.configure_cards({"enabled": False}, self.bms)
        with pytest.raises(RuntimeError, match="disabled"):
            self.run("dock")
        self.request.assert_not_called()

    def test_confirm_recovers_only_after_fresh_estop_release(self):
        self.controller.latch_estop()
        with pytest.raises(RuntimeError):
            self.run("dock")
        self.now += 1
        self.basic["HES"] = 1
        with pytest.raises(RuntimeError):
            self.run("dock")
        self.basic.update(HES=0, MotionState=4)
        with pytest.raises(RuntimeError):
            self.run("dock")
        self.request.assert_not_called()
        self.basic["MotionState"] = 17
        self.run("dock")
        assert self.request.call_args_list == [DOCK]

    def test_legacy_schema_and_guards_do_not_depend_on_sibling_registration(self):
        legacy = self.bundle.plugins[1]
        schema = legacy.get_tool()["inputSchema"]
        self.nodes.charging = None
        assert legacy.get_tool()["inputSchema"] == schema
        assert not hasattr(legacy.controller, "dispatch")
        assert not hasattr(legacy.controller, "get_tool")
        with pytest.raises(ValueError, match="requires onsite confirmation"):
            legacy.dispatch("start_charging", {})
        self.request.assert_not_called()

    def test_standard_charging_exit_only_is_dangerous(self):
        self.nodes.charging = None
        legacy = device.M20ChargePlugin(self.nodes, None)
        schema = legacy.get_tool()["inputSchema"]
        assert schema["x-is-dangerous"] and "confirm_at_dock" not in schema["properties"]
        assert schema["properties"]["action"]["enum"] == ["stop_charging"]
        assert set(schema["x-action-params"]) == {"stop_charging"}
        for action in ("start_charging", "reset"):
            with pytest.raises(RuntimeError, match="unavailable on Standard"):
                legacy.dispatch(action, {"confirm": True, "confirm_at_dock": True})
        self.request.assert_not_called()

    def test_cache_preserves_receive_time_and_invalidates_disconnect(self):
        native = self.nodes.native
        self.now += 10
        stamp, push = native.report(1002, 6)
        assert stamp == 10 and push["PatrolDevice"]["Items"]["BasicStatus"] == self.basic
        native.close()
        assert native.report(1002, 6) == (None, push)

    @pytest.mark.parametrize("late", [0, 1])
    def test_default_cancel_recovers_unknown_only_after_new_idle(self, late):
        self.configure_cards(self.defaults, self.bms)
        self.run("dock")
        self.now += 60
        assert self.update(0)["phase"] == "unknown"
        with pytest.raises(ValueError):
            self.run("cancel", confirm=False)
        assert self.run("cancel")["phase"] == "recovering"
        assert self.controller.tick()["busy"]
        result = self.update(late)
        assert result["busy"] == bool(late)
        assert result["phase"] == ("unknown" if late else "idle")
        self.request.assert_called_once_with(2, 24, {"Charge": 1})

    @pytest.mark.parametrize("charge", [1, 2, 3])
    def test_exit_deadline_keeps_lock_until_explicit_cancel(self, charge):
        self.configure_cards(self.defaults, self.bms)
        self.basic["Charge"] = 2
        self.run("cancel")
        self.now += 58
        assert self.update(charge)["phase"] in ("cancelled_request", "exiting")
        result = self.update(charge)
        assert result["phase"] == "unknown" and "退桩超时" in result["error"]
        assert self.controller.tick()["busy"]
        assert self.request.call_args_list == [EXIT]
        self.run("cancel")
        assert self.request.call_args_list == ([EXIT] if charge == 3 else [EXIT, EXIT])

    def test_exit_timeout_survives_feedback_gap_and_needs_both_new_reports(self):
        self.configure_cards(self.defaults, self.bms)
        self.basic["Charge"] = 2
        self.run("cancel")
        self.now += 60
        assert self.controller.tick()["phase"] == "unknown"
        assert "退桩超时" in self.update(2)["error"]
        assert self.update(0)["busy"]
        self.run("cancel")
        self.now += 1
        self.nodes.native._remember(self.nodes.native.report(1002, 6)[1])
        assert self.controller.tick()["phase"] == "recovering"
        self.now += 4
        assert self.controller.tick()["phase"] == "unknown"
        assert self.update(0)["busy"]
        self.run("cancel")
        assert not self.update(0)["busy"]
        assert self.request.call_args_list == [EXIT]

    def test_external_exit_timeout_does_not_unlock_on_late_idle(self):
        self.configure_cards(self.defaults, self.bms)
        assert self.update(3)["phase"] == "exiting"
        self.now += 60
        assert self.update(3)["phase"] == "unknown"
        assert self.update(0)["busy"]
        self.run("cancel")
        assert not self.update(0)["busy"]
        self.request.assert_not_called()

    def begin_external_recovery(self):
        self.configure_cards(self.defaults, self.bms)
        assert self.update(1)["phase"] == "docking"
        self.controller.latch_estop()
        assert self.update(0)["phase"] == "unknown"
        assert self.controller.submitted_at is None
        assert self.run("cancel")["phase"] == "recovering"

    @pytest.mark.parametrize("fault", ["gap", "mode", "navigation", "estop", "pending_stand"])
    def test_interrupted_external_recovery_requires_new_confirmation_and_both_reports(self, fault):
        self.begin_external_recovery()
        if fault == "gap":
            self.now += 4
        elif fault == "mode":
            self.basic["ControlUsageMode"] = 2
        elif fault == "navigation":
            self.nav = 1
        elif fault == "estop":
            self.controller.latch_estop()
        else:
            self.nodes.native._remember({"PatrolDevice": {"Type": 2, "Command": 22, "Items": {"ErrorCode": 0}}})
        state = self.controller.tick() if fault in ("gap", "pending_stand") else self.update(0)
        assert state["phase"] == "unknown" and state["busy"]
        self.basic["ControlUsageMode"], self.nav = 0, 0
        locked = self.update(0)
        assert locked["busy"] and locked["phase"] == "unknown" and "cancel" in locked["message"]
        assert self.bundle.dispatch("motion", {"action": "stand"})["reason"] == "charging"
        with pytest.raises(RuntimeError):
            self.run("dock")
        assert self.run("cancel")["phase"] == "recovering"
        for cmd in (6, 7):
            self.now += 1
            self.nodes.native._remember(self.nodes.native.report(1002, cmd)[1])
            assert self.controller.tick()["busy"] == (cmd == 6)
        self.request.assert_not_called()
        assert self.run("dock")["phase"] == "docking"
        assert self.request.call_args_list == [DOCK]

    @pytest.mark.parametrize("charge", [1, 2, 3])
    def test_external_recovery_superseded_by_confirmed_exit(self, charge):
        self.begin_external_recovery()
        assert self.update(charge)["phase"] == "unknown"
        self.request.assert_not_called()
        result = self.run("cancel")
        assert result["busy"]
        assert self.request.call_args_list == ([] if charge == 3 else [EXIT])
        assert not self.update(0)["busy"]
        assert self.run("dock")["phase"] == "docking"

    def test_ambiguous_dock_recovery_requires_fresh_safe_feedback(self):
        self.configure_cards(self.defaults, self.bms)
        self.request.side_effect = TimeoutError()
        with pytest.raises(RuntimeError):
            self.run("dock")
        with pytest.raises(RuntimeError):
            self.run("cancel")
        self.now += 1
        self.run("cancel")
        self.basic["HES"] = 1
        assert self.update(0)["busy"]
        assert self.update(0)["busy"]
        self.request.assert_called_once()

    def test_dock_start_timeout_requires_confirmed_reset_and_fresh_idle(self):
        self.run("dock")
        self.now += 58
        assert self.update(0)["phase"] == "docking"
        status = self.update(0)
        assert status["phase"] == "unknown" and status["busy"]
        assert "60" in status["error"] and "现场" in status["error"]
        assert self.update(0)["phase"] == "unknown"
        with pytest.raises(ValueError):
            self.run("legacy_reset", confirm=False)
        assert self.request.call_args_list == [DOCK]
        self.run("legacy_reset", confirm=True)
        assert self.request.call_args_list == [DOCK, call(2, 24, {"Charge": 2})]
        assert self.controller.tick()["busy"]
        assert not self.update(0)["busy"]

    def test_dock_deadline_needs_new_zero_report_not_cached_idle(self):
        self.run("dock")
        self.now += 58
        assert self.update(0)["phase"] == "docking"
        self.now += 1
        assert self.controller.tick()["phase"] == "docking"
        assert self.update(1)["phase"] == "docking"
        self.now += 60
        assert self.update(1)["phase"] == "docking"
        assert self.request.call_args_list == [DOCK]

    def test_start_timeout_after_feedback_gap_keeps_late_dock_locked(self):
        self.run("dock")
        self.now += 61
        assert self.controller.tick()["phase"] == "unknown"
        assert self.update(0)["phase"] == "unknown"
        assert self.update(1)["busy"]
        with pytest.raises(RuntimeError):
            self.run("legacy_reset", confirm=True)
        assert self.request.call_args_list == [DOCK]
        self.run("cancel")
        assert self.request.call_args_list == [DOCK, EXIT]

    @pytest.mark.parametrize("charge", [0, 1, 2])
    def test_interlock_reports_each_block_without_writing(self, charge):
        self.run("dock")
        self.controller.sample = self.now, [0.5, 0.8]
        assert self.update(charge)["phase"] == ("charging" if charge == 2 else "docking")
        self.nodes.publish_motion_event.reset_mock()
        for name, action in (("motion", "stand"), ("navigation", "goal"),
                             ("navigation", "localize"), ("hibernation", "hibernate")):
            result = self.bundle.dispatch(name, dict(action=action, x=0, y=0, yaw=0))
            assert result["reason"] == "charging"
            if name == "hibernation":
                assert result["sleep_ready"] is False and result["physical_state_confirmed"] is False
        assert self.nodes.publish_motion_event.call_args_list == [
            call("motion_command_blocked", reason="charging")] * 4
        assert self.request.call_args_list == [DOCK]

    def test_reset_after_timeout_requires_new_idle(self):
        self.request.side_effect = TimeoutError()
        with pytest.raises(RuntimeError):
            self.run("dock")
        self.request.side_effect = None
        with pytest.raises(RuntimeError):
            self.run("legacy_reset", confirm=True)
        self.now += 1
        self.run("legacy_reset", confirm=True)
        assert self.controller.busy
        assert not self.update(0)["busy"]

    def test_stop_lock_covers_native_write_but_not_ack(self):
        tcp = self.nodes.native._tcp
        seen = []
        original = tcp.recv.side_effect

        def inspect_write(frame):
            if decode_frame(frame)[1]["PatrolDevice"]["Type"] == 2:
                seen.append(("send", self.controller._stop_lock.locked()))

        def inspect_recv(size):
            if seen:
                seen.append(("recv", self.controller._stop_lock.locked()))
            return original(size)

        tcp.sendall.side_effect = inspect_write
        tcp.recv.side_effect = inspect_recv
        self.run("dock")
        assert seen == [("send", True), ("recv", False)]

    def test_canvas_stop_warns_without_moving(self):
        self.run("dock")
        stop = self.run("stop")
        assert stop["busy"] and stop["phase"] == "docking"
        for text in (self.plugin.get_tool()["description"], stop["message"]):
            assert "stop" in text and "cancel" in text and "不会停止" in text
        assert self.request.call_args_list == [DOCK]

    def test_only_status_includes_raw_reports(self):
        self.run("dock")
        self.plugin.publisher, self.plugin.message = Mock(), SimpleNamespace
        self.plugin._publish()
        topic = json.loads(self.plugin.publisher.publish.call_args.args[0].data)
        assert "reports" not in topic and "mode" not in topic and topic["phase"] == "docking"
        status = self.controller.status()
        assert "mode" not in status and status["reports"]["1002/6"]["raw"]["Items"]["BasicStatus"]
        with self.controller.lock:
            pending = self.controller.status(cached=True)
            assert pending["busy"] and pending["phase"] == "unknown" and "mode" not in pending

    def test_navigation_complete_does_not_block_dock_or_exit(self):
        self.nav = 4
        self.run("dock")
        assert self.update(1)["phase"] == "docking"
        self.run("cancel")
        assert self.update(0)["phase"] == "idle"

    def test_locked_status_preserves_fields(self):
        status = self.controller.status()
        with self.nodes.chassis_command_lock:
            locked = self.controller.status()
        assert locked.keys() == status.keys()
        assert locked["busy"] and locked["reports"] == {}
        assert locked["battery_age_s"] is None

    def test_timer_restart_preserves_uncertain_write(self, monkeypatch):
        import sys
        monkeypatch.setitem(sys.modules, "rclpy.clock", SimpleNamespace(
            Clock=Mock(), ClockType=SimpleNamespace(STEADY_TIME=1)))
        self.nodes.robot = Mock()
        self.plugin.start()
        self.run("dock")
        self.plugin.stop()
        self.plugin.start()
        self.plugin.start()
        assert self.nodes.robot.create_timer.call_count == 2
        assert self.controller.ready and not self.controller.done.is_set()
        assert self.controller.phase == "unknown" and self.controller.busy
        assert self.request.call_args_list == [DOCK]

    @pytest.mark.parametrize("transport", ["native", "ros2"])
    @pytest.mark.parametrize("confirm", [None, False, 1, "true"])
    def test_legacy_dock_requires_confirmation(self, transport, confirm):
        args = dict(action="start_charging", transport=transport)
        if confirm is not None:
            args["confirm_at_dock"] = confirm
        with pytest.raises(ValueError):
            self.bundle.dispatch("charging", args)
        self.request.assert_not_called()

    @pytest.mark.parametrize("fault", ["disabled", "polarity", "hes", "nav", "sleep", "standing"])
    def test_legacy_dock_checks(self, fault):
        if fault == "disabled":
            self.controller.enabled = False
        elif fault == "polarity":
            self.controller.sign = 0
        elif fault == "nav":
            self.nav = 1
        else:
            self.basic[{"hes": "HES", "sleep": "Sleep", "standing": "MotionState"}[fault]] = 1
        self.update(0)
        with pytest.raises((ValueError, RuntimeError)):
            self.bundle.dispatch("charging", dict(action="start_charging", confirm_at_dock=True))
        self.request.assert_not_called()

    def test_confirmed_legacy_ros_dock(self):
        self.nodes.config = {"topics": {"charge": "/CHARGE"}}
        self.nodes.charge_pub = Mock()
        with patch.dict("sys.modules", {"drdds.msg": SimpleNamespace(StdMsgInt32=SimpleNamespace)}):
            reply = self.bundle.dispatch("charging", dict(action="start_charging",
                                         transport="ros2", confirm_at_dock=True))
        assert reply["value"] == 1 and self.controller.busy
        self.nodes.charge_pub.publish.assert_called_once()
        self.request.assert_not_called()

    @pytest.mark.parametrize("count, issue, expected", [
        (None, "invalid_slot_array", []),
        (0, None, []),
        (2, None, []),
        (1, None, [2.0]),
    ])
    def test_bms_invalid_slot_count_never_confirms_current(self, count, issue, expected):
        self.bms.snapshot.return_value = {
            "age_s": 0.25, "received_at_monotonic": self.now - 0.25, "reported_slot_count": count, "slot_count_issue": issue,
            "slots": [{"state": "present", "current_a": 2.0}],
        }
        assert self.controller._battery_sample()[:2] == (self.now - 0.25, expected)

    def test_bms_age_uses_source_threshold(self):
        self.bms.stale_after_s = 5
        self.run("dock")
        self.controller.sample = (self.now, [1.25, 1.25])
        self.now += 3
        assert self.update(2)["phase"] == "charging"
        self.now += 1
        assert self.update(2)["phase"] == "evidence_lost"

    @pytest.mark.parametrize("transport", ["native", "ros2"])
    def test_legacy_reset_confirmation_and_estop(self, transport):
        args = dict(action="reset", transport=transport)
        with pytest.raises(ValueError):
            self.bundle.dispatch("charging", args)
        self.controller.latch_estop()
        with pytest.raises(RuntimeError, match="E-stop"):
            self.bundle.dispatch("charging", dict(args, confirm=True))
        self.request.assert_not_called()

    def test_disabled_legacy_schema_and_motion_estop(self):
        self.controller.enabled = False
        definition = self.bundle.plugins[1].get_tool()
        schema = definition["inputSchema"]
        assert schema["properties"]["action"]["enum"] == ["stop_charging"]
        assert set(schema["x-action-params"]) == {"stop_charging"}
        assert "confirm" not in schema["properties"]
        assert "confirm_at_dock" not in schema["properties"]
        assert "auto_charge" in definition["description"]
        self.bundle.dispatch("motion", {"action": "soft_estop"})
        assert self.controller.estop.is_set()
        assert self.controller._stopped_at == self.now
        self.request.assert_called_once_with(2, 22, {"MotionParam": 2})

    def test_disabled_legacy_reset_cannot_fall_back_to_wire(self):
        self.controller.enabled = False
        with pytest.raises(RuntimeError, match="disabled"):
            self.bundle.dispatch("charging", dict(action="reset", confirm=True))
        self.request.assert_not_called()

    def test_legacy_reset_tracks_new_idle(self):
        self.bundle.dispatch("charging", dict(action="reset", confirm=True))
        assert self.controller.phase == "reset_request" and self.controller.busy
        assert not self.update(0)["busy"]

    def test_native_disabled_cannot_move(self):
        self.nodes.native.enabled = False
        for action in ("info", "start"):
            assert self.run(action)["state"] == "ready"
        with pytest.raises(RuntimeError):
            self.run("dock")
        self.request.assert_not_called()

    @pytest.mark.parametrize("disconnect", [False, True])
    def test_stale_external_feedback_blocks_without_claiming_activity(self, disconnect):
        self.basic["Charge"] = 2
        self.nodes.native.request(100, 100)
        if disconnect:
            self.nodes.native.close()
        else:
            self.now += 4
        state = self.controller.status()
        assert state["busy"] and "stale" in state["error"]
        assert not self.update(0)["busy"]

    @pytest.mark.parametrize("name", ["charging"])
    def test_confirmed_reset_while_asleep(self, name):
        self.nodes.sleep_interlock = True
        self.basic["Sleep"] = 1
        self.update(0)
        with pytest.raises(ValueError):
            self.bundle.dispatch(name, {"action": "reset"})
        self.bundle.dispatch(name, {"action": "reset", "confirm": True})
        self.request.assert_called_once_with(2, 24, {"Charge": 2})
        assert self.nodes.sleep_interlock and self.controller.phase == "reset_request"

    @pytest.mark.parametrize("name,action", [("auto_charge", "dock"), ("auto_charge", "cancel"),
                                           ("charging", "start_charging"), ("charging", "stop_charging")])
    def test_sleep_exemption_does_not_apply_to_movement(self, name, action):
        self.nodes.sleep_interlock = True
        with patch.object(self.nodes, "refresh_sleep_interlock"):
            response = self.bundle.dispatch(name, {"action": action, "confirm" if name == "auto_charge" else "confirm_at_dock": True})
        assert response["reason"] == "sleep_not_cleared"
        self.request.assert_not_called()

    def test_legacy_confirmation_schema(self):
        actions = self.bundle.plugins[1].get_tool()["inputSchema"]["x-action-params"]
        assert actions["start_charging"]["required"] == ["confirm_at_dock"]
        assert actions["reset"]["required"] == ["confirm"]

    @pytest.mark.parametrize("phase", ["charging", "cancelled_request"])
    def test_missing_report_still_publishes_locked_status(self, phase):
        self.controller.phase = phase
        self.controller.submitted_at = self.now
        self.controller.raw.clear()
        state = self.controller.status()
        assert state["busy"] and state["phase"] in ("evidence_lost", "cancelled_request")

    @pytest.mark.parametrize("outcome", ["completed", "cancelled", "error", "timeout", "shutdown"])
    def test_dock_completion(self, outcome):
        from common.vendor_runtime import marked_strings

        schema = self.plugin.get_tool()["inputSchema"]
        assert schema["x-completion"]["actions"] == ["dock"]
        sent = threading.Event()
        with patch("deep_robotics.lynx_m20.auto_charge.acp_notify",
                   side_effect=lambda *args: sent.set()) as notify:
            receipt = self.run("dock")
            action_id, = marked_strings(receipt)
            assert json.loads(json.dumps(receipt))["action_id"] == action_id
            self.update(1)
            if outcome == "completed":
                self.update(2)
                self.controller.sample = self.now, [1]
                self.update(2)
                self.update(2)
            elif outcome == "cancelled":
                assert "action_id" not in self.run("cancel")
            elif outcome == "shutdown":
                self.plugin.stop()
            elif outcome == "error":
                self.controller.latch_estop()
                self.update(1)
            notify.assert_not_called()
            with patch("deep_robotics.lynx_m20.auto_charge._NOTIFY_WAIT_S", 0):
                self.bundle.action_response_sent(action_id)
                assert sent.wait(2)
            notify.assert_called_once()
            key, status, result, tool_name = notify.call_args.args
            assert key == action_id and tool_name == "auto_charge"
            assert status == (outcome if outcome in ("completed", "cancelled") else "error")
            if status == "completed":
                assert result["phase"] == "charging"
            assert self.request.call_args_list == ([DOCK, EXIT] if outcome == "cancelled" else [DOCK])

    def test_dock_posts_only_after_current_evidence(self):
        from common.vendor_runtime import marked_strings

        sent = threading.Event()
        receipt = self.run("dock")
        with patch("urllib.request.urlopen") as post:
            post.return_value.__exit__.side_effect = lambda *args: sent.set()
            self.bundle.action_response_sent(marked_strings(receipt)[0])
            assert self.update(2)["phase"] == "verifying"
            post.assert_not_called()
            self.controller.sample = self.now, [1]
            assert self.update(2)["phase"] == "charging"
            assert sent.wait(3)
            post.assert_called_once()
            request = post.call_args.args[0]
            assert request.full_url.endswith("/api/acp/complete")
            payload = json.loads(request.data)
            assert payload["action_id"] == receipt["action_id"]
            assert payload["status"] == "completed"
            assert payload["result"]["phase"] == "charging"

    def test_first_charging_logged_once_per_session(self, capsys):
        self.run("dock")
        for current in (1, 0, 1):
            self.controller.sample = self.now, [current]
            self.update(2)
        assert capsys.readouterr().out.count("-> charging") == 1

    def test_legacy_reset(self):
        with pytest.raises(ValueError):
            self.run("legacy_reset", confirm=False)
        self.run("legacy_reset", confirm=True)
        assert self.update(0)["phase"] == "idle"
        self.request.assert_called_once_with(2, 24, {"Charge": 2})

    @pytest.mark.parametrize("args", [{"confirm_at_dock": False}, {"confirm_at_dock": 1},
                                     {"x": 1, "y": 2, "yaw": 0}, {"retries": 1}, {"timeout": 180}])
    def test_reject_invalid_dock_parameters(self, args):
        with pytest.raises(ValueError):
            self.run("dock", **args)
        self.request.assert_not_called()

    @pytest.mark.parametrize("key,value", [("Version", "STD"), ("MotionState", 4), ("HES", 1),
                                           ("HES", False), ("Sleep", 1), ("ControlUsageMode", 2), ("Charge", 2)])
    def test_unsafe_dock(self, key, value):
        self.basic[key] = value
        with pytest.raises(RuntimeError):
            self.run("dock")
        assert self.controller.phase == "failed"
        self.request.assert_not_called()

    @pytest.mark.parametrize("action", ["dock", "cancel"])
    @pytest.mark.parametrize("target,key,value", [
        ("controller", "done", Mock(is_set=lambda: True)), ("self", "nav", 1),
        ("nodes", "_motion_command", "axis"),
        ("controller", "estop", Mock(is_set=lambda: True)),
    ])
    def test_chassis_guards(self, action, target, key, value):
        self.basic["Charge"] = 2 if action == "cancel" else 0
        setattr(self if target == "self" else getattr(self, target), key, value)
        with pytest.raises(RuntimeError):
            self.run(action)
        assert self.controller.busy == (action == "cancel")
        self.request.assert_not_called()

    @pytest.mark.parametrize("sign", [1, -1])
    def test_direct_dock_without_map_or_completion_deadline(self, sign):
        self.controller.sign = sign
        status = self.run("dock")
        assert status["phase"] == "docking" and "mode" not in status
        self.now += 3600
        assert self.update(1)["phase"] == "docking"
        assert self.update(2)["phase"] == "verifying"
        self.controller.sample = self.now, [-sign]
        assert self.update(2)["phase"] == "verifying"
        self.controller.sample = self.now, [2.0 * sign, -0.3 * sign]
        assert self.update(2)["phase"] == "charging"
        self.now += 4
        assert self.controller.status()["phase"] == self.update(2)["phase"] == "evidence_lost"
        self.controller.sample = self.now, [1.5 * sign]
        assert self.update(2)["phase"] == "charging"
        assert self.update(5)["phase"] == "unknown"
        assert self.controller.busy and "Charge=5" in self.controller.error
        assert self.request.call_args_list == [DOCK]

    @pytest.mark.parametrize("charge", [1, 2])
    @pytest.mark.parametrize("source", ["handheld", "auto_charge", "charging"])
    @pytest.mark.parametrize("legacy_exit", [False, True])
    def test_cancel_waits_for_fresh_idle_and_never_repeats(self, source, charge, legacy_exit):
        if source == "auto_charge":
            self.run("dock")
        elif source == "charging":
            self.bundle.dispatch("charging", {"action": "start_charging", "confirm_at_dock": True})
        self.update(charge)
        if legacy_exit:
            reply = self.bundle.dispatch("charging", {"action": "stop_charging"})
            assert reply["PatrolDevice"]["Items"]["ErrorCode"] == 0
            result = self.controller.status()
        else:
            result = self.run("cancel")
        assert result["phase"] == "cancelled_request" and result["busy"]
        assert "已受理" in result["message"]
        self.basic["Charge"] = 0
        self.controller.tick()
        assert self.controller.busy and "等待机器人上报新状态" in self.controller.status()["message"]
        assert f"Charge={charge}" in self.update(charge)["message"]
        with pytest.raises(RuntimeError, match="未重复"):
            if legacy_exit:
                self.run("cancel")
            else:
                self.bundle.dispatch("charging", {"action": "stop_charging"})
        assert "正在退桩" in self.update(3)["message"]
        assert self.controller.busy and self.update(0)["phase"] == "idle"
        assert not self.controller.busy
        assert self.request.call_args_list == ([EXIT] if source == "handheld" else [DOCK, EXIT])

    @pytest.mark.parametrize("charge", [1, 2])
    @pytest.mark.parametrize("exiting", [False, True])
    def test_handheld_exit_during_card_dock(self, charge, exiting):
        self.run("dock")
        assert "尚未确认进桩" in self.update(0)["message"]
        assert self.controller.busy
        self.update(charge)
        if exiting:
            assert "正在退桩" in self.update(3)["message"]
            with pytest.raises(RuntimeError, match="未重复"):
                self.run("cancel")
            assert self.update(0)["phase"] == "idle"
        else:
            assert self.update(0)["phase"] == "ended"
            assert "充电未确认" in self.controller.error
        assert not self.controller.busy
        assert self.request.call_args_list == [DOCK]

    def test_already_exiting_then_interrupted_allows_explicit_cancel(self):
        self.basic["Charge"] = 3
        assert "正在退桩" in self.run("cancel")["message"]
        assert "Charge=2" in self.update(2)["error"] and self.controller.busy
        self.request.assert_not_called()
        self.run("cancel")
        assert not self.update(0)["busy"]
        assert self.request.call_args_list == [EXIT]

    @pytest.mark.parametrize("missing", [6, 7])
    @pytest.mark.parametrize("card,action", [("auto_charge", "cancel"), ("charging", "stop_charging"),
                                              ("charging", "reset")])
    def test_stale_feedback_explains_exit_and_reset_block(self, card, action, missing):
        self.update(0 if action == "reset" else 2)
        self.now += 4
        fresh = 7 if missing == 6 else 6
        self.nodes.native._remember(self.nodes.native.report(1002, fresh)[1])
        with pytest.raises(RuntimeError, match=f"stale or missing push 1002/{missing}.*basic_server.*退桩.*复位.*恢复"):
            self.bundle.dispatch(card, {"action": action, "confirm": True})
        self.request.assert_not_called()

    @pytest.mark.parametrize("card,action", [("auto_charge", "cancel"), ("charging", "stop_charging")])
    def test_exit_refuses_sleeping_robot(self, card, action):
        self.basic["Sleep"] = 1
        self.update(2)
        with pytest.raises(RuntimeError, match="awake"):
            self.bundle.dispatch(card, {"action": action, "confirm": True})
        self.request.assert_not_called()

    @pytest.mark.parametrize("charge,hes", [(0, 0), (4, 0), (5, 0), (True, 0), (None, 0), (6, 0), (2, 1), (2, False)])
    def test_no_blind_exit(self, charge, hes):
        self.basic.update(Charge=charge, HES=hes)
        with pytest.raises(RuntimeError, match="Charge|E-stop"):
            self.run("cancel")
        assert self.controller.status()["error"]
        self.request.assert_not_called()

    def test_wait_for_post_start_report(self):
        self.run("dock")
        with pytest.raises(RuntimeError, match="新状态"):
            self.run("cancel")
        assert self.controller.busy and self.update(1)["phase"] == "docking"
        assert self.request.call_args_list == [DOCK]

    @pytest.mark.parametrize("action", ["dock", "cancel"])
    @pytest.mark.parametrize("fault", ["rejected", "timeout", "missing", "invalid"])
    def test_no_retry_or_silent_success(self, action, fault):
        self.basic["Charge"] = 2 if action == "cancel" else 0
        if fault == "timeout":
            self.request.side_effect = TimeoutError("no ack")
        else:
            self.request.return_value = {
                "rejected": {"ErrorCode": 8}, "missing": {}, "invalid": {"ErrCode": False}}[fault]
        with pytest.raises(RuntimeError, match="2/24.*8" if fault == "rejected" else "可能已开始移动"):
            self.run(action)
        released = action == "dock" and fault == "rejected"
        status = self.update(0)
        assert status["phase"] == ("failed" if released else "unknown")
        assert status["error"] and status["busy"] != released
        assert self.request.call_args_list == [DOCK if action == "dock" else EXIT]

    @pytest.mark.parametrize("fault", ["estop", "stale", "shutdown"])
    def test_dock_fault_keeps_guard(self, fault):
        self.run("dock")
        self.update(1)
        if fault == "estop":
            self.controller.estop.set()
            with pytest.raises(RuntimeError, match="E-stop"):
                self.run("cancel")
        elif fault == "stale":
            self.now += 4
            self.controller.tick()
        else:
            self.plugin.stop()
        assert self.controller.busy and self.controller.phase == "unknown"
        if fault == "stale":
            assert self.update(1)["phase"] == "docking"
            assert self.controller.error is None
        assert self.request.call_args_list == [DOCK]

    @pytest.mark.parametrize("cmd", [6, 7, None])
    def test_confirmed_charge_recovers_after_feedback_gap(self, cmd):
        self.run("dock")
        self.controller.sample = self.now, [1, 1]
        assert self.update(2)["phase"] == "charging"
        if cmd is None:
            self.nodes.native._close_tcp()
        else:
            original = self.nodes.native.report
            def gap(typ, command):
                stamp, payload = original(typ, command)
                return (self.now - 4, payload) if (typ, command) == (1002, cmd) else (stamp, payload)
            with patch.object(self.nodes.native, "report", side_effect=gap):
                assert self.controller.tick()["phase"] == "unknown"
                assert self.controller.tick()["busy"]
        if cmd is None:
            assert self.controller.tick()["phase"] == "unknown"
        self.now += 4
        assert self.update(2)["phase"] == "evidence_lost"
        self.controller.sample = self.now, [1, 1]
        result = self.update(2)
        assert result["phase"] == "charging" and result["busy"]
        assert result["error"] is None and result["attempt"] == 1
        assert not self.update(0)["busy"]
        assert self.request.call_args_list == [DOCK]

    @pytest.mark.parametrize("action", ["cancel", "legacy_reset"])
    def test_confirmed_recovery_waits_for_idle_after_gap(self, action):
        self.basic["Charge"] = 2 if action == "cancel" else 0
        self.run(action, confirm=True)
        self.now += 4
        assert self.controller.tick()["phase"] == "unknown"
        assert self.update(3)["busy"]
        assert not self.update(0)["busy"]
        self.request.assert_called_once()

    def test_estop_after_gap_never_passively_releases_guard(self):
        self.run("dock")
        self.update(1)
        self.now += 4
        assert self.controller.tick()["phase"] == "unknown"
        self.basic["HES"] = 1
        assert self.update(1)["phase"] == "unknown"
        self.basic["HES"] = 0
        assert self.update(0)["busy"]
        assert self.request.call_args_list == [DOCK]

    def test_unknown_exit_write_overrides_read_gap(self):
        self.run("dock")
        self.update(1)
        self.now += 4
        assert self.controller.tick()["phase"] == "unknown"
        self.request.side_effect = TimeoutError()
        with pytest.raises(RuntimeError):
            self.run("cancel")
        assert self.update(0)["phase"] == "unknown"
        assert self.controller.busy

    def test_stale_before_first_progress_keeps_pending_dock(self):
        self.run("dock")
        self.now += 4
        self.controller.tick()
        assert self.update(0)["phase"] == "docking"
        assert self.controller.busy

    @pytest.mark.parametrize("hes,charge,error", [(1, 0, "E-stop"), (0, 4, "Charge=4")])
    def test_exit_fault_keeps_guard(self, hes, charge, error):
        self.basic["Charge"] = 2
        self.run("cancel")
        self.basic["HES"] = hes
        assert error in self.update(charge)["error"]
        assert self.controller.busy and self.controller.phase == "unknown"
        assert self.request.call_args_list == [EXIT]


def test_recheck_after_connect_can_veto_a_write_and_release_the_client():
    native = BasicServerClient({})
    with patch("socket.create_connection") as connect:
        tcp = connect.return_value
        tcp.recv.side_effect = lambda size: tcp.sendall.call_args.args[0]

        def check():
            if connect.called:
                raise RuntimeError("E-stop")

        with pytest.raises(RuntimeError, match="E-stop"):
            native.request(2, 24, {"Charge": 1}, before_send=check)
        tcp.sendall.assert_not_called()
        native.request(100, 100)
        native.close()
