"""Exercise the public card dispatch with a controllable native report clock."""
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

import pytest

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20.auto_charge import AutoCharge
from deep_robotics.lynx_m20.basic_server import BasicServerClient

DOCK = call(2, 24, {"Charge": 1})
EXIT = call(2, 24, {"Charge": 0})


class TestDirectDock:
    def setup_method(self):
        self.now = self.report_time = 10.0
        self.basic = dict(Version="PRO", MotionState=17, HES=0, Sleep=0, ControlUsageMode=0, Charge=0)
        self.nav = 0
        self.nodes = SimpleNamespace(native=Mock(), _motion_command=None, _active_motion=None)
        self.nodes.native.report.side_effect = self.report
        self.request = self.nodes.native.request
        self.request.return_value = {"PatrolDevice": {"Type": 2, "Command": 24, "Items": {"ErrorCode": 0}}}
        self.card = AutoCharge(self.nodes, {"enabled": True, "current_sign": 1}, "test", clock=lambda: self.now)
        self.card.ready = True
        self.bundle = DriverBundle([self.card])

    def report(self, typ, cmd):
        items = {"BasicStatus": dict(self.basic)} if cmd == 6 else {"NavStatus": {"Status": self.nav}}
        return self.report_time, {"PatrolDevice": {"Type": typ, "Command": cmd, "Items": items}}

    def run(self, action, **args):
        return self.bundle.dispatch("auto_charge", {"action": action, **args})

    def update(self, charge):
        self.now += 1
        self.report_time = self.now
        self.basic["Charge"] = charge
        return self.card.tick()

    def test_canvas_actions_and_saved_start_parameters(self):
        schema = self.bundle.get_all_tools()[0]["inputSchema"]
        assert list(schema["properties"]) == ["action"]
        assert schema["properties"]["action"]["enum"] == ["dock", "cancel"]
        assert {k: v["params"] for k, v in schema["x-action-params"].items()} == {"dock": [], "cancel": []}
        for params in ({}, {"confirm_at_dock": True, "timeout": 180}, {"confirm": True}, {"x": 1, "y": 2, "yaw": 0}):
            status = self.run("start", **params)
            assert status["state"] == "ready" and status["phase"] == "idle"
            assert not status["busy"] and status["attempt"] == 0
        assert self.run("status")["phase"] == self.run("stop")["state"] == "idle"
        self.request.assert_not_called()
        self.nodes.native.report.assert_not_called()

    def test_legacy_reset(self):
        with pytest.raises(ValueError):
            self.run("reset", confirm=False)
        self.run("reset")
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
        assert self.card.phase == "failed"
        self.request.assert_not_called()

    @pytest.mark.parametrize("action", ["dock", "cancel"])
    @pytest.mark.parametrize("target,key,value", [
        ("card", "enabled", False), ("self", "report_time", 0), ("self", "nav", 1),
        ("nodes", "_motion_command", "axis"), ("nodes", "_active_motion", True),
        ("nodes", "navigation_charge", SimpleNamespace(busy=True)), ("card", "estop", Mock(is_set=lambda: True)),
    ])
    def test_chassis_guards(self, action, target, key, value):
        self.basic["Charge"] = 2 if action == "cancel" else 0
        setattr(self if target == "self" else getattr(self, target), key, value)
        with pytest.raises(RuntimeError):
            self.run(action)
        assert not self.card.busy
        self.request.assert_not_called()

    @pytest.mark.parametrize("sign", [1, -1])
    def test_direct_dock_without_map_or_deadline(self, sign):
        self.card.sign = sign
        status = self.run("dock", confirm_at_dock=True)
        assert (status["mode"], status["phase"]) == ("direct", "docking")
        self.now += 3600
        assert self.update(1)["phase"] == "docking"
        assert self.update(2)["phase"] == "verifying"
        self.card.sample = self.now, [-sign]
        assert self.update(2)["phase"] == "verifying"
        self.card.sample = self.now, [2.0 * sign, -0.3 * sign]
        assert self.update(2)["phase"] == "charging"
        self.now += 4
        assert self.run("status")["phase"] == self.update(2)["phase"] == "evidence_lost"
        self.card.sample = self.now, [1.5 * sign]
        assert self.update(2)["phase"] == "charging"
        assert self.update(5)["phase"] == "unknown"
        assert self.card.busy and "Charge=5" in self.card.error
        assert self.request.call_args_list == [DOCK]

    @pytest.mark.parametrize("charge", [1, 2])
    @pytest.mark.parametrize("local", [False, True], ids=["handheld", "card"])
    def test_cancel_waits_for_fresh_idle_and_never_repeats(self, local, charge):
        if local:
            self.run("dock")
        self.update(charge)
        result = self.run("cancel")
        assert result["phase"] == "cancelled_request" and result["busy"]
        assert "已受理" in result["message"]
        self.basic["Charge"] = 0
        self.card.tick()
        assert self.card.busy and "等待机器人上报新状态" in self.run("status")["message"]
        assert f"Charge={charge}" in self.update(charge)["message"]
        with pytest.raises(RuntimeError, match="未重复"):
            self.run("cancel")
        assert "正在退桩" in self.update(3)["message"]
        assert self.card.busy and self.update(0)["phase"] == "idle"
        assert not self.card.busy
        assert self.request.call_args_list == ([DOCK, EXIT] if local else [EXIT])

    @pytest.mark.parametrize("charge", [1, 2])
    @pytest.mark.parametrize("exiting", [False, True])
    def test_handheld_exit_during_card_dock(self, charge, exiting):
        self.run("dock")
        assert "尚未确认进桩" in self.update(0)["message"]
        assert self.card.busy
        self.update(charge)
        if exiting:
            assert "正在退桩" in self.update(3)["message"]
            with pytest.raises(RuntimeError, match="未重复"):
                self.run("cancel")
            assert self.update(0)["phase"] == "idle"
        else:
            assert self.update(0)["phase"] == "ended"
            assert "充电未确认" in self.card.error
        assert not self.card.busy
        assert self.request.call_args_list == [DOCK]

    def test_already_exiting_then_interrupted_allows_explicit_cancel(self):
        self.basic["Charge"] = 3
        assert "正在退桩" in self.run("cancel")["message"]
        assert "Charge=2" in self.update(2)["error"] and self.card.busy
        self.request.assert_not_called()
        self.run("cancel")
        assert not self.update(0)["busy"]
        assert self.request.call_args_list == [EXIT]

    @pytest.mark.parametrize("charge,hes", [(0, 0), (4, 0), (5, 0), (True, 0), (None, 0), (6, 0), (2, 1), (2, False)])
    def test_no_blind_exit(self, charge, hes):
        self.basic.update(Charge=charge, HES=hes)
        with pytest.raises(RuntimeError, match="Charge|E-stop"):
            self.run("cancel")
        assert not self.card.busy and self.run("status")["error"]
        self.request.assert_not_called()

    def test_wait_for_post_start_report(self):
        self.run("dock")
        with pytest.raises(RuntimeError, match="新状态"):
            self.run("cancel")
        assert self.card.busy and self.update(1)["phase"] == "docking"
        assert self.request.call_args_list == [DOCK]

    @pytest.mark.parametrize("action", ["dock", "cancel"])
    @pytest.mark.parametrize("fault", ["rejected", "timeout", "missing", "invalid"])
    def test_no_retry_or_silent_success(self, action, fault):
        self.basic["Charge"] = 2 if action == "cancel" else 0
        if fault == "timeout":
            self.request.side_effect = TimeoutError("no ack")
        else:
            self.request.return_value["PatrolDevice"]["Items"] = {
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
            self.card.estop.set()
            with pytest.raises(RuntimeError, match="E-stop"):
                self.run("cancel")
        elif fault == "stale":
            self.now += 4
            self.card.tick()
        else:
            self.card.stop()
        assert self.card.busy and self.card.phase == "unknown"
        assert self.request.call_args_list == [DOCK]

    @pytest.mark.parametrize("hes,charge,error", [(1, 0, "E-stop"), (0, 4, "Charge=4")])
    def test_exit_fault_keeps_guard(self, hes, charge, error):
        self.basic["Charge"] = 2
        self.run("cancel")
        self.basic["HES"] = hes
        assert error in self.update(charge)["error"]
        assert self.card.busy and self.card.phase == "unknown"
        assert self.request.call_args_list == [EXIT]


def test_cache_preserves_receive_time_and_invalidates_disconnect():
    native = BasicServerClient({})
    push = {"PatrolDevice": {"Type": 1002, "Command": 6, "Items": {"BasicStatus": {}}}}
    assert native.report(1002, 6) == (None, None)
    with patch("deep_robotics.lynx_m20.basic_server.time.monotonic", return_value=10.0):
        native._remember(push)
    with patch("deep_robotics.lynx_m20.basic_server.time.monotonic", return_value=100.0):
        assert native.report(1002, 6) == (10.0, push)
    native._close_tcp()
    assert native.report(1002, 6) == (None, push)
