"""Regression coverage for Tianyi's Slamtec home-dock card."""

from __future__ import annotations

import sys
import types
from pathlib import Path


def _load_device_module():
    """Load device.py without requiring ROS 2 in the unit-test environment."""
    rclpy = types.ModuleType("rclpy")
    rclpy.node = types.ModuleType("rclpy.node")
    rclpy.qos = types.ModuleType("rclpy.qos")

    class Node:
        def __init__(self, *args, **kwargs):
            pass

    class QoSProfile:
        def __init__(self, **kwargs):
            pass

    class Enum:
        BEST_EFFORT = RELIABLE = KEEP_LAST = VOLATILE = 0

    rclpy.node.Node = Node
    rclpy.qos.QoSProfile = QoSProfile
    rclpy.qos.ReliabilityPolicy = Enum
    rclpy.qos.HistoryPolicy = Enum
    rclpy.qos.DurabilityPolicy = Enum
    sys.modules.update({"rclpy": rclpy, "rclpy.node": rclpy.node, "rclpy.qos": rclpy.qos})

    std_msgs = types.ModuleType("std_msgs")
    std_msgs.msg = types.ModuleType("std_msgs.msg")
    for name in ("String", "Bool", "UInt32MultiArray"):
        setattr(std_msgs.msg, name, type(name, (), {}))
    sys.modules.update({"std_msgs": std_msgs, "std_msgs.msg": std_msgs.msg})

    module = types.ModuleType("tianyi_device_test")
    source = (Path(__file__).parents[1] / "device.py").read_text(encoding="utf-8")
    exec(compile(source, "device.py", "exec"), module.__dict__)
    return module


class _Client:
    def __init__(self, status):
        self.status = status
        self.calls = []
        self.start_result = {"action_id": 1}
        self.cancel_result = {"ok": True}

    def get_nav_status(self):
        return self.status

    def get_pose(self):
        return {"x": 0, "y": 0}

    def go_home(self, **kwargs):
        self.calls.append(("go_home", kwargs))
        return self.start_result

    def move_to(self, x, y, speed_ratio=None):
        self.calls.append(("move_to", x, y))
        return self.start_result

    def rotate(self, angle):
        self.calls.append(("rotate", angle))
        return self.start_result

    def register_home_dock(self, display_name):
        self.calls.append(("register_home_dock", display_name))
        return {"id": "dock-new", "pose": {"x": 3, "y": 4, "yaw": 0.5}}

    def get_home_docks(self):
        return {"raw": [{"id": "dock-a", "pose": {"x": 1, "y": 2, "yaw": 0}}]}

    def set_home_pose(self, pose):
        self.calls.append(("set_home_pose", pose))
        return {"ok": True}

    def cancel_action(self):
        self.calls.append(("cancel",))
        return self.cancel_result


def _plugin(status):
    module = _load_device_module()
    module.time.sleep = lambda _: None
    client = _Client(status)
    return module, module.HomePlugin({}, "", None, client), client


def test_home_schema_owns_go_home():
    module, home, _ = _plugin({"action_state": 1, "result": 0})
    tool = home.get_tool()
    home_actions = tool["inputSchema"]["properties"]["action"]["enum"]
    assert "go_home" in home_actions
    assert "go_home_no_dock" not in home_actions
    assert all(step in tool["description"] for step in ("register_dock", "list_docks", "set_dock", "go_home"))
    set_dock = home.get_tool()["inputSchema"]["x-action-params"]["set_dock"]
    assert "二者任选其一" in set_dock["description"]
    register_dock = home.get_tool()["inputSchema"]["x-action-params"]["register_dock"]
    assert "自动设为当前回桩目标" in register_dock["description"]
    assert "go_home" not in module.NavPlugin({}, "", types.SimpleNamespace(ctx_tianyi=None, executor_tianyi=types.SimpleNamespace(add_node=lambda _: None)), _Client({})).get_tool()["inputSchema"]["properties"]["action"]["enum"]


def test_set_dock_resolves_pose_from_dock_id():
    _, home, client = _plugin({"action_state": 1, "result": 0})
    result = home.dispatch("set_dock", {"dock_id": "dock-a"})
    assert result["pose"] == {"x": 1, "y": 2, "yaw": 0}
    assert client.calls == [("set_home_pose", {"x": 1, "y": 2, "yaw": 0})]


def test_register_dock_selects_new_dock():
    _, home, client = _plugin({"action_state": 1, "result": 0})
    result = home.dispatch("register_dock", {"display_name": "main_dock"})
    assert result["state"] == "registered_and_selected"
    assert result["pose"] == {"x": 3, "y": 4, "yaw": 0.5}
    assert client.calls == [
        ("register_home_dock", "main_dock"),
        ("set_home_pose", {"x": 3, "y": 4, "yaw": 0.5}),
    ]


def test_home_poll_only_completes_on_done_success():
    module, home, _ = _plugin({"action_state": 4, "result": 0})
    calls = []
    module._acp_notify = lambda *args: calls.append(args)
    home._active_poll = "a"
    home._poll_loop("a", "go_home", {})
    assert calls[0][1] == "completed"


def test_home_poll_does_not_complete_when_action_disappears():
    module, home, client = _plugin({"action_state": -1})
    calls = []
    module._acp_notify = lambda *args: calls.append(args)
    home._MISSING_ACTION_TIMEOUT = -1
    home._active_poll = "a"
    home._poll_loop("a", "go_home", {})
    assert calls[0][1] == "error"
    assert calls[0][2]["error"] == "action_disappeared"
    assert client.calls == []


def test_home_poll_failed_result_does_not_cancel():
    module, home, client = _plugin({"action_state": 4, "result": 1, "reason": "blocked", "action_id": 1})
    client.get_power_status = lambda: {}
    calls = _notes(module)
    home._active_poll = "a"
    home._poll_loop("a", "go_home", {}, 1)
    assert client.calls == []
    assert calls[0][1:3] == ("error", {"action": "go_home", "error": "blocked", "elapsed": calls[0][2]["elapsed"]})


def test_give_up_reports_no_current_chassis_action():
    module, home, client = _plugin({"action_state": -1})
    calls = _notes(module)
    home._active_poll = "a"
    home._give_up("a", 1, {"action": "go_home", "error": "stall_timeout"})
    assert client.calls == []
    assert calls[0][2]["chassis_cancelled"] is False
    assert calls[0][2]["chassis_cancel_error"] == "no current chassis action"


def test_dock_changes_are_saved_with_the_map():
    _, home, client = _plugin({})
    client.delete_home_dock = client.clear_home_docks = lambda *_: {"raw": True}
    saves = []
    home.save_docks = lambda: saves.append(1) or {"saved": True, "count": 1}
    for action, args in (("register_dock", {"display_name": "main"}), ("set_dock", {"dock_id": "dock-a"}),
                         ("delete_dock", {"dock_id": "dock-a"}), ("clear_docks", {})):
        assert home.dispatch(action, args)["persistence"] == {"saved": True, "count": 1}
    assert len(saves) == 4


def test_failed_dock_change_is_not_saved():
    _, home, client = _plugin({})
    client.clear_home_docks = client.delete_home_dock = lambda *_: {"error": "HTTP 500"}
    home.save_docks = lambda: (_ for _ in ()).throw(AssertionError("must not save"))
    assert "persistence" not in home.dispatch("clear_docks", {})
    assert "persistence" not in home.dispatch("delete_dock", {"dock_id": "dock-a"})


def test_register_without_controlled_spatial_says_it_is_not_saved():
    _, home, _ = _plugin({})
    result = home.dispatch("register_dock", {"display_name": "main"})
    assert result["state"] == "registered_and_selected"
    assert result["persistence"]["saved"] is False


def _give_up(current_id, *, stall, timeout):
    """A running GoHome (chassis id 1) that never moves, until the poll gives up."""
    module, home, client = _plugin({"action_state": 1, "result": 0, "action_id": current_id})
    calls = []
    module._acp_notify = lambda *args: calls.append(args)
    home._STALL_TIMEOUT = stall
    home._ACTION_TIMEOUT = timeout
    home._active_poll = "a"
    home._poll_loop("a", "go_home", {}, 1)
    return calls, client


def test_home_stall_cancels_own_chassis_action():
    calls, client = _give_up(1, stall=0, timeout=60)
    assert client.calls == [("cancel",)]
    assert calls[0][1] == "error"
    assert calls[0][2]["error"] == "stall_timeout"
    assert calls[0][2]["chassis_cancelled"] is True


def test_home_timeout_cancels_own_chassis_action():
    calls, client = _give_up(1, stall=60, timeout=-1)
    assert client.calls == [("cancel",)]
    assert calls[0][2]["error"] == "timeout"
    assert calls[0][2]["chassis_cancelled"] is True


def test_home_give_up_leaves_newer_chassis_action_alone():
    calls, client = _give_up(2, stall=0, timeout=60)
    assert client.calls == []
    assert calls[0][2]["error"] == "stall_timeout"
    assert calls[0][2]["chassis_cancelled"] is False


def _run_poll_inline(module):
    """Run the poll thread a dispatch starts synchronously, inside dispatch()."""
    module.threading = types.SimpleNamespace(
        Lock=module.threading.Lock,
        Thread=lambda target, args, daemon: types.SimpleNamespace(start=lambda: target(*args)),
    )


def _notes(module):
    calls = []
    module._acp_notify = lambda *args: calls.append(args)
    return calls


def test_go_home_dispatch_cancels_the_chassis_action_it_started():
    module, home, client = _plugin({"action_state": 1, "result": 0, "action_id": 1})
    calls = _notes(module)
    _run_poll_inline(module)
    home._STALL_TIMEOUT = -1
    home.dispatch("go_home", {})
    assert client.calls[-1] == ("cancel",)
    assert calls[0][2]["error"] == "stall_timeout"
    assert calls[0][2]["chassis_cancelled"] is True


def test_go_home_without_chassis_id_never_cancels():
    module, home, client = _plugin({"action_state": 1, "result": 0, "action_id": 1})
    client.start_result = {}
    calls = _notes(module)
    _run_poll_inline(module)
    home._STALL_TIMEOUT = -1
    home.dispatch("go_home", {})
    assert ("cancel",) not in client.calls
    assert calls[0][2]["chassis_cancelled"] is False
    assert calls[0][2]["chassis_cancel_error"] == "start response had no action_id"


def test_give_up_reports_unreadable_chassis_status():
    module, home, client = _plugin({"error": "connection refused"})
    calls = _notes(module)
    home._ACTION_TIMEOUT = -1
    home._active_poll = "a"
    home._poll_loop("a", "go_home", {}, 1)
    assert client.calls == []
    assert calls[0][2]["chassis_cancelled"] is False
    assert calls[0][2]["chassis_cancel_error"] == "status unavailable: connection refused"


def test_give_up_reports_failed_cancel():
    module, home, client = _plugin({"action_state": 1, "result": 0, "action_id": 1})
    client.cancel_result = {"error": "HTTP 500"}
    calls = _notes(module)
    home._STALL_TIMEOUT = -1
    home._active_poll = "a"
    home._poll_loop("a", "go_home", {}, 1)
    assert client.calls == [("cancel",)]
    assert calls[0][2]["chassis_cancelled"] is False
    assert calls[0][2]["chassis_cancel_error"] == "HTTP 500"


def test_give_up_after_stop_neither_cancels_nor_reports():
    module, home, client = _plugin({"action_state": 1, "result": 0, "action_id": 1})
    calls = _notes(module)
    home._active_poll = "a"
    home.stop()
    home._give_up("a", 1, {"action": "go_home", "error": "stall_timeout"})
    assert client.calls == []
    assert calls == []


def _nav(status):
    module = _load_device_module()
    module.time.sleep = lambda _: None
    client = _Client(status)
    ros2 = types.SimpleNamespace(ctx_tianyi=None, executor_tianyi=types.SimpleNamespace(add_node=lambda _: None))
    return module, module.NavPlugin({}, "", ros2, client), client


def test_nav_move_to_stall_cancels_the_chassis_action_it_started():
    module, nav, client = _nav({"action_state": 1, "result": 0, "action_id": 1})
    calls = _notes(module)
    _run_poll_inline(module)
    nav._STALL_TIMEOUT = -1
    nav.dispatch("move_to", {"x": 1, "y": 2})
    assert client.calls == [("move_to", 1, 2), ("cancel",)]
    assert calls[0][2]["error"] == "stall_timeout"
    assert calls[0][2]["chassis_cancelled"] is True
    assert calls[0][3] == "nav"


def test_nav_rotate_timeout_cancels_the_chassis_action_it_started():
    module, nav, client = _nav({"action_state": 1, "result": 0, "action_id": 1})
    calls = _notes(module)
    _run_poll_inline(module)
    nav._ACTION_TIMEOUT = -1
    nav.dispatch("rotate", {"angle": 90})
    assert client.calls[-1] == ("cancel",)
    assert calls[0][2]["error"] == "timeout"
    assert calls[0][2]["chassis_cancelled"] is True


def test_nav_give_up_leaves_newer_chassis_action_alone():
    module, nav, client = _nav({"action_state": 1, "result": 0, "action_id": 2})
    calls = _notes(module)
    nav._STALL_TIMEOUT = -1
    nav._active_poll = "a"
    nav._poll_loop("a", "move_to", {}, 1)
    assert client.calls == []
    assert calls[0][2]["error"] == "stall_timeout"
    assert calls[0][2]["chassis_cancelled"] is False


def test_nav_give_up_after_stop_neither_cancels_nor_reports():
    module, nav, client = _nav({"action_state": 1, "result": 0, "action_id": 1})
    calls = _notes(module)
    nav._active_poll = "a"
    nav.stop()
    nav._poll_loop("a", "move_to", {}, 1)
    nav._give_up("a", 1, {"action": "move_to", "error": "stall_timeout"})
    assert client.calls == []
    assert calls == []
