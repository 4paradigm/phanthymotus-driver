"""回桩判定失败后，驱动要取消自己发起的 GoHomeAction。

天轶 2026-12-18 实测：充电桩登记错位时 GoHome 规划不出路线，驱动 60 s 后报
stall_timeout，但底盘上的 GoHomeAction 没人取消，从 09:59 挂到 10:23，直到下一次
go_home 才被挤掉。上报失败的同时应当停掉这个动作；已被别的动作替换时不能误停。

Run: PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tianyi_home_give_up.py -q
"""

from __future__ import annotations

import ast
import threading
import time
from pathlib import Path

import pytest

DEVICE = Path(__file__).resolve().parents[1] / "x-humanoid" / "tianyi2.0" / "device.py"


def _home_plugin(notes):
    tree = ast.parse(DEVICE.read_text())
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "HomePlugin")
    scope = {
        "threading": threading, "time": time,
        "_acp_notify": lambda action_id, status, result, tool="": notes.append((status, result)),
    }
    exec(compile(ast.Module(body=[node], type_ignores=[]), "device.py", "exec"), scope)
    return scope["HomePlugin"]


class _Chassis:
    """一直在跑、位置不变的回桩动作；current_id 可换成别的动作。"""

    def __init__(self, current_id):
        self.current_id = current_id
        self.cancels = 0

    def get_nav_status(self):
        return {"action_state": 1, "result": 0, "action_id": self.current_id}

    def get_pose(self):
        return {"x": 3.0, "y": 4.0}

    def cancel_current_action(self):
        self.cancels += 1
        return {"raw": True}


def _run(current_id, *, stall=0.0, timeout=60.0):
    notes = []
    cls = _home_plugin(notes)
    plugin = cls.__new__(cls)
    plugin._slamtec = _Chassis(current_id)
    plugin._poll_lock = threading.Lock()
    plugin._active_poll = "home_go_home_t"
    plugin._POLL_INTERVAL = 0.0
    plugin._STALL_TIMEOUT = stall
    plugin._ACTION_TIMEOUT = timeout
    plugin._poll_loop("home_go_home_t", "go_home", {}, 15)
    return plugin._slamtec, notes


def test_stall_cancels_own_chassis_action():
    chassis, notes = _run(15)
    assert chassis.cancels == 1
    assert notes == [("error", {"action": "go_home", "error": "stall_timeout",
                                "elapsed": pytest.approx(0, abs=1), "chassis_cancel": {"raw": True}})]


def test_timeout_cancels_own_chassis_action():
    chassis, notes = _run(15, stall=60.0, timeout=0.0)
    assert chassis.cancels == 1
    assert notes[0][1]["error"] == "timeout"


def test_give_up_leaves_newer_chassis_action_alone():
    chassis, notes = _run(16)
    assert chassis.cancels == 0
    assert notes[0][0] == "error" and "chassis_cancel" not in notes[0][1]
