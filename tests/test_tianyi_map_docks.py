"""Tianyi keeps its charging docks with the saved map.

The chassis holds docks only in memory, so a power cycle or a map reload loses
them and go_home has no target until someone registers the dock again.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT / "x-humanoid" / "tianyi2.0"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(BUNDLE))

spec = importlib.util.spec_from_file_location("tianyi_spatial_docks", BUNDLE / "controlled_spatial.py")
mod = importlib.util.module_from_spec(spec)
try:
    spec.loader.exec_module(mod)
except Exception as error:  # pragma: no cover
    pytest.skip(f"天轶 bundle 导入失败：{error}", allow_module_level=True)

DOCK = {"id": "d1", "pose": {"x": 0.03, "y": 0.07, "yaw": -0.1}, "metadata": {"display_name": "main"}}
SELECTED = {"x": 0.03, "y": 0.07, "z": 0, "yaw": -0.1, "pitch": 0, "roll": 0}


class _Chassis:
    """Docks live in memory and go away with the map, as on the real one."""

    def __init__(self):
        self.docks, self.home = [], None
        self.put_error = None

    def clear_map(self):
        self.docks, self.home = [], None
        return {}

    def get_home_docks(self):
        return {"raw": list(self.docks)}

    def set_home_docks(self, docks):
        if self.put_error:
            return {"error": self.put_error}
        self.docks = list(docks)
        return {"raw": True}

    def get_home_pose(self):
        return dict(self.home) if self.home else {"error": "HTTP Error 404: Not Found"}

    def set_home_pose(self, pose):
        self.home = dict(pose)
        return {"raw": True}

    def __getattr__(self, name):  # every other chassis request succeeds
        return lambda *args, **kwargs: {}


def _card(tmp_path, chassis):
    card = mod.ControlledSpatialPlugin(
        {"native_slam_pcd_dir": str(tmp_path), "native_slam_db_path": str(tmp_path / "s.db")},
        "", None, chassis)
    card._wait_for_localization = lambda timeout: True
    return card


@pytest.fixture
def env(tmp_path, monkeypatch):
    monkeypatch.setattr(mod.time, "sleep", lambda _: None)
    chassis = _Chassis()
    card = _card(tmp_path, chassis)
    for name in ("F5", "F1"):
        path = tmp_path / f"controlled_{name}.stcm"
        path.write_bytes(b"map")
        card._db.add_map(name, str(path))
    return card, chassis, tmp_path


def _load(card, name="F5"):
    return card.dispatch("load_map", {"map_name": name})


def _register(card, chassis):
    chassis.docks, chassis.home = [DOCK], SELECTED
    return card.save_docks()


def test_docks_come_back_after_power_cycle_and_map_load(env):
    card, _, tmp_path = env
    assert _load(card)["docks"] == {"status": "none_saved"}
    assert _register(card, card._slamtec) == {"saved": True, "map_name": "F5", "count": 1}

    rebooted = _Chassis()
    card = _card(tmp_path, rebooted)
    result = _load(card)
    assert result["status"] == "loaded"
    assert result["docks"] == {"status": "restored", "count": 1}
    assert rebooted.docks == [DOCK]
    assert rebooted.home == SELECTED


def test_docks_belong_to_their_map(env):
    card, chassis, _ = env
    _load(card)
    _register(card, chassis)
    assert _load(card, "F1")["docks"] == {"status": "none_saved"}
    assert chassis.docks == []
    assert _load(card)["docks"]["status"] == "restored"


def test_cleared_docks_stay_cleared(env):
    card, chassis, _ = env
    _load(card)
    _register(card, chassis)
    chassis.clear_map()
    assert card.save_docks()["count"] == 0
    assert _load(card)["docks"] == {"status": "none_saved"}


def test_restore_failure_is_reported(env):
    card, chassis, _ = env
    _load(card)
    _register(card, chassis)
    chassis.put_error = "HTTP 500"
    assert _load(card)["docks"] == {"status": "error", "error": "set docks: HTTP 500"}


def test_chassis_that_ignores_the_write_is_reported(env):
    card, chassis, _ = env
    _load(card)
    _register(card, chassis)
    chassis.set_home_docks = lambda docks: {"raw": False}
    assert _load(card)["docks"]["status"] == "error"


def test_unreadable_chassis_does_not_overwrite_saved_docks(env):
    card, chassis, _ = env
    _load(card)
    _register(card, chassis)
    chassis.get_home_docks = lambda: {"error": "timed out"}
    assert card.save_docks()["saved"] is False
    del chassis.get_home_docks
    chassis.get_home_pose = lambda: {"error": "timed out"}
    assert card.save_docks()["saved"] is False
    assert card._db.get_docks("F5") == {"docks": [DOCK], "selected": SELECTED}


def test_without_active_map_nothing_is_saved(env):
    card, chassis, _ = env
    assert _register(card, chassis) == {"saved": False, "reason": "no active map"}


def test_deleting_or_rebuilding_a_map_drops_its_docks(env):
    card, chassis, _ = env
    for name in ("F5", "F1"):
        card._db.set_docks(name, {"docks": [DOCK], "selected": SELECTED})
    card._db.delete_map("F1")
    assert card._db.get_docks("F1") is None
    card._check_password = lambda args: None
    assert card.dispatch("start_mapping", {"map_name": "F5"})["status"] == "mapping"
    assert card._db.get_docks("F5") is None
