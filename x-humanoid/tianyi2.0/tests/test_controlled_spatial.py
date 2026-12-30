"""Unit tests for Tianyi controlled_spatial active_map persistence, restore, and relocalization.

No ROS, no network, no robot: SlamtecClient is replaced by an in-memory fake,
SQLite and map files live in tmp_path, and time.sleep / time.monotonic are
controlled deterministically via monkeypatch.
"""

from __future__ import annotations

import importlib.util
import sqlite3
import sys
import threading
import time
from pathlib import Path

import pytest

DRIVER_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = DRIVER_DIR.parents[1]
for _p in (str(REPO_ROOT), str(DRIVER_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import controlled_spatial as cs  # noqa: E402


def _load_stcm_builders():
    spec = importlib.util.spec_from_file_location("_root_test_stcm", REPO_ROOT / "tests" / "test_stcm.py")
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.container, mod.grid_layer, mod.SEMANTIC


_stcm_container, _stcm_grid_layer, _STCM_SEMANTIC = _load_stcm_builders()
_VALID_STCM = _stcm_container(_stcm_grid_layer())


class FakeSlamtecClient:
    """In-memory fake of nav_client.SlamtecClient recording calls and returning preset values."""

    def __init__(self):
        self.calls: list[tuple[str, tuple, dict]] = []
        self.mapping_status: dict = {"raw": False}
        self.current_map: tuple[bytes | None, str | None] = (_VALID_STCM, None)
        self.current_map_hook = None
        self.pose: dict = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        self.quality: dict | int = {"raw": 60}
        self.clear_map_result: dict = {}
        self.upload_map_result: dict = {}
        self.set_pose_init_result: dict = {}
        self.recover_localization_result: dict = {"action_id": 101}
        self.action_status_responses: list[dict] = [
            {"state": {"status": 4, "result": 0, "reason": ""}},
        ]
        self.nav_status: dict = {"action_state": -1}
        self.cancel_result: dict = {}

    def _record(self, name: str, *args, **kwargs):
        self.calls.append((name, args, kwargs))

    def call_names(self) -> list[str]:
        return [c[0] for c in self.calls]

    def get_mapping_status(self) -> dict:
        self._record("get_mapping_status")
        return dict(self.mapping_status)

    def get_current_map(self) -> tuple[bytes | None, str | None]:
        self._record("get_current_map")
        if self.current_map_hook is not None:
            self.current_map_hook()
        return self.current_map

    def get_pose(self) -> dict:
        self._record("get_pose")
        return dict(self.pose)

    def get_localization_quality(self) -> dict | int:
        self._record("get_localization_quality")
        return dict(self.quality) if isinstance(self.quality, dict) else self.quality

    def clear_map(self) -> dict:
        self._record("clear_map")
        return dict(self.clear_map_result)

    def clear_lines(self, usage: str) -> dict:
        self._record("clear_lines", usage)
        return {}

    def clear_rectangle_areas(self, usage: str) -> dict:
        self._record("clear_rectangle_areas", usage)
        return {}

    def clear_pois(self) -> dict:
        self._record("clear_pois")
        return {}

    def upload_map(self, map_data: bytes) -> dict:
        self._record("upload_map", map_data)
        return dict(self.upload_map_result)

    def set_pose_init(self, x: float, y: float, yaw: float) -> dict:
        self._record("set_pose_init", x, y, yaw)
        return dict(self.set_pose_init_result)

    def recover_localization(self) -> dict:
        self._record("recover_localization")
        return dict(self.recover_localization_result)

    def get_action_status(self, action_id: str) -> dict:
        self._record("get_action_status", action_id)
        if len(self.action_status_responses) > 1:
            return self.action_status_responses.pop(0)
        return self.action_status_responses[0]

    def get_nav_status(self) -> dict:
        self._record("get_nav_status")
        return dict(self.nav_status)

    def cancel_current_action(self) -> dict:
        self._record("cancel_current_action")
        return dict(self.cancel_result)


def _iter_strings(obj):
    if isinstance(obj, str):
        yield obj
    elif isinstance(obj, dict):
        for v in obj.values():
            yield from _iter_strings(v)
    elif isinstance(obj, (list, tuple)):
        for v in obj:
            yield from _iter_strings(v)


def _make_plugin(tmp_path: Path, slamtec: FakeSlamtecClient, **extra_cfg) -> cs.ControlledSpatialPlugin:
    cfg = {
        "native_slam_db_path": str(tmp_path / "controlled_spatial.db"),
        "native_slam_pcd_dir": str(tmp_path / "maps"),
    }
    cfg.update(extra_cfg)
    return cs.ControlledSpatialPlugin(cfg, "tianyi", None, slamtec)


def _seed_map(plugin: cs.ControlledSpatialPlugin, tmp_path: Path, name: str, data: bytes = _VALID_STCM) -> Path:
    map_path = tmp_path / "maps" / f"controlled_{name}.stcm"
    map_path.parent.mkdir(parents=True, exist_ok=True)
    map_path.write_bytes(data)
    plugin._db.add_map(name, str(map_path))
    return map_path


def _run_restore(plugin: cs.ControlledSpatialPlugin) -> None:
    name = plugin._db.get_state("active_map")
    info = plugin._db.get_map(name) if name else None
    plugin._restore_active_map(name, info, plugin._map_epoch)


@pytest.fixture(autouse=True)
def _stub_sleep(monkeypatch):
    monkeypatch.setattr(cs.time, "sleep", lambda _s: None)


# ── Startup restore ──────────────────────────────────────────────────────────


def test_restore_active_map_success_and_get_pose(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.mapping_status = {"raw": False}
    chassis_reencoded = _stcm_container(_STCM_SEMANTIC, _stcm_grid_layer(), extension=b"reencoded")
    assert chassis_reencoded != _VALID_STCM
    slamtec.current_map = (chassis_reencoded, None)

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new", _VALID_STCM)
    plugin._db.set_state("active_map", "F5_new")
    plugin._current_pose = {"x": 0.012, "y": 0.065, "yaw": -0.097}

    _run_restore(plugin)

    assert plugin._active_map == "F5_new"
    res = plugin.dispatch("get_pose", {})
    assert res["map"] == "F5_new"


def test_start_runs_restore_thread(tmp_path, monkeypatch):
    orig_sleep = time.sleep
    monkeypatch.setattr(cs.time, "sleep", lambda _s: orig_sleep(0.005))

    restored = threading.Event()
    slamtec = FakeSlamtecClient()
    slamtec.mapping_status = {"raw": False}
    slamtec.current_map = (_stcm_container(_STCM_SEMANTIC, _stcm_grid_layer()), None)
    slamtec.pose = {"x": 0.1, "y": 0.2, "yaw": 0.3}
    slamtec.current_map_hook = restored.set

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new", _VALID_STCM)
    plugin._db.set_state("active_map", "F5_new")

    plugin.start()
    try:
        assert restored.wait(timeout=2.0)
        deadline = time.monotonic() + 2.0
        while plugin._active_map != "F5_new" and time.monotonic() < deadline:
            orig_sleep(0.005)
        assert plugin._active_map == "F5_new"
    finally:
        plugin.stop()
        if plugin._poll_thread is not None:
            plugin._poll_thread.join(timeout=1.0)


def test_restore_does_not_access_db(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.mapping_status = {"raw": False}
    slamtec.current_map = (_VALID_STCM, None)

    plugin = _make_plugin(tmp_path, slamtec)
    map_path = _seed_map(plugin, tmp_path, "F5_new", _VALID_STCM)
    info = {"name": "F5_new", "pcd_path": str(map_path)}
    epoch = plugin._map_epoch

    class _NoDB:
        def __getattr__(self, attr):
            raise AssertionError(f"restore thread must not access _db.{attr}")

    plugin._db = _NoDB()
    plugin._restore_active_map("F5_new", info, epoch)

    assert plugin._active_map == "F5_new"


def test_restore_rejects_different_grid_cell(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.mapping_status = {"raw": False}
    altered = _stcm_container(_stcm_grid_layer(cells=b"\x7f\x00\xff\x00\x32\x00"))
    slamtec.current_map = (altered, None)

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new", _VALID_STCM)
    plugin._db.set_state("active_map", "F5_new")

    _run_restore(plugin)

    assert plugin._active_map is None
    assert plugin._db.get_state("active_map") == "F5_new"


@pytest.mark.parametrize(
    "geometry_override",
    [
        {"dimension_width": 2, "dimension_height": 3},
        {"origin_x": -1},
        {"resolution_x": 0.25},
    ],
)
def test_restore_rejects_different_grid_geometry(tmp_path, geometry_override):
    slamtec = FakeSlamtecClient()
    slamtec.mapping_status = {"raw": False}
    slamtec.current_map = (_stcm_container(_stcm_grid_layer(**geometry_override)), None)

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new", _VALID_STCM)
    plugin._db.set_state("active_map", "F5_new")

    _run_restore(plugin)

    assert plugin._active_map is None
    assert plugin._db.get_state("active_map") == "F5_new"


def test_restore_rejects_malformed_chassis_or_saved_stcm(tmp_path):
    # Malformed chassis STCM
    slamtec1 = FakeSlamtecClient()
    slamtec1.current_map = (b"NOT_A_VALID_STCM", None)
    plugin1 = _make_plugin(tmp_path / "c1", slamtec1)
    _seed_map(plugin1, tmp_path / "c1", "F5_new", _VALID_STCM)
    plugin1._db.set_state("active_map", "F5_new")
    _run_restore(plugin1)
    assert plugin1._active_map is None
    assert plugin1._db.get_state("active_map") == "F5_new"

    # Malformed saved STCM
    slamtec2 = FakeSlamtecClient()
    slamtec2.current_map = (_VALID_STCM, None)
    plugin2 = _make_plugin(tmp_path / "c2", slamtec2)
    _seed_map(plugin2, tmp_path / "c2", "F5_new", b"CORRUPT_SAVED_STCM")
    plugin2._db.set_state("active_map", "F5_new")
    _run_restore(plugin2)
    assert plugin2._active_map is None
    assert plugin2._db.get_state("active_map") == "F5_new"


@pytest.mark.parametrize(
    "mapping_status,current_map",
    [
        ({"raw": True}, (_VALID_STCM, None)),
        ({"error": "connection refused"}, (_VALID_STCM, None)),
        ({"raw": False}, (None, "HTTP 500")),
    ],
)
def test_restore_skipped_when_mapping_or_read_fails(tmp_path, mapping_status, current_map):
    slamtec = FakeSlamtecClient()
    slamtec.mapping_status = mapping_status
    slamtec.current_map = current_map

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new", _VALID_STCM)
    plugin._db.set_state("active_map", "F5_new")

    _run_restore(plugin)

    assert plugin._active_map is None
    assert plugin._db.get_state("active_map") == "F5_new"


def test_restore_yields_when_load_map_bumps_epoch_during_check(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.mapping_status = {"raw": False}
    slamtec.current_map = (_VALID_STCM, None)

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new", _VALID_STCM)
    _seed_map(plugin, tmp_path, "OtherMap", _VALID_STCM)
    plugin._db.set_state("active_map", "F5_new")

    def _on_first_map_read():
        slamtec.current_map_hook = None
        plugin.dispatch("load_map", {"map_name": "OtherMap"})

    slamtec.current_map_hook = _on_first_map_read

    _run_restore(plugin)

    assert plugin._active_map == "OtherMap"
    assert plugin._db.get_state("active_map") == "OtherMap"


# ── State persistence, delete_map & unload_map ───────────────────────────────


def test_set_active_map_persists_and_unload_map_deletes_state_row(tmp_path):
    slamtec = FakeSlamtecClient()
    plugin = _make_plugin(tmp_path, slamtec)
    db_path = tmp_path / "controlled_spatial.db"

    plugin._set_active_map("F5_new")
    assert plugin._db.get_state("active_map") == "F5_new"

    res = plugin.dispatch("unload_map", {})
    assert res == {"status": "unloaded", "map_name": "F5_new"}
    assert plugin._active_map is None
    assert plugin._db.get_state("active_map") is None

    conn = sqlite3.connect(str(db_path))
    try:
        row = conn.execute("SELECT value FROM state WHERE key = 'active_map'").fetchone()
    finally:
        conn.close()
    assert row is None


def test_delete_map_clears_persisted_active_map_and_invalidates_inflight_restore(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.mapping_status = {"raw": False}
    slamtec.current_map = (_VALID_STCM, None)
    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "X", _VALID_STCM)
    plugin._db.set_state("active_map", "X")

    name = plugin._db.get_state("active_map")
    info = plugin._db.get_map(name) if name else None
    epoch = plugin._map_epoch

    res = plugin.dispatch("delete_map", {"map_name": "X", "password": plugin._password})
    assert res == {"status": "deleted", "map_name": "X"}
    assert plugin._db.get_state("active_map") is None
    assert plugin._db.get_map("X") is None
    assert plugin._map_epoch == epoch + 1

    plugin._restore_active_map(name, info, epoch)
    assert plugin._active_map is None


def test_delete_other_map_and_missing_map_keep_persisted_state_and_epoch(tmp_path):
    slamtec = FakeSlamtecClient()
    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "X", _VALID_STCM)
    _seed_map(plugin, tmp_path, "Y", _VALID_STCM)
    plugin._db.set_state("active_map", "Y")
    epoch = plugin._map_epoch

    res_other = plugin.dispatch("delete_map", {"map_name": "X", "password": plugin._password})
    assert res_other == {"status": "deleted", "map_name": "X"}
    assert plugin._db.get_state("active_map") == "Y"
    assert plugin._map_epoch == epoch

    plugin._db.set_state("active_map", "Ghost")
    res_missing = plugin.dispatch("delete_map", {"map_name": "Ghost", "password": plugin._password})
    assert res_missing == {"error": "Map 'Ghost' not found"}
    assert plugin._db.get_state("active_map") == "Ghost"
    assert plugin._map_epoch == epoch


# ── Relocalization & load_map ────────────────────────────────────────────────


def test_relocalize_working_then_done_success_no_cancel(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.action_status_responses = [
        {"state": {"status": 1, "result": 0, "reason": ""}},
        {"state": {"status": 1, "result": 0, "reason": ""}},
        {"state": {"status": 4, "result": 0, "reason": ""}},
    ]
    plugin = _make_plugin(tmp_path, slamtec)

    res = plugin._relocalize()

    assert res["outcome"] == "succeeded"
    assert "cancel_current_action" not in slamtec.call_names()


@pytest.mark.parametrize(
    "current_nav_action_id,expect_cancel",
    [
        (101, True),
        (999, False),
    ],
)
def test_relocalize_timeout_cancel_depends_on_current_action_id(
    tmp_path, monkeypatch, current_nav_action_id, expect_cancel
):
    now = [0.0]
    monkeypatch.setattr(cs.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(cs.time, "sleep", lambda dt: now.__setitem__(0, now[0] + dt))

    slamtec = FakeSlamtecClient()
    slamtec.recover_localization_result = {"action_id": 101}
    slamtec.action_status_responses = [{"state": {"status": 1, "result": 0, "reason": ""}}]
    slamtec.nav_status = {"action_state": 1, "action_id": current_nav_action_id}

    plugin = _make_plugin(tmp_path, slamtec)
    res = plugin._relocalize()

    assert res["outcome"] == "timeout"
    assert ("cancel_current_action" in slamtec.call_names()) is expect_cancel


def test_relocalize_done_on_timeout_boundary_succeeds_without_cancel(tmp_path, monkeypatch):
    now = [0.0]
    monkeypatch.setattr(cs.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(cs.time, "sleep", lambda dt: now.__setitem__(0, now[0] + dt))
    monkeypatch.setattr(cs, "_RELOCALIZE_TIMEOUT_S", 1.0)

    slamtec = FakeSlamtecClient()
    slamtec.recover_localization_result = {"action_id": 101}
    slamtec.action_status_responses = [
        {"state": {"status": 1, "result": 0, "reason": ""}},
        {"state": {"status": 1, "result": 0, "reason": ""}},
        {"state": {"status": 4, "result": 0, "reason": ""}},
    ]
    slamtec.nav_status = {"action_state": 4, "action_id": 101}

    plugin = _make_plugin(tmp_path, slamtec)
    res = plugin._relocalize()

    assert res["outcome"] == "succeeded"
    assert "cancel_current_action" not in slamtec.call_names()


@pytest.mark.parametrize("recover_result", [{"error": "HTTP 500"}, {}])
def test_relocalize_request_error_or_missing_action_id(tmp_path, recover_result):
    slamtec = FakeSlamtecClient()
    slamtec.recover_localization_result = recover_result
    plugin = _make_plugin(tmp_path, slamtec)

    res = plugin._relocalize()

    assert res["outcome"] == "error"
    assert "cancel_current_action" not in slamtec.call_names()


def test_load_map_succeeded_high_quality_returns_loaded_and_inits_origin(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.current_map = (None, "no map")
    slamtec.pose = {"x": 0.01, "y": 0.06, "yaw": -0.09}
    slamtec.quality = {"raw": 62}
    slamtec.action_status_responses = [{"state": {"status": 4, "result": 0, "reason": ""}}]

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new")
    plugin._current_pose = {"x": 0.01, "y": 0.06, "yaw": -0.09}

    res = plugin.dispatch("load_map", {"map_name": "F5_new"})

    init_calls = [c for c in slamtec.calls if c[0] == "set_pose_init"]
    assert init_calls == [("set_pose_init", (0, 0, 0), {})]
    assert res["status"] == "loaded"
    assert res["map_name"] == "F5_new"
    assert res["quality"] == 62
    assert res["pose"] == {"x": 0.01, "y": 0.06, "yaw": -0.09}
    assert res["relocalization"] == "succeeded"
    assert plugin._active_map == "F5_new"
    assert plugin._db.get_state("active_map") == "F5_new"


def test_load_map_low_quality_returns_loaded_poor_without_directive_words(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.quality = {"raw": 20}
    slamtec.action_status_responses = [{"state": {"status": 4, "result": 0, "reason": ""}}]

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new")

    res = plugin.dispatch("load_map", {"map_name": "F5_new"})

    assert res["status"] == "loaded_poor"
    assert res["quality"] == 20
    assert res["relocalization"] == "succeeded"
    forbidden = ("try", "请", "please", "建议", "禁止", "必须", "先")
    for text in _iter_strings(res):
        lower = text.lower()
        for word in forbidden:
            assert word not in lower, f"directive word {word!r} found in {text!r}"


@pytest.mark.parametrize(
    "action_status,expected_outcome",
    [
        ({"state": {"status": 1, "result": 0, "reason": ""}}, "timeout"),
        ({"state": {"status": 4, "result": -1, "reason": "no match"}}, "failed"),
    ],
)
def test_load_map_relocalize_unsuccessful_high_quality_returns_loaded_unconfirmed(
    tmp_path, monkeypatch, action_status, expected_outcome
):
    now = [0.0]
    monkeypatch.setattr(cs.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(cs.time, "sleep", lambda dt: now.__setitem__(0, now[0] + dt))
    monkeypatch.setattr(cs, "_RELOCALIZE_TIMEOUT_S", 1.0)

    slamtec = FakeSlamtecClient()
    slamtec.current_map = (None, "no map")
    slamtec.quality = {"raw": 60}
    slamtec.action_status_responses = [action_status]

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new")

    res = plugin.dispatch("load_map", {"map_name": "F5_new"})

    assert res["status"] == "loaded_unconfirmed"
    assert res["quality"] == 60
    assert res["relocalization"] == expected_outcome


def test_load_map_missing_file_returns_error_without_clear_map(tmp_path):
    slamtec = FakeSlamtecClient()
    plugin = _make_plugin(tmp_path, slamtec)
    missing_path = tmp_path / "maps" / "controlled_missing.stcm"
    plugin._db.add_map("missing_map", str(missing_path))
    plugin._set_active_map("F5_new")

    res = plugin.dispatch("load_map", {"map_name": "missing_map"})

    assert "error" in res
    assert "clear_map" not in slamtec.call_names()
    assert plugin._active_map == "F5_new"


def test_load_map_init_pose_failure_marks_active_map_for_unload(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.current_map = (None, "no map")
    slamtec.set_pose_init_result = {"error": "HTTP 500 init"}
    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new")

    res = plugin.dispatch("load_map", {"map_name": "F5_new"})
    assert "error" in res
    assert plugin._active_map == "F5_new"
    assert plugin._db.get_state("active_map") == "F5_new"

    unload_res = plugin.dispatch("unload_map", {})
    assert unload_res == {"status": "unloaded", "map_name": "F5_new"}


def test_load_map_same_map_localized_keeps_chassis_untouched(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.current_map = (
        _stcm_container(_STCM_SEMANTIC, _stcm_grid_layer(), extension=b"reencoded"),
        None,
    )
    slamtec.quality = {"raw": 62}

    plugin = _make_plugin(tmp_path, slamtec)
    map_path = _seed_map(plugin, tmp_path, "F5_new", _VALID_STCM)
    plugin._current_pose = {"x": 0.012, "y": 0.065, "yaw": -0.097}
    assert plugin._active_map is None

    res = plugin.dispatch("load_map", {"map_name": "F5_new"})

    assert res["status"] == "already_loaded"
    assert res["map_name"] == "F5_new"
    assert res["map_path"] == str(map_path)
    assert res["quality"] == 62
    assert res["pose"] == {"x": 0.012, "y": 0.065, "yaw": -0.097}
    assert res["relocalization"] == "skipped"
    assert plugin._active_map == "F5_new"
    assert plugin._db.get_state("active_map") == "F5_new"

    calls = set(slamtec.call_names())
    forbidden = {
        "clear_map",
        "clear_lines",
        "clear_rectangle_areas",
        "clear_pois",
        "upload_map",
        "set_pose_init",
        "recover_localization",
        "cancel_current_action",
    }
    assert calls.isdisjoint(forbidden)


@pytest.mark.parametrize(
    ("quality", "current_map", "mapping_status"),
    [
        (cs._MIN_LOCALIZATION_QUALITY - 1, (_VALID_STCM, None), {"raw": False}),
        (60, (b"garbage", None), {"raw": False}),
        (60, (_VALID_STCM, None), {"raw": True}),
        (0, (None, "HTTP 404"), {"raw": True}),  # chassis just powered on
    ],
)
def test_load_map_same_map_reloads_when_not_reusable(
    tmp_path, quality, current_map, mapping_status
):
    slamtec = FakeSlamtecClient()
    slamtec.quality = {"raw": quality}
    slamtec.current_map = current_map
    slamtec.mapping_status = mapping_status

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new", _VALID_STCM)

    plugin.dispatch("load_map", {"map_name": "F5_new"})

    calls = slamtec.call_names()
    assert "clear_map" in calls
    assert "upload_map" in calls
    assert "set_pose_init" in calls


@pytest.mark.parametrize(
    "mapping_status",
    [
        {"error": "HTTP 500 mapping status"},
        {},
        "not-a-dict",
        None,
    ],
)
def test_load_map_refuses_when_mapping_status_unreadable(tmp_path, mapping_status):
    """The chassis must not be cleared when its mapping status cannot be read."""
    slamtec = FakeSlamtecClient()
    slamtec.mapping_status = mapping_status
    slamtec.current_map = (_VALID_STCM, None)
    slamtec.quality = {"raw": 60}

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new")
    plugin._set_active_map("F5_new")

    res = plugin.dispatch("load_map", {"map_name": "F5_new"})

    assert "error" in res
    forbidden = {
        "clear_map",
        "clear_lines",
        "clear_rectangle_areas",
        "clear_pois",
        "upload_map",
        "set_pose_init",
        "recover_localization",
    }
    assert set(slamtec.call_names()).isdisjoint(forbidden)
    assert plugin._active_map == "F5_new"


def test_load_map_mismatch_never_raises_when_map_file_vanishes_or_open_fails(tmp_path, monkeypatch):
    slamtec = FakeSlamtecClient()
    slamtec.current_map = (_VALID_STCM, None)
    slamtec.quality = {"raw": 60}
    slamtec.action_status_responses = [{"state": {"status": 4, "result": 0, "reason": ""}}]

    plugin = _make_plugin(tmp_path, slamtec)
    map_path = _seed_map(plugin, tmp_path, "F5_new")

    def fail_open(*_args, **_kwargs):
        raise OSError("No such file or directory")

    monkeypatch.setattr(cs, "open", fail_open, raising=False)
    monkeypatch.setattr(cs.os.path, "isfile", lambda _p: True)

    reason = plugin._chassis_map_mismatch("F5_new", {"pcd_path": str(map_path)})
    assert reason is not None and "unreadable" in reason

    def boom():
        raise RuntimeError("rpc exploded")

    slamtec.get_current_map = boom
    reason = plugin._chassis_map_mismatch("F5_new", {"pcd_path": str(map_path)})
    assert reason is not None and "unavailable" in reason


def test_load_map_quality_at_threshold_keeps_map(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.current_map = (_VALID_STCM, None)
    slamtec.quality = {"raw": cs._MIN_LOCALIZATION_QUALITY}

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new", _VALID_STCM)

    res = plugin.dispatch("load_map", {"map_name": "F5_new"})

    assert res["status"] == "already_loaded"
    assert res["quality"] == cs._MIN_LOCALIZATION_QUALITY
    assert "upload_map" not in slamtec.call_names()


@pytest.mark.parametrize("quality", [{"error": "timeout"}, {}])
def test_load_map_quality_unreadable_returns_error_without_touching_chassis(tmp_path, quality):
    slamtec = FakeSlamtecClient()
    slamtec.current_map = (_VALID_STCM, None)
    slamtec.quality = quality

    plugin = _make_plugin(tmp_path, slamtec)
    _seed_map(plugin, tmp_path, "F5_new", _VALID_STCM)
    assert plugin._active_map is None

    res = plugin.dispatch("load_map", {"map_name": "F5_new"})

    assert "error" in res
    calls = set(slamtec.call_names())
    forbidden = {
        "clear_map",
        "upload_map",
        "set_pose_init",
        "recover_localization",
        "cancel_current_action",
    }
    assert calls.isdisjoint(forbidden)
    assert plugin._active_map is None


# ── _poll_loop nav status guard & callbacks ──────────────────────────────────


def test_poll_loop_does_not_callback_when_nav_inactive_with_stale_action_id(tmp_path, monkeypatch):
    slamtec = FakeSlamtecClient()
    slamtec.pose = {"x": 0.1, "y": 0.2, "yaw": 0.0}
    slamtec.nav_status = {"action_state": 4, "result": 0, "action_id": 101}

    plugin = _make_plugin(tmp_path, slamtec)
    plugin._nav_active = False
    plugin._nav_action_id = "42"
    callbacks = []
    monkeypatch.setattr(plugin, "_acp_callback", lambda *args: callbacks.append(args))
    monkeypatch.setattr(cs.time, "sleep", lambda _s: setattr(plugin, "_poll_running", False))

    plugin._poll_running = True
    plugin._poll_loop()

    assert callbacks == []
    assert plugin._current_pose == {"x": 0.1, "y": 0.2, "yaw": 0.0}


def test_poll_loop_nav_completed_callbacks_and_sets_arrived(tmp_path, monkeypatch):
    slamtec = FakeSlamtecClient()
    slamtec.pose = {"x": 1.25, "y": -0.5, "yaw": 0.4}
    slamtec.nav_status = {"action_state": 4, "result": 0, "action_id": "nav-1"}

    plugin = _make_plugin(tmp_path, slamtec)
    plugin._nav_active = True
    plugin._nav_action_id = "nav-1"
    plugin._nav_start_time = 100.0
    monkeypatch.setattr(cs.time, "monotonic", lambda: 103.5)

    callbacks = []

    def fake_callback(*args):
        callbacks.append(args)
        plugin._poll_running = False

    monkeypatch.setattr(plugin, "_acp_callback", fake_callback)
    monkeypatch.setattr(cs.time, "sleep", lambda _s: setattr(plugin, "_poll_running", False))

    plugin._poll_running = True
    plugin._poll_loop()

    assert len(callbacks) == 1
    action_id, status, payload = callbacks[0]
    assert action_id == "nav-1"
    assert status == "completed"
    assert payload["elapsed_s"] == 3.5
    assert payload["pose"] == {"x": 1.25, "y": -0.5, "yaw": 0.4}
    assert plugin._nav_active is False
    assert plugin._nav_arrived.is_set()


@pytest.mark.parametrize(
    ("result_code", "expected_label"),
    [(-1, "failed"), (-2, "aborted")],
)
def test_poll_loop_nav_failed_or_aborted_callbacks_error_and_sets_nav_error(
    tmp_path, monkeypatch, result_code, expected_label
):
    slamtec = FakeSlamtecClient()
    slamtec.pose = {"x": 0.5, "y": -1.0, "yaw": 0.2}
    slamtec.nav_status = {
        "action_state": 4,
        "result": result_code,
        "reason": "obstacle",
        "action_id": "nav-1",
    }

    plugin = _make_plugin(tmp_path, slamtec)
    plugin._nav_active = True
    plugin._nav_action_id = "nav-1"
    plugin._nav_start_time = 200.0
    monkeypatch.setattr(cs.time, "monotonic", lambda: 204.2)

    callbacks = []

    def fake_callback(*args):
        callbacks.append(args)
        plugin._poll_running = False

    monkeypatch.setattr(plugin, "_acp_callback", fake_callback)
    monkeypatch.setattr(cs.time, "sleep", lambda _s: setattr(plugin, "_poll_running", False))

    plugin._poll_running = True
    plugin._poll_loop()

    assert len(callbacks) == 1
    action_id, status, payload = callbacks[0]
    assert action_id == "nav-1"
    assert status == "error"
    assert payload["result_code"] == result_code
    assert payload["elapsed_s"] == 4.2
    assert payload["pose"] == {"x": 0.5, "y": -1.0, "yaw": 0.2}
    assert expected_label in payload["error"]
    assert plugin._nav_error is not None and expected_label in plugin._nav_error
    assert plugin._nav_active is False
    assert plugin._nav_arrived.is_set()


# ── navigate_* errors ────────────────────────────────────────────────────────


def test_navigate_to_tag_no_active_map_and_low_quality(tmp_path):
    slamtec = FakeSlamtecClient()
    plugin = _make_plugin(tmp_path, slamtec)

    assert plugin.dispatch("navigate_to_tag", {"tag_name": "diantikou"}) == {"error": "No active map"}

    plugin._set_active_map("F5_new")
    plugin._db.add_poi("diantikou", -2.576, -12.510, 0.0, "F5_new")
    slamtec.quality = {"raw": 18}

    expected_low_q = {
        "error": "Localization quality below navigation threshold",
        "quality": 18,
        "threshold": 30,
    }
    assert plugin.dispatch("navigate_to_tag", {"tag_name": "diantikou"}) == expected_low_q
    assert plugin.dispatch("navigate_to_pose", {"x": 1.0, "y": 2.0}) == expected_low_q


def test_navigation_refused_when_quality_unreadable(tmp_path):
    slamtec = FakeSlamtecClient()
    slamtec.quality = {"error": "timeout"}
    plugin = _make_plugin(tmp_path, slamtec)
    plugin._set_active_map("F5_new")
    plugin._db.add_poi("diantikou", -2.576, -12.510, 0.0, "F5_new")

    expected = {
        "error": "Localization quality below navigation threshold",
        "quality": None,
        "threshold": 30,
    }
    assert plugin.dispatch("navigate_to_tag", {"tag_name": "diantikou"}) == expected
    assert plugin.dispatch("navigate_to_pose", {"x": 1.0, "y": 2.0}) == expected

# ── _action_outcome ──────────────────────────────────────────────────────────


def test_action_outcome_nested_flat_error_and_non_dict(tmp_path):
    slamtec = FakeSlamtecClient()
    plugin = _make_plugin(tmp_path, slamtec)

    # Nested state dict
    slamtec.action_status_responses = [
        {"action_id": 10, "state": {"status": 4, "result": 0, "reason": "done"}},
    ]
    assert plugin._action_outcome(10) == (4, 0, "done")

    # Flat top-level fields (stringified ints)
    slamtec.action_status_responses = [
        {"action_state": "4", "result": "-1"},
    ]
    assert plugin._action_outcome(11) == (4, -1, "")

    # Missing numeric fields -> None
    slamtec.action_status_responses = [
        {"state": {"status": 4}},
    ]
    assert plugin._action_outcome(12) == (4, None, "")

    # Error dict and non-dict -> None
    slamtec.action_status_responses = [{"error": "HTTP 404: Not Found"}]
    assert plugin._action_outcome(13) is None
    slamtec.action_status_responses = ["unexpected-string"]
    assert plugin._action_outcome(14) is None
