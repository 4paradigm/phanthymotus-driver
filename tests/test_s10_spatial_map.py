import importlib.util
import json
import math
from pathlib import Path
import struct
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from deep_robotics.s10_pro import controlled_spatial_map as sensor
from deep_robotics.s10_pro.spatial import S10ControlledSpatialPlugin
from deep_robotics.s10_pro.spatial_map import encode_mapping, grid_frame, pcd_frame


def test_s10_accumulated_cloud_uses_canvas_mapping_wire_format():
    message = {
        "width": 2,
        "height": 1,
        "point_step": 12,
        "row_step": 24,
        "is_bigendian": False,
        "fields": [
            {"name": "x", "offset": 0, "datatype": 7, "count": 1},
            {"name": "y", "offset": 4, "datatype": 7, "count": 1},
            {"name": "z", "offset": 8, "datatype": 7, "count": 1},
        ],
        "data": struct.pack("<ffffff", 1, 2, 0.1, 3, 4, 0.2),
        "header": {"frame_id": "map"},
    }

    payload, metadata = encode_mapping(message, "floor2")

    robot_x, robot_y, yaw, flags, count = struct.unpack_from("<fffBI", payload)
    assert (robot_x, robot_y, yaw) == (0, 0, 0)
    assert flags & 0x02
    assert count == 2
    points_offset = struct.calcsize("<fffBI")
    assert payload[points_offset:points_offset + 24] == struct.pack("<ffffff", 1, 2, 0.1, 3, 4, 0.2)
    metadata_offset = points_offset + count * 12
    metadata_size = struct.unpack_from("<I", payload, metadata_offset)[0]
    decoded = json.loads(payload[metadata_offset + 4:metadata_offset + 4 + metadata_size])
    assert decoded["map_name"] == "floor2"
    assert decoded["frame_id"] == "map"
    assert metadata["point_count"] == 2
    assert metadata_offset + 4 + metadata_size == len(payload)


def packet(data):
    x, y, heading, flags, size = struct.unpack_from("<fffBI", data)
    assert flags == 7 and size <= 16000
    end = 17 + size*12
    assert struct.unpack_from("<I", data, end)[0] + end + 4 == len(data)
    return (x, y, heading), json.loads(data[end+4:])


def message(x=1., frame="map"):
    return {"header": {"frame_id": frame}, "width": 1, "height": 1,
            "fields": [{"name": n, "offset": i*4, "datatype": 7} for i, n in enumerate("xyz")],
            "row_step": 12, "point_step": 12, "data": struct.pack("<fff", x, 2, 3)}


@pytest.fixture
def card(tmp_path, monkeypatch):
    monkeypatch.setenv("S10_DRMAP_TAGS_FILE", str(tmp_path / "tags.json"))
    monkeypatch.setenv("S10_MAP_CLOUD_DIR", str(tmp_path / "cache"))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(UInt8MultiArray=SimpleNamespace))
    spatial = S10ControlledSpatialPlugin({})
    spatial._tags = {"maps": {"A": {"A1": {"x": 1., "y": 2., "yaw_degrees": 90}},
                              "B": {"B1": {"x": 2., "y": 3.}}}}
    spatial._map_inventory = Mock(return_value={"active_map": "A", "maps": [
        {"name": "A", "is_valid": True, "is_active": True},
        {"name": "B", "is_valid": True, "is_active": False},
        {"name": "C", "is_valid": False}]})
    def apply(command):
        assert "drmap map apply B" in command and "restart localization.service" in command
        data = spatial._map_inventory.return_value
        data["active_map"] = "B"
        for item in data["maps"]:
            item["is_active"] = item["name"] == "B"
        return {"ok": True}
    spatial._run_command = Mock(side_effect=apply)
    spatial.saved_grid = Mock(side_effect=ValueError("no PCD"))
    card = sensor.ControlledSpatialMapPlugin(spatial, "/test/", Mock())
    # Advance the two workers manually to reproduce races deterministically.
    monkeypatch.setattr(card, "_render_loop", lambda event: None)
    monkeypatch.setattr(card, "_pose_loop", lambda event: None)
    monkeypatch.setattr(card, "_sync_loop", lambda event: None)
    yield card
    card.stop()


def test_matches_g1_card_and_single_sensor_registration(card):
    root = Path(__file__).resolve().parents[1]
    path = root / "unitree/g1/controlled_spatial_map.py"
    spec = importlib.util.spec_from_file_location("g1_view", path)
    g1 = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(g1)
    reference = g1.ControlledSpatialMapPlugin.__new__(g1.ControlledSpatialMapPlugin)
    reference._map_topic = "/test/controlled_spatial/map"
    expected = reference.get_tool()
    actual = card.get_tool()
    for field in ("name", "type", "multiInstance", "topic_out"):
        assert actual[field] == expected[field]
    props = actual["inputSchema"]["properties"]
    assert set(props) == {"action", "map_name"}
    assert set(props["action"]["enum"]) == {"start", "stop", "info", "list_maps", "select_map"}
    manifest = yaml.safe_load((root / "deep_robotics/s10_pro/driver.yaml").read_text(encoding="utf8"))
    from deep_robotics.s10_pro.spatial_map import S10SpatialMap
    viewer = S10SpatialMap(card.spatial, "/test/", None, card).get_tool()
    assert viewer["name"] == "spatial_map" and viewer["type"] == "actuator"
    for plugin in (actual, viewer):
        assert [entry["type"] for entry in manifest["cards"]
                if entry["name"] == plugin["name"]] == [plugin["type"]]
    assert all(entry["name"] != "map_view" for entry in manifest["cards"])


def test_map_switch_discards_inflight_cloud(card, monkeypatch):
    card.start()
    card._sync()
    card.spatial.saved_grid.side_effect = lambda n, f: (n, pcd_data())
    def switch(*args):
        assert card.dispatch("select_map", {"map_name": "B"})["state"] == "selected"
        return encode_mapping(*args)
    monkeypatch.setattr(sensor, "encode_mapping", switch)
    card._on_pointcloud(message(42))
    card._consume()
    assert card._cloud[1]["map_name"] == "B"
    assert struct.unpack_from("<f", card._cloud[0], 17)[0] == 1.
    card.stop()
    assert card.dispatch("info", {})["frame_age_s"] is None
    card.nodes.remove_lidar_map_listener.assert_called_once()


def pcd_data():
    return (b"FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
            b"POINTS 1\nDATA binary\n" + struct.pack("<ffff", 1, 2, 3, 0))


def test_select_applies_map_and_isolates_tags(card):
    card.spatial.saved_grid.side_effect = lambda n, f: (n, pcd_data())
    assert card.dispatch("select_map", {"map_name": "C"})["error"] == "MAP_NOT_FOUND"
    assert card.dispatch("select_map", {"map_name": "B"})["state"] == "selected"
    card.spatial._run_command.assert_called_once()
    assert card._pending is None
    card._render()
    xyz, meta = packet(card._publisher.publish.call_args.args[0].data.tobytes())
    assert xyz == (0, 0, 0)
    assert meta["active_map"] == "B" and meta["robot_active_map"] == "B"
    assert [t["name"] for t in meta["tags"]] == ["B1"]
    assert not meta["robot"]["pose_available"]
    assert meta["tag_overlay_points"] > 0 and meta["map_points"] == 1



def test_live_pose_and_tags_use_map_yaw_and_display_heading(card):
    assert card.dispatch("start", {})["state"] == "ready"
    card.start()
    card._sync(force=True)
    card._on_pointcloud(message(frame="base_link"))
    card._on_pointcloud(message())
    card._consume()
    for yaw in (0., 1.57, -1.57, 3.14, -3.14):
        card._last_pose = (time.monotonic(), (2, 3, yaw))
        card._render()
        xyz, meta = packet(card._publisher.publish.call_args.args[0].data.tobytes())
        assert xyz == pytest.approx((2, 3, -yaw))
        assert meta["robot"]["yaw"] == yaw
        assert meta["tags"][0]["yaw"] == pytest.approx(math.pi / 2)
    card._last_pose = (0., (2, 3, 1.))
    assert not card.dispatch("info", {})["pose_available"]


def test_list_maps_matches_control(card):
    card.spatial._run_drmap = Mock(return_value={"ok": True, "data": card.spatial._map_inventory()})
    assert card.dispatch("list_maps", {}) == card.spatial.dispatch("list_maps", {})
    assert "load_map" not in card.spatial.ACTIONS
    for action in ("save_cloud", "record_cloud", "stop_record_cloud"):
        assert card.dispatch(action, {})["error"] == "INVALID_ACTION"


def test_lost_localization_does_not_add_registered_points_to_saved_map(card):
    card.spatial.saved_grid.side_effect = lambda n, f: (n, pcd_data())
    card.start()
    card._sync(force=True)
    card._on_pointcloud(message(4.), "/REGIS_ALIGNED_POINTS")
    assert card._pending is None and card._cloud[1]["source"] == "PCD"
    card._last_pose = (time.monotonic(), (1., 2., 0.))
    card._on_pointcloud(message(4.), "/REGIS_ALIGNED_POINTS")
    card._consume()
    assert card._cloud[1]["point_count"] == 2
    assert card._cloud[1]["source"] == "/REGIS_ALIGNED_POINTS"


def test_stop_mapping_without_activation_resumes_previous_map(card):
    card.spatial.saved_grid.side_effect = lambda n, f: (n, pcd_data())
    card.spatial._mapping_before = ({"A"}, "A", True)
    card.live("new")
    card.spatial._mapping_before = None
    card._sync()
    assert not card._mapping and card.dispatch("info", {})["active_map"] == "A"
    assert card._cloud[1]["map_name"] == "A"


@pytest.mark.parametrize("bad", ["", " ", "../A", "..", "x\\y", False, 12, "\n"])
def test_select_rejects_bad_names(card, bad):
    assert card.dispatch("select_map", {"map_name": bad})["error"] == "INVALID_MAP_NAME"


def test_grid_fallback_retains_origin_and_rotation(card):
    data = b"P5\n2 2\n255\n\x00\xff\xff\x80"
    cfg = b"origin: [1, 2, 1.57079632679]\nresolution: 0.1"
    def fetch(name, filename):
        if filename.endswith(".pcd"):
            raise ValueError
        return name, data if filename.endswith(".pgm") else cfg
    card.spatial.saved_grid.side_effect = fetch
    assert card.dispatch("select_map", {"map_name": "B"})["point_source"] == "PGM"
    assert struct.unpack_from("<fff", card._cloud[0], 17) == pytest.approx((.85, 2.05, 0.))
    with pytest.raises(ValueError):
        pcd_frame(pcd_data()[:-1], "B", 1)
    with pytest.raises(ValueError):
        grid_frame(data, cfg.replace(b"0.1", b"0.0"), "B")


def test_mapping_pose_rejects_stale_or_unrelated_frames(card):
    card.spatial._mapping_before = (set(), None, False)
    card.live("new")
    assert "error" in card.dispatch("select_map", {"map_name": "B"})
    msg = Mock()
    msg.header.frame_id = "/map"
    p = msg.pose.pose
    p.position.x, p.position.y = 2., 3.
    p.orientation.x, p.orientation.y = 0., 0.
    p.orientation.z, p.orientation.w = 0., 1.
    card._cache_odom(msg)
    assert card._mapping_pose("map") == (2., 3., 0.)
    assert card._mapping_pose("base_link") is None
    card._frame_poses["map"] = (0., "map", (2., 3., 0.))
    assert card._mapping_pose("map") is None


def test_auto_load_once_per_session_and_verified_save(card):
    card.start()
    card.spatial._run_command = Mock(side_effect=lambda cmd: {"ok": True})
    for _ in range(3):
        card._sync()
        card._ensure_loaded()
    assert card.spatial._run_command.call_count == 1
    assert "map apply A" in card.spatial._run_command.call_args.args[0]
    card.spatial._mapping_before = ({"A"}, "A", False)
    card.live("B")
    card._ensure_loaded()
    assert card.spatial._run_command.call_count == 1
    data = card.spatial._map_inventory.return_value
    data["active_map"] = "B"
    for item in data["maps"]:
        item["is_active"] = item["name"] == "B"
    card.spatial._run_drmap = Mock(return_value={"ok": True})
    assert card.spatial.dispatch("stop_mapping", {})["activated"]
    for _ in range(3):
        card._sync()
        card._ensure_loaded()
    assert card.spatial._run_command.call_count == 2
    assert "map apply B" in card.spatial._run_command.call_args.args[0]


def test_retry_then_pose_timeout_and_loss(card):
    card.start()
    card._sync()
    card.spatial.select_map = Mock(side_effect=[{"ok": False}, {"ok": True}])
    card._ensure_loaded()
    card._ensure_loaded()
    assert card.spatial.select_map.call_count == 1
    card._retry_at = 0
    card._ensure_loaded()
    assert not card._auto_load
    card.spatial.navigation = Mock()
    card.spatial.navigation.dispatch.side_effect = [
        {"PatrolDevice": {"Items": dict(Location=0, Relocation=1, PosX=1, PosY=2, YawDegrees=0)}},
        TimeoutError(), {"PatrolDevice": {"Items": {"Location": 1}}}]
    card._poll_pose()
    card._last_sync -= 7
    with pytest.raises(TimeoutError):
        card._poll_pose()
    assert card._pose() == (1, 2, 0)
    card._poll_pose()
    assert card._pose() is None


def test_mapping_tag_isolated_until_verified_save(card):
    ctl = card.spatial
    ctl._mapping_before = ({"A"}, "A", True)
    card.live("survey")
    assert ctl.dispatch("tag_place", {"name": "door"})["code"] == "POSE_UNAVAILABLE"
    card._cloud = encode_mapping(message(), "survey", 10)
    card._frame_poses["map"] = (time.monotonic(), "map", (2., 4., math.pi/2))
    assert ctl.dispatch("tag_place", {"name": "door"})["pending"]
    assert ctl.dispatch("tag_place", {"name": "door"})["code"] == "TAG_EXISTS"
    assert ctl.dispatch("list_tags", {})["tag_names"] == ["door"]
    assert "door" not in ctl._tags["maps"]["A"]
    ctl._run_drmap = Mock(return_value={"ok": True})
    ctl._commit_tags = Mock(return_value=True)
    assert ctl.dispatch("stop_mapping", {})["saved_tags"] == ["door"]
    target, maps = ctl._commit_tags.call_args.args
    assert target == "B" and maps["B"]["door"]["yaw_degrees"] == pytest.approx(90)
    assert "B1" in maps["B"] and "door" not in maps["A"]


def test_tag_detour():
    from deep_robotics.s10_pro.tag_planner import Tracker, clearance
    grid = {(x,y) for x in range(-10,40) for y in range(-20,21)}
    free = clearance(grid, [(12,0)], 5)
    tracker = Tracker((2.5,0.,0.), .8)
    x = y = yaw = 0.
    for _ in range(1500):
        state,v,w = tracker.step((x,y,yaw), free)
        assert abs(w) <= .321 and 0 <= v <= .181
        if state == "ARRIVED":
            break
        x += .1*v*math.cos(yaw)
        y += .1*v*math.sin(yaw)
        yaw += .1*w
        assert (round(x*10),round(y*10)) in free
    assert state == "ARRIVED" and math.hypot(x-2.5,y) <= .12
    assert tracker.step((x,y,yaw), set()) == ("BLOCKED",0.,0.)
