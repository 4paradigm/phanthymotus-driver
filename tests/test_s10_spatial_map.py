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
    spatial.dispatch = Mock(side_effect=AssertionError("must never forward actuator actions"))
    spatial.saved_grid = Mock(side_effect=ValueError("no PCD"))
    card = sensor.ControlledSpatialMapPlugin(spatial, "/test/", Mock())
    # Advance the two workers manually to reproduce races deterministically.
    monkeypatch.setattr(card, "_render_loop", lambda event: None)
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
    other = expected["inputSchema"]["properties"]
    assert {k: v["type"] for k, v in props.items()} == {k: v["type"] for k, v in other.items()}
    assert props["action"]["enum"] == other["action"]["enum"]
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


def test_inactive_map_preview_is_read_only_and_isolates_tags(card):
    card.spatial.saved_grid.side_effect = lambda n, f: (n, pcd_data())
    assert card.dispatch("select_map", {"map_name": "C"})["error"] == "MAP_NOT_FOUND"
    assert card.dispatch("select_map", {"map_name": "B"})["state"] == "selected"
    card._last_pose = (time.monotonic(), (2, 3, 1.57))
    card._on_pointcloud(message())
    assert card._pending is None
    card._render()
    xyz, meta = packet(card._publisher.publish.call_args.args[0].data.tobytes())
    assert xyz == (0, 0, 0)
    assert meta["active_map"] == "B" and meta["robot_active_map"] == "A"
    assert [t["name"] for t in meta["tags"]] == ["B1"]
    assert not meta["robot"]["pose_available"]
    assert meta["tag_overlay_points"] > 0 and meta["map_points"] == 1
    card.spatial.dispatch.assert_not_called()


def test_live_pose_and_tags_use_map_yaw_and_display_heading(card):
    assert card.dispatch("start", {})["state"] == "ready"
    card.dispatch("refresh", {})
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


def test_recording_and_replay_never_write_the_native_map(card):
    assert not card.dispatch("save_cloud", {})["saved"]
    args = {"map_name": "trial", "overwrite": False}
    assert card.dispatch("record_cloud", args)["status"] == "recording"
    assert "error" in card.dispatch("select_map", {"map_name": "A"})
    for x in (1., 2., 2.):
        card._next_frame = 0.
        card._on_pointcloud(message(x))
        card._consume()
    assert card.dispatch("stop_record_cloud", {})["saved"]
    assert card.dispatch("record_cloud", args)["error"] == "CACHE_EXISTS"
    assert card.dispatch("stop", {})["state"] == "idle"
    assert card.dispatch("list_maps", {})["map_count"] == 3
    info = card.dispatch("select_map", args)
    assert info["point_source"] == "cached_cloud" and info["point_count"] == 2
    assert card.dispatch("save_cloud", {})["saved"]
    card.spatial.dispatch.assert_not_called()


def test_lost_localization_does_not_add_registered_points_to_saved_map(card):
    card.spatial.saved_grid.side_effect = lambda n, f: (n, pcd_data())
    card.dispatch("refresh", {})
    card._on_pointcloud(message(4.), "/REGIS_ALIGNED_POINTS")
    assert card._pending is None and card._cloud[1]["source"] == "PCD"
    card._last_pose = (time.monotonic(), (1., 2., 0.))
    card._on_pointcloud(message(4.), "/REGIS_ALIGNED_POINTS")
    card._consume()
    assert card._cloud[1]["point_count"] == 2
    assert card._cloud[1]["source"] == "/REGIS_ALIGNED_POINTS"


def test_recording_cannot_mix_different_active_maps(card):
    card.dispatch("record_cloud", {"map_name": "trial", "overwrite": "false"})
    card._on_pointcloud(message())
    card._consume()
    original = card.spatial._map_inventory.return_value
    card.spatial._map_inventory.return_value = None
    card._sync()
    card.spatial._map_inventory.return_value = original
    card._sync()
    card._next_frame = 0.
    card._on_pointcloud(message(4.))
    assert card._pending is None
    assert card.dispatch("info", {})["error"] == "RECORD_SOURCE_CHANGED"
    assert card.dispatch("stop_record_cloud", {})["saved"]
    assert card.cache.load("trial")[1]["point_count"] == 1


def test_stop_mapping_without_activation_resumes_previous_map(card):
    card.spatial.saved_grid.side_effect = lambda n, f: (n, pcd_data())
    card.spatial._mapping_before = ({"A"}, "A", True)
    card.live("new")
    card.spatial._mapping_before = None
    card._sync()
    assert not card._mapping and card.dispatch("info", {})["active_map"] == "A"
    assert card._cloud[1]["map_name"] == "A"


@pytest.mark.parametrize("bad", ["", " ", "../A", "..", "x\\y", False, 12, "\n"])
def test_recording_rejects_bad_names(card, bad):
    assert card.dispatch("record_cloud", {"map_name": bad})["error"] == "INVALID_MAP_NAME"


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
