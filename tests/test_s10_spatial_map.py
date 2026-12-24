import json
import struct

from deep_robotics.s10_pro.spatial_map import encode_mapping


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


def test_map_switch_discards_inflight_cloud():
    from unittest.mock import Mock, patch
    from deep_robotics.s10_pro import spatial_map

    spatial = Mock(_mapping_before=None)
    spatial.dispatch.return_value = {"active_map": "B", "maps": [{"name": "B"}]}
    card = spatial_map.S10SpatialMap(spatial, "test", Mock())
    with patch.dict("sys.modules", {"std_msgs.msg": Mock(), "sensor_msgs.msg": Mock()}):
        card.start()
        with patch.object(spatial_map, "encode_mapping") as encode:
            def switch_map(*args):
                card.dispatch("select_map", {"map_name": "B"})
                return b"old", {"point_count": 3, "frame_id": "A"}

            encode.side_effect = switch_map
            card._on_pointcloud({})
            card._publisher.publish.assert_not_called()
            assert card.dispatch("info", {})["waiting_for_cloud"]
            encode.side_effect = None
            encode.return_value = b"new", {"point_count": 6, "frame_id": "B"}
            card._on_pointcloud({})
            card._on_pointcloud({})
            card._publisher.publish.assert_called_once()
            assert card.dispatch("info", {})["point_count"] == 6
            card.stop()
            assert card.dispatch("info", {})["frame_age_s"] is None


def test_inactive_grid_preview_is_read_only():
    from unittest.mock import Mock, patch
    from deep_robotics.s10_pro.spatial_map import S10SpatialMap

    spatial = Mock(_mapping_before=None)
    spatial.dispatch.return_value = {"active_map": "A", "maps": [{"name": "B"}]}
    spatial.saved_grid.return_value = ("B", b"P5\n2 2\n255\n\x00\xff\xff\x00")
    card = S10SpatialMap(spatial, "test", Mock())
    with patch.dict("sys.modules", {"std_msgs.msg": Mock(), "sensor_msgs.msg": Mock()}):
        try:
            result = card.dispatch("select_map", {"map_name": "B"})
            assert result["ok"] and result["topic_out"][0]["format"] == "image/jpeg"
            shown = card.dispatch("show_robot", {"view_mode": "3D"})
            assert shown["map_name"] == "B" and shown["view_mode"] == "2D"
            assert shown["code"] == "MAP_NOT_ACTIVE" and not shown["pose_available"]
            assert shown["topic_out"] == result["topic_out"]
            card._on_pointcloud({})
            assert card.dispatch("info", {})["frame_id"] == "preview"
            assert all(c.args == ("list_maps", {}) for c in spatial.dispatch.call_args_list)
        finally:
            card.stop()


def test_mapping_pose_rejects_stale_or_unrelated_frames():
    from unittest.mock import Mock
    from deep_robotics.s10_pro.spatial_map import S10SpatialMap
    card = S10SpatialMap(Mock(), "test", Mock())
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


def test_3d_heading_matches_canvas_and_keeps_map_yaw():
    from deep_robotics.s10_pro.spatial_map import display_frame

    for yaw in (0.0, 1.57, -1.57, 3.14, -3.14):
        frame = display_frame(bytes(17), {"point_count": 0}, "3D", (2, 3, yaw))
        x, y, heading = struct.unpack_from("<fff", frame)
        assert (x, y) == (2, 3)
        assert abs(heading + yaw) < 1e-6
        assert json.loads(frame[21:])["robot"]["yaw"] == yaw
