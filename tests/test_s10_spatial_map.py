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
