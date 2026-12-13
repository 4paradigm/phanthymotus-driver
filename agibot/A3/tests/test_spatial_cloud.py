"""Sensor geometry tests independent of DDS and installed ROS distributions."""
import math
import struct
import sys
import unittest
from types import SimpleNamespace as Msg
from unittest.mock import Mock, patch

import numpy as np

from agibot.A3.spatial_cloud import MapCloudProjector


class MapCloudProjectionTests(unittest.TestCase):
    def test_padded_endian_lidar_preserves_ros_height(self):
        fields = [Msg(name=n, offset=4*i, datatype=7) for i, n in enumerate("xyz")]
        msg = Msg(fields=fields, width=1, height=2, point_step=12, row_step=16, is_bigendian=True,
                  header=Msg(frame_id="livox"),
                  data=struct.pack(">fff4xfff4x", 1, 2, 3, 0, 0, 0))
        np.testing.assert_allclose(MapCloudProjector._lidar(msg), [[1, 2, 3]])

    def test_depth_uses_matching_intrinsics_and_preserves_metric_height(self):
        projector = MapCloudProjector.__new__(MapCloudProjector)
        projector.calibrations = {}
        header = Msg(frame_id="chest_optical")
        image = Msg(width=2, height=1, header=header, encoding="16UC1", is_bigendian=False,
                    step=6, data=struct.pack("<HH2x", 0, 2000))
        with self.assertRaisesRegex(ValueError, "CameraInfo"):
            projector._depth(image)
        projector._camera_info(Msg(width=2, height=1, header=header, k=[2,0,0,0,2,0,0,0,1], d=[]))
        xyz = projector._depth(image)
        np.testing.assert_allclose(xyz, [[1, 0, 2]])
        q = [0, 0, math.sqrt(0.5), math.sqrt(0.5)]
        np.testing.assert_allclose(projector.transform(xyz, q, [1, 2, 3]), [[1, 3, 5]], atol=1e-6)

    def test_missing_map_tf_uses_only_time_matched_odometry_with_body_tf(self):
        class MissingTransform(Exception):
            pass

        projector = MapCloudProjector.__new__(MapCloudProjector)
        transform = Msg(rotation=Msg(x=0, y=0, z=0, w=1), translation=Msg(x=0, y=0, z=1))
        projector.buffer = Mock()
        projector.buffer.lookup_transform.side_effect = [MissingTransform(), Msg(transform=transform),
                                                         MissingTransform()]
        projector.odometry = lambda: [0, "map", 100, 0, 3, 4, 0, 0, 0, 1, "robot", 0]
        xyz = np.array([[1., 0., 0.]])
        with patch.dict(sys.modules, {"rclpy.duration": Msg(Duration=Mock()),
                                      "tf2_ros": Msg(TransformException=MissingTransform)}):
            mapped = projector._to_map("sensor", Msg(nanoseconds=100_000_000_000), xyz)
            np.testing.assert_allclose(mapped, [[4, 4, 1]])
            with self.assertRaises(MissingTransform):
                projector._to_map("sensor", Msg(nanoseconds=101_000_000_000), xyz)
