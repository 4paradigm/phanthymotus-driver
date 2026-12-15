from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import json
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deep_robotics/lynx_m20"))
import device

class LidarLayoutTest(unittest.TestCase):
    def sample(self, size=16):
        fields = [SimpleNamespace(name=axis, count=1, datatype=7, offset=j*4)
                  for j, axis in enumerate("xyz")]
        return SimpleNamespace(header=SimpleNamespace(frame_id="lidar"), width=1, height=1,
                               point_step=12, row_step=16, fields=fields, data=bytes(size))

    def test_padding_and_frame_are_preserved(self):
        data = device._lidar_observation(self.sample())
        self.assertEqual(("received", "lidar", 1),
                         (data["state"], data["frame_id"], data["point_count"]))

    def test_truncated_cloud_is_not_valid(self):
        self.assertEqual("invalid", device._lidar_observation(self.sample(15))["state"])

    def test_invalid_cloud_is_kept_as_diagnostic_but_not_published(self):
        import threading
        node = object.__new__(device.M20Nodes)
        node.lock, node.values = threading.Lock(), {}
        publisher = Mock()
        node._callback("lidar", publisher)(self.sample(15))
        publisher.publish.assert_not_called()
        self.assertEqual("invalid", node.values["lidar"]["state"])

    def test_info_keeps_the_topic_and_reports_stale_data(self):
        import threading
        target = {"topic": "/host/lynx_m20/lidar", "format": "pointcloud/ros2"}
        nodes = SimpleNamespace(lock=threading.Lock(), streams={"lidar": target},
                                values={"lidar": {"state": "received", "received_at": 1}})
        plugin = device.M20StatePlugin(nodes)
        with patch.object(device.time, "monotonic", return_value=7):
            info = plugin.dispatch("info", {"_tool_name": "lidar"})
        self.assertEqual([target], info["topic_out"])
        self.assertEqual("stale", info["cloud_observation"]["state"])
