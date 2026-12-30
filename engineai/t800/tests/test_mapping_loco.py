"""T800 mapping with the real loco command stream, stub ROS and synthetic Odin2 data."""

import json
from pathlib import Path
import struct
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).parent))
from test_device_contract import CONFIG, FakeRos, odometry_message
from test_relocalization import cloud, device, read_pcd, room


class MappingLocoTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.ros = FakeRos()
        state = Mock(current_motion=Mock(return_value=("rl_basic", None)))
        self.loco = device.LocomotionPlugin(CONFIG, "test", self.ros, state)
        self.loco.start()
        self.addCleanup(self.loco.stop)
        self.cfg = dict(db_path=tmp.name + "/mapping.db", map_save_dir=tmp.name, cloud_dir=tmp.name)
        self.s = device.ControlledSpatialPlugin(self.cfg, "test", self.ros, self.loco)
        self.addCleanup(self.s.stop)
        self.action = self.s.dispatch
        self.points = room()
        self.start()

    def start(self, **kwargs):
        result = self.action("start_mapping", dict(map_name="route", **kwargs))
        self.assertEqual(result.get("state"), "mapping", result)

    def odom(self, stamp, **kw):
        self.s._on_odometry(odometry_message(stamp=stamp, **kw))

    def begin(self):
        self.odom(10.)
        self.odom(10.05)
        self.s._on_pointcloud(cloud(self.points, 10.05))
        self.assertEqual(self.action("tag_place", {"name": "A"})["status"], "tagged")

    def test_loco_tags_use_measured_pose_after_zero_release(self):
        self.begin()
        completed = threading.Event()
        self.loco._acp_notify = Mock(side_effect=lambda *args: completed.set())
        move = self.loco.dispatch("move_displacement", dict(x_m=3., y_m=0., speed_m_s=.5))
        self.assertTrue(move["open_loop"])
        self.assertEqual(move["duration"], 6.)
        self.assertEqual(self.loco._publisher.messages[-1].linear_velocity, [.5, 0.])
        self.assertIn("loco", self.action("tag_place", {"name": "moving"})["error"])
        # Keep feeding synthetic motion until the actual command stream expires.
        start = time.monotonic()
        while not completed.wait(.1):
            dt = time.monotonic() - start
            if dt >= 5.8:
                self.assertTrue(completed.wait(2.))
                break
            self.odom(10.05 + dt, x=dt * .49, linear=(.49, 0., 0.))
            self.s._on_pointcloud(cloud(self.points, 10.05 + dt))
        self.assertEqual(self.loco._acp_notify.call_args.args[:2], (move["action_id"], "completed"))
        self.assertEqual(self.loco._publisher.messages[-1].linear_velocity, [0., 0.])
        self.assertIn("error", self.action("tag_place", {"name": "early"}))
        time.sleep(.05)  # One more sensor cycle, even on coarse Windows monotonic clocks.
        stamp = 10.05 + time.monotonic() - start
        self.odom(stamp, x=2.94)
        self.s._on_pointcloud(cloud(self.points, stamp))
        result = self.action("tag_place", {"name": "B"})
        self.assertIn("pose", result, self.action("mapping_status", {}))
        self.assertAlmostEqual(result["pose"]["x"], 2.94)
        self.assertGreater(self.action("mapping_status", {})["frame_count"], 2)
        saved = self.action("stop_mapping", {})
        self.assertEqual(len(read_pcd(saved["pcd_path"])), saved["point_count"])
        tags = self.action("list_tags", {})["tags"]
        self.assertEqual([t["name"] for t in tags], ["A", "B"])
        self.assertAlmostEqual(tags[1]["x"] - tags[0]["x"], 2.94)

    def test_cancelled_overwrite_keeps_old_tags_and_view_shows_only_pending_tags(self):
        self.begin()
        self.action("stop_mapping", {})
        self.start(overwrite=True)
        self.odom(10.1, x=.1)
        self.s._on_pointcloud(cloud(self.points, 10.1, frame="base_link"))
        self.action("tag_place", {"name": "B"})
        with patch.dict(sys.modules, {"device": device}):
            from controlled_spatial_map import make_plugin
        view = make_plugin(self.cfg, "test", self.ros, client=self.s)
        self.addCleanup(view.stop)
        def snapshot():
            view.dispatch("refresh", {})
            data = bytes(view._map_node._pub.messages[-1].data)
            count = struct.unpack_from("<fffBI", data)[-1]
            meta = json.loads(data[17 + 12 * count + 4:])
            return data[17:17 + 12 * meta["map_points"]], meta

        points, meta = snapshot()
        expected = len(
            device.ControlledSpatialPlugin._dedupe_frame_voxels(
                self.points + [0.1, 0.0, 0.0], self.s._voxel_size
            )[0]
        )
        self.assertEqual(meta["point_source"], "live")
        self.assertEqual(meta["map_points"], expected)
        self.assertAlmostEqual(struct.unpack_from("<f", points)[0], .1)
        self.assertEqual([t["name"] for t in meta["tags"]], ["B"])
        self.action("untag_place", {"name": "B"})
        self.assertEqual(self.action("list_tags", {})["tags"], [])
        self.odom(10.2, x=500.)
        self.s._on_pointcloud(cloud(self.points, 10.2))
        frozen, meta = snapshot()
        self.assertEqual(frozen, points)
        self.assertEqual(meta["mapping_error"], "odometry_jump")
        self.assertFalse(meta["robot"]["pose_available"])
        self.assertEqual(meta["tags"], [])
        self.assertIn("error", self.action("stop_mapping", {}))
        self.action("cancel_mapping", {})
        self.action("load_map", {"map_name": "route"})
        self.assertEqual([t["name"] for t in self.action("list_tags", {})["tags"]], ["A"])

    def test_first_sample_after_start_is_checked_against_recent_pose(self):
        self.action("cancel_mapping", {})
        self.odom(9.95)
        self.start()
        self.odom(10., x=-29143.)
        self.assertEqual(self.action("mapping_status", {})["mapping_error"], "odometry_jump")

    def test_kilometre_jump_freezes_capture_and_does_not_persist_tags(self):
        # Synthetic timestamps. A large but constant odom origin is legitimate.
        self.odom(10., x=-29143., y=4401.)
        self.assertIn("error", self.action("tag_place", {"name": "first"}))
        self.odom(10.05, x=-29143., y=4401.)
        self.s._on_pointcloud(cloud(self.points, 10.05))
        self.assertEqual(self.action("tag_place", {"name": "A"})["status"], "tagged")
        self.odom(10.1, x=-35908., y=5038.)
        self.odom(10.15, x=-35908., y=5038.)
        self.s._on_pointcloud(cloud(self.points, 10.15))
        status = self.action("mapping_status", {})
        self.assertEqual(status["mapping_error"], "odometry_jump")
        self.assertEqual(status["frame_count"], 1)
        self.assertIsNone(status["current_pose"])
        self.assertIsNone(self.s.pose_for_map("route"))
        for action in ("tag_place", "get_pose", "stop_mapping"):
            self.assertIn("cancel_mapping", self.action(action, {"name": "B"})["error"])
        self.assertEqual(self.action("list_maps", {})["maps"], [])
        self.action("cancel_mapping", {})
        self.start()
        self.assertEqual(self.action("list_tags", {})["tags"], [])
        self.begin()
        self.assertEqual(self.action("stop_mapping", {})["state"], "saved")

    def test_parse_error_log_is_sampled_per_mapping_session(self):
        msg = cloud(self.points, 10.05)
        for count in (101, 1):
            self.odom(10.)
            self.odom(10.05)
            with patch.object(self.s, "_cloud_in_odom", side_effect=ValueError("bad xyz")), \
                    patch("builtins.print") as log:
                for _ in range(count):
                    self.s._on_pointcloud(msg)
            self.assertEqual(log.call_count, 2 if count == 101 else 1)
            self.assertIn("error #1:", log.call_args_list[0].args[0])
            if count == 101:
                self.assertIn("error #100:", log.call_args_list[1].args[0])
                self.action("cancel_mapping", {})
                self.start()

    def test_bad_odom_blocks_inflight_cloud(self):
        self.begin()
        convert = self.s._cloud_in_odom

        def during_conversion(*args):
            self.odom(10.15, linear=(3., 0., 0.))
            return convert(*args)

        with patch.object(self.s, "_cloud_in_odom", during_conversion):
            self.s._on_pointcloud(cloud(self.points, 10.1))
        status = self.action("mapping_status", {})
        self.assertEqual(status["mapping_error"], "implausible_linear_speed")
        self.assertEqual(status["frame_count"], 1)
        self.assertIn("error", self.action("tag_place", {"name": "B"}))

    def test_rejects_discontinuities_and_sustained_drift(self):
        for kw in (dict(stamp=10.1, frame_id="other"), dict(stamp=12.),
                   dict(stamp=0.), dict(stamp=9.), dict(stamp=10.1, x=float("nan")),
                   dict(stamp=10.1, angular=(0., 0., float("inf")))):
            with self.subTest(kw=kw):
                self.begin()
                self.odom(**kw)
                self.assertTrue(self.action("mapping_status", {})["mapping_error"])
                self.action("cancel_mapping", {})
                self.start()
        self.begin()
        for i in range(1, 11):
            self.odom(10.05 + .01*i, x=.10*i)
        self.assertEqual(self.action("mapping_status", {})["mapping_error"], "odometry_jump")

    def test_stale_duplicate_and_unsynchronized_clouds_are_not_counted(self):
        self.begin()
        for stamp in (0., 10.05, 9.95, 10.7):
            self.s._on_pointcloud(cloud(self.points, stamp))
        self.s._pose_ts -= 2.
        self.s._on_pointcloud(cloud(self.points, 10.1))
        status = self.action("mapping_status", {})
        self.assertEqual(status["frame_count"], 1)
        self.assertIsNone(status["current_pose"])
        self.assertIn("error", self.action("tag_place", {"name": "B"}))

    def test_point_limit_visible_and_partial_last_frame(self):
        dedup_count = len(
            device.ControlledSpatialPlugin._dedupe_frame_voxels(
                self.points, self.s._voxel_size
            )[0]
        )
        self.s._max_points = dedup_count + 1
        self.begin()
        self.s._on_pointcloud(cloud(self.points + [1.0, 0.0, 0.0], 10.1))
        self.s._on_pointcloud(cloud(self.points + [2.0, 0.0, 0.0], 10.15))
        status = self.action("mapping_status", {})
        self.assertEqual(status["frame_count"], 2)
        self.assertEqual(status["point_count"], dedup_count + 1)
        self.assertTrue(status["buffer_full"])

    def test_incremental_voxel_dedup_prevents_premature_buffer_full(self):
        self.s._max_points = 1000
        self.odom(10.)
        self.odom(10.05)
        for i in range(10):
            stamp = 10.05 + i * 0.05
            if i > 0:
                self.odom(stamp)
            self.s._on_pointcloud(cloud(self.points, stamp))
        status = self.action("mapping_status", {})
        self.assertEqual(status["frame_count"], 10)
        self.assertFalse(status["buffer_full"])
        dedup_single = len(
            device.ControlledSpatialPlugin._dedupe_frame_voxels(
                self.points, self.s._voxel_size
            )[0]
        )
        self.assertEqual(status["point_count"], dedup_single)
        self.assertLess(status["point_count"], 1000)

        self.odom(10.6)
        self.s._on_pointcloud(cloud(self.points + [2.0, 0.0, 0.0], 10.6))
        moved = self.action("mapping_status", {})
        self.assertEqual(moved["frame_count"], 11)
        self.assertGreater(moved["point_count"], status["point_count"])
        self.assertEqual(moved["point_count"], 1000)
        self.assertTrue(moved["buffer_full"])

    def test_voxel_key_merge_batch_consistency_across_status_preview_and_save(self):
        with patch.object(device.ControlledSpatialPlugin, "_VOXEL_KEY_MERGE_BATCH", 50):
            self.begin()
            self.odom(10.1)
            self.s._on_pointcloud(cloud(self.points + [1.5, 0.0, 0.0], 10.1))
            self.odom(10.15)
            self.s._on_pointcloud(cloud(self.points + [3.0, 0.0, 0.0], 10.15))
            before_dup = self.action("mapping_status", {})
            self.odom(10.2)
            self.s._on_pointcloud(cloud(self.points, 10.2))
            after_dup = self.action("mapping_status", {})
            self.assertEqual(after_dup["frame_count"], before_dup["frame_count"] + 1)
            self.assertEqual(after_dup["point_count"], before_dup["point_count"])
            self.assertGreater(len(self.s._voxel_keys_arr), 0)
            preview = self.s.mapping_preview("route", 10000)
            self.assertEqual(len(preview["points"]), after_dup["point_count"])
            saved = self.action("stop_mapping", {})
            self.assertEqual(saved["point_count"], after_dup["point_count"])
            self.assertEqual(len(read_pcd(saved["pcd_path"])), saved["point_count"])

    def test_zero_voxel_size_keeps_raw_accumulation_and_limit(self):
        tmpdir = tempfile.TemporaryDirectory()
        self.addCleanup(tmpdir.cleanup)
        cfg = dict(
            db_path=tmpdir.name + "/mapping.db",
            map_save_dir=tmpdir.name,
            cloud_dir=tmpdir.name,
            voxel_size=0.0,
            max_points=len(self.points) + 5,
        )
        spatial = device.ControlledSpatialPlugin(cfg, "test", self.ros, self.loco)
        self.addCleanup(spatial.stop)
        self.assertEqual(
            spatial.dispatch("start_mapping", {"map_name": "raw"})["state"],
            "mapping",
        )
        spatial._on_odometry(odometry_message(stamp=10.))
        spatial._on_odometry(odometry_message(stamp=10.05))
        spatial._on_pointcloud(cloud(self.points, 10.05))
        self.assertEqual(
            spatial.dispatch("mapping_status", {})["point_count"],
            len(self.points),
        )
        spatial._on_odometry(odometry_message(stamp=10.1))
        spatial._on_pointcloud(cloud(self.points, 10.1))
        status = spatial.dispatch("mapping_status", {})
        self.assertEqual(status["frame_count"], 2)
        self.assertEqual(status["point_count"], len(self.points) + 5)
        self.assertTrue(status["buffer_full"])

    def test_overflow_voxel_keys_dedup_large_coordinates(self):
        far_points = self.points + [1e5, 0.0, 0.0]
        far_moved = self.points + [1e5 + 1.0, 0.0, 0.0]
        self.odom(10., x=1e5)
        self.odom(10.05, x=1e5)
        self.s._on_pointcloud(cloud(far_points, 10.05))
        first = self.action("mapping_status", {})
        self.assertGreater(len(self.s._overflow_voxel_keys), 0)
        expected_first = len(
            device.ControlledSpatialPlugin._voxel_downsample(far_points, self.s._voxel_size)
        )
        self.assertEqual(first["point_count"], expected_first)

        self.odom(10.1, x=1e5)
        self.s._on_pointcloud(cloud(far_points, 10.1))
        dup = self.action("mapping_status", {})
        self.assertEqual(dup["frame_count"], 2)
        self.assertEqual(dup["point_count"], expected_first)

        self.odom(10.15, x=1e5)
        self.s._on_pointcloud(cloud(far_moved, 10.15))
        moved = self.action("mapping_status", {})
        self.assertEqual(moved["frame_count"], 3)
        self.assertGreater(moved["point_count"], expected_first)
