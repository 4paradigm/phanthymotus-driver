"""Offline Odin2 registration and #925 navigation integration."""

import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from test_controlled_spatial_nav import (  # noqa: E402
    FakeRos, NotifyRecorder, SimulatedLocomotion, device, odometry_message,
)
from relocalization import read_pcd, register  # noqa: E402


def room():
    vertices = [(0, 0), (8, 0), (8, 3), (6, 3), (6, 6),
                (0, 6), (0, 0), (0, 3), (2, 3), (2, 4)]
    xy = np.concatenate([np.linspace(a, b, 100) for a, b in zip(vertices, vertices[1:])])
    return np.column_stack((xy, np.linspace(-1., 1., len(xy))))


def cloud(points, stamp, frame="odom"):
    return SimpleNamespace(
        header=odometry_message(stamp=stamp, frame_id=frame).header,
        fields=[SimpleNamespace(name=k, offset=4*i, datatype=7, count=1) for i, k in enumerate("xyz")],
        width=len(points), height=1, point_step=12, row_step=len(points)*12,
        is_bigendian=False, data=points.astype("<f4").tobytes(),
    )


class RegistrationTests(unittest.TestCase):
    def solve(self, target, scan, verify):
        return register(target, scan, verify, threading.Event(), time.monotonic() + 10)

    def test_partial_observation_unknown_heading_noise_and_outliers(self):
        rng = np.random.default_rng(9)
        target = room()
        for angle in (1.47, -2.33, 3.13):
            c, s = math.cos(angle), math.sin(angle)
            local = target[:650].copy()
            local[:, :2] = (local[:, :2] - [12, -7]) @ np.array([[c, -s], [s, c]])
            def sample():
                return np.vstack((local + rng.normal(0, .02, local.shape), local[:40] + 1))
            transform, _, overlap = self.solve(target, sample(), sample())
            np.testing.assert_allclose(transform[:2], [12, -7], atol=.08)
            self.assertLess(abs(math.remainder(transform[2] - angle, math.tau)), .01)
            self.assertGreater(overlap, .8)

    def test_repeated_rooms_are_ambiguous(self):
        scan = room()
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            self.solve(np.vstack([scan, scan + [18, 0, 0]]), scan, scan)

    def test_vertical_support_disambiguates_same_footprint_in_both_paths(self):
        from relocalization import register_isolated

        # Same XY outline, but only one room has full-height walls. Repeating
        # returns from the other outline must not count as additional heights.
        outline = room()
        walls = np.vstack([outline * [1, 1, 0] + [0, 0, z]
                           for z in np.linspace(-1.3, 1.3, 27)])
        clutter = np.repeat(outline + [16, 0, 0], 27, axis=0)
        target = np.vstack([walls, clutter])
        angle = .73
        c, s = math.cos(angle), math.sin(angle)
        local = walls.copy()
        local[:, :2] = (local[:, :2] - [4, -3]) @ np.array([[c, -s], [s, c]])
        verify = local + np.random.default_rng(8).normal(0, .005, local.shape)
        for solve in (register, register_isolated):
            transform, _, _ = solve(target, local, verify, threading.Event(), time.monotonic() + 10)
            np.testing.assert_allclose(transform, [4, -3, angle], atol=.06)
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            self.solve(np.vstack([walls, walls + [16, 0, 0]]), local, verify)
        with self.assertRaisesRegex(ValueError, "inconsistent"):
            self.solve(target, local, verify + [5, 0, 0])

    def test_sparse_verification_uses_common_planar_features(self):
        outline = room()
        walls = np.vstack([outline * [1, 1, 0] + [0, 0, z]
                           for z in np.linspace(-1.3, 1.3, 27)])
        transform, _, _ = self.solve(walls, walls, outline)
        np.testing.assert_allclose(transform, [0, 0, 0], atol=.04)

    def test_no_support_or_disagreeing_second_frame(self):
        scan = room()
        for points in (scan[:10], scan[:100], scan * np.nan):
            with self.assertRaises(ValueError):
                self.solve(scan, points, scan)
        with self.assertRaisesRegex(ValueError, "inconsistent"):
            self.solve(scan, scan, scan + [5, 0, 0])

    def test_chunked_pcd_checks_budget_and_preserves_preview_stride(self):
        from unittest.mock import Mock

        count = 65539
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "large.pcd"
            header = f"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS {count}\nDATA ascii\n"
            path.write_text(header + "".join(f"{i} 2 3\n" for i in range(count)))
            np.testing.assert_equal(read_pcd(path, max_points=22000)[:, 0], np.arange(0, count, 3))
            cancel = Mock()
            cancel.is_set.side_effect = [False, False, True]
            with self.assertRaisesRegex(ValueError, "cancelled"):
                read_pcd(path, cancelled=cancel)
            with self.assertRaisesRegex(ValueError, "timed out"):
                read_pcd(path, deadline=time.monotonic() - 1)
            with path.open("a") as f:
                f.write("1 2 3\n")
            with self.assertRaisesRegex(ValueError, "extra PCD rows"):
                read_pcd(path)

    def test_binary_and_truncated_pcd(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "map.pcd"
            data = b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 1\nDATA binary\n"
            path.write_bytes(data + struct.pack("<fff", 1, 2, 3))
            np.testing.assert_equal(read_pcd(path), [[1, 2, 3]])
            path.write_bytes(data)
            with self.assertRaises(ValueError):
                read_pcd(path)


class SpatialTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.cfg = {"db_path": tmp.name + "/mapping.db", "map_save_dir": tmp.name,
                    "nav_loop_interval_s": .01}
        self.ros = FakeRos()
        self.loco = SimulatedLocomotion(None, advance_pose=False)
        self.s = device.ControlledSpatialPlugin(self.cfg, "test", self.ros, self.loco)
        self.addCleanup(self.s.stop)
        self.action = self.s.dispatch
        self.target = room()
        self.assertEqual(self.s._save_map("hall", self.target)["state"], "saved")
        self.action("load_map", {"map_name": "hall"})
        self.odom(10.)
        # map = R(+90°) odom + (4, 1); odometry starts at (1, 2).
        self.scan = self.target.copy()
        self.scan[:, 0], self.scan[:, 1] = self.target[:, 1] - 1, 4 - self.target[:, 0]

    def odom(self, stamp, x=1., frame="odom"):
        self.s._on_odometry(odometry_message(x=x, y=2., stamp=stamp, frame_id=frame))

    def finish_relocalization(self, expected="completed"):
        notify = NotifyRecorder()
        with patch.object(device, "_notify_acp_completion", notify):
            accepted = self.action("relocalize", {})
            self.assertEqual(accepted.get("status"), "relocalizing", accepted)
            self.assertTrue(notify.event.wait(24))
            self.s._nav_thread.join(1)
        self.assertEqual(len(notify.calls), 1)
        tool, action_id, status, result, _ = notify.calls[0]
        self.assertEqual((tool, action_id), ("controlled_spatial", accepted["action_id"]))
        self.assertEqual(status, expected, result)
        self.assertFalse(self.s.nav_active())
        return result

    def localize(self, scan=None, expected="completed"):
        if scan is None:
            scan = self.scan
        subscribe = self.s._node.create_subscription
        done = threading.Event()

        # Registration can outlast the 1 s pose lease on emulated ARM. A stationary
        # Odin2 still publishes throughout matching. Keep the real timeout checks.
        def stationary_odometry():
            while not done.wait(.05):
                self.odom(self.s._odom_stamp + .05)

        stream = threading.Thread(target=stationary_odometry)

        def emit(*args, **kwargs):
            sub = subscribe(*args, **kwargs)
            self.odom(10.1)
            for stamp, frame in [(9., "odom"), (10.03, "other"), (10.05, "odom"),
                                 (10.05, "odom"), (10.1, "odom")]:
                sub.callback(cloud(scan if frame == "odom" and stamp > 10 else self.target, stamp, frame))
            stream.start()
            return sub

        try:
            with patch.object(self.s._node, "create_subscription", emit):
                result = self.finish_relocalization(expected)
        finally:
            done.set()
            if stream.is_alive():
                stream.join()
        self.assertEqual(len(self.s._node.subscriptions), 1)
        return result

    def test_map_pose_is_shared_by_tags_viewer_and_navigation(self):
        self.assertIn("relocalize", self.s.get_tool()["inputSchema"]["x-action-params"])
        goal = {"x": 2., "y": 2., "yaw": math.pi / 2}
        self.assertIn("error", self.action("navigate_to_pose", goal))
        self.assertIn("error", self.action("tag_place", {"name": "wrong"}))
        result = self.localize()
        self.assertEqual(result.get("status"), "relocalized", result)
        self.assertFalse(self.loco.moves)
        self.assertEqual(self.action("get_pose", {})["pose"], result["pose"])
        pose = self.s.pose_for_map("hall")
        self.assertIsNone(self.s.pose_for_map("elsewhere"))
        for k, v in goal.items():
            self.assertAlmostEqual(pose[k], v, delta=.04)
        self.assertAlmostEqual(abs(pose["qz"]), math.sqrt(.5), delta=.01)
        self.action("tag_place", {"name": "dock"})
        self.odom(self.s._odom_stamp + .1, 1.1)
        self.assertAlmostEqual(self.action("get_pose", {})["pose"]["y"], 2.1, delta=.04)
        self.assertAlmostEqual(self.action("list_tags", {})["tags"][0]["distance"], .1, delta=.01)
        notify = NotifyRecorder()
        with patch.object(device, "_notify_acp_completion", notify):
            nav = self.action("navigate_to_tag", {"tag_name": "dock"})
            self.assertEqual(nav["status"], "navigating")
            self.assertIn("error", self.action("relocalize", {}))
            for _ in range(10):
                if notify.event.wait(.03):
                    break
                self.odom(self.s._odom_stamp + .03)
            self.assertEqual(notify.statuses(), ["completed"])
            self.assertTrue(all(m["vx"] == m["vyaw"] == 0 for m in self.loco.moves))
        self.action("load_map", {"map_name": "hall"})
        self.assertIn("error", self.action("navigate_to_tag", {"tag_name": "dock"}))
        self.assertNotIn("distance", self.action("list_tags", {})["tags"][0])

    def test_failed_match_never_reuses_prior_alignment(self):
        self.s._map_from_odom = (2., 1., .5)
        self.assertIn("insufficient", self.localize(self.scan[:5], "error")["error"])
        self.assertIn("error", self.action("get_pose", {}))
        self.assertFalse(self.loco.moves)

    def test_discontinuities_require_new_match(self):
        for change in (dict(x=11.), dict(frame="new_odom")):
            self.s._map_from_odom = (1., 0., .5)
            self.odom(self.s._odom_stamp + .1, **change)
            self.assertIsNone(self.s.pose_for_map("hall"))
            self.assertIn("error", self.action("navigate_to_pose", dict(x=0, y=0, yaw=0)))

    def test_cancel_during_capture_prevents_late_install(self):
        subscribed = threading.Event()
        subscribe = self.s._node.create_subscription
        def capture(*args, **kwargs):
            sub = subscribe(*args, **kwargs)
            subscribed.set()
            return sub
        notify = NotifyRecorder()
        with patch.object(self.s._node, "create_subscription", capture), \
                patch.object(device, "_notify_acp_completion", notify):
            accepted = self.action("relocalize", {})
            self.assertTrue(subscribed.wait(2))
            self.assertIn("error", self.action("delete_map", {"map_name": "hall"}))
            self.assertEqual(self.action("stop_nav", {})["action_id"], accepted["action_id"])
            self.assertTrue(notify.event.wait(2))
        self.assertEqual(notify.statuses(accepted["action_id"]), ["cancelled"])
        self.assertEqual(len(self.s._node.subscriptions), 1)
        self.assertIsNone(self.s.pose_for_map("hall"))

    def test_relocalization_holds_navigation_activity_until_cancelled(self):
        started = threading.Event()
        release = threading.Event()
        notify = NotifyRecorder()

        def capture(*args):
            started.set()
            release.wait(2)
            return self.scan, self.scan

        with patch.object(self.s, "_capture_scans", side_effect=capture), \
                patch.object(device, "_notify_acp_completion", notify):
            accepted = self.action("relocalize", {})
            self.assertTrue(started.wait(2))
            self.assertFalse(notify.event.is_set())
            self.assertTrue(self.s.nav_active())
            self.assertIn("error", self.action("relocalize", {}))
            self.assertEqual(self.action("info", {})["navigation"]["state"], "relocalizing")
            self.assertEqual({"state": "canceling", "action_id": accepted["action_id"]},
                             self.action("stop_nav", {}))
            release.set()
            self.assertTrue(notify.event.wait(2))
        self.assertEqual(notify.statuses(), ["cancelled"])
        self.assertFalse(self.s.nav_active())
        self.assertIsNone(self.loco.owner)

    def test_extra_pcd_field_invalidates_old_alignment_without_motion(self):
        self.s._map_from_odom = (1., 0., .5)
        path = Path(self.s._db.get_map("hall")["pcd_path"])
        path.write_bytes(b"FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
                         b"POINTS 1\nDATA ascii\n0 0 0 1\n")
        result = self.finish_relocalization("error")
        self.assertIn("XYZ PCD", result["error"])
        self.assertIsNone(self.s.pose_for_map("hall"))
        self.assertIsNone(self.loco.owner)
        self.assertFalse(self.loco.moves)

    def test_timeout_drops_result_and_acp_budget_covers_short_navigation(self):
        self.s._nav_timeout_s = 1
        completion = self.s.get_tool()["inputSchema"]["x-completion"]
        self.assertEqual(completion["timeout"], 35)
        self.s._RELOCALIZE_TIMEOUT_S = 0
        self.assertIn("timed out", self.finish_relocalization("error")["error"])
        self.assertIsNone(self.loco.owner)

    def test_stale_odom_and_start_failure_reject_without_acp(self):
        notify = NotifyRecorder()
        with patch.object(device, "_notify_acp_completion", notify):
            self.s._pose_ts -= 2
            self.assertIn("error", self.action("relocalize", {}))
            self.assertIsNone(self.loco.owner)
            self.odom(10.1)
            with patch.object(threading.Thread, "start", side_effect=RuntimeError("start failed")):
                self.assertIn("start failed", self.action("relocalize", {})["error"])
            self.assertIsNone(self.loco.owner)
            self.assertFalse(self.s.nav_active())
        self.assertFalse(notify.calls)

    def test_mapping_does_not_apply_odom_twice(self):
        self.action("start_mapping", {"map_name": "other"})
        self.assertIn("error", self.action("relocalize", {}))
        self.odom(11.)
        self.s._on_pointcloud(cloud(self.scan, 11.))
        expected = device.ControlledSpatialPlugin._dedupe_frame_voxels(
            self.scan, self.s._voxel_size
        )[0]
        np.testing.assert_allclose(np.concatenate(self.s._point_chunks), expected, atol=1e-6)
        self.action("cancel_mapping", {})
        self.assertIn("error", self.action("relocalize", {}))

    def test_view_teardown_uses_each_owning_executor_once(self):
        with patch.dict(sys.modules, {"device": device}):
            from controlled_spatial_map import make_plugin
        cfg = dict(self.cfg, cloud_dir=self.cfg["map_save_dir"])
        view = make_plugin(cfg, "robot", self.ros, client=self.s)
        self.addCleanup(view.stop)
        events = []
        def route(label, fn, timeout=2.0):
            events.append(label)
            return fn()
        self.ros.run_on_executor = route
        self.ros.executor_core.remove_node = self.ros.executor_core.nodes.remove
        self.ros.executor_robot.remove_node = self.ros.executor_robot.nodes.remove
        node = view._map_node
        node._pub_node.destroy_node = lambda: events.append("publisher")
        node._sub_node.destroy_node = lambda: events.append("subscriber")
        view.stop()
        node.stop()
        self.assertEqual(events, ["core", "publisher", "robot", "subscriber"])
        self.assertNotIn(node._pub_node, self.ros.executor_core.nodes)
        self.assertNotIn(node._sub_node, self.ros.executor_robot.nodes)

    def test_map_view_payload_uses_the_corrected_pose_only_for_active_map(self):
        with patch.dict(sys.modules, {"device": device}):
            from controlled_spatial_map import make_plugin
        cfg = dict(self.cfg, cloud_dir=self.cfg["map_save_dir"])
        view = make_plugin(cfg, "robot", self.ros, client=self.s)
        self.addCleanup(view.stop)
        self.assertIsNone(view._startup_error)

        def snapshot():
            view._map_node.publish_now(force=True)
            data = bytes(view._map_node._pub.messages[-1].data)
            x, y, yaw, flags, count = struct.unpack_from("<fffBI", data)
            self.assertTrue(flags & 4)
            meta = json.loads(data[17 + 12 * count + 4:])
            self.assertTrue(meta["local_pcd_available"])
            return (x, y, yaw), meta

        self.assertFalse(snapshot()[1]["robot"]["pose_available"])
        self.assertEqual(self.localize()["status"], "relocalized")
        xyz, meta = snapshot()
        np.testing.assert_allclose(xyz, [2., 2., -math.pi / 2], atol=.04)
        self.assertAlmostEqual(meta["robot"]["yaw"], math.pi / 2, delta=.02)
        self.s._save_map("other", self.target + 10)
        self.action("load_map", {"map_name": "other"})
        view._sync_from_db()
        _, meta = snapshot()
        self.assertEqual(meta["active_map"], "other")
        self.assertFalse(meta["robot"]["pose_available"])
        self.assertGreaterEqual(view._map_node._get_render_cloud_points()[:, 0].min(), 10)

    def test_driver_restart_does_not_restore_a_stale_transform(self):
        self.assertEqual(self.localize()["status"], "relocalized")
        restarted = device.ControlledSpatialPlugin(self.cfg, "test", self.ros, self.loco)
        self.addCleanup(restarted.stop)
        restarted._on_odometry(odometry_message(stamp=1.))
        self.assertEqual(restarted._active_map, "hall")
        self.assertIn("error", restarted.dispatch("get_pose", {}))
        self.assertIn("error", restarted.dispatch("navigate_to_pose", dict(x=2, y=2, yaw=0)))

    def test_motion_and_odometry_loss_cancel_inflight_matching(self):
        for fault in ("movement", "stale", "interrupt"):
            def during_fit(*args):
                self.odom(self.s._odom_stamp + .01)
                if fault == "movement":
                    self.odom(10.2, x=1.1)
                    self.odom(10.3)
                elif fault == "stale":
                    self.s._pose_ts -= 2.
                else:
                    self.action("stop_nav", {})
                return (1., 2., 0.), .99, .99
            with patch.object(device, "register_clouds", side_effect=during_fit) as fit:
                with patch.object(self.s, "_capture_scans", return_value=(self.scan, self.scan)):
                    self.finish_relocalization("cancelled" if fault == "interrupt" else "error")
                fit.assert_called_once()
            self.assertIsNone(self.s.pose_for_map("hall"))
            self.assertIsNone(self.loco.owner)
            self.odom(self.s._odom_stamp + .01)

    def test_explicit_body_frame_and_unknown_frame(self):
        expected = self.scan + [1., 2., 0.]
        for frame in ("unknown", "base_link"):
            msg = cloud(self.scan, 10., frame)
            result = self.s._cloud_in_odom(msg, self.s._odom_frames, self.s._current_pose)
            if frame == "unknown":
                self.assertIsNone(result)
            else:
                np.testing.assert_allclose(result, expected, atol=1e-6)

    def test_corrected_pose_drives_forward_then_odom_jump_stops_navigation(self):
        self.assertEqual(self.localize()["status"], "relocalized")
        notify = NotifyRecorder()
        sent = threading.Event()
        step = self.loco.navigation_step
        def forward(*args):
            result = step(*args)
            sent.set()
            return result
        with patch.object(device, "_notify_acp_completion", notify), patch.object(
                self.loco, "navigation_step", forward):
            goal = dict(x=2., y=4., yaw=math.pi/2)
            nav = self.action("navigate_to_pose", goal)
            self.assertTrue(sent.wait(1))
            self.assertGreater(self.loco.moves[0]["vx"], 0)
            self.assertAlmostEqual(self.loco.moves[0]["vyaw"], 0, delta=.02)
            self.odom(self.s._odom_stamp + .1, x=10.)
            self.assertTrue(notify.event.wait(1))
            self.assertEqual(notify.statuses(nav["action_id"]), ["error"])
            self.assertGreater(self.loco.halt_count, 0)
            self.assertIn("error", self.action("navigate_to_pose", goal))

    def test_xyz_layout_respects_padding_and_byte_order(self):
        xyz = self.target[:6]
        msg = cloud(xyz, 10.)
        msg.width, msg.height, msg.row_step = 3, 2, 40
        msg.is_bigendian = True
        msg.data = b"".join(row.astype(">f4").tobytes() + b"pad!" for row in xyz.reshape(2, 3, 3))
        np.testing.assert_allclose(self.s._parse_pointcloud2(msg), xyz, atol=1e-6)
        msg.data = msg.data[:-1]
        self.assertIsNone(self.s._parse_pointcloud2(msg))

    def test_failed_capture_releases_real_loco_without_sending_velocity(self):
        from test_device_contract import CONFIG
        from unittest.mock import Mock

        loco = device.LocomotionPlugin(CONFIG, "test", self.ros,
                                       Mock(current_motion=Mock(return_value=("walk", None))))
        self.s._locomotion = loco
        loco.start()
        self.addCleanup(loco.stop)
        self.assertIn("error", self.localize(self.scan[:5], "error"))
        self.assertFalse(loco._publisher.messages)
        owner = threading.Event()
        self.assertTrue(loco.claim_navigation(owner))
        loco.release_navigation(owner)
