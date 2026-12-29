"""Offline Adam bundle, Navi wiring and DDS sample diagnostics."""

import json
from pathlib import Path
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import yaml

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1])]
with patch.dict(sys.modules, {"numpy": Mock()}):
    import device

from common.control import navi_preview


def state(tick, pitch=0.0, yaw_rate=0.2):
    motors = [SimpleNamespace(q=0.) for _ in range(31)]
    motors[0].q = motors[6].q = pitch
    return SimpleNamespace(
        tick=tick, motor_state=motors,
        imu_state=SimpleNamespace(quaternion=[1., 0., 0., 0.], gyroscope=[0., 0., yaw_rate]),
    )


class AdamNaviTests(unittest.TestCase):
    def setUp(self):
        self.cfg = yaml.safe_load((HERE / "config.yaml").read_text(encoding="utf-8"))
        self.grpc = Mock()
        self.writer = Mock()
        self.receive = []
        self.unsubscribe = Mock()

        def subscribe(topic, callback):
            self.receive.append(callback)
            return self.unsubscribe

        mic = Mock()
        mic.MicPlugin.return_value = SimpleNamespace(get_tool=lambda: {"name": "mic"}, stop=Mock())
        for replacement in (
            patch.dict(sys.modules, {"adam_mic": mic}),
            patch.object(device, "HAS_ROS2", True),
            patch.object(device.Node, "__init__", lambda *_a, **_kw: None),
            patch.object(device.Node, "create_publisher", create=True),
            patch.object(device.Node, "create_timer", create=True),
            patch.object(device.Node, "destroy_node", create=True),
            patch.object(device, "_reliable_qos", return_value=None),
            patch.object(device, "_best_effort_qos", return_value=None),
            patch.object(navi_preview, "ros_subscription", return_value=subscribe),
        ):
            replacement.start()
            self.addCleanup(replacement.stop)

    def bundle(self, ros=True):
        bundle = device.AdamDeviceBundle(
            self.cfg, "adam", Mock(), self.grpc, dds_lowcmd_pub=self.writer,
            dds_hand_pub=self.writer, ros2_enabled=ros,
        )
        self.addCleanup(bundle.close_all)
        return bundle

    def test_packaged_legacy_and_disabled(self):
        def names():
            return {tool["name"] for tool in self.bundle().get_all_tools()}

        manifest = yaml.safe_load((HERE / "driver.yaml").read_text(encoding="utf-8"))
        self.assertEqual({card["name"] for card in manifest["cards"]}, names())
        self.assertIn("loco_servo", names())
        plugins = self.cfg["plugins"]
        del plugins["loco_servo"]
        self.assertIn("loco_servo", names())
        plugins["loco_servo"] = {}
        self.assertIn("loco_servo", names())
        for key in ("loco_servo", "state"):
            plugins[key]["enabled"] = False
            self.assertNotIn("loco_servo", names(), key)
            plugins[key]["enabled"] = True
        self.assertNotIn("loco_servo", self.bundle(ros=False)._tool_map)
        self.assertFalse(self.receive)

    def test_preview_visibility_depends_on_feedback_not_the_loco_actuator(self):
        plugins = self.cfg["plugins"]
        plugins["loco"]["enabled"] = False
        with patch.object(device, "RlLocoPlugin") as loco:
            for mount in ({"enabled": True}, {}, None):
                if mount is None:
                    plugins.pop("loco_servo")
                else:
                    plugins["loco_servo"] = mount
                with self.subTest(mount=mount):
                    tools = {tool["name"] for tool in self.bundle().get_all_tools()}
                    self.assertNotIn("loco", tools)
                    self.assertIn("loco_servo", tools)
                    self.assertIn("motion", tools)  # Independently configured card.
            for mount in ({"enabled": False}, {"enabled": "false"}, None):
                plugins["loco_servo"] = mount
                self.assertNotIn("loco_servo", self.bundle()._tool_map)
            plugins["loco_servo"] = {"enabled": True}
            with patch.object(device.StatePlugin, "motion_feedback", None):
                self.assertNotIn("loco_servo", self.bundle()._tool_map)
            self.assertNotIn("loco_servo", self.bundle(ros=False)._tool_map)
            plugins["state"]["enabled"] = False
            self.assertNotIn("loco_servo", self.bundle()._tool_map)
            loco.assert_not_called()
        self.assertFalse(self.receive or self.grpc.mock_calls or self.writer.mock_calls)

    def test_preview_only_startup_does_not_arm_subscribe_or_write(self):
        for name, plugin in self.cfg["plugins"].items():
            plugin["enabled"] = name in ("state", "loco_servo")
        with patch.object(device, "RlLocoPlugin") as loco, patch.object(device, "BatteryStatusReceiver"):
            bundle = self.bundle()
            bundle.start_all()
            self.assertFalse(self.receive)
            self.assertIn("error", bundle.dispatch("loco", {"action": "move"}))
            self.assertNotIn("motion", bundle._tool_map)
            self.assertEqual(bundle.dispatch("loco_servo", {"action": "info"})["feedback"]["status"], "waiting")
            bundle._tool_map["imu"]._node.update_state(state(7))
            info = self._check_preview_roundtrip(bundle)
            self.assertEqual(info["feedback"]["last_tick"], 7)
            self.assertFalse(info["physical_output"])
            bundle.stop_all()
            loco.assert_not_called()
        self.assertFalse(self.grpc.mock_calls or self.writer.mock_calls)

    def test_without_leg_odometry_only_report_available_imu(self):
        self.cfg["plugins"]["leg_odometry"]["enabled"] = False
        bundle = self.bundle()
        self.assertNotIn("leg_odometry", bundle._tool_map)
        node = bundle._tool_map["imu"]._node
        node.set_active(True)
        node.update_state(state(1))
        feedback = bundle.dispatch("loco_servo", {"action": "info"})["feedback"]
        self.assertIsNone(feedback["linear_source"])
        self.assertIsNone(feedback["vy_m_s"])
        self.assertEqual(feedback["wz_rad_s"], .2)
        self.assertEqual(list(feedback["quaternion_wxyz"]), [1., 0., 0., 0.])

    def test_single_navi_input_never_reaches_an_actuator(self):
        self._check_preview_roundtrip(self.bundle())

    def _check_preview_roundtrip(self, bundle):
        topic = "/actucore/navi/cmd"

        def call(action, **args):
            return bundle.dispatch("loco_servo", dict(action=action, **args))

        for args in ({}, {"input_topics": [topic, "/other"]}, {"input_topic": topic, "dry_run": False}):
            self.assertEqual(call("start", **args)["state"], "error")
        self.assertFalse(self.receive)
        start = call("start", input_topics=[topic])
        self.assertEqual(start["state"], "ready")
        self.assertTrue(start["dry_run"])
        self.assertFalse(start["physical_output"])
        self.assertNotIn("footprint", start["control_interface"])
        self.assertEqual(call("move")["state"], "error")
        now = time.time_ns() // 1_000_000
        frame = dict(schema="motus.control/1", mode="twist", dof=6, seq=1, stamp_ms=now,
                     obs_stamp_ms=now, ttl_ms=300, source="mcp__actucore__navi", priority=50,
                     values=[.2, 0, 0, 0, 0, -.1])
        self.receive[0](json.dumps(frame))
        info = call("info")
        self.assertEqual(info["accepted"], 1, info)
        self.assertGreater(info["preview"][0], 0)
        self.assertFalse(info["feedback"]["dds_reader_available"])
        self.assertIsNone(info["feedback"]["vx_m_s"])
        self.receive[0](json.dumps(frame))
        self.assertEqual(call("info")["dropped"], 1)
        self.assertEqual(call("info")["rejected"], 0)
        self.assertEqual(call("info")["preview"], info["preview"])
        self.receive[0](json.dumps(dict(frame, seq=2, frame_id="map")))
        self.assertEqual(call("info")["rejected"], 1)
        self.assertEqual(call("info")["preview"], [0.] * 6)
        self.assertEqual(call("stop")["state"], "idle")
        self.unsubscribe.assert_called_once_with()
        self.assertFalse(self.grpc.mock_calls)
        self.assertFalse(self.writer.mock_calls)
        return info

    def test_kinematic_snapshot_does_not_drain_odom_and_resets(self):
        bundle = self.bundle()
        node = bundle._tool_map["leg_odometry"]._node
        node.set_active(True)

        def info():
            return bundle.dispatch("loco_servo", {"action": "info"})["feedback"]

        with patch.object(device, "time") as clock:
            clock.monotonic.return_value = clock.time.return_value = 10.
            self.assertEqual(info()["status"], "waiting")
            node.update_state(state(2**32 - 1))
            self.assertIsNone(info()["vx_m_s"])
            clock.monotonic.return_value = clock.time.return_value = 10.02
            node.update_state(state(0, .005, -.35))
            feedback = info()
            self.assertFalse(feedback["accuracy_validated"])
            self.assertEqual(feedback["linear_status"], "estimated")
            self.assertGreater(feedback["vx_m_s"], 0.)
            self.assertAlmostEqual(feedback["vy_m_s"], 0.)
            self.assertEqual(feedback["wz_rad_s"], -.35)
            self.assertIsNone(feedback["sample_age_ms"])
            self.assertEqual(node._leg_odom.build_samples(10.02)[0]["samples"], 2)
            self.assertEqual(info(), feedback)
            clock.monotonic.return_value = 10.521
            self.assertEqual(info()["status"], "stale")
            self.assertIsNone(info()["vx_m_s"])
            self.assertIsNone(info()["wz_rad_s"])
            node.set_active(False)
            self.assertEqual(info()["status"], "inactive")
            node.set_active(True)
            self.assertEqual(info()["status"], "waiting")

    def test_kinematics_does_not_block_dashboard_or_mix_preview_samples(self):
        node = self.bundle()._tool_map["leg_odometry"]._node
        node.set_active(True)
        node._pub_leg_odom_json, node._pub_leg_odom = Mock(), Mock()
        entered, release = threading.Event(), threading.Event()
        update = node._leg_odom.update

        def blocked(*args):
            entered.set()
            if not release.wait(5):
                raise AssertionError("timed out waiting for the reader")
            return update(*args)

        with patch.object(device, "time") as clock, ThreadPoolExecutor(max_workers=1) as pool:
            clock.monotonic.return_value = clock.time.return_value = 10.
            node.update_state(state(10))
            clock.monotonic.return_value = clock.time.return_value = 10.02
            with patch.object(node._leg_odom, "update", side_effect=blocked):
                pending = pool.submit(node.update_state, state(11, .005, -.35))
                try:
                    self.assertTrue(entered.wait(2))
                    self.assertTrue(node._lock.acquire(blocking=False),
                                    "leg kinematics held the dashboard lock")
                    node._lock.release()
                    previous = node.motion_feedback()
                    self.assertEqual((10, .2), (previous["last_tick"], previous["wz_rad_s"]))
                    self.assertIsNone(previous["vx_m_s"])
                    with patch.object(device, "String", SimpleNamespace):
                        node._publish_leg_odom()
                    node._pub_leg_odom_json.publish.assert_called_once()
                    node._pub_leg_odom.publish.assert_called_once()
                finally:
                    release.set()
                pending.result(timeout=2)
            current = node.motion_feedback()
            self.assertEqual((11, -.35), (current["last_tick"], current["wz_rad_s"]))
            self.assertGreater(current["vx_m_s"], 0.)
            first = json.loads(node._pub_leg_odom_json.publish.call_args.args[0].data)
            second = node._leg_odom.build_samples(10.02)[0]
            self.assertEqual([1, 1], [first["samples"], second["samples"]])
            self.assertEqual([10000, 10020], [first["stamp_ms"], second["stamp_ms"]])
            self.assertEqual([.2, -.35], [first["angular_vel_rad_s_z"], second["angular_vel_rad_s_z"]])
            self.assertIsNone(node._leg_odom.build_samples(10.02))

    def test_ingest_wait_never_refreshes_or_reorders_dds_samples(self):
        for scenario in ("delay", "newer", "same_time", "restart", "resume_leg"):
            with self.subTest(scenario=scenario), patch.object(device, "time") as clock:
                node = self.bundle()._tool_map["leg_odometry"]._node
                node.set_active(True)
                clock.monotonic.return_value = clock.time.return_value = 10.
                lock = node._ingest_lock

                @contextmanager
                def queued_once():
                    # Emulate a lock waiter being overtaken before acquisition.
                    node._ingest_lock = lock
                    if scenario != "same_time":
                        clock.monotonic.return_value = clock.time.return_value = 11.
                    if scenario in ("same_time", "newer"):
                        node.update_state(state(12, .005, -.35))
                    elif scenario in ("restart", "resume_leg"):
                        gate = node.set_active if scenario == "restart" else node.set_leg_odom_active
                        gate(False)
                        gate(True)
                    with lock:
                        yield

                node._ingest_lock = queued_once()
                node.update_state(state(11))
                feedback = node.motion_feedback()
                if scenario == "delay":
                    self.assertEqual("stale", feedback["status"])
                    self.assertEqual(10000, feedback["received_at_ms"])
                    self.assertEqual(10000, node._latest_state_at_ms)
                    self.assertIsNone(node._leg_odom.build_samples(11.))
                elif scenario in ("same_time", "newer"):
                    self.assertEqual(12, node._latest_state.tick)
                    self.assertEqual((12, -.35), (feedback["last_tick"], feedback["wz_rad_s"]))
                    self.assertEqual(1, node._leg_odom.build_samples()[0]["samples"])
                else:
                    self.assertIsNone(node._leg_odom.build_samples())
                    node.update_state(state(12, .005, -.35))
                    self.assertEqual(12, node.motion_feedback()["last_tick"])
                    self.assertIsNone(node.motion_feedback()["vx_m_s"])

    def test_pausing_during_ingestion_clears_the_sample_before_restart(self):
        for stop_all in (False, True):
            with self.subTest(stop_all=stop_all), ThreadPoolExecutor(max_workers=2) as pool:
                node = self.bundle()._tool_map["leg_odometry"]._node
                node.set_active(True)
                gate = node.set_active if stop_all else node.set_leg_odom_active
                entered, release, stopping = threading.Event(), threading.Event(), threading.Event()
                update = node._leg_odom.update

                def blocked(*args):
                    entered.set()
                    if not release.wait(5):
                        raise AssertionError("pause did not start")
                    return update(*args)

                def pause():
                    stopping.set()
                    gate(False)

                with patch.object(node._leg_odom, "update", side_effect=blocked):
                    pending = pool.submit(node.update_state, state(21))
                    try:
                        self.assertTrue(entered.wait(2))
                        stopped = pool.submit(pause)
                        self.assertTrue(stopping.wait(2))
                    finally:
                        release.set()
                    pending.result(timeout=2)
                    stopped.result(timeout=2)
                self.assertIsNone(node._leg_odom.build_samples())
                gate(True)
                if stop_all:
                    self.assertEqual("waiting", node.motion_feedback()["status"])
                node.update_state(state(22, .01))
                self.assertIsNone(node.motion_feedback()["vx_m_s"])
                self.assertEqual(1, node._leg_odom.build_samples()[0]["samples"])

    def test_without_a_tick_both_legacy_odometry_streams_keep_integrating(self):
        node = self.bundle()._tool_map["leg_odometry"]._node
        node.set_active(True)
        reference = device.AdamLegOdometry()
        with patch.object(device, "time") as clock:
            for index in range(4):
                now = 10. + .02 * index
                clock.monotonic.return_value = clock.time.return_value = now
                packet = state(None, pitch=.005 * index)
                del packet.tick
                node.update_state(packet)
                reference.update([m.q for m in packet.motor_state[:12]], (1., 0., 0., 0.),
                                 (0., 0., .2), now, int(now * 1000))
                snap = node.motion_feedback()
                self.assertEqual(snap["status"], "missing_tick")
                for axis in ("vx_m_s", "vy_m_s", "wz_rad_s"):
                    self.assertIsNone(snap[axis])
        expected = reference.build_samples()
        self.assertEqual(expected[0]["samples"], 4)
        self.assertGreater(expected[0]["pose_m_x"], 0)
        self.assertEqual(node._leg_odom.build_samples(), expected)

    def test_repeated_or_invalid_tick_cannot_manufacture_zero_speed(self):
        node = self.bundle()._tool_map["leg_odometry"]._node
        node.set_active(True)
        reference = device.AdamLegOdometry()
        with patch.object(device, "time") as clock:
            def feed(tick, index):
                now = 10. + .02 * index
                clock.monotonic.return_value = clock.time.return_value = now
                packet = state(tick, pitch=.005 if tick == 17 else .005 * index)
                node.update_state(packet)
                reference.update([m.q for m in packet.motor_state[:12]], (1., 0., 0., 0.),
                                 (0., 0., .2), now, int(now * 1000))
                return node.motion_feedback()

            feed(16, 0)
            last = feed(17, 1)
            self.assertGreater(last["vx_m_s"], 0.)
            self.assertEqual(node._leg_odom.build_samples(), reference.build_samples())
            for index, (tick, reason) in enumerate((
                    (17, "duplicate_tick"), (16, "out_of_order_tick"), (True, "invalid_tick"),
                    (2**32, "invalid_tick"), (None, "missing_tick")), start=2):
                snap = feed(tick, index)
                self.assertEqual(snap["last_tick"], 17)
                self.assertEqual(snap["received_at_ms"], last["received_at_ms"])
                self.assertEqual(snap["status"], reason)
                for axis in ("vx_m_s", "vy_m_s", "wz_rad_s"):
                    self.assertIsNone(snap[axis])
                self.assertEqual(node._leg_odom.build_samples(), reference.build_samples())
            self.assertIsNone(feed(18, 7)["vx_m_s"])
            self.assertGreater(feed(19, 8)["vx_m_s"], 0.)
            self.assertEqual(node._leg_odom.build_samples(), reference.build_samples())
            with patch.object(node._leg_odom, "update", return_value=False):
                node.update_state(state(20))
                self.assertIsNone(node.motion_feedback()["vx_m_s"])
                self.assertIsNone(node.motion_feedback()["vy_m_s"])

    def test_fixed_float_arrays_match_the_odometer_and_preserve_tick_order(self):
        import ctypes

        class Motor(ctypes.Structure):
            _fields_ = [("q", ctypes.c_float)]

        node = self.bundle()._tool_map["leg_odometry"]._node
        node.set_active(True)
        with patch.object(device, "time") as clock:
            for index, tick in enumerate((10, 11, 9)):
                clock.monotonic.return_value = clock.time.return_value = 10. + .02 * index
                packet = state(tick, pitch=.005 * index)
                packet.motor_state = (Motor * 31)(*(Motor(m.q) for m in packet.motor_state))
                packet.imu_state.quaternion = (ctypes.c_float * 4)(1., 0., 0., 0.)
                packet.imu_state.gyroscope = (ctypes.c_float * 3)(0., 0., -.25)
                node.update_state(packet)
                data = node.motion_feedback()
                json.dumps(data, allow_nan=False)
                if index == 1:
                    planar = node._leg_odom.latest_planar()
                    self.assertGreater(planar[0], 0.)
                    self.assertEqual((data["vx_m_s"], data["vy_m_s"]), planar)
                    self.assertEqual(data["wz_rad_s"], -.25)
                    self.assertEqual(data["quaternion_wxyz"], (1., 0., 0., 0.))
            self.assertEqual(data["status"], "out_of_order_tick")
            self.assertTrue(all(data[k] is None for k in ("vx_m_s", "vy_m_s", "wz_rad_s")))
        self.assertFalse(self.writer.mock_calls or self.grpc.mock_calls)

    def test_preview_reads_only_fixed_indices_and_never_coerces_malformed_arrays(self):
        class Indexed:
            def __init__(self, values, size):
                self.values, self.size = values, size

            def __len__(self):
                return self.size

            def __getitem__(self, index):
                if type(index) is not int or not 0 <= index < len(self.values):
                    raise AssertionError("unexpected slice or extra read")
                return self.values[index]

            def __iter__(self):
                raise AssertionError("unbounded iteration")

        feedback = device.AdamFeedback()
        packet = state(1)
        packet.motor_state = Indexed(packet.motor_state[:12], 1000000)
        packet.imu_state.quaternion = Indexed([1., 0., 0., 0.], 4)
        packet.imu_state.gyroscope = Indexed([0., 0., .25], 3)

        def read():
            packet.tick += 1
            feedback.update(packet, 1., 1000, odom_enabled=True, planar=(.1, .2))
            return feedback.snapshot(1., active=True)

        self.assertIsNone(read()["vx_m_s"])
        self.assertEqual(read()["vx_m_s"], .1)
        for invalid in ("123", b"123", {0: 0, 1: 0, 2: 1}, {0, 1, 2}, iter([0, 0, 1]),
                        [0, 0], [0, 0, 1, 2], [0, 0, True], [0, 0, ".25"], [0, 0, [.25]],
                        [0, 0, float("inf")], [0, 0, float("nan")]):
            packet.imu_state.gyroscope = invalid
            self.assertEqual(read()["wz_status"], "invalid_gyro")
        packet.imu_state.gyroscope = (0, 0, .25)
        for invalid in (dict(enumerate(state(1).motor_state)), state(1).motor_state[:11],
                        [SimpleNamespace(q=True)] * 12, [SimpleNamespace(q=[1.])] * 12):
            packet.motor_state = invalid
            data = read()
            self.assertEqual(data["linear_status"], "invalid_leg_angles")
            self.assertIsNone(data["vx_m_s"])
            self.assertEqual(data["wz_rad_s"], .25)

    def test_axes_remain_independent_when_imu_or_legs_degrade(self):
        node = self.bundle()._tool_map["leg_odometry"]._node
        node.set_active(True)
        packet = state(1, yaw_rate=float("nan"))
        node.update_state(packet)
        self.assertIsNone(node.motion_feedback()["wz_rad_s"])
        packet = state(2)
        packet.imu_state.quaternion = [0.] * 4
        node.update_state(packet)
        self.assertEqual(node.motion_feedback()["linear_status"], "invalid_quaternion")
        self.assertIsNone(node.motion_feedback()["quaternion_wxyz"])
        packet = state(3)
        packet.motor_state[0].q = float("inf")
        node.update_state(packet)
        self.assertEqual(node.motion_feedback()["linear_status"], "invalid_leg_angles")
        self.assertEqual(node.motion_feedback()["wz_rad_s"], .2)
        packet = state(4)
        packet.motor_state = True
        packet.imu_state.gyroscope = [0, 0, 10**500]
        node.update_state(packet)
        self.assertEqual(node.motion_feedback()["linear_status"], "invalid_leg_angles")
        self.assertEqual(node.motion_feedback()["wz_status"], "invalid_gyro")
        node.set_leg_odom_active(False)
        node.update_state(state(5, yaw_rate=.4))
        self.assertIsNone(node.motion_feedback()["vx_m_s"])
        self.assertEqual(node.motion_feedback()["wz_rad_s"], .4)
        json.dumps(node.motion_feedback(), allow_nan=False)
