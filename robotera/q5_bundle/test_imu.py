"""Offline contract and regression tests for the Q5 read-only RealSense camera IMU card."""

from __future__ import annotations

import io
import json
import os
from pathlib import Path
import shlex
import tempfile
import threading
import unittest
from unittest import mock

import yaml

import imu
import q5_bus_bridge
import q5_sdk_client
import q5_ssh


def _make_imu_msg(*, frame_id="", sec=100, nanosec=500_000_000, accel=None, gyro=None):
    stamp = type("Stamp", (), {"sec": sec, "nanosec": nanosec})()
    header = type("Header", (), {"stamp": stamp, "frame_id": frame_id})()
    attrs = {"header": header}
    if accel is not None:
        attrs["linear_acceleration"] = type("Vec3", (), {"x": accel[0], "y": accel[1], "z": accel[2]})()
    if gyro is not None:
        attrs["angular_velocity"] = type("Vec3", (), {"x": gyro[0], "y": gyro[1], "z": gyro[2]})()
    return type("Imu", (), attrs)()


class Q5CameraImuTests(unittest.TestCase):
    def test_distinct_accel_and_gyro_frames_are_preserved_without_mixing(self):
        client = q5_sdk_client.Q5SdkClient()
        client._on_imu_accel(_make_imu_msg(
            frame_id="camera_accel_optical_frame",
            sec=100, nanosec=100_000_000,
            accel=(0.12, -9.78, 0.34),
        ))
        client._on_imu_gyro(_make_imu_msg(
            frame_id="camera_gyro_optical_frame",
            sec=100, nanosec=250_000_000,
            gyro=(0.01, -0.02, 0.03),
        ))

        snap = client.sensor_snapshot("imu")
        self.assertNotIn("linear_acceleration", snap)
        self.assertNotIn("angular_velocity", snap)
        data = imu.build(snap)

        self.assertTrue(data["available"])
        self.assertTrue(data["fresh"])
        self.assertFalse(data["stale"])
        self.assertIsNone(data["frame_id"])
        self.assertEqual(data["accel_frame_id"], "camera_accel_optical_frame")
        self.assertEqual(data["gyro_frame_id"], "camera_gyro_optical_frame")
        self.assertEqual(data["streams"]["linear_acceleration"]["frame_id"], "camera_accel_optical_frame")
        self.assertEqual(data["streams"]["linear_acceleration"]["message_timestamp_ms"], 100100)
        self.assertEqual(data["streams"]["angular_velocity"]["frame_id"], "camera_gyro_optical_frame")
        self.assertEqual(data["streams"]["angular_velocity"]["message_timestamp_ms"], 100250)
        self.assertEqual(data["linear_acceleration_m_s2"], [0.12, -9.78, 0.34])
        self.assertEqual(data["angular_velocity_rad_s"], [0.01, -0.02, 0.03])
        self.assertEqual(data["source_topics"], [
            "/camera/camera/accel/sample",
            "/camera/camera/gyro/sample",
        ])
        self.assertNotIn("source_topic", data)
        self.assertIsNone(data["orientation_xyzw"])
        self.assertIsNone(data["euler_rpy_rad"])
        self.assertNotIn("message", data)
        json.dumps(data, allow_nan=False)

    def test_shared_frame_id_is_exposed_when_both_vectors_match(self):
        client = q5_sdk_client.Q5SdkClient()
        client._on_imu_accel(_make_imu_msg(frame_id="camera_imu_optical_frame", accel=(0.0, -9.8, 0.0)))
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_imu_optical_frame", gyro=(0.0, 0.0, 0.0)))

        data = imu.build(client.sensor_snapshot("imu"))
        self.assertTrue(data["fresh"])
        self.assertEqual(data["frame_id"], "camera_imu_optical_frame")

    def test_partial_single_vector_keeps_top_level_fresh_false_and_frame_id_none(self):
        client = q5_sdk_client.Q5SdkClient()
        client._on_imu_gyro(_make_imu_msg(
            frame_id="camera_gyro_optical_frame",
            gyro=(0.01, -0.02, 0.03),
        ))

        snap = client.sensor_snapshot("imu")
        self.assertTrue(snap["available"])
        self.assertFalse(snap["fresh"])
        self.assertFalse(snap["stale"])

        data = imu.build(snap)
        self.assertTrue(data["available"])
        self.assertFalse(data["fresh"])
        self.assertFalse(data["stale"])
        self.assertIsNone(data["frame_id"])
        self.assertIsNone(data["accel_frame_id"])
        self.assertEqual(data["gyro_frame_id"], "camera_gyro_optical_frame")
        self.assertIsNone(data["linear_acceleration_m_s2"])
        self.assertEqual(data["angular_velocity_rad_s"], [0.01, -0.02, 0.03])
        self.assertTrue(data["streams"]["angular_velocity"]["fresh"])
        self.assertFalse(data["streams"]["linear_acceleration"]["available"])
        self.assertIn("等待加速度计", data["message"])
        json.dumps(data, allow_nan=False)

    def test_independent_stream_ages_and_expiry_via_monotonic_clock(self):
        now = [100.0]
        wall = [1700000000.0]
        client = q5_sdk_client.Q5SdkClient()
        with mock.patch("q5_sdk_client.time.monotonic", side_effect=lambda: now[0]), \
                mock.patch("q5_sdk_client.time.time", side_effect=lambda: wall[0]):
            client._on_imu_accel(_make_imu_msg(
                frame_id="camera_accel_optical_frame",
                accel=(0.1, -9.8, 0.2),
            ))
            now[0] = 100.5
            wall[0] = 1700000000.5
            client._on_imu_gyro(_make_imu_msg(
                frame_id="camera_gyro_optical_frame",
                gyro=(0.01, 0.02, 0.03),
            ))
            now[0] = 100.75
            wall[0] = 1700000000.75

            live_snap = client.sensor_snapshot("imu")
            self.assertTrue(live_snap["fresh"])
            self.assertEqual(live_snap["streams"]["linear_acceleration"]["age_ms"], 750)
            self.assertEqual(live_snap["streams"]["angular_velocity"]["age_ms"], 250)
            self.assertEqual(live_snap["age_ms"], 750)
            # Top-level received_at_ms must match the oldest stream that produced age_ms.
            self.assertEqual(live_snap["received_at_ms"], 1700000000000)

            # Advance past IMU_STALE_THRESHOLD_MS for accel while gyro keeps updating.
            delta_s = (q5_sdk_client.IMU_STALE_THRESHOLD_MS / 1000.0) + 0.5
            now[0] = 100.0 + delta_s
            wall[0] = 1700000000.0 + delta_s
            client._on_imu_gyro(_make_imu_msg(
                frame_id="camera_gyro_optical_frame",
                gyro=(0.04, 0.05, 0.06),
            ))

            snap = client.sensor_snapshot("imu")
            data = imu.build(snap)

        self.assertTrue(snap["available"])
        self.assertFalse(snap["fresh"])
        self.assertTrue(snap["stale"])
        self.assertEqual(snap["received_at_ms"], 1700000000000)
        self.assertEqual(data["received_at_ms"], 1700000000000)
        self.assertTrue(data["available"])
        self.assertFalse(data["fresh"])
        self.assertTrue(data["stale"])
        self.assertIsNone(data["frame_id"])
        self.assertFalse(data["streams"]["linear_acceleration"]["fresh"])
        self.assertTrue(data["streams"]["linear_acceleration"]["stale"])
        self.assertIsNone(data["linear_acceleration_m_s2"])
        self.assertTrue(data["streams"]["angular_velocity"]["fresh"])
        self.assertFalse(data["streams"]["angular_velocity"]["stale"])
        self.assertEqual(data["streams"]["angular_velocity"]["age_ms"], 0)
        self.assertEqual(data["angular_velocity_rad_s"], [0.04, 0.05, 0.06])
        self.assertIsNone(data["orientation_xyzw"])
        self.assertIsNone(data["euler_rpy_rad"])
        self.assertIn("linear_acceleration", data["message"])
        json.dumps(data, allow_nan=False)

    def test_empty_and_non_finite_vectors_are_rejected_at_client_source(self):
        client = q5_sdk_client.Q5SdkClient()
        empty = imu.build(client.sensor_snapshot("imu"))
        self.assertFalse(empty["available"])
        self.assertFalse(empty["fresh"])
        self.assertIsNone(empty["linear_acceleration_m_s2"])
        self.assertIsNone(empty["angular_velocity_rad_s"])
        self.assertIsNone(empty["orientation_xyzw"])
        self.assertIsNone(empty["euler_rpy_rad"])
        self.assertIn("未收到相机 IMU 消息", empty["message"])

        client._on_imu_accel(_make_imu_msg(frame_id="camera_accel_optical_frame", accel=(0.0, -9.8, 0.0)))
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(float("nan"), 0.0, 0.0)))
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(0.0, float("inf"), 0.0)))

        snap = client.sensor_snapshot("imu")
        # Client verdict itself must reject non-finite vectors and match imu.build().
        self.assertTrue(snap["available"])
        self.assertFalse(snap["fresh"])
        self.assertFalse(snap["streams"]["angular_velocity"]["available"])
        self.assertFalse(snap["streams"]["angular_velocity"]["fresh"])
        self.assertIsNone(snap["streams"]["angular_velocity"]["value"])

        data = imu.build(snap)
        self.assertEqual(data["available"], snap["available"])
        self.assertEqual(data["fresh"], snap["fresh"])
        self.assertEqual(data["linear_acceleration_m_s2"], [0.0, -9.8, 0.0])
        self.assertIsNone(data["angular_velocity_rad_s"])
        json.dumps(data, allow_nan=False)

        # A valid stream that later emits NaN must immediately stop reporting the old vector as fresh.
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(0.01, 0.02, 0.03)))
        self.assertTrue(client.sensor_snapshot("imu")["fresh"])
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(float("nan"), 0.0, 0.0)))
        after_nan = client.sensor_snapshot("imu")
        self.assertFalse(after_nan["fresh"])
        self.assertFalse(after_nan["streams"]["angular_velocity"]["fresh"])
        self.assertIsNone(after_nan["streams"]["angular_velocity"]["value"])
        after_nan_data = imu.build(after_nan)
        self.assertFalse(after_nan_data["fresh"])
        self.assertIsNone(after_nan_data["angular_velocity_rad_s"])
        json.dumps(after_nan_data, allow_nan=False)

    def test_build_rejects_malformed_or_non_fresh_vectors(self):
        snap = {
            "available": True,
            "fresh": True,
            "stale": False,
            "age_ms": 0,
            "received_at_ms": 1,
            "streams": {
                "linear_acceleration": {
                    "available": True, "fresh": True, "stale": False, "age_ms": 0,
                    "value": {"x": "bad", "y": 1.0, "z": 2.0},
                },
                "angular_velocity": {
                    "available": True, "fresh": False, "stale": True, "age_ms": 9000,
                    "value": {"x": float("nan"), "y": 0.0, "z": 0.0},
                },
            },
        }
        data = imu.build(snap)
        self.assertIsNone(data["linear_acceleration_m_s2"])
        self.assertIsNone(data["angular_velocity_rad_s"])
        json.dumps(data, allow_nan=False)

        snap["streams"]["angular_velocity"].update(
            {"fresh": True, "stale": False, "value": {"x": 1.0, "y": float("inf"), "z": 0.0}})
        data = imu.build(snap)
        self.assertIsNone(data["angular_velocity_rad_s"])
        self.assertIn("无效", data["message"])
        json.dumps(data, allow_nan=False)

    def test_tick_swallows_publish_errors(self):
        client = q5_sdk_client.Q5SdkClient()
        plugin = imu.make_plugin({}, "q5_host", None, client)

        class _Pub:
            def __init__(self):
                self.sent = []
                self.fail = False

            def publish(self, msg):
                if self.fail:
                    raise RuntimeError("publisher invalidated")
                self.sent.append(msg.data)

        class _Msg:
            data = ""

        pub = _Pub()
        plugin._pub = pub
        with mock.patch.object(imu, "String", create=True, side_effect=lambda: _Msg()), \
                mock.patch("builtins.print") as log:
            plugin._tick()
            self.assertEqual(len(pub.sent), 1)

            # Exceptions from _pub.publish() must not escape the timer callback, and logs are throttled.
            pub.fail = True
            for _ in range(105):
                plugin._tick()
            self.assertEqual(len(pub.sent), 1)
            self.assertEqual(log.call_count, 2)  # logged on errors #1 and #100 only

            # A successful publish resets the failure streak so a later error logs again.
            pub.fail = False
            plugin._tick()
            self.assertEqual(len(pub.sent), 2)

            plugin._client = None  # makes _data() raise inside the timer callback
            plugin._tick()
            self.assertEqual(len(pub.sent), 2)
            self.assertEqual(log.call_count, 3)

    def test_plugin_lifecycle_and_bus_bridge_registration(self):
        client = q5_sdk_client.Q5SdkClient()
        client._on_imu_accel(_make_imu_msg(frame_id="camera_accel_optical_frame", accel=(0.0, -9.8, 0.0)))
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(0.0, 0.0, 0.0)))

        plugin = imu.make_plugin({}, "q5_host", None, client)
        tool = plugin.get_tool()

        self.assertEqual(tool["name"], "imu")
        self.assertEqual(tool["type"], "sensor")
        self.assertEqual(tool["inputSchema"]["properties"]["action"]["enum"], ["info", "start", "stop"])
        self.assertNotIn("ssh_host", tool["inputSchema"]["properties"])
        self.assertNotIn("x-action-params", tool["inputSchema"])
        self.assertEqual(tool["topic_out"], [{"topic": "/q5_host/q5/imu", "format": "data/json"}])
        self.assertEqual(q5_bus_bridge.select_sensor_tools([tool]), {"imu": ["/q5_host/q5/imu"]})
        self.assertEqual(
            imu.HZ,
            q5_bus_bridge.DEFAULT_POLL_HZ,
            "imu.HZ must match q5_bus_bridge.DEFAULT_POLL_HZ",
        )

        # Always-on sensor: start/stop are lifecycle no-ops and keep info live for q5_bus_bridge.
        self.assertEqual(plugin.dispatch("start", {}), {"state": "running"})
        self.assertEqual(plugin.dispatch("stop", {}), {"state": "idle"})
        info = plugin.dispatch("info", {})
        self.assertEqual(info["state"], "running")
        self.assertTrue(info["data"]["fresh"])
        self.assertEqual(info["data"]["linear_acceleration_m_s2"], [0.0, -9.8, 0.0])
        self.assertIsNone(plugin.dispatch("read", {}))
        self.assertIsNone(plugin.dispatch("get", {}))
        self.assertIsNone(plugin.dispatch("imu", {}))
        self.assertIsNone(plugin.dispatch("unknown", {}))

    def test_hybrid_merge_prefers_ros_and_fills_missing_or_stale_vector_from_iio(self):
        client = q5_sdk_client.Q5SdkClient()
        reader = imu._RemoteIioReader(
            {"ssh_host": "192.168.8.100", "ssh_port": 2222, "ssh_user": "developer", "ssh_pass": "developer"},
            10.0,
        )
        self.addCleanup(reader.stop)
        now = [200.0]
        wall = [1700000100.0]
        with mock.patch("q5_sdk_client.time.monotonic", side_effect=lambda: now[0]), \
                mock.patch("q5_sdk_client.time.time", side_effect=lambda: wall[0]), \
                mock.patch("imu.time.monotonic", side_effect=lambda: now[0]), \
                mock.patch("imu.time.time", side_effect=lambda: wall[0]):
            # Fresh ROS accel + live IIO gyro
            client._on_imu_accel(_make_imu_msg(
                frame_id="camera_accel_optical_frame",
                accel=(0.1, -9.8, 0.2),
            ))
            self.assertTrue(reader.ingest_line(json.dumps({
                "ts_ms": 1700000100000,
                "accel": [1.0, 2.0, 3.0],
                "gyro": [0.01, -0.02, 0.03],
            })))

            data = imu.build(imu.merge_snapshots(client.sensor_snapshot("imu"), reader.snapshot()))
            self.assertTrue(data["available"])
            self.assertTrue(data["fresh"])
            self.assertFalse(data["stale"])
            self.assertIsNone(data["frame_id"])
            self.assertEqual(data["accel_frame_id"], "camera_accel_optical_frame")
            self.assertIsNone(data["gyro_frame_id"])
            self.assertEqual(data["linear_acceleration_m_s2"], [0.1, -9.8, 0.2])
            self.assertEqual(data["angular_velocity_rad_s"], [0.01, -0.02, 0.03])
            self.assertEqual(data["source_topics"], [
                "/camera/camera/accel/sample",
                "ssh-iio://gyro_3d",
            ])

            # Advance past stale threshold for ROS accel while ROS gyro and IIO accel are fresh.
            now[0] = 200.0 + (q5_sdk_client.IMU_STALE_THRESHOLD_MS / 1000.0) + 0.5
            wall[0] = 1700000100.0 + (q5_sdk_client.IMU_STALE_THRESHOLD_MS / 1000.0) + 0.5
            client._on_imu_gyro(_make_imu_msg(
                frame_id="camera_gyro_optical_frame",
                gyro=(0.04, 0.05, 0.06),
            ))
            self.assertTrue(reader.ingest_line(json.dumps({
                "ts_ms": 1700000101500,
                "accel": [-0.1, -9.3, 2.2],
                "gyro": [9.0, 9.0, 9.0],
            })))

            data2 = imu.build(imu.merge_snapshots(client.sensor_snapshot("imu"), reader.snapshot()))
            self.assertTrue(data2["fresh"])
            self.assertFalse(data2["stale"])
            self.assertIsNone(data2["frame_id"])
            self.assertEqual(data2["linear_acceleration_m_s2"], [-0.1, -9.3, 2.2])
            self.assertEqual(data2["angular_velocity_rad_s"], [0.04, 0.05, 0.06])
            self.assertEqual(data2["source_topics"], [
                "ssh-iio://accel_3d",
                "/camera/camera/gyro/sample",
            ])
            json.dumps(data2, allow_nan=False)

    def test_pure_iio_snapshot_and_staleness(self):
        client = q5_sdk_client.Q5SdkClient()
        reader = imu._RemoteIioReader(
            {"ssh_host": "192.168.8.100", "ssh_port": 2222, "ssh_user": "developer", "ssh_pass": "developer"},
            10.0,
        )
        self.addCleanup(reader.stop)
        now = [50.0]
        wall = [1700000200.0]
        with mock.patch("imu.time.monotonic", side_effect=lambda: now[0]), \
                mock.patch("imu.time.time", side_effect=lambda: wall[0]):
            self.assertTrue(reader.ingest_line(json.dumps({
                "ts_ms": 1700000200000,
                "accel": [-0.11, -9.35, 2.29],
                "gyro": [0.0017, 0.0, 0.0035],
            })))
            live = imu.build(imu.merge_snapshots(client.sensor_snapshot("imu"), reader.snapshot()))
            self.assertTrue(live["available"])
            self.assertTrue(live["fresh"])
            self.assertFalse(live["stale"])
            self.assertIsNone(live["frame_id"])
            self.assertIsNone(live["orientation_xyzw"])
            self.assertIsNone(live["euler_rpy_rad"])
            self.assertEqual(live["source_topics"], ["ssh-iio://accel_3d", "ssh-iio://gyro_3d"])
            self.assertEqual(live["linear_acceleration_m_s2"], [-0.11, -9.35, 2.29])
            self.assertEqual(live["angular_velocity_rad_s"], [0.0017, 0.0, 0.0035])

            now[0] = 50.0 + (q5_sdk_client.IMU_STALE_THRESHOLD_MS / 1000.0) + 0.5
            wall[0] = 1700000200.0 + (q5_sdk_client.IMU_STALE_THRESHOLD_MS / 1000.0) + 0.5
            stale = imu.build(imu.merge_snapshots(client.sensor_snapshot("imu"), reader.snapshot()))
            self.assertTrue(stale["available"])
            self.assertFalse(stale["fresh"])
            self.assertTrue(stale["stale"])
            self.assertIsNone(stale["linear_acceleration_m_s2"])
            self.assertIsNone(stale["angular_velocity_rad_s"])

            # Non-finite update immediately invalidates previously cached vector.
            self.assertTrue(reader.ingest_line(json.dumps({
                "ts_ms": 1700000201500,
                "accel": [0.0, -9.8, 0.0],
                "gyro": [0.0, 0.0, 0.0],
            })))
            self.assertTrue(reader.snapshot()["fresh"])
            reader.ingest_line('{"ts_ms": 1700000201600, "accel": [NaN, 0, 0], "gyro": [0.0, 0.0, 0.0]}')
            self.assertFalse(reader.snapshot()["fresh"])
            self.assertIsNone(reader.snapshot()["streams"]["linear_acceleration"]["value"])

    def test_parse_iio_line_rejects_malformed_and_out_of_range_payloads(self):
        self.assertIsNone(imu._parse_iio_line(""))
        self.assertIsNone(imu._parse_iio_line("not json"))
        self.assertIsNone(imu._parse_iio_line("[]"))
        self.assertIsNone(imu._parse_iio_line('"hello"'))
        self.assertIsNone(imu._parse_iio_line("123"))

        parsed_bad, keys_bad = imu._parse_iio_line(json.dumps({
            "ts_ms": True,
            "accel": [float("nan"), 0.0, 0.0],
            "gyro": [1e9, 0.0, 0.0],
        }))
        self.assertEqual(keys_bad, {"accel", "gyro"})
        self.assertIsNone(parsed_bad["linear_acceleration"])
        self.assertIsNone(parsed_bad["angular_velocity"])
        self.assertIsNone(parsed_bad["message_timestamp_ms"])

        parsed_shape, keys_shape = imu._parse_iio_line(json.dumps({
            "accel": [True, 0.0, 0.0],
            "gyro": [1.0, 2.0],
        }))
        self.assertEqual(keys_shape, {"accel", "gyro"})
        self.assertIsNone(parsed_shape["linear_acceleration"])
        self.assertIsNone(parsed_shape["angular_velocity"])

        parsed_ok, keys_ok = imu._parse_iio_line(json.dumps({
            "ts_ms": 1700000000000,
            "accel": [0.1, -9.8, 0.2],
            "gyro": [0.0, 0.01, -0.01],
        }))
        self.assertEqual(keys_ok, {"accel", "gyro"})
        self.assertEqual(parsed_ok["linear_acceleration"], {"x": 0.1, "y": -9.8, "z": 0.2})
        self.assertEqual(parsed_ok["angular_velocity"], {"x": 0.0, "y": 0.01, "z": -0.01})
        self.assertEqual(parsed_ok["message_timestamp_ms"], 1700000000000)

    def test_ssh_command_validation_and_redaction(self):
        cfg = {
            "ssh_host": "192.168.8.100",
            "ssh_port": 2222,
            "ssh_user": "developer",
            "ssh_pass": "s3cret-pw",
        }
        with mock.patch.dict("os.environ", {}, clear=False):
            os_env = dict(__import__("os").environ)
            os_env.pop(q5_ssh.SSH_KNOWN_HOSTS_ENV, None)
            with mock.patch.dict("os.environ", os_env, clear=True):
                cmd, env = q5_ssh.build_ssh_command(cfg, ["python3", "-", "10.000"])
        self.assertEqual(cmd[:2], ["sshpass", "-e"])
        self.assertNotIn("s3cret-pw", cmd)
        self.assertEqual(env["SSHPASS"], "s3cret-pw")
        self.assertIn("--", cmd)
        self.assertNotIn("BatchMode=no", cmd)
        self.assertIn("StrictHostKeyChecking=accept-new", cmd)
        self.assertEqual(cmd[-3:], ["python3", "-", "10.000"])

        shell_cmd, _ = q5_ssh.build_ssh_command(cfg, [f"bash -lc {shlex.quote('echo hi')}"])
        self.assertEqual(shell_cmd[-1], "bash -lc 'echo hi'")

        with mock.patch.dict("os.environ", {"AGENT_CORE_TOKEN": "top-secret-token", "PATH": os.environ.get("PATH", "")}, clear=True):
            bash_cmd, bash_env = q5_ssh.build_ssh_command(cfg, ["bash", "-s"])
        self.assertEqual(bash_cmd[:2], ["sshpass", "-e"])
        self.assertNotIn("s3cret-pw", bash_cmd)
        self.assertEqual(bash_env["SSHPASS"], "s3cret-pw")
        self.assertNotIn("AGENT_CORE_TOKEN", bash_env)
        self.assertEqual(bash_cmd[-2:], ["bash", "-s"])

        with mock.patch.dict("os.environ", {q5_ssh.SSH_KNOWN_HOSTS_ENV: "/etc/ssh/q5_known_hosts"}):
            strict_cmd, _ = q5_ssh.build_ssh_command(cfg, ["python3", "-", "10.000"])
        self.assertIn("StrictHostKeyChecking=yes", strict_cmd)
        self.assertIn("UserKnownHostsFile=/etc/ssh/q5_known_hosts", strict_cmd)

        self.assertNotIn("s3cret-pw", q5_ssh.redact_secret("auth failed for s3cret-pw", "s3cret-pw"))
        self.assertIn("***", q5_ssh.redact_secret("auth failed for s3cret-pw", "s3cret-pw"))
        escaped = q5_ssh.escape_log_text("\x1b[31merr s3cret-pw\n", "s3cret-pw")
        self.assertNotIn("s3cret-pw", escaped)
        self.assertNotIn("\x1b", escaped)
        self.assertIn("\\x1b[31m", escaped)
        self.assertIn("***", escaped)

        for good_host in ("192.168.8.100", "10.0.0.2", "127.0.0.1", "169.254.1.2"):
            validated = q5_ssh.validate_ssh_config(good_host, 2222, "developer", "s3cret-pw")
            self.assertEqual(validated["ssh_host"], good_host)

        for bad in (
            {**cfg, "ssh_host": "-oProxyCommand=id"},
            {**cfg, "ssh_host": "192.168.8.100 bad"},
            {**cfg, "ssh_host": "8.8.8.8"},
            {**cfg, "ssh_host": "example.com"},
            {**cfg, "ssh_user": "dev;id"},
            {**cfg, "ssh_port": 0},
            {**cfg, "ssh_port": 70000},
            {**cfg, "ssh_port": True},
            {**cfg, "ssh_port": "bad"},
            {**cfg, "ssh_pass": ""},
            {**cfg, "ssh_pass": "bad\npass"},
        ):
            with self.assertRaises(ValueError):
                q5_ssh.validate_ssh_config(bad["ssh_host"], bad["ssh_port"], bad["ssh_user"], bad["ssh_pass"])

    def test_config_schema_env_override_and_lifecycle(self):
        client = q5_sdk_client.Q5SdkClient()
        with mock.patch.dict("os.environ", {
            "Q5_IMU_SSH_HOST": "10.0.0.2",
            "Q5_IMU_SSH_PORT": "2200",
            "Q5_IMU_SSH_USER": "envuser",
            "Q5_IMU_SSH_PASS": "envpass",
        }):
            plugin = imu.make_plugin({"ssh_host": "192.168.8.100"}, "q5_host", None, client)

        self.assertEqual(plugin._ssh_cfg, {
            "ssh_host": "10.0.0.2",
            "ssh_port": 2200,
            "ssh_user": "envuser",
            "ssh_pass": "envpass",
        })
        tool = plugin.get_tool()
        self.assertIs(plugin.get_tool(), tool)
        props = tool["configSchema"]["properties"]
        self.assertEqual(set(props.keys()), {"ssh_host", "ssh_port", "ssh_user", "ssh_pass"})
        for key in ("ssh_host", "ssh_port", "ssh_user", "ssh_pass"):
            self.assertEqual(props[key]["scope"], "shared")
            self.assertNotIn(key, tool["inputSchema"]["properties"])
        self.assertEqual(props["ssh_host"]["default"], "")
        self.assertEqual(props["ssh_user"]["default"], "")
        self.assertEqual(props["ssh_pass"]["format"], "password")
        self.assertNotIn("x-sensitive", props["ssh_pass"])
        self.assertNotIn("default", props["ssh_pass"])
        self.assertEqual(tool["inputSchema"]["properties"]["action"]["enum"], ["info", "start", "stop"])
        self.assertNotIn("x-action-params", tool["inputSchema"])

        started = []
        stopped = []

        class _FakeReader:
            def __init__(self, cfg, hz):
                self.cfg = cfg
                self.hz = hz
                self.alive = False

            def start(self):
                self.alive = True
                started.append(self.cfg["ssh_host"])

            def stop(self):
                self.alive = False
                stopped.append(self.cfg["ssh_host"])

            def snapshot(self):
                return None

        with mock.patch.object(imu, "_RemoteIioReader", _FakeReader):
            plugin = imu.make_plugin({
                "publish_rate_hz": 25.0,
                "ssh_host": "192.168.8.100",
                "ssh_port": 2222,
                "ssh_user": "developer",
                "ssh_pass": "developer",
            }, "q5_host", None, client)
            first_reader = plugin._iio_reader
            self.assertEqual(first_reader.hz, imu.IIO_SAMPLE_HZ)
            self.assertFalse(first_reader.alive)  # __init__ must not spawn SSH

            self.assertEqual(plugin.start(), {"state": "running"})
            self.assertTrue(first_reader.alive)

            # dispatch("stop") is a no-op for always-on sensor.
            self.assertEqual(plugin.dispatch("stop", {}), {"state": "idle"})
            self.assertTrue(first_reader.alive)

            # Invalid config returns error dict and logs without disturbing the running reader.
            with mock.patch("builtins.print") as cfg_log:
                bad_res = plugin.dispatch("config", {"ssh_port": 99999})
                self.assertFalse(bad_res["configured"])
                self.assertIn("error", bad_res)
                self.assertIs(plugin._iio_reader, first_reader)
                self.assertTrue(first_reader.alive)

                # Unchanged endpoint with string port "2222" normalizes cleanly and reuses existing reader.
                same_res = plugin.dispatch("config", {
                    "ssh_host": "192.168.8.100",
                    "ssh_port": "2222",
                    "ssh_user": "developer",
                })
                self.assertTrue(same_res["configured"])
                self.assertEqual(same_res["ssh_port"], 2222)
                self.assertIs(plugin._iio_reader, first_reader)
                self.assertTrue(first_reader.alive)
                self.assertEqual(stopped, [])

                # Changing host, port (even as string), or user without ssh_pass must fail closed to block password exfiltration.
                for redirect in (
                    {"ssh_host": "10.0.0.9"},
                    {"ssh_port": "2229"},
                    {"ssh_user": "attacker"},
                ):
                    redir_res = plugin.dispatch("config", redirect)
                    self.assertFalse(redir_res["configured"])
                    self.assertIn("ssh_pass", redir_res["error"])
                    self.assertIs(plugin._iio_reader, first_reader)
                    self.assertTrue(first_reader.alive)
                    self.assertEqual(plugin._ssh_cfg["ssh_host"], "192.168.8.100")
                    self.assertIn("ssh_pass", plugin.dispatch("info", {})["data"]["config_error"])

            self.assertEqual(cfg_log.call_count, 4)
            for call in cfg_log.call_args_list:
                line = " ".join(str(arg) for arg in call[0])
                self.assertIn("rejected SSH fallback config", line)
                self.assertNotIn("developer", line)

            # Valid config replaces and starts a new reader without echoing ssh_pass.
            res = plugin.dispatch("config", {
                "ssh_host": "192.168.8.101",
                "ssh_port": 2223,
                "ssh_user": "dev2",
                "ssh_pass": "secret2",
            })
            self.assertNotIn("config_error", plugin.dispatch("info", {})["data"])
            self.assertEqual(res, {
                "configured": True,
                "ssh_host": "192.168.8.101",
                "ssh_port": 2223,
                "ssh_user": "dev2",
                "fallback_enabled": True,
            })
            self.assertNotIn("ssh_pass", res)
            self.assertFalse(first_reader.alive)
            second_reader = plugin._iio_reader
            self.assertTrue(second_reader.alive)

            # Empty ssh_host disables fallback cleanly.
            res_off = plugin.dispatch("config", {"ssh_host": ""})
            self.assertEqual(res_off["fallback_enabled"], False)
            self.assertFalse(second_reader.alive)
            self.assertIsNone(plugin._iio_reader)

            # Plugin.stop() shuts down active reader.
            plugin.dispatch("config", {"ssh_host": "192.168.8.102", "ssh_pass": "secret3"})
            third_reader = plugin._iio_reader
            self.assertTrue(third_reader.alive)
            self.assertEqual(plugin.stop(), {"state": "idle"})
            self.assertFalse(third_reader.alive)
            # First reader stayed alive across unchanged config replay (2 starts because early-out calls idempotent start()).
            self.assertEqual(started, ["192.168.8.100", "192.168.8.100", "192.168.8.101", "192.168.8.102"])
            self.assertEqual(stopped, ["192.168.8.100", "192.168.8.101", "192.168.8.102"])

    def test_invalid_initial_ssh_config_disables_fallback_without_dropping_card(self):
        client = q5_sdk_client.Q5SdkClient()
        client._on_imu_accel(_make_imu_msg(frame_id="camera_accel_optical_frame", accel=(0.0, -9.8, 0.0)))
        client._on_imu_gyro(_make_imu_msg(frame_id="camera_gyro_optical_frame", gyro=(0.0, 0.0, 0.0)))

        with mock.patch("builtins.print") as log:
            with mock.patch.dict("os.environ", {"Q5_IMU_SSH_HOST": "192.168.8.100"}, clear=False):
                plugin_env = imu.make_plugin({}, "q5_host", None, client)
            plugin_cfg = imu.make_plugin({"ssh_host": "192.168.8.100", "ssh_port": 99999, "ssh_user": "dev", "ssh_pass": "pw"}, "q5_host", None, client)

        for plugin in (plugin_env, plugin_cfg):
            self.assertIsNone(plugin._iio_reader)
            info = plugin.dispatch("info", {})
            self.assertEqual(info["state"], "running")
            self.assertTrue(info["data"]["fresh"])
            self.assertEqual(info["data"]["linear_acceleration_m_s2"], [0.0, -9.8, 0.0])
            self.assertTrue(info["data"]["config_error"])
        self.assertEqual(log.call_count, 2)

    def test_remote_iio_reader_run_loop_redacts_stderr_backs_off_and_stops_cleanly(self):
        attempts = []
        waits = []
        sample_seen = threading.Event()
        release_second = threading.Event()

        class _FakeProc:
            def __init__(self, idx, stderr_file):
                self.idx = idx
                self.stdin = io.StringIO()
                self.terminated = False
                self._rc = 255 if idx == 1 else None
                if idx == 1:
                    stderr_file.write("\x1b[31mPermission denied for s3cret-pw\n")
                    stderr_file.flush()
                    self.stdout = iter(())
                else:
                    def _gen():
                        yield json.dumps({
                            "ts_ms": 1700000300000,
                            "accel": [0.1, -9.8, 0.2],
                            "gyro": [0.0, 0.01, -0.01],
                        }) + "\n"
                        sample_seen.set()
                        release_second.wait(timeout=2.0)

                    self.stdout = _gen()

            def poll(self):
                return self._rc

            def terminate(self):
                self.terminated = True
                self._rc = -15
                release_second.set()

            def kill(self):
                self.terminated = True
                self._rc = -9
                release_second.set()

            def wait(self, timeout=None):
                del timeout
                return 0 if self._rc is None else self._rc

        def _fake_popen(cmd, **kwargs):
            attempts.append((cmd, kwargs.get("env")))
            return _FakeProc(len(attempts), kwargs["stderr"])

        reader = imu._RemoteIioReader(
            {
                "ssh_host": "192.168.8.100",
                "ssh_port": 2222,
                "ssh_user": "developer",
                "ssh_pass": "s3cret-pw",
            },
            10.0,
            popen_factory=_fake_popen,
        )
        self.addCleanup(reader.stop)

        def _fake_wait(delay):
            waits.append(delay)
            return False

        with mock.patch.object(reader._stop_event, "wait", side_effect=_fake_wait), \
                mock.patch("builtins.print") as log:
            reader.start()
            self.assertTrue(sample_seen.wait(timeout=2.0))
            snap = reader.snapshot()
            reader.stop()

        self.assertEqual(len(attempts), 2)
        self.assertEqual(waits, [2.0])
        self.assertTrue(snap["fresh"])
        self.assertEqual(snap["streams"]["linear_acceleration"]["value"], {"x": 0.1, "y": -9.8, "z": 0.2})
        self.assertEqual(log.call_count, 2)
        logged_fail = " ".join(str(arg) for arg in log.call_args_list[0][0])
        logged_recover = " ".join(str(arg) for arg in log.call_args_list[1][0])
        self.assertNotIn("s3cret-pw", logged_fail)
        self.assertNotIn("\x1b", logged_fail)
        self.assertIn("***", logged_fail)
        self.assertIn("recovered after 1 failure(s)", logged_recover)

    def test_q5_ssh_resolve_known_hosts_modes(self):
        env_no_pin = dict(os.environ)
        env_no_pin.pop(q5_ssh.SSH_KNOWN_HOSTS_ENV, None)
        with mock.patch.dict("os.environ", env_no_pin, clear=True):
            with tempfile.TemporaryDirectory() as tmpdir:
                with mock.patch.object(q5_ssh, "PERSISTENT_DATA_DIR", tmpdir):
                    persisted_path, persisted_strict = q5_ssh.resolve_known_hosts()
                self.assertFalse(persisted_strict)
                self.assertEqual(persisted_path, os.path.join(tmpdir, q5_ssh.PERSISTENT_KNOWN_HOSTS_NAME))

            with mock.patch.object(q5_ssh, "PERSISTENT_DATA_DIR", "/nonexistent-q5-data-dir"):
                kh_path, strict = q5_ssh.resolve_known_hosts()
            self.assertFalse(strict)
            self.assertTrue(kh_path.endswith("known_hosts"))

        with mock.patch.dict("os.environ", {q5_ssh.SSH_KNOWN_HOSTS_ENV: "/etc/ssh/q5_known_hosts"}):
            pinned_path, pinned_strict = q5_ssh.resolve_known_hosts()
        self.assertTrue(pinned_strict)
        self.assertEqual(pinned_path, "/etc/ssh/q5_known_hosts")

    def test_shipped_config_yaml_disables_ssh_fallback_by_default(self):
        cfg_path = Path(__file__).resolve().with_name("config.yaml")
        cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
        imu_cfg = cfg["plugins"]["imu"]
        self.assertTrue(imu_cfg["enabled"])
        self.assertEqual(imu_cfg["ssh_host"], "")
        self.assertEqual(imu_cfg["ssh_user"], "")
        self.assertEqual(imu_cfg["ssh_pass"], "")


if __name__ == "__main__":
    unittest.main()
