from __future__ import annotations

import importlib.util
import json
import os
import socket
import sys
import threading
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from common.vendor_runtime import DriverBundle, load_config
from deep_robotics.lynx_m20.gas_sensor import (
    MAGIC,
    MAX_FRAME_BYTES,
    RELAY_HOST,
    RELAY_PORT,
    UNITS,
    GasSensorPlugin,
    decode_frame,
)

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"


def make_packet(rows=None) -> bytes:
    if rows is None:
        rows = [
            {
                "name": name,
                "unit": unit,
                "value": "20.91" if name == "O2" else "0",
                "alarmStatus": "0",
                "magnification": "10",
            }
            for name, unit in UNITS.items()
        ]
    data = json.dumps(rows).encode("utf-8")
    return MAGIC + len(data).to_bytes(2, "big") + data


def fake_std_msgs() -> dict[str, types.ModuleType]:
    std = types.ModuleType("std_msgs")
    std_msg = types.ModuleType("std_msgs.msg")
    std_msg.String = type("String", (), {"data": ""})
    std.msg = std_msg
    return {"std_msgs": std, "std_msgs.msg": std_msg}


class FakeClock:
    def __init__(self, now: float = 100.0):
        self.now = now

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


class FrameDecodeTests(unittest.TestCase):
    def test_decode_valid_six_channels_ignores_unverified_vendor_extras(self):
        result = decode_frame(make_packet())
        self.assertEqual(set(result), {"co", "h2s", "o2", "ex", "co2", "nox"})
        self.assertEqual(result["o2"], 20.91)
        self.assertEqual(result["co"], 0.0)

    def test_decode_accepts_bytearray_and_numeric_values(self):
        rows = [
            {"name": name, "unit": unit, "value": 20.9 if name == "O2" else 1}
            for name, unit in UNITS.items()
        ]
        result = decode_frame(bytearray(make_packet(rows)))
        self.assertEqual(result["o2"], 20.9)
        self.assertEqual(result["h2s"], 1.0)

    def test_rejects_bad_headers_lengths_encoding_and_types(self):
        valid = make_packet()
        bad_utf8 = MAGIC + (2).to_bytes(2, "big") + b"\xff\xfe"
        oversized_payload = b"[" + b" " * MAX_FRAME_BYTES + b"]"
        oversized = MAGIC + len(oversized_payload).to_bytes(2, "big") + oversized_payload
        for raw in (
            None,
            "not-bytes",
            b"",
            b"bad!" + valid[4:],
            valid[:-1],
            valid + b"!",
            bad_utf8,
            oversized,
            MAGIC + (2).to_bytes(2, "big") + b"{}",
        ):
            with self.subTest(raw=type(raw).__name__):
                with self.assertRaises(ValueError):
                    decode_frame(raw)

    def test_rejects_duplicate_missing_extra_mismatched_or_nonfinite_channels(self):
        base_rows = json.loads(make_packet()[6:])
        cases = [
            {"name": "H2S"},
            {"name": ["CO"]},
            {"name": "TEMP"},
            {"unit": "bad"},
            {"value": "NaN"},
            {"value": "inf"},
            {"value": True},
            {"value": None},
            {"value": "abc"},
        ]
        for change in cases:
            rows = [dict(row) for row in base_rows]
            rows[0].update(change)
            with self.subTest(change=change):
                with self.assertRaises(ValueError):
                    decode_frame(make_packet(rows))

        extra_rows = [*base_rows, {"name": "fixture_T", "unit": "C", "value": "27.7"}]
        with self.assertRaises(ValueError):
            decode_frame(make_packet(extra_rows))
        with self.assertRaises(ValueError):
            decode_frame(make_packet(base_rows[:-1]))


class ContractAndConfigTests(unittest.TestCase):
    def test_schema_query_and_info_contracts(self):
        card = GasSensorPlugin(None, "test", {})
        tool_def = card.get_tool()
        self.assertEqual(card.PREFIX, "gas_sensor")
        self.assertEqual(tool_def["name"], "gas_sensor")
        self.assertEqual(tool_def["type"], "sensor")
        actions = tool_def["inputSchema"]["properties"]["action"]["enum"]
        self.assertEqual({"start", "stop", "info", "query"}, set(actions))

        query = card.dispatch("query", {})
        expected_query_keys = {
            "co", "h2s", "o2", "ex", "co2", "nox",
            "co_unit", "h2s_unit", "o2_unit", "ex_unit", "co2_unit", "nox_unit",
            "state", "fresh", "age_s",
        }
        self.assertEqual(set(query), expected_query_keys)
        self.assertEqual(query["state"], "idle")
        self.assertFalse(query["fresh"])
        self.assertIsNone(query["age_s"])
        self.assertEqual(query["co_unit"], "PPM")
        self.assertEqual(query["o2_unit"], "%VOL")
        self.assertEqual(query["ex_unit"], "%LEL")
        self.assertNotIn("topic_out", query)

        excluded = {
            "co_alarm", "h2s_alarm", "o2_alarm", "ex_alarm", "co2_alarm", "nox_alarm",
            "temperature_c", "humidity_pct", "pressure_pa", "instrument_fault",
            "calibration_status_raw", "alarm_active", "alarm_semantics_verified",
        }
        self.assertTrue(excluded.isdisjoint(query))

        info = card.dispatch("info", {})
        self.assertEqual(info["state"], "ready")
        self.assertEqual(info["topic_out"], tool_def["topic_out"])
        self.assertFalse(info["relay_authorized"])
        self.assertEqual(info["received_samples"], 0)
        self.assertEqual(info["rejected_frames"], 0)
        self.assertEqual(info["published_messages"], 0)

        self.assertEqual(card.dispatch("stop", {})["state"], "idle")

    def test_unknown_action_raises_value_error_without_opening_socket(self):
        card = GasSensorPlugin(None, "test", {"allow_exclusive_registration": True})
        with patch("deep_robotics.lynx_m20.gas_sensor.socket.socket") as sock:
            with self.assertRaises(ValueError):
                card.dispatch("calibrate", {})
            sock.assert_not_called()

    def test_invalid_config_values_fail_fast(self):
        for cfg in (
            "not-a-dict",
            {"stale_after_s": 0},
            {"stale_after_s": -1},
            {"stale_after_s": True},
            {"stale_after_s": float("nan")},
            {"port": 0},
            {"port": 70000},
            {"port": True},
            {"port": "8686"},
            {"recv_timeout_s": 0},
            {"recv_timeout_s": 10},
        ):
            with self.subTest(cfg=cfg):
                with self.assertRaises(ValueError):
                    GasSensorPlugin(None, "test", cfg)

    def test_deployment_authorization_and_fail_closed(self):
        for env, yaml_allowed, expected in (
            (None, False, False),
            (None, True, True),
            ("true", False, True),
            (" TRUE ", False, True),
            ("false", True, False),
            ("1", True, False),
            ("typo", True, False),
            ("", True, False),
        ):
            with self.subTest(env=env, yaml_allowed=yaml_allowed):
                cfg = {"allow_exclusive_registration": yaml_allowed}
                with patch.dict(os.environ, {}, clear=True):
                    if env is not None:
                        os.environ["M20_GAS_RELAY_EXCLUSIVE"] = env
                    card = GasSensorPlugin(None, "test", cfg)
                self.assertIs(card.exclusive_authorized, expected)
                self.assertIs(cfg["allow_exclusive_registration"], yaml_allowed)
                if not expected:
                    with patch("deep_robotics.lynx_m20.gas_sensor.socket.socket") as sock:
                        result = card.dispatch("start", {"allow_exclusive_registration": True})
                        self.assertEqual(result["state"], "error")
                        self.assertIn("M20_GAS_RELAY_EXCLUSIVE=true", result["error"])
                        sock.assert_not_called()
                    # Unauthorized start does not corrupt subsequent info state.
                    self.assertEqual(card.dispatch("info", {})["state"], "ready")

    def test_disabled_card_and_bundle_start_all_never_open_socket(self):
        disabled = GasSensorPlugin(None, "test", {"enabled": False, "allow_exclusive_registration": True})
        authorized = GasSensorPlugin(Mock(), "test", {"allow_exclusive_registration": True})
        bundle = DriverBundle([authorized])
        with patch("deep_robotics.lynx_m20.gas_sensor.socket.socket") as sock:
            self.assertEqual(disabled.dispatch("start", {})["state"], "error")
            bundle.start_all()
            sock.assert_not_called()


class TelemetryAndLifecycleTests(unittest.TestCase):
    def test_flat_telemetry_staleness_and_error_transitions_with_injected_clock(self):
        clock = FakeClock(100.0)
        frames: list[dict] = []
        publisher = Mock()
        publisher.publish.side_effect = lambda msg: frames.append(json.loads(msg.data))
        nodes = types.SimpleNamespace(core=Mock())
        nodes.core.create_publisher.return_value = publisher

        step = {"idx": 0}

        def fake_recv(_size):
            idx = step["idx"]
            step["idx"] += 1
            if idx == 0:
                return make_packet()
            if idx == 1:
                clock.advance(3.5)
                raise socket.timeout()
            if idx == 2:
                clock.advance(1.0)
                raise socket.timeout()
            if idx == 3:
                return b"corrupt-1"
            if idx == 4:
                return b"corrupt-2"
            if idx == 5:
                return make_packet()
            raise OSError("relay closed")

        fake_sock = Mock()
        fake_sock.recv.side_effect = fake_recv

        card = GasSensorPlugin(
            nodes,
            "test",
            {"allow_exclusive_registration": True, "stale_after_s": 3.0},
            monotonic=clock,
        )
        self.addCleanup(card.stop)
        with patch.dict(sys.modules, fake_std_msgs()), patch(
            "deep_robotics.lynx_m20.gas_sensor.socket.socket",
            return_value=fake_sock,
        ):
            started = card.dispatch("start", {})
            self.assertEqual(started["state"], "running")
            card.worker.join(2.0)
            self.assertFalse(card.worker.is_alive())

            fake_sock.connect.assert_called_once_with((RELAY_HOST, RELAY_PORT))
            fake_sock.send.assert_called_once_with(b"read")
            fake_sock.close.assert_called_once()

            # 1: valid frame, 2: single stale transition (no duplicate on 2nd timeout),
            # 3: single invalid-frame error (no duplicate on 2nd bad frame),
            # 4: recovery valid frame, 5: disconnect error.
            self.assertEqual(len(frames), 5)
            for frame in frames:
                self.assertNotIn("topic_out", frame)

            self.assertTrue(frames[0]["fresh"])
            self.assertEqual(frames[0]["o2"], 20.91)
            self.assertEqual(frames[0]["age_s"], 0.0)
            self.assertNotIn("error", frames[0])

            self.assertFalse(frames[1]["fresh"])
            self.assertEqual(frames[1]["state"], "running")
            self.assertIsNone(frames[1]["o2"])
            self.assertEqual(frames[1]["age_s"], 3.5)

            self.assertFalse(frames[2]["fresh"])
            self.assertEqual(frames[2]["state"], "error")
            self.assertEqual(frames[2]["error"], "invalid relay frame")
            self.assertIsNone(frames[2]["o2"])

            self.assertTrue(frames[3]["fresh"])
            self.assertEqual(frames[3]["o2"], 20.91)
            self.assertNotIn("error", frames[3])

            self.assertFalse(frames[4]["fresh"])
            self.assertEqual(frames[4]["state"], "error")
            self.assertEqual(frames[4]["error"], "gas relay disconnected")
            self.assertIsNone(frames[4]["o2"])

            info = card.dispatch("info", {})
            self.assertEqual(info["state"], "error")
            self.assertEqual(info["error"], "gas relay disconnected")
            self.assertEqual(info["received_samples"], 2)
            self.assertEqual(info["rejected_frames"], 2)
            self.assertEqual(info["published_messages"], 5)

            stopped = card.dispatch("stop", {})
            self.assertEqual(stopped["state"], "idle")
            self.assertNotIn("error", stopped)
            self.assertEqual(frames[-1]["state"], "idle")
            self.assertFalse(frames[-1]["fresh"])

    def test_first_invalid_frame_publishes_error_immediately(self):
        frames: list[dict] = []
        publisher = Mock()
        publisher.publish.side_effect = lambda msg: frames.append(json.loads(msg.data))
        nodes = types.SimpleNamespace(core=Mock())
        nodes.core.create_publisher.return_value = publisher

        fake_sock = Mock()
        fake_sock.recv.side_effect = [b"invalid", b"still-invalid", OSError("closed")]

        card = GasSensorPlugin(nodes, "test", {"allow_exclusive_registration": True})
        self.addCleanup(card.stop)
        with patch.dict(sys.modules, fake_std_msgs()), patch(
            "deep_robotics.lynx_m20.gas_sensor.socket.socket",
            return_value=fake_sock,
        ):
            card.dispatch("start", {})
            card.worker.join(2.0)

        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0]["state"], "error")
        self.assertEqual(frames[0]["error"], "invalid relay frame")
        self.assertEqual(frames[1]["state"], "error")
        self.assertEqual(frames[1]["error"], "gas relay disconnected")

    def test_publisher_failure_in_loop_releases_socket_and_reports_error(self):
        publisher = Mock()
        publisher.publish.side_effect = RuntimeError("bridge queue broken")
        nodes = types.SimpleNamespace(core=Mock())
        nodes.core.create_publisher.return_value = publisher
        fake_sock = Mock()
        fake_sock.recv.side_effect = [make_packet()]

        card = GasSensorPlugin(nodes, "test", {"allow_exclusive_registration": True})
        with patch.dict(sys.modules, fake_std_msgs()), patch(
            "deep_robotics.lynx_m20.gas_sensor.socket.socket",
            return_value=fake_sock,
        ):
            card.dispatch("start", {})
            card.worker.join(2.0)

        fake_sock.close.assert_called_once()
        info = card.dispatch("info", {})
        self.assertEqual(info["state"], "error")
        self.assertEqual(info["error"], "gas telemetry unavailable")
        self.assertIsNone(info["o2"])

    def test_restart_waits_for_exiting_disconnected_worker_before_reopening(self):
        release_close = threading.Event()
        closing_entered = threading.Event()
        frames: list[dict] = []
        publisher = Mock()
        publisher.publish.side_effect = lambda msg: frames.append(json.loads(msg.data))
        nodes = types.SimpleNamespace(core=Mock())
        nodes.core.create_publisher.return_value = publisher

        first_sock = Mock()
        first_sock.recv.side_effect = [OSError("disconnected")]

        def slow_close():
            closing_entered.set()
            release_close.wait(1.0)

        first_sock.close.side_effect = slow_close
        second_sock = Mock()
        second_sock.recv.side_effect = [make_packet(), OSError("done")]

        card = GasSensorPlugin(nodes, "test", {"allow_exclusive_registration": True})
        self.addCleanup(card.stop)
        with patch.dict(sys.modules, fake_std_msgs()), patch(
            "deep_robotics.lynx_m20.gas_sensor.socket.socket",
            side_effect=[first_sock, second_sock],
        ):
            card.dispatch("start", {})
            self.assertTrue(closing_entered.wait(1.0))
            threading.Timer(0.05, release_close.set).start()
            restarted = card.dispatch("start", {})
            self.assertEqual(restarted["state"], "running")
            card.worker.join(2.0)

        first_sock.close.assert_called_once()
        second_sock.send.assert_called_once_with(b"read")
        second_sock.close.assert_called_once()
        self.assertTrue(any(frame["fresh"] and frame["o2"] == 20.91 for frame in frames))

    def test_timed_out_worker_must_be_reconciled_before_relay_reopen(self):
        core = Mock()
        card = GasSensorPlugin(
            types.SimpleNamespace(core=core),
            "test",
            {"allow_exclusive_registration": True},
        )
        with patch.dict(sys.modules, fake_std_msgs()):
            card.prepare_publisher()
            card.worker = Mock()
            card.worker.is_alive.return_value = True
            self.assertEqual(card.dispatch("stop", {})["state"], "error")
            info = card.dispatch("info", {})
            self.assertEqual(info["state"], "error")
            self.assertIn("retry stop", info["error"])

            card.worker.is_alive.return_value = False
            with patch("deep_robotics.lynx_m20.gas_sensor.socket.socket") as sock:
                self.assertEqual(card.dispatch("start", {})["state"], "error")
                sock.assert_not_called()
            self.assertEqual(card.dispatch("stop", {})["state"], "idle")

    def test_stop_status_publish_can_retry_without_reopening_relay(self):
        core, relay = Mock(), Mock()
        relay.recv.side_effect = [make_packet(), OSError("disconnected")]
        nodes = types.SimpleNamespace(core=core)
        card = GasSensorPlugin(nodes, "test", {"allow_exclusive_registration": True})
        self.addCleanup(card.stop)
        with patch.dict(sys.modules, fake_std_msgs()), patch(
            "deep_robotics.lynx_m20.gas_sensor.socket.socket",
            return_value=relay,
        ) as socket_factory:
            card.dispatch("start", {})
            card.worker.join(2.0)
            core.create_publisher.return_value.publish.side_effect = [RuntimeError("publish failed"), None]
            failed_stop = card.dispatch("stop", {})
            self.assertEqual(failed_stop["state"], "error")
            self.assertIn("publication failed", failed_stop["error"])
            published = core.create_publisher.return_value.publish.call_count
            self.assertEqual(card.dispatch("start", {})["state"], "error")
            self.assertFalse(card.dispatch("query", {})["fresh"])
            self.assertEqual(card.dispatch("stop", {})["state"], "idle")
            self.assertEqual(published + 1, core.create_publisher.return_value.publish.call_count)
            socket_factory.assert_called_once()
        core.destroy_node.assert_not_called()

    def test_loopback_relay_roundtrip_stale_stop_and_restart(self):
        real_socket = socket.socket
        relay = real_socket(socket.AF_INET, socket.SOCK_DGRAM)
        relay.bind((RELAY_HOST, 0))
        relay.settimeout(2.0)
        self.addCleanup(relay.close)
        relay_port = relay.getsockname()[1]

        clients: list[socket.socket] = []
        frames: list[dict] = []
        changed = threading.Condition()

        def tracking_socket(*args):
            sock = real_socket(*args)
            clients.append(sock)
            return sock

        def publish(msg):
            with changed:
                frames.append(json.loads(msg.data))
                changed.notify_all()

        def wait_frame(predicate, timeout=2.0):
            with changed:
                self.assertTrue(changed.wait_for(lambda: frames and predicate(frames[-1]), timeout))

        nodes = types.SimpleNamespace(core=Mock())
        nodes.core.create_publisher.return_value.publish.side_effect = publish
        card = GasSensorPlugin(
            nodes,
            "test",
            {
                "allow_exclusive_registration": True,
                "port": relay_port,
                "stale_after_s": 0.15,
                "recv_timeout_s": 0.05,
            },
        )
        self.addCleanup(card.stop)

        with patch.dict(sys.modules, fake_std_msgs()), patch(
            "deep_robotics.lynx_m20.gas_sensor.socket.socket",
            side_effect=tracking_socket,
        ):
            self.assertEqual(card.dispatch("start", {})["state"], "running")
            command, peer = relay.recvfrom(64)
            self.assertEqual(command, b"read")
            # Repeated start reuses the active socket.
            self.assertEqual(card.dispatch("start", {})["state"], "running")
            self.assertEqual(len(clients), 1)

            relay.sendto(make_packet(), peer)
            wait_frame(lambda frame: frame["fresh"])
            self.assertEqual(card.dispatch("query", {})["o2"], 20.91)
            self.assertNotIn("topic_out", frames[-1])

            wait_frame(lambda frame: not frame["fresh"], timeout=1.5)
            self.assertIsNone(card.dispatch("query", {})["o2"])

            relay.sendto(make_packet(), peer)
            wait_frame(lambda frame: frame["fresh"])

            self.assertEqual(card.dispatch("stop", {})["state"], "idle")
            self.assertEqual(clients[0].fileno(), -1)
            self.assertFalse(frames[-1]["fresh"])
            self.assertEqual(frames[-1]["state"], "idle")
            self.assertEqual(card.dispatch("stop", {})["state"], "idle")

            self.assertEqual(card.dispatch("start", {})["state"], "running")
            self.assertFalse(card.dispatch("query", {})["fresh"])
            self.assertEqual(relay.recvfrom(64)[0], b"read")
            self.assertEqual(len(clients), 2)
            self.assertEqual(card.dispatch("stop", {})["state"], "idle")

        nodes.core.create_publisher.assert_called_once()
        nodes.core.destroy_node.assert_not_called()


class RegistrationIntegrationTests(unittest.TestCase):
    def test_registration_defaults_null_config_and_model_variant(self):
        spec = importlib.util.spec_from_file_location("gas_test_device", DRIVER / "device.py")
        device = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        with patch.object(sys, "path", [str(DRIVER), *sys.path]):
            spec.loader.exec_module(device)

        with patch.dict(os.environ, {"CONFIG_PATH": str(DRIVER / "config.yaml")}):
            config = load_config(str(DRIVER / "main.py"))
        self.assertIs(config["gas_sensor"]["enabled"], True)
        self.assertIs(config["gas_sensor"]["allow_exclusive_registration"], False)
        self.assertEqual(config["gas_sensor"]["stale_after_s"], 3.0)

        def make_nodes(cfg, namespace, ros2):
            pro = cfg.get("model_variant") == "pro"
            streams = (
                {"odometry": {"robot_topic": "/ODOM", "topic": "/test/odom", "format": "data/odometry"}}
                if pro
                else {}
            )
            return types.SimpleNamespace(
                is_pro=pro,
                streams=streams,
                rtsp_streams={},
                motion_event_topic="/test/events",
                core=Mock(),
                robot=Mock(),
                close=Mock(),
                state_output=[],
            )

        for mode, expected_gas, extra in (
            ("pro", True, None),
            ("pro", True, config["gas_sensor"]),
            ("standard", True, {}),
            ("standard", True, "NULL_YAML"),
            ("pro", False, {"enabled": False}),
        ):
            cfg = dict(config)
            if extra == "NULL_YAML":
                cfg["gas_sensor"] = None
            elif extra is not None:
                cfg["gas_sensor"] = extra
            else:
                cfg.pop("gas_sensor", None)
            with (
                patch.dict(os.environ, {"M20_MODEL_VARIANT": mode}),
                patch.object(device, "M20Nodes", side_effect=make_nodes),
                patch("deep_robotics.lynx_m20.gas_sensor.GasSensorPlugin.prepare_publisher"),
            ):
                bundle = DriverBundle(device.build_plugins({**cfg, "battery": {"enabled": False}}, "test", Mock()))
            names = {item["name"] for item in bundle.get_all_tools()}
            self.assertEqual("gas_sensor" in names, expected_gas)
            self.assertEqual("navigation" in names, mode == "pro")
            self.assertEqual("odometry" in names, mode == "pro")

        bad_cfg = {**config, "gas_sensor": "invalid", "battery": {"enabled": False}}
        with (
            patch.dict(os.environ, {"M20_MODEL_VARIANT": "standard"}),
            patch.object(device, "M20Nodes", side_effect=make_nodes),
        ):
            with self.assertRaises(ValueError):
                device.build_plugins(bad_cfg, "test", Mock())

    def test_manifest_dockerfile_and_config_include_gas_sensor(self):
        self.assertIn("name: gas_sensor,", (DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertIn("gas_sensor.py", (DRIVER / "Dockerfile").read_text(encoding="utf-8"))
        self.assertIn("gas_sensor:", (DRIVER / "config.yaml").read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
