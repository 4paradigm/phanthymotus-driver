import json
import os
import socket
import sys
import threading
import time
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics" / "lynx_m20"
sys.path.insert(0, str(ROOT))
from deep_robotics.lynx_m20.gas_sensor import (
    GasSensorPlugin,
    decode_frame,
    gas_config,
)


# Reconstructed from the 2026-12-08 relay observation, with JSON whitespace normalized.
# Keep the wire bytes independent of the decoder, including the size and unit case.
RELAY_FRAME = (
    b'"\x01\x0f\x01\x01\xf1'
    b'[{"name":"CO","value":"0.00","unit":"PPM","alarmStatus":"0","magnification":"10"},'
    b'{"name":"H2S","value":"0.00","unit":"PPM","alarmStatus":"0","magnification":"100"},'
    b'{"name":"O2","value":"20.91","unit":"%VOL","alarmStatus":"0","magnification":"100"},'
    b'{"name":"EX","value":"0.00","unit":"%LEL","alarmStatus":"0","magnification":"10"},'
    b'{"name":"CO2","value":"277.00","unit":"PPM","alarmStatus":"0","magnification":"1"},'
    b'{"name":"NOX","value":"0.00","unit":"PPM","alarmStatus":"0","magnification":"100"}]'
)


def packet(rows=None):
    if rows is None:
        return RELAY_FRAME
    data = json.dumps(rows).encode()
    return bytes.fromhex("22010f01") + len(data).to_bytes(2, "big") + data


class Tests(unittest.TestCase):
    def test_decode(self):
        result = decode_frame(packet())
        self.assertEqual((result["o2"], result["co2"]), (20.91, 277.0))
        self.assertEqual(set(result), {"co", "h2s", "o2", "ex", "co2", "nox"})

    def test_bad_header_and_length(self):
        for value in [b"", b"bad!" + packet()[4:], packet()[:-1]]:
            with self.assertRaises(ValueError):
                decode_frame(value)

    def test_duplicate_invalid_units_nonfinite(self):
        for change in [dict(name="H2S"), dict(unit="bad"), dict(value="NaN")]:
            rows = json.loads(packet()[6:])
            rows[0].update(change)
            with self.assertRaises(ValueError):
                decode_frame(packet(rows))

    def test_stale_no_fake_value(self):
        card = GasSensorPlugin(None, {}, "test")
        card.sample = decode_frame(packet())
        card.received_mono = time.monotonic() - 4
        self.assertFalse(card.dispatch("info", {})["fresh"])
        self.assertEqual("—", card.dispatch("info", {})["Oxygen"])

    def test_contract(self):
        card = GasSensorPlugin(None, {}, "test")
        info = card.dispatch("info", {})
        self.assertEqual("ready", info["state"])
        self.assertEqual(card.get_tool()["topic_out"], info["topic_out"])
        self.assertEqual(card.get_tool()["inputSchema"], {"type": "object", "properties": {}})
        self.assertNotIn("x-action-params", card.get_tool()["inputSchema"])
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        self.assertEqual("ready", card.dispatch("info", {})["state"])
        self.assertEqual(
            {
                "Carbon Monoxide",
                "Hydrogen Sulfide",
                "Oxygen",
                "Combustible Gas",
                "Carbon Dioxide",
                "Nitrogen Oxides",
                "state",
                "fresh",
                "age_s",
                "topic_out",
                "error",
            },
            set(info),
        )

    def test_unverified_alarm_and_device_fields_are_not_exposed(self):
        info = GasSensorPlugin(None, {}, "test").dispatch("info", {})
        self.assertTrue(
            {
                "co_alarm",
                "temperature_c",
                "humidity_pct",
                "instrument_fault",
                "exclusive_registration_authorized",
                "received_at",
            }.isdisjoint(info)
        )

    def test_no_public_diagnostic_action_opens_a_socket(self):
        card = GasSensorPlugin(
            None, {"enabled": True, "allow_exclusive_registration": True}, "test"
        )
        with patch("deep_robotics.lynx_m20.gas_sensor.socket.socket") as s:
            for action in ("read", "refresh", "register", "query"):
                with self.assertRaises(ValueError):
                    card.dispatch(action, {})
            s.assert_not_called()


class IntegrationTests(unittest.TestCase):
    def test_receive_lifecycle(self):
        fake = Mock()
        fake.recv.side_effect = [packet(), socket.timeout(), OSError("closed")]
        fake_string = type("String", (), {"data": ""})
        std = types.ModuleType("std_msgs")
        stdmsg = types.ModuleType("std_msgs.msg")
        stdmsg.String = fake_string
        std.msg = stdmsg
        nodes = Mock()
        card = GasSensorPlugin(
            nodes, {"enabled": True, "allow_exclusive_registration": True}, "test"
        )
        with (
            patch.dict(sys.modules, {"std_msgs": std, "std_msgs.msg": stdmsg}),
            patch("deep_robotics.lynx_m20.gas_sensor.socket.socket", return_value=fake),
        ):
            card.prepare_publisher()
            card.dispatch("start", {})
            card.worker.join(1)
            self.assertFalse(card.worker.is_alive())
            fake.connect.assert_called_once_with(("127.0.0.1", 8686))
            fake.send.assert_called_once_with(b"read")
            published = [json.loads(c.args[0].data) for c in card.publisher.publish.call_args_list]
            sample = next(p for p in published if p["fresh"])
            self.assertEqual(
                {
                    "Carbon Monoxide",
                    "Hydrogen Sulfide",
                    "Oxygen",
                    "Combustible Gas",
                    "Carbon Dioxide",
                    "Nitrogen Oxides",
                    "state",
                    "fresh",
                    "age_s",
                },
                set(sample),
            )
            self.assertEqual("gas relay disconnected", published[-1]["error"])
            self.assertEqual("0.00 ppm", sample["Carbon Monoxide"])
            self.assertEqual("277.00 ppm", sample["Carbon Dioxide"])
            self.assertEqual("20.91 %VOL", sample["Oxygen"])
            self.assertEqual("0.00 %LEL", sample["Combustible Gas"])
            self.assertEqual("—", card.dispatch("info", {})["Oxygen"])
            self.assertEqual("idle", card.dispatch("stop", {})["state"])
            fake.close.assert_called()


class DeploymentTests(unittest.TestCase):
    def test_deployment_authorization_and_fail_closed(self):
        for env, yaml_allowed, expected in [
            (None, False, False),
            (None, True, True),
            ("true", False, True),
            (" TRUE ", False, True),
            ("false", True, False),
            ("typo", True, False),
            ("", True, False),
        ]:
            with self.subTest(env=env, yaml_allowed=yaml_allowed):
                cfg = {"enabled": True, "allow_exclusive_registration": yaml_allowed}
                with patch.dict(os.environ, {}, clear=True):
                    if env is not None:
                        os.environ["M20_GAS_RELAY_EXCLUSIVE"] = env
                    card = GasSensorPlugin(None, cfg, "test")
                self.assertIs(card.exclusive_authorized, expected)
                self.assertIs(cfg["allow_exclusive_registration"], yaml_allowed)
                if not expected:
                    with patch("deep_robotics.lynx_m20.gas_sensor.socket.socket") as sock:
                        card.publisher = Mock()
                        with patch.dict(
                            sys.modules, {"std_msgs.msg": types.SimpleNamespace(String=Mock())}
                        ):
                            result = card.dispatch("start", {"allow_exclusive_registration": True})
                        self.assertEqual("ready", result["state"])
                        self.assertIn("M20_GAS_RELAY_EXCLUSIVE", result["error"])
                        sock.assert_not_called()

    def test_authorized_deployment_starts_relay(self):
        fake = Mock()
        fake.recv.side_effect = [packet(), OSError("closed")]
        std = types.ModuleType("std_msgs")
        msg = types.ModuleType("std_msgs.msg")
        msg.String = type("String", (), {"data": ""})
        std.msg = msg
        with patch.dict(os.environ, {"M20_GAS_RELAY_EXCLUSIVE": "true"}, clear=True):
            card = GasSensorPlugin(Mock(), gas_config({}), "test")
        with (
            patch.dict(sys.modules, {"std_msgs": std, "std_msgs.msg": msg}),
            patch("deep_robotics.lynx_m20.gas_sensor.socket.socket", return_value=fake),
        ):
            card.prepare_publisher()
            self.assertEqual("running", card.start()["state"])
            card.worker.join(1)
            fake.send.assert_called_once_with(b"read")
            self.assertTrue(
                any(
                    json.loads(c.args[0].data)["fresh"]
                    for c in card.publisher.publish.call_args_list
                )
            )
            self.assertEqual("idle", card.dispatch("stop", {})["state"])

    def test_extra_unverified_channels_are_rejected(self):
        rows = json.loads(packet()[6:])
        rows.pop()
        rows.append({"name": "fixture_T", "unit": "C", "value": "27.7"})
        with self.assertRaises(ValueError):
            decode_frame(packet(rows))

    def test_prefix_and_info(self):
        card = GasSensorPlugin(None, {}, "test")
        self.assertEqual("gas_sensor", type(card).PREFIX)
        self.assertEqual(card.get_tool()["name"], card.PREFIX)
        self.assertEqual(card.dispatch("info", {}), card.dispatch(card.PREFIX, {}))
        self.assertFalse(card.dispatch(card.PREFIX, {})["fresh"])

    def test_registration_defaults_and_model_variant(self):
        from common.vendor_runtime import DriverBundle, load_config
        from deep_robotics.lynx_m20 import device

        with patch.dict(os.environ, {"CONFIG_PATH": str(DRIVER / "config.yaml")}):
            config = load_config(str(DRIVER / "main.py"))
        self.assertIn("gas_sensor.py", (DRIVER / "Dockerfile").read_text(encoding="utf-8"))
        self.assertIs(config["gas_sensor"]["enabled"], True)
        self.assertIs(config["gas_sensor"]["allow_exclusive_registration"], False)

        def make_nodes(cfg, namespace, ros2):
            pro = cfg.get("model_variant") == "pro"
            streams = (
                {
                    "odometry": {
                        "robot_topic": "/ODOM",
                        "topic": "/test/odom",
                        "format": "data/odometry",
                    }
                }
                if pro
                else {}
            )
            return types.SimpleNamespace(
                is_pro=pro,
                streams=streams,
                rtsp_streams={},
                motion_event_topic="/test/events",
                core=core,
                robot=Mock(),
                close=Mock(),
                state_output=[],
            )

        enabled = {"enabled": True}
        missing = object()
        # (variant, gas_sensor section, M20_GAS_SENSOR_ENABLED, registered)
        for mode, section, env, expected_gas in [
            ("pro", missing, None, True),
            ("pro", None, None, True),
            ("pro", {}, None, True),
            ("pro", config["gas_sensor"], None, True),
            ("pro", enabled, None, True),
            ("pro", {"enabled": False}, None, False),
            ("pro", None, "false", False),
            ("pro", missing, "true", True),
            ("pro", config["gas_sensor"], "true", True),
            ("pro", enabled, "false", False),
            ("pro", enabled, "typo", False),
            ("pro", False, "true", False),
            ("pro", "invalid", None, False),
            ("pro", [], None, False),
            ("standard", missing, None, False),
            ("standard", None, None, False),
            ("standard", config["gas_sensor"], None, False),
            ("standard", enabled, None, False),
            ("standard", enabled, "true", False),
        ]:
            cfg = {**config}
            if section is not missing:
                cfg["gas_sensor"] = section
            else:
                cfg.pop("gas_sensor", None)
            core = Mock()
            environ = {"M20_MODEL_VARIANT": mode}
            if env is not None:
                environ["M20_GAS_SENSOR_ENABLED"] = env
            with (
                self.subTest(mode=mode, section=section, env=env),
                patch.dict(os.environ, environ, clear=True),
                patch.object(device, "M20Nodes", side_effect=make_nodes),
                patch.dict(sys.modules, {"std_msgs.msg": types.SimpleNamespace(String=Mock())}),
            ):
                bundle = DriverBundle(
                    device.build_plugins({**cfg, "battery": {"enabled": False}}, "test", Mock())
                )
                names = {t["name"] for t in bundle.get_all_tools()}
                self.assertEqual(expected_gas, "gas_sensor" in names)
                topics = [call.args[1] for call in core.create_publisher.call_args_list]
                self.assertEqual(int(expected_gas), topics.count("/test/lynx_m20/gas_sensor"))
                if not expected_gas:
                    with patch("socket.socket") as sock:
                        self.assertIsNone(bundle.dispatch("gas_sensor", {"action": "start"}))
                        sock.assert_not_called()
                self.assertNotIn("capabilities", names)
                self.assertTrue({"state", "motion", "charging", "device", "lights"}.issubset(names))
                self.assertEqual(mode == "pro", "navigation" in names)
                self.assertEqual(mode == "pro", "odometry" in names)

    def test_default_pro_card_explains_blocked_relay_without_opening_socket(self):
        msg = types.SimpleNamespace(String=type("String", (), {}))
        with (
            patch.dict(os.environ, {}, clear=True),
            patch("deep_robotics.lynx_m20.gas_sensor.socket.socket") as sock,
            patch.dict(sys.modules, {"std_msgs.msg": msg}),
        ):
            card = GasSensorPlugin(types.SimpleNamespace(core=Mock()), gas_config({}), "test")
            card.prepare_publisher()
            start = card.start()
            self.assertEqual("ready", start["state"])
            blocked = json.loads(card.publisher.publish.call_args.args[0].data)
            self.assertEqual(
                ("ready", False, "—"), (blocked["state"], blocked["fresh"], blocked["Oxygen"])
            )
            self.assertIn("M20_GAS_RELAY_EXCLUSIVE", blocked["error"])
            self.assertLessEqual(len(blocked["error"]), 60)
            self.assertEqual(blocked["error"], start["error"])
            for action in ("info", "gas_sensor"):
                info = card.dispatch(action, {})
                self.assertEqual("ready", info["state"])
                self.assertIn("M20_GAS_RELAY_EXCLUSIVE", info["error"])
                self.assertFalse(info["fresh"])
                self.assertEqual("—", info["Oxygen"])
            sock.assert_not_called()

            stopped = card.stop()
            self.assertEqual("idle", stopped["state"])
            self.assertNotIn("error", stopped)

            final = json.loads(card.publisher.publish.call_args.args[0].data)
            self.assertEqual("idle", final["state"])
            self.assertNotIn("error", final)
            card.stop()
            self.assertEqual(2, card.publisher.publish.call_count)

    def test_blocked_publication_failure_is_not_a_successful_start(self):
        with patch.dict(os.environ, {}, clear=True):
            card = GasSensorPlugin(Mock(), {"enabled": True}, "test")
        card.publisher = Mock()
        with patch.object(card, "_publish", side_effect=RuntimeError):
            self.assertEqual("error", card.start()["state"])
        with patch.object(card, "_publish"):
            self.assertEqual("ready", card.start()["state"])

    def test_deployment_switches_come_only_from_env_file(self):
        import yaml

        service = yaml.safe_load((DRIVER / "deploy/service.yml").read_text(encoding="utf-8"))[
            "deep-robotics-lynx-m20"
        ]
        self.assertIn("/opt/phanthy-motus/.env", service["env_file"])
        # An `environment` entry, even with a Compose default, overrides env_file.
        environment = service.get("environment", {})
        keys = (
            environment
            if isinstance(environment, dict)
            else [e.split("=", 1)[0] for e in environment]
        )
        self.assertTrue({"M20_GAS_SENSOR_ENABLED", "M20_GAS_RELAY_EXCLUSIVE"}.isdisjoint(keys))


class RecoveryTests(unittest.TestCase):
    def _patch_modules(self, modules):
        patcher = patch.dict(sys.modules, modules)
        self.addCleanup(patcher.stop)
        patcher.start()

    def test_timed_out_worker_must_be_reconciled_before_relay_reopen(self):
        core = Mock()
        card = GasSensorPlugin(
            types.SimpleNamespace(core=core, core_bridge=core),
            {"enabled": True, "allow_exclusive_registration": True},
            "test",
        )
        self._patch_modules({"std_msgs.msg": types.SimpleNamespace(String=type("String", (), {}))})
        card.prepare_publisher()
        card.worker = Mock()
        card.worker.is_alive.return_value = True
        stopped = card.dispatch("stop", {})
        info = card.dispatch("info", {})
        self.assertEqual("error", info["state"])
        self.assertFalse(info["fresh"])
        self.assertIsNone(info["age_s"])
        self.assertEqual("—", info["Oxygen"])
        self.assertEqual(card.get_tool()["topic_out"], info["topic_out"])
        card.worker.is_alive.return_value = False
        with patch("deep_robotics.lynx_m20.gas_sensor.socket.socket") as sock:
            blocked = card.dispatch("start", {})
            sock.assert_not_called()
        for reply, reason in (
            (stopped, "gas worker has not stopped; retry stop"),
            (blocked, "gas stop not confirmed; retry stop"),
        ):
            with self.subTest(reason=reason):
                self.assertEqual({**info, "error": reason}, reply)
        self.assertEqual("idle", card.dispatch("stop", {})["state"])

    def test_stop_status_publish_can_retry_without_reopening_relay(self):
        core, relay = Mock(), Mock()
        relay.recv.side_effect = [packet(), OSError("disconnected")]
        nodes = types.SimpleNamespace(core=core, core_bridge=core)
        card = GasSensorPlugin(
            nodes, {"enabled": True, "allow_exclusive_registration": True}, "test"
        )
        self._patch_modules({"std_msgs.msg": types.SimpleNamespace(String=type("String", (), {}))})
        card.prepare_publisher()
        self.addCleanup(card.stop)
        with patch(
            "deep_robotics.lynx_m20.gas_sensor.socket.socket", return_value=relay
        ) as socket_factory:
            card.dispatch("start", {})
            card.worker.join(1)
            core.create_publisher.return_value.publish.side_effect = [
                RuntimeError("publish failed"),
                None,
            ]
            self.assertEqual("error", card.dispatch("stop", {})["state"])
            published = core.create_publisher.return_value.publish.call_count
            self.assertEqual("error", card.dispatch("start", {})["state"])
            self.assertFalse(card.dispatch("info", {})["fresh"])
            self.assertEqual("idle", card.dispatch("stop", {})["state"])
            self.assertEqual(published + 1, core.create_publisher.return_value.publish.call_count)
            socket_factory.assert_called_once()
        core.destroy_node.assert_not_called()

    def test_loopback_relay_timeout_resume_stop_and_restart(self):
        real_socket = socket.socket
        relay = real_socket(socket.AF_INET, socket.SOCK_DGRAM)
        relay.bind(("127.0.0.1", 0))
        relay.settimeout(2)
        self.addCleanup(relay.close)
        clients, frames = [], []
        changed = threading.Condition()

        class LocalReceiver:
            def __init__(self, *args):
                self.sock = real_socket(*args)
                clients.append(self.sock)

            def connect(self, address):
                assert address == relay.getsockname()
                self.sock.connect(address)

            def __getattr__(self, name):
                return getattr(self.sock, name)

        def publish(msg):
            with changed:
                frames.append(json.loads(msg.data))
                changed.notify_all()

        def wait_frame(predicate, timeout=2):
            with changed:
                self.assertTrue(changed.wait_for(lambda: frames and predicate(frames[-1]), timeout))

        nodes = types.SimpleNamespace(core=Mock())
        nodes.core.create_publisher.return_value.publish.side_effect = publish
        self._patch_modules({"std_msgs.msg": types.SimpleNamespace(String=type("String", (), {}))})
        socket_patcher = patch("deep_robotics.lynx_m20.gas_sensor.socket.socket", LocalReceiver)
        self.addCleanup(socket_patcher.stop)
        socket_patcher.start()
        card = GasSensorPlugin(
            nodes,
            {
                "enabled": True,
                "allow_exclusive_registration": True,
                "host": relay.getsockname()[0],
                "udp_port": relay.getsockname()[1],
            },
            "test",
        )
        card.prepare_publisher()
        self.addCleanup(card.stop)
        card.STALE_AFTER_S = 0.5
        self.assertEqual("running", card.dispatch("start", {})["state"])
        command, peer = relay.recvfrom(64)
        self.assertEqual(b"read", command)
        self.assertEqual("running", card.dispatch("start", {})["state"])
        self.assertEqual(1, len(clients))
        relay.sendto(packet(), peer)
        wait_frame(lambda frame: frame["fresh"])
        self.assertEqual("20.91 %VOL", card.dispatch("info", {})["Oxygen"])
        wait_frame(lambda frame: not frame["fresh"])
        self.assertEqual("—", card.dispatch("info", {})["Oxygen"])
        relay.sendto(packet(), peer)
        wait_frame(lambda frame: frame["fresh"])
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        self.assertEqual(-1, clients[0].fileno())
        self.assertFalse(frames[-1]["fresh"])
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        self.assertEqual("running", card.dispatch("start", {})["state"])
        self.assertFalse(card.dispatch("info", {})["fresh"])
        self.assertEqual(b"read", relay.recvfrom(64)[0])
        self.assertEqual(2, len(clients))
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        nodes.core.create_publisher.assert_called_once()
        nodes.core.destroy_node.assert_not_called()

    def test_publish_failure_followed_by_silence_revokes_last_reading(self):
        relay = Mock()
        relay.recv.side_effect = [packet(), packet(), socket.timeout(), socket.timeout(), OSError()]
        self._patch_modules({"std_msgs.msg": types.SimpleNamespace(String=type("String", (), {}))})
        card = GasSensorPlugin(
            Mock(), {"enabled": True, "allow_exclusive_registration": True}, "test"
        )
        card.prepare_publisher()
        delivered = []
        failed = set()

        def publish(msg):
            frame = json.loads(msg.data)
            # Lose the second reading and the first disconnect notification.
            if (frame["fresh"] and delivered) or frame.get("error") == "gas relay disconnected":
                if frame["state"] not in failed:
                    failed.add(frame["state"])
                    raise RuntimeError("temporary DDS failure")
            delivered.append(frame)

        card.publisher.publish.side_effect = publish
        with patch("socket.socket", return_value=relay):
            card.start()
            card.worker.join(1)
        relay.close.assert_called_once()
        first, invalid, final = delivered
        self.assertTrue(first["fresh"])
        self.assertEqual("gas telemetry publication failed", invalid["error"])
        self.assertFalse(invalid["fresh"])
        self.assertEqual("—", invalid["Oxygen"])
        self.assertEqual("gas relay disconnected", final["error"])
        self.assertEqual(final["error"], card.dispatch("info", {})["error"])

    def test_transient_publish_failure_recovers_on_same_receiver(self):
        relay, nodes = Mock(), Mock()
        relay.recv.side_effect = [packet(), packet(), OSError("closed")]
        msg = types.SimpleNamespace(String=type("String", (), {}))
        self._patch_modules({"std_msgs.msg": msg})
        card = GasSensorPlugin(
            nodes, {"enabled": True, "allow_exclusive_registration": True}, "test"
        )
        card.prepare_publisher()
        card.publisher.publish.side_effect = [RuntimeError("temporary"), None, None]
        with patch("socket.socket", return_value=relay) as factory:
            card.start()
            card.worker.join(1)
        factory.assert_called_once()
        relay.close.assert_called_once()
        frames = [json.loads(call.args[0].data) for call in card.publisher.publish.call_args_list]
        self.assertTrue(frames[1]["fresh"])
        self.assertNotIn("error", frames[1])
        self.assertFalse(frames[-1]["fresh"])

    def test_invalid_frame_revokes_previous_fresh_values_and_closes_socket(self):
        publisher = Mock()
        frames = []
        publisher.publish.side_effect = lambda msg: frames.append(json.loads(msg.data))
        nodes = types.SimpleNamespace(core=Mock())
        nodes.core.create_publisher.return_value = publisher
        relay = Mock()
        relay.recv.side_effect = [packet(), b"invalid", OSError("disconnected")]
        msg = types.SimpleNamespace(String=type("String", (), {}))
        card = GasSensorPlugin(
            nodes, {"enabled": True, "allow_exclusive_registration": True}, "test"
        )
        self._patch_modules({"std_msgs.msg": msg})
        card.prepare_publisher()
        self.addCleanup(card.stop)
        with patch("deep_robotics.lynx_m20.gas_sensor.socket.socket", return_value=relay):
            card.dispatch("start", {})
            card.worker.join(1)
            self.assertEqual(3, len(frames))
            self.assertTrue(frames[0]["fresh"])
            self.assertFalse(frames[1]["fresh"])
            self.assertEqual("error", frames[1]["state"])
            self.assertEqual("—", frames[1]["Oxygen"])
            self.assertFalse(card.dispatch("info", {})["fresh"])
            relay.close.assert_called_once()
        next_relay = Mock()
        next_relay.recv.side_effect = [packet(), OSError("disconnected again")]
        with patch("deep_robotics.lynx_m20.gas_sensor.socket.socket", return_value=next_relay):
            self.assertEqual("running", card.dispatch("start", {})["state"])
            card.worker.join(1)
            next_relay.send.assert_called_once_with(b"read")
            next_relay.close.assert_called_once()
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        nodes.core.create_publisher.assert_called_once()

    def test_silent_relay_is_re_registered_on_the_same_socket(self):
        relay = Mock()
        resent = threading.Event()

        def recv(_size):
            if relay.send.call_count >= 2:
                resent.set()
                raise OSError("closed")
            time.sleep(0.01)
            # A restarting relay yields timeouts and ICMP port-unreachable.
            raise ConnectionRefusedError() if relay.recv.call_count % 2 else socket.timeout()

        relay.recv.side_effect = recv
        nodes = types.SimpleNamespace(core=Mock())
        self._patch_modules({"std_msgs.msg": types.SimpleNamespace(String=type("String", (), {}))})
        card = GasSensorPlugin(
            nodes, {"enabled": True, "allow_exclusive_registration": True}, "test"
        )
        card.RESEND_INTERVAL_S = 0.05
        card.prepare_publisher()
        self.addCleanup(card.stop)
        with patch(
            "deep_robotics.lynx_m20.gas_sensor.socket.socket", return_value=relay
        ) as socket_factory:
            self.assertEqual("running", card.dispatch("start", {})["state"])
            self.assertTrue(resent.wait(2))
            card.worker.join(1)
            socket_factory.assert_called_once()
        self.assertEqual([((b"read",),), ((b"read",),)], [c[:1] for c in relay.send.call_args_list])
        self.assertEqual("idle", card.dispatch("stop", {})["state"])

    def test_initial_registration_refused_recovers_on_same_socket(self):
        relay = Mock()
        relay.send.side_effect = [ConnectionRefusedError(), None]

        def recv(_size):
            time.sleep(0.01)
            if relay.send.call_count >= 2:
                return packet()
            raise socket.timeout()

        relay.recv.side_effect = recv
        fresh = threading.Event()
        nodes = types.SimpleNamespace(core=Mock())
        nodes.core.create_publisher.return_value.publish.side_effect = lambda msg: (
            fresh.set() if json.loads(msg.data)["fresh"] else None
        )
        self._patch_modules({"std_msgs.msg": types.SimpleNamespace(String=type("String", (), {}))})
        card = GasSensorPlugin(
            nodes, {"enabled": True, "allow_exclusive_registration": True}, "test"
        )
        card.RESEND_INTERVAL_S = 0.05
        card.prepare_publisher()
        with patch(
            "deep_robotics.lynx_m20.gas_sensor.socket.socket", return_value=relay
        ) as factory:
            try:
                self.assertEqual("running", card.dispatch("start", {})["state"])
                self.assertTrue(fresh.wait(2))
                self.assertTrue(card.dispatch("info", {})["fresh"])
            finally:
                self.assertEqual("idle", card.stop()["state"])
            factory.assert_called_once()
            relay.close.assert_called_once()
            self.assertEqual(2, relay.send.call_count)

    def test_initial_registration_hard_error_closes_socket(self):
        relay = Mock()
        relay.send.side_effect = OSError("permission denied")
        nodes = types.SimpleNamespace(core=Mock())
        self._patch_modules({"std_msgs.msg": types.SimpleNamespace(String=type("String", (), {}))})
        card = GasSensorPlugin(
            nodes, {"enabled": True, "allow_exclusive_registration": True}, "test"
        )
        card.prepare_publisher()
        with patch("deep_robotics.lynx_m20.gas_sensor.socket.socket", return_value=relay):
            self.assertEqual("error", card.dispatch("start", {})["state"])
        self.assertIsNone(card.worker)
        info = card.dispatch("info", {})
        self.assertEqual("error", info["state"])
        self.assertEqual("gas relay unavailable", info["error"])
        self.assertFalse(info["fresh"])
        self.assertEqual("—", info["Oxygen"])
        frame = json.loads(card.publisher.publish.call_args.args[0].data)
        self.assertEqual(info["error"], frame["error"])
        self.assertFalse(frame["fresh"])
        relay.close.assert_called_once()
        relay.recv.assert_not_called()
        self.assertEqual("idle", card.stop()["state"])
        self.assertNotIn("error", card.dispatch("info", {}))

    def test_exceptional_worker_exit_attempts_final_invalidation(self):
        self._patch_modules({"std_msgs.msg": types.SimpleNamespace(String=type("String", (), {}))})
        for scenario in ("transient_publish", "persistent_publish", "resend_error"):
            with self.subTest(scenario=scenario):
                relay, nodes = Mock(), types.SimpleNamespace(core=Mock())
                card = GasSensorPlugin(
                    nodes, {"enabled": True, "allow_exclusive_registration": True}, "test"
                )
                card.worker = Mock()
                card.prepare_publisher()
                now, attempted, delivered = [0.0], [], []

                def recv(_size):
                    if relay.recv.call_count == 1:
                        return packet()
                    now[0] = 16.0
                    raise socket.timeout()

                def publish(msg):
                    frame = json.loads(msg.data)
                    attempted.append(frame)
                    if not frame["fresh"] and (
                        scenario == "persistent_publish"
                        or (scenario == "transient_publish" and len(attempted) == 2)
                    ):
                        raise RuntimeError("publish failed")
                    delivered.append(frame)

                relay.recv.side_effect = recv
                relay.send.side_effect = PermissionError("registration failed")
                card.publisher.publish.side_effect = publish
                with patch(
                    "deep_robotics.lynx_m20.gas_sensor.monotonic", side_effect=lambda: now[0]
                ):
                    card._loop(relay)
                relay.close.assert_called_once()
                self.assertTrue(attempted[0]["fresh"])
                # One final retry is reserved for a failed disconnect notification.
                self.assertEqual(4 if scenario == "persistent_publish" else 3, len(attempted))
                final = attempted[-1]
                self.assertEqual(
                    ("error", False, "—"), (final["state"], final["fresh"], final["Oxygen"])
                )
                info = card.dispatch("info", {})
                self.assertFalse(info["fresh"])
                self.assertEqual("gas relay disconnected", info["error"])
                self.assertEqual(info["error"], final["error"])
                if scenario != "persistent_publish":
                    self.assertEqual(final, delivered[-1])


if __name__ == "__main__":
    unittest.main()
