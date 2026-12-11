"""Q1 light card and shared-link contract tests. Uses no hardware or DDS network."""
import importlib.util
import sys
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import Queue
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import jsonschema
import yaml

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER.parents[1]))
sys.path.insert(0, str(DRIVER))

from common.vendor_runtime import DriverBundle
from led import EFFECTS, SERVICE, LedCard, command_for
from led_robot import LedTransport
from vendor_link import LinkSession, VendorLink


class CardTest(unittest.TestCase):
    def setUp(self):
        self.link = Mock()
        self.link.state.return_value = "ready"
        self.card = LedCard(self.link)

    def test_custom_modes_and_preset_allowlist(self):
        rgb = {"r": 0, "g": 128, "b": 255}
        self.assertEqual(command_for("steady", rgb), {"led_strip_mode": 255, **rgb, "period": 0})
        for action, mode in (("breathe", 254), ("blink", 255)):
            for period in (1, 65535):
                with self.subTest(action=action, period=period):
                    self.assertEqual(command_for(action, {**rgb, "period_ms": period}),
                                     {"led_strip_mode": mode, **rgb, "period": period})
        self.assertEqual(command_for("off", {}), {"led_strip_mode": 0, "r": 0, "g": 0, "b": 0, "period": 0})
        self.assertEqual({key: command_for("effect", {"effect": key})["led_strip_mode"] for key in EFFECTS},
                         {"green_flow": 1, "rainbow": 2, "dancing": 3, "twinkle": 4, "tail_increase": 5,
                          "tail_decrease": 6, "white_flow": 16, "white_on": 17, "white_breath": 20})

    def test_invalid_input_never_reaches_the_link(self):
        self.card.start()
        args = {"r": 0, "g": 0, "b": 80, "period_ms": 500}
        for action, params in (("steady", {"r": 1}), ("steady", {**args, "r": True}),
                               ("steady", {**args, "b": 256}), ("blink", {**args, "period_ms": 0}),
                               ("breathe", {**args, "period_ms": 65536}), ("effect", {"effect": 11}),
                               ("effect", {"effect": "display_fault"})):
            with self.subTest(action=action, params=params):
                reply = self.card.dispatch(action, params)
                self.assertEqual(reply["code"], "INVALID_ARGUMENT")
                self.assertFalse(reply["command_sent"])
        self.link.request.assert_not_called()

    def test_cold_start_and_stop_send_no_light_command_or_shared_cancellation(self):
        self.assertEqual(self.card.dispatch("off", {})["code"], "STOPPED")
        self.assertEqual(self.card.dispatch("start", {})["state"], "ready")
        self.link.request.return_value = {"service_ready": True}
        info = self.card.dispatch("info", {})
        self.assertTrue(info["service_ready"])
        self.assertEqual(info["hardware_state"]["state"], "unknown")
        self.assertEqual(self.link.request.call_args.args[:2], ("light", None))
        self.assertEqual(self.card.dispatch("stop", {})["state"], "idle")
        self.assertEqual(self.card.dispatch("off", {})["code"], "STOPPED")
        self.assertEqual(self.link.request.call_count, 1)
        self.link.close.assert_not_called()
        self.link.cancel.assert_not_called()

    def test_write_once_and_keep_unknown_receipt(self):
        self.card.start()
        rgb = {"r": 0, "g": 0, "b": 80}
        self.link.request.return_value = {
            "state": "unknown", "accepted": None, "command_sent": None, "execution_confirmed": False,
            "message": "SDK reply lost",
        }
        reply = self.card.dispatch("steady", rgb)
        self.assertIsNone(reply["accepted"])
        self.assertFalse(reply["execution_confirmed"])
        self.assertEqual(self.link.request.call_count, 1)
        self.assertEqual(self.link.request.call_args.args[:2], ("light", command_for("steady", rgb)))
        self.link.request.return_value = {"service_ready": True}
        self.assertEqual(self.card.dispatch("info", {})["last_request"], reply)

    def test_standard_bundle_registers_manifest_cards_and_uses_the_shared_link(self):
        # Only replace ROS system resources. Let build_plugins construct the actual cards.
        modules = {"rclpy.node": NS(Node=Mock()), "rclpy.qos": NS(QoSProfile=Mock(), ReliabilityPolicy=Mock()),
                   "std_msgs.msg": NS(String=Mock()), "audio_msgs.msg": NS(AudioChunk=Mock())}
        spec = importlib.util.spec_from_file_location("q1_light_entry", DRIVER / "main.py")
        entry = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modules):
            spec.loader.exec_module(entry)
            with patch("battery.Node"), patch("multiprocessing.get_context"), \
                    patch.object(entry, "VendorLink", return_value=self.link):
                bundle = DriverBundle(entry.build_plugins({"ros": {"robot_domain_id": 93}}, "test", Mock()))
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        tools = {tool["name"]: tool for tool in bundle.get_all_tools()}
        self.assertCountEqual([(name, tool["type"]) for name, tool in tools.items()],
                              [(card["name"], card["type"]) for card in manifest["cards"]])
        self.assertEqual(tools["light"]["type"], "actuator")
        self.assertTrue({"battery", "mic", "loco_state", "loco", "loco_relative_move", "preset_postures"} <= tools.keys())
        validator = jsonschema.Draft202012Validator(tools["light"]["inputSchema"])
        self.assertTrue(validator.is_valid({"action": "steady", "r": 0, "g": 0, "b": 80}))
        self.assertFalse(validator.is_valid({"action": "blink", "r": 0, "g": 0, "b": 80}))
        self.assertNotIn("x-completion", tools["light"]["inputSchema"])
        bundle.dispatch("light", {"action": "start"})
        self.link.request.return_value = {"service_ready": True}
        self.assertTrue(bundle.dispatch("light", {"action": "info"})["service_ready"])
        self.assertEqual(self.link.request.call_args.args[:2], ("light", None))


class VendorLightTest(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.client = self.node.create_client.return_value
        self.client.service_is_ready.return_value = True
        self.send = Mock()
        self.service = NS(Request=lambda: NS(request=NS(header=NS())))
        with patch.dict(sys.modules, {"aimdk_msgs.srv": NS(LedStripCommand=self.service)}):
            self.light = LedTransport(self.node, self.send)
        self.node.create_client.assert_called_once_with(self.service, SERVICE)
        self.session = LinkSession(Mock(), self.send, light=self.light)
        self.command = command_for("blink", {"r": 0, "g": 16, "b": 80, "period_ms": 500})

    def test_shared_session_sends_sdk_fields_and_requires_both_success_codes(self):
        for code, status, expected in ((0, 1, "accepted"), (1, 1, "rejected"), (0, 0, "rejected")):
            with self.subTest(code=code, status=status):
                future = self.client.call_async.return_value
                future.done.return_value = True
                future.result.return_value = NS(header=NS(header=NS(code=code), status=NS(value=status), message=""))
                self.session.handle("light", "rid", self.command, time.monotonic() + 1)
                self.session.tick()
                self.client.call_async.assert_called_once()
                request = self.client.call_async.call_args.args[0]
                self.assertEqual(request.request.header.stamp, self.node.get_clock().now().to_msg())
                self.assertEqual({key: getattr(request, key) for key in self.command}, self.command)
                self.assertEqual(self.send.call_args.args[0][:2], ("reply", "rid"))
                receipt = self.send.call_args.args[0][2]
                self.assertEqual(receipt["state"], expected)
                self.assertFalse(receipt["execution_confirmed"])
                self.client.call_async.reset_mock()
                self.send.reset_mock()

    def test_service_discovery_and_expired_work_never_write(self):
        self.client.service_is_ready.return_value = False
        self.session.handle("light", "info", None, time.monotonic() + 1)
        self.assertFalse(self.send.call_args.args[0][2]["service_ready"])
        self.session.handle("light", "write", self.command, time.monotonic() + 1)
        self.assertFalse(self.send.call_args.args[0][2]["command_sent"])
        self.client.service_is_ready.return_value = True
        self.session.handle("light", "expired", self.command, time.monotonic() - 1)
        self.assertFalse(self.send.call_args.args[0][2]["command_sent"])
        self.client.call_async.assert_not_called()

    def test_pending_light_does_not_delay_stop_move_or_retry_after_timeout(self):
        motion = Mock()
        motion.state = {"busy": True}
        motion.handle.return_value = {"state": "stopping"}
        session = LinkSession(Mock(), self.send, motion=motion, light=self.light)
        self.client.call_async.return_value.done.return_value = False
        with patch("led_robot.time.monotonic", return_value=100):
            session.handle("light", "light-1", self.command, 101.5)
            session.handle("locomotion", "stop", ("stop_move", {}), 101.5)
        motion.handle.assert_called_once_with("stop_move", {}, None)
        self.assertEqual(self.send.call_args.args[0], ("reply", "stop", {"state": "stopping"}))
        # A transport callback arriving after the deadline cannot confirm this write.
        self.client.call_async.return_value.done.return_value = True
        with patch("led_robot.time.monotonic", return_value=102):
            session.tick()
            session.tick()
        self.client.call_async.assert_called_once()
        self.assertEqual(self.send.call_count, 2)
        _, rid, reply = self.send.call_args.args[0]
        self.assertEqual((rid, reply["state"]), ("light-1", "unknown"))
        self.assertTrue(reply["command_sent"])
        self.assertIsNone(reply["accepted"])

    def test_parent_link_routes_out_of_order_light_and_motion_replies(self):
        sent = Queue()
        link = VendorLink(93)
        link._ready = True
        link._conn = NS(send=sent.put)
        with ThreadPoolExecutor(max_workers=2) as pool:
            light = pool.submit(link.request, "light", self.command, 2)
            kind, light_id, _, _ = sent.get(timeout=1)
            self.assertEqual(kind, "light")
            stop = pool.submit(link.request, "locomotion", ("stop_move", {}), 2)
            kind, stop_id, _, _ = sent.get(timeout=1)
            self.assertEqual(kind, "locomotion")
            link._route(("reply", stop_id, {"state": "stopping"}))
            self.assertEqual(stop.result(timeout=1), {"state": "stopping"})
            self.assertFalse(light.done())
            link._route(("reply", light_id, {"state": "accepted"}))
            self.assertEqual(light.result(timeout=1), {"state": "accepted"})


if __name__ == "__main__":
    unittest.main()
