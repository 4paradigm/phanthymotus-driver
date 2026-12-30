"""Compact regression set for the Lynx M20 Pro read-only six-gas card."""
import json
import socket
import sys
import time
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from deep_robotics.lynx_m20.gas_sensor import GasSensorPlugin, decode_frame, gas_config

# Reconstructed from the 2026-12-08 relay observation, with JSON whitespace normalized.
RELAY_FRAME = (
    b'"\x01\x0f\x01\x01\xf1'
    b'[{"name":"CO","value":"0.00","unit":"PPM","alarmStatus":"0","magnification":"10"},'
    b'{"name":"H2S","value":"0.00","unit":"PPM","alarmStatus":"0","magnification":"100"},'
    b'{"name":"O2","value":"20.91","unit":"%VOL","alarmStatus":"0","magnification":"100"},'
    b'{"name":"EX","value":"0.00","unit":"%LEL","alarmStatus":"0","magnification":"10"},'
    b'{"name":"CO2","value":"277.00","unit":"PPM","alarmStatus":"0","magnification":"1"},'
    b'{"name":"NOX","value":"0.00","unit":"PPM","alarmStatus":"0","magnification":"100"}]'
)
AUTHORIZED = {"enabled": True, "allow_exclusive_registration": True}
SOCKET = "deep_robotics.lynx_m20.gas_sensor.socket.socket"


def packet(rows=None):
    if rows is None:
        return RELAY_FRAME
    data = json.dumps(rows).encode()
    return bytes.fromhex("22010f01") + len(data).to_bytes(2, "big") + data


class ProtocolTests(unittest.TestCase):
    def test_decodes_the_observed_relay_frame(self):
        expected = {"co": 0.0, "h2s": 0.0, "o2": 20.91, "ex": 0.0, "co2": 277.0, "nox": 0.0}
        self.assertEqual(expected, decode_frame(RELAY_FRAME))

    def test_rejects_malformed_frames_and_unverified_channels(self):
        rows = json.loads(RELAY_FRAME[6:])
        bad = {
            "header": b"\x00" + RELAY_FRAME[1:],
            "length": RELAY_FRAME[:-1],
            "duplicate": packet(rows[:5] + [rows[0]]),
            "extra channel": packet(rows + [{"name": "NH3", "value": "1", "unit": "PPM"}]),
            "unit": packet([{**rows[0], "unit": "ppm"}] + rows[1:]),
            "nonfinite": packet([{**rows[0], "value": "NaN"}] + rows[1:]),
            "boolean": packet([{**rows[0], "value": True}] + rows[1:]),
        }
        for name, raw in bad.items():
            with self.subTest(name=name), self.assertRaises(ValueError):
                decode_frame(raw)

    def test_deployment_switches_fail_closed(self):
        self.assertEqual({"enabled": False}, gas_config({"gas_sensor": "yes"}))
        self.assertTrue(gas_config({})["enabled"])
        with patch.dict("os.environ", {"M20_GAS_SENSOR_ENABLED": " False "}):
            self.assertFalse(gas_config({})["enabled"])
        with patch.dict("os.environ", {"M20_GAS_RELAY_EXCLUSIVE": "yes"}):
            self.assertFalse(GasSensorPlugin(Mock(), AUTHORIZED, "test").exclusive_authorized)


class LifecycleTests(unittest.TestCase):
    def setUp(self):
        modules = {"std_msgs.msg": types.SimpleNamespace(String=type("String", (), {}))}
        patcher = patch.dict(sys.modules, modules)
        patcher.start()
        self.addCleanup(patcher.stop)

    def card(self):
        card = GasSensorPlugin(Mock(), AUTHORIZED, "test")
        card.prepare_publisher()
        self.addCleanup(card.stop)
        return card

    def run_relay(self, card, relay):
        with patch(SOCKET, return_value=relay) as factory:
            self.assertEqual("running", card.dispatch("start", {})["state"])
            card.worker.join(2)
        self.assertFalse(card.worker.is_alive())
        factory.assert_called_once()
        relay.close.assert_called_once()

    @staticmethod
    def frames(card):
        return [json.loads(call.args[0].data) for call in card.publisher.publish.call_args_list]

    def test_receives_publishes_and_releases_the_relay(self):
        relay = Mock()
        relay.recv.side_effect = [packet(), socket.timeout(), OSError("closed")]
        card = self.card()
        self.run_relay(card, relay)
        relay.connect.assert_called_once_with(("127.0.0.1", 8686))
        relay.send.assert_called_once_with(b"read")
        sample, final = self.frames(card)
        readings = {key: value for key, value in sample.items() if key not in ("state", "fresh", "age_s")}
        self.assertEqual(
            {"Carbon Monoxide": "0.00 ppm", "Hydrogen Sulfide": "0.00 ppm", "Oxygen": "20.91 %VOL",
             "Combustible Gas": "0.00 %LEL", "Carbon Dioxide": "277.00 ppm", "Nitrogen Oxides": "0.00 ppm"},
            readings)
        self.assertEqual(("running", True), (sample["state"], sample["fresh"]))
        self.assertEqual(("gas relay disconnected", "—", False), (final["error"], final["Oxygen"], final["fresh"]))
        info = card.dispatch("info", {})
        self.assertEqual(("error", "—"), (info["state"], info["Oxygen"]))
        self.assertEqual(card.get_tool()["topic_out"], info["topic_out"])
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        self.assertEqual("idle", self.frames(card)[-1]["state"])

    def test_unconfirmed_stop_blocks_reopening_the_relay(self):
        card = self.card()
        card.worker = Mock()
        card.worker.is_alive.return_value = True
        self.assertEqual("gas worker has not stopped; retry stop", card.dispatch("stop", {})["error"])
        with patch(SOCKET) as sock:
            blocked = card.dispatch("start", {})
        sock.assert_not_called()
        self.assertEqual(("error", "gas stop not confirmed; retry stop"), (blocked["state"], blocked["error"]))
        card.worker.is_alive.return_value = False
        self.assertEqual("idle", card.dispatch("stop", {})["state"])

    def test_publish_failure_followed_by_silence_revokes_last_reading(self):
        relay = Mock()
        relay.recv.side_effect = [packet(), packet(), socket.timeout(), socket.timeout(), OSError()]
        card = self.card()
        delivered, failed = [], set()

        def publish(msg):
            frame = json.loads(msg.data)
            # Lose the second reading and the first disconnect notification once each.
            if (frame["fresh"] and delivered) or frame.get("error") == "gas relay disconnected":
                if frame["state"] not in failed:
                    failed.add(frame["state"])
                    raise RuntimeError("temporary DDS failure")
            delivered.append(frame)

        card.publisher.publish.side_effect = publish
        self.run_relay(card, relay)
        first, invalid, final = delivered
        self.assertTrue(first["fresh"])
        self.assertEqual(("gas telemetry publication failed", False, "—"),
                         (invalid["error"], invalid["fresh"], invalid["Oxygen"]))
        self.assertEqual("gas relay disconnected", final["error"])
        self.assertEqual(final["error"], card.dispatch("info", {})["error"])

    def test_transient_publish_failure_recovers_on_same_receiver(self):
        relay = Mock()
        relay.recv.side_effect = [packet(), packet(), OSError("closed")]
        card = self.card()
        card.publisher.publish.side_effect = [RuntimeError("temporary"), None, None]
        self.run_relay(card, relay)
        frames = self.frames(card)
        self.assertTrue(frames[1]["fresh"])
        self.assertNotIn("error", frames[1])
        self.assertFalse(frames[-1]["fresh"])

    def test_refused_or_silent_relay_is_re_registered_on_the_same_socket(self):
        relay = Mock()
        relay.send.side_effect = [ConnectionRefusedError(), None]
        received = []

        def recv(_size):
            if relay.send.call_count < 2:
                time.sleep(0.01)
                # A restarting relay yields timeouts and ICMP port-unreachable.
                raise ConnectionRefusedError() if relay.recv.call_count % 2 else socket.timeout()
            if not received:
                received.append(True)
                return packet()
            raise OSError("closed")

        relay.recv.side_effect = recv
        card = self.card()
        card.RESEND_INTERVAL_S = 0.05
        self.run_relay(card, relay)
        self.assertEqual([((b"read",),), ((b"read",),)], [c[:1] for c in relay.send.call_args_list])
        frames = self.frames(card)
        self.assertTrue(any(frame["fresh"] for frame in frames))
        self.assertEqual("gas relay disconnected", frames[-1]["error"])


if __name__ == "__main__":
    unittest.main()
