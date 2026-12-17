"""Tests for the Lynx M20 Pro opt-in Hikvision PTZ control actuator card."""

from __future__ import annotations

import importlib.util
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import yaml

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20.ptz import PTZControl, build, response_ok

DRIVER = Path(__file__).resolve().parents[1] / "deep_robotics" / "lynx_m20"
OK = b"<ResponseStatus><statusCode>1</statusCode><subStatusCode>ok</subStatusCode></ResponseStatus>"
CAP = (
    b'<PTZAbsoluteEx>'
    b'<azimuth min="0" max="360"/>'
    b'<elevation min="-20" max="90"/>'
    b'<absoluteZoom min="1" max="20"/>'
    b"</PTZAbsoluteEx>"
)
POS = b"<PTZAbsoluteEx><azimuth>10</azimuth><elevation>5</elevation><absoluteZoom>2</absoluteZoom></PTZAbsoluteEx>"


def make_cfg(**overrides) -> dict:
    base = {
        "enabled": True,
        "allow_control": True,
        "exclusive_control_verified": True,
        "momentary_verified": True,
        "installation_clearance_verified": True,
        "absolute_stop_verified": True,
        "channel_id": 1,
        "speed_limit": 10,
        "absolute_limits": {"azimuth": [0, 30], "elevation": [0, 20], "absoluteZoom": [1, 5]},
    }
    base.update(overrides)
    return base


def _load_device_module():
    spec = importlib.util.spec_from_file_location("ptz_test_device", DRIVER / "device.py")
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    with patch.object(sys, "path", [str(DRIVER), *sys.path]):
        spec.loader.exec_module(module)
    return module


class PtzContractAndRegistrationTests(unittest.TestCase):
    def test_standard_variant_never_registers_ptz_and_pro_requires_explicit_enable(self):
        device = _load_device_module()

        def make_nodes(cfg, _namespace, _ros2):
            pro = cfg.get("model_variant") == "pro"
            return SimpleNamespace(
                is_pro=pro,
                streams={},
                rtsp_streams={},
                motion_event_topic="/test/events",
                core=Mock(),
                robot=Mock(),
                close=Mock(),
                state_output=[],
            )

        for variant, ptz_cfg, expected in (
            ("standard", make_cfg(enabled=True), False),
            ("standard", {"enabled": False}, False),
            ("pro", {"enabled": False}, False),
            ("pro", None, False),
            ("pro", make_cfg(enabled=True), True),
        ):
            with self.subTest(variant=variant, expected=expected):
                cfg = {"model_variant": variant, "battery": {"enabled": False}}
                if ptz_cfg is not None:
                    cfg["ptz"] = ptz_cfg
                with patch.dict("os.environ", {}, clear=True), patch.object(device, "M20Nodes", side_effect=make_nodes):
                    bundle = DriverBundle(device.build_plugins(cfg, "test", Mock()))
                names = {tool["name"] for tool in bundle.get_all_tools()}
                self.assertEqual(expected, "ptz" in names)

        with patch.dict("os.environ", {}, clear=True), patch.object(device, "M20Nodes", side_effect=make_nodes):
            with self.assertRaises(ValueError):
                device.build_plugins({"model_variant": "pro", "battery": {"enabled": False}, "ptz": "invalid"}, "test", Mock())

    def test_manifest_dockerfile_config_and_optional_override_contract(self):
        copies = {
            name
            for line in (DRIVER / "Dockerfile").read_text(encoding="utf-8").splitlines()
            if line.startswith("COPY ")
            for name in line.split()[1:-1]
        }
        self.assertTrue({"hikvision_client.py", "ptz.py"} <= copies)
        self.assertNotIn("name: ptz,", (DRIVER / "driver.yaml").read_text(encoding="utf-8"))

        shipped = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        self.assertIs(shipped["ptz"]["enabled"], False)
        self.assertIs(shipped["ptz"]["allow_control"], False)
        self.assertIs(shipped["ptz"]["allow_plain_http"], False)

        override = yaml.safe_load((DRIVER / "deploy/hikvision.override.yml").read_text(encoding="utf-8"))
        svc = override["services"]["deep-robotics-lynx-m20"]
        self.assertEqual("pro", svc["environment"]["M20_MODEL_VARIANT"])
        self.assertEqual(3, len(svc["volumes"]))
        for mount in svc["volumes"]:
            self.assertEqual("bind", mount["type"])
            self.assertIs(mount["read_only"], True)
            self.assertIs(mount["bind"]["create_host_path"], False)
            self.assertTrue(mount["target"].startswith("/run/secrets/"))

    def test_schema_declares_dangerous_resource_and_per_action_requirements(self):
        tool_def = build(None, "test", {}).get_tool()
        self.assertEqual(("ptz", "actuator"), (tool_def["name"], tool_def["type"]))
        schema = tool_def["inputSchema"]
        self.assertTrue(schema["x-is-dangerous"])
        self.assertEqual(["ptz"], schema["x-resource"])
        self.assertEqual(["confirm"], schema["x-action-params"]["move"]["required"])
        self.assertEqual(["zoom", "confirm"], schema["x-action-params"]["zoom"]["required"])
        self.assertEqual(["pan", "tilt", "zoom", "confirm"], schema["x-action-params"]["move_to"]["required"])
        self.assertEqual([False, True], schema["properties"]["confirm"]["enum"])
        self.assertNotIn("ptz_state", tool_def["description"])


class PtzSafetyAndConcurrencyTests(unittest.TestCase):
    def test_idle_lifecycle_and_unknown_action_never_write(self):
        client = Mock()
        card = PTZControl(make_cfg(), client)
        self.assertEqual("ready", card.dispatch("start", {})["state"])
        self.assertEqual("ready", card.dispatch("info", {})["state"])
        self.assertEqual("idle", card.dispatch("stop", {})["state"])
        with self.assertRaises(ValueError):
            card.dispatch("unknown_action", {})
        client.request.assert_not_called()

    def test_installation_timeout_and_argument_guards_precede_device_io(self):
        for changes in (
            {"installation_clearance_verified": False},
            {"request_timeout_s": True},
            {"request_timeout_s": 5},
            {"speed_limit": True},
        ):
            client = Mock()
            card = PTZControl(make_cfg(**changes), client)
            self.assertEqual("error", card.dispatch("move", {"pan": 1, "confirm": True})["state"])
            client.request.assert_not_called()

        for action, args in (
            ("move", {"pan": True, "confirm": True}),
            ("move", {"pan": 11, "confirm": True}),
            ("move", {"pan": float("nan"), "confirm": True}),
            ("move", {"pan": 2}),
            ("move", {"pan": 2, "duration_ms": 5000, "confirm": True}),
            ("move", {"pan": 2, "confirm": True, "extra_bad": 1}),
            ("zoom", {"zoom": 1, "pan": 2, "confirm": True}),
        ):
            with self.subTest(action=action, args=args):
                client = Mock()
                card = PTZControl(make_cfg(), client)
                self.assertEqual("error", card.dispatch(action, args)["state"])
                client.request.assert_not_called()

    def test_bounded_move_accepts_canvas_instance_id_and_sends_momentary_then_zero(self):
        client = Mock()
        client.request.return_value = OK
        card = PTZControl(make_cfg(), client)
        result = card.dispatch("move", {"pan": 5, "duration_ms": 100, "confirm": True, "instance_id": "card-1"})
        self.assertEqual("accepted", result["state"])
        self.assertTrue(result["stop_acknowledged"])
        self.assertFalse(result["physical_confirmed"])
        calls = client.request.call_args_list
        self.assertTrue(calls[0].args[0].endswith("/momentary"))
        self.assertIn(b"<duration>100</duration>", calls[0].kwargs["data"])
        self.assertTrue(calls[-1].args[0].endswith("/continuous"))
        self.assertIn(b"<pan>0</pan>", calls[-1].kwargs["data"])

    def test_write_timeout_still_attempts_zero_and_stop_failure_latches(self):
        client = Mock()
        client.request.side_effect = [TimeoutError(), OSError()]
        card = PTZControl(make_cfg(), client)
        result = card.dispatch("move", {"pan": 1, "confirm": True})
        self.assertEqual("error", result["state"])
        self.assertTrue(card.stop_unconfirmed)
        self.assertEqual("error", card.dispatch("info", {})["state"])
        self.assertTrue(client.request.call_args_list[-1].args[0].endswith("/continuous"))
        self.assertTrue(all(c.kwargs["timeout"] == 0.5 for c in client.request.call_args_list))

        # Latched state blocks subsequent moves without I/O.
        self.assertEqual("error", card.dispatch("move", {"pan": 1, "confirm": True})["state"])
        self.assertEqual(2, client.request.call_count)

        # Explicit stopmotion clears the latch once acknowledged.
        client.request.side_effect = None
        client.request.return_value = OK
        self.assertEqual("idle", card.dispatch("stopmotion", {})["state"])
        self.assertFalse(card.stop_unconfirmed)
        self.assertEqual("ready", card.dispatch("info", {})["state"])

    def test_concurrent_move_to_is_serialized_and_stop_cancels_before_put(self):
        in_cap = threading.Event()
        release_cap = threading.Event()
        puts: list[str] = []
        client = Mock()

        def request(path, **kwargs):
            if path.endswith("/absoluteEx/capabilities"):
                in_cap.set()
                release_cap.wait(1.0)
                return CAP
            if path.endswith("/absoluteEx") and kwargs.get("method") == "PUT":
                puts.append(path)
                return OK
            return OK

        client.request.side_effect = request
        card = PTZControl(make_cfg(), client)
        first_result: list[dict] = []
        worker = threading.Thread(
            target=lambda: first_result.append(card.dispatch("move_to", {"pan": 10, "tilt": 5, "zoom": 2, "confirm": True})),
            daemon=True,
        )
        worker.start()
        self.assertTrue(in_cap.wait(1.0))

        # Concurrent move_to is rejected immediately while first move_to owns the lock.
        busy = card.dispatch("move_to", {"pan": 15, "tilt": 5, "zoom": 2, "confirm": True})
        self.assertEqual("error", busy["state"])
        self.assertIn("active", busy["error"])

        # Concurrent stopmotion sets stop_event and serializes behind the command lock,
        # cancelling the first move_to BEFORE it ever sends PUT /absoluteEx!
        stop_result: list[dict] = []
        stopper = threading.Thread(target=lambda: stop_result.append(card.dispatch("stopmotion", {})), daemon=True)
        stopper.start()
        time.sleep(0.05)
        release_cap.set()
        worker.join(1.5)
        stopper.join(1.5)

        self.assertFalse(worker.is_alive())
        self.assertFalse(stopper.is_alive())
        self.assertEqual([], puts)
        self.assertEqual("error", first_result[0]["state"])
        self.assertEqual("idle", stop_result[0]["state"])
        self.assertTrue(stop_result[0]["stop_acknowledged"])

    def test_stopmotion_interrupts_active_pulse_and_absolute_poll_immediately(self):
        entered = threading.Event()
        zero = threading.Event()
        client = Mock()

        def pulse_request(path, **kwargs):
            if path.endswith("/momentary"):
                entered.set()
            if path.endswith("/continuous"):
                zero.set()
            return OK

        client.request.side_effect = pulse_request
        card = PTZControl(make_cfg(), client)
        result: list[dict] = []
        worker = threading.Thread(
            target=lambda: result.append(card.dispatch("move", {"pan": 1, "duration_ms": 1000, "confirm": True})),
            daemon=True,
        )
        worker.start()
        self.assertTrue(entered.wait(1.0))
        started = time.monotonic()
        stopped = card.dispatch("stopmotion", {})
        worker.join(1.0)
        self.assertFalse(worker.is_alive())
        self.assertTrue(zero.is_set())
        self.assertLess(time.monotonic() - started, 0.5)
        self.assertTrue(stopped["stop_acknowledged"])
        self.assertEqual("error", result[0]["state"])
        self.assertTrue(result[0]["interrupted"])

        # Now verify stopmotion interrupts an active /absoluteEx feedback poll.
        entered.clear()
        abs_client = Mock()

        def abs_request(path, **kwargs):
            if path.endswith("/absoluteEx/capabilities"):
                return CAP
            if path.endswith("/absoluteEx") and kwargs.get("method") == "PUT":
                entered.set()
                return OK
            if path.endswith("/absoluteEx"):
                return b"<PTZAbsoluteEx><azimuth>0</azimuth><elevation>0</elevation><absoluteZoom>1</absoluteZoom></PTZAbsoluteEx>"
            return OK

        abs_client.request.side_effect = abs_request
        abs_card = PTZControl(make_cfg(), abs_client)
        abs_result: list[dict] = []
        abs_worker = threading.Thread(
            target=lambda: abs_result.append(abs_card.dispatch("move_to", {"pan": 10, "tilt": 5, "zoom": 2, "confirm": True})),
            daemon=True,
        )
        abs_worker.start()
        self.assertTrue(entered.wait(1.0))
        started = time.monotonic()
        abs_stopped = abs_card.dispatch("stopmotion", {})
        abs_worker.join(1.0)
        self.assertFalse(abs_worker.is_alive())
        self.assertLess(time.monotonic() - started, 0.5)
        self.assertTrue(abs_stopped["stop_acknowledged"])
        self.assertEqual("error", abs_result[0]["state"])

    def test_absolute_limits_capabilities_feedback_and_deadline_expiry(self):
        for limits in ({"azimuth": [10, 10]}, {"azimuth": [30, 0]}, {"azimuth": [False, 30]}, {"azimuth": [0, 10, 20]}):
            client = Mock()
            card = PTZControl(make_cfg(absolute_limits=limits), client)
            self.assertEqual("error", card.dispatch("move_to", {"pan": 10, "tilt": 5, "zoom": 2, "confirm": True})["state"])
            client.request.assert_not_called()

        # Out-of-installation-limit target sends zero requests.
        out_client = Mock()
        self.assertEqual(
            "error",
            PTZControl(make_cfg(), out_client).dispatch("move_to", {"pan": 31, "tilt": 5, "zoom": 2, "confirm": True})["state"],
        )
        out_client.request.assert_not_called()

        # Duplicate capability element rejects before PUT.
        dup_client = Mock()
        dup_client.request.return_value = CAP.replace(b"</PTZAbsoluteEx>", b'<azimuth min="0" max="360"/></PTZAbsoluteEx>')
        self.assertEqual(
            "error",
            PTZControl(make_cfg(), dup_client).dispatch("move_to", {"pan": 10, "tilt": 5, "zoom": 2, "confirm": True})["state"],
        )
        self.assertTrue(all(call.kwargs.get("method", "GET") == "GET" for call in dup_client.request.call_args_list))

        # Deadline expiry stops gimbal and refuses to claim arrival.
        ticks = iter([0.0, 0.0, 3.0, 3.0])
        exp_client = Mock()
        exp_client.request.side_effect = [CAP, OK, OK]
        exp_card = PTZControl(make_cfg(), exp_client, monotonic=lambda: next(ticks))
        expired = exp_card.dispatch("move_to", {"pan": 10, "tilt": 5, "zoom": 2, "confirm": True})
        self.assertEqual("error", expired["state"])
        self.assertFalse(expired["feedback_confirmed"])
        self.assertTrue(expired["stop_acknowledged"])

        # Confirmed target arrival within deadline succeeds cleanly.
        ok_client = Mock()
        ok_client.request.side_effect = [CAP, OK, POS, OK]
        ok_card = PTZControl(make_cfg(), ok_client)
        confirmed = ok_card.dispatch("move_to", {"pan": 10, "tilt": 5, "zoom": 2, "confirm": True})
        self.assertEqual("accepted", confirmed["state"])
        self.assertTrue(confirmed["feedback_confirmed"])
        self.assertTrue(confirmed["stop_acknowledged"])
        self.assertFalse(confirmed["physical_confirmed"])

    def test_response_ok_rejects_errors_and_duplicates(self):
        for xml in (
            b"<ResponseStatus><statusCode>4</statusCode></ResponseStatus>",
            b"<ResponseStatus><statusCode>1</statusCode><statusCode>1</statusCode></ResponseStatus>",
            b"<broken",
            b"<PTZStatus/>",
        ):
            with self.subTest(xml=xml), self.assertRaises(ValueError):
                response_ok(xml)


if __name__ == "__main__":
    unittest.main()
