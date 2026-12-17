"""Offline unit and runtime contract tests for Lynx M20 Pro read-only ptz_state."""

from __future__ import annotations

import http.client
import json
import os
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "deep_robotics/lynx_m20"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(DRIVER))

from common.vendor_runtime import DriverBundle
from deep_robotics.lynx_m20 import device as m20_device
from deep_robotics.lynx_m20.ptz_state import PTZStatePlugin, parse_status, stream_sample

RAW_NAMESPACED = (
    b'<?xml version="1.0" encoding="UTF-8"?>'
    b'<PTZStatus version="2.0" xmlns="http://www.hikvision.com/ver20/XMLSchema">'
    b"<AbsoluteHigh><elevation>4</elevation><azimuth>30</azimuth>"
    b"<absoluteZoom>10</absoluteZoom></AbsoluteHigh>"
    b"</PTZStatus>"
)
RAW_ZERO = (
    b"<PTZStatus><azimuth>0</azimuth><elevation>0.0</elevation>"
    b"<absoluteZoom>0</absoluteZoom></PTZStatus>"
)


class ParseStatusTests(unittest.TestCase):
    def test_parse_status_keeps_raw_values_and_leaves_unverified_units_null(self):
        sample = parse_status(RAW_NAMESPACED)
        self.assertEqual(
            {"azimuth": 30.0, "elevation": 4.0, "absoluteZoom": 10.0},
            sample["raw_status"],
        )
        self.assertIsNone(sample["pan_deg"])
        self.assertIsNone(sample["tilt_deg"])
        self.assertIsNone(sample["zoom_ratio"])
        self.assertIsNone(sample["moving"])
        self.assertIsNone(sample["preset_id"])
        self.assertFalse(sample["units_verified"])
        self.assertEqual("ISAPI PTZStatus", sample["source"])

        zero = parse_status(RAW_ZERO)
        self.assertEqual(
            {"azimuth": 0.0, "elevation": 0.0, "absoluteZoom": 0.0},
            zero["raw_status"],
        )

    def test_parse_status_rejects_malformed_missing_duplicate_nonfinite_and_dtd(self):
        invalid_payloads = (
            b"<bad",
            b"<ResponseStatus/>",
            b"<PTZStatus><azimuth>1</azimuth><elevation>2</elevation></PTZStatus>",
            b"<PTZStatus><azimuth>1</azimuth><azimuth>2</azimuth>"
            b"<elevation>3</elevation><absoluteZoom>4</absoluteZoom></PTZStatus>",
            b"<PTZStatus><azimuth>   </azimuth><elevation>2</elevation>"
            b"<absoluteZoom>3</absoluteZoom></PTZStatus>",
            b"<PTZStatus><azimuth>nan</azimuth><elevation>2</elevation>"
            b"<absoluteZoom>3</absoluteZoom></PTZStatus>",
            b"<PTZStatus><azimuth>inf</azimuth><elevation>2</elevation>"
            b"<absoluteZoom>3</absoluteZoom></PTZStatus>",
            b"<!DOCTYPE x><PTZStatus><azimuth>1</azimuth><elevation>2</elevation>"
            b"<absoluteZoom>3</absoluteZoom></PTZStatus>",
        )
        for raw in invalid_payloads:
            with self.subTest(raw=raw):
                with self.assertRaises(ValueError):
                    parse_status(raw)
        with self.assertRaises(ValueError):
            parse_status("not-bytes")

    def test_stream_sample_flattens_raw_scalars_and_omits_topic_out(self):
        fresh = stream_sample(
            {
                "state": "ready",
                "data_status": "fresh",
                "available": True,
                "raw_status": {"azimuth": 30.0, "elevation": 4.0, "absoluteZoom": 10.0},
                "pan_deg": None,
                "topic_out": [{"topic": "/x", "format": "data/json"}],
            }
        )
        self.assertNotIn("topic_out", fresh)
        self.assertEqual(30.0, fresh["raw_azimuth"])
        self.assertEqual(4.0, fresh["raw_elevation"])
        self.assertEqual(10.0, fresh["raw_absolute_zoom"])
        self.assertIsNone(fresh["pan_deg"])

        unavailable = stream_sample(
            {
                "state": "error",
                "data_status": "unavailable",
                "available": False,
                "raw_status": None,
            }
        )
        self.assertIsNone(unavailable["raw_azimuth"])
        self.assertIsNone(unavailable["raw_elevation"])
        self.assertIsNone(unavailable["raw_absolute_zoom"])


class PTZStateLifecycleTests(unittest.TestCase):
    def test_stream_lifecycle_passive_info_disconnect_and_restart(self):
        client = Mock()
        client.request.return_value = RAW_NAMESPACED
        samples: list[dict] = []
        received = threading.Event()

        def capture(sample: dict) -> None:
            samples.append(sample)
            received.set()

        card = PTZStatePlugin(
            {"enabled": True, "channel_id": 1, "frequency_hz": 10},
            client,
            namespace="test",
            publish=capture,
        )
        bundle = DriverBundle([card])
        self.addCleanup(bundle.stop_all)

        # Bundle startup and idle info must never poll the device.
        bundle.start_all()
        self.assertFalse(received.wait(0.05))
        client.request.assert_not_called()

        tool_def = card.get_tool()
        self.assertEqual("ptz_state", tool_def["name"])
        self.assertEqual("sensor", tool_def["type"])
        self.assertNotIn("configSchema", tool_def)
        self.assertEqual(
            [{"topic": "/test/lynx_m20/ptz_state", "format": "data/json"}],
            tool_def["topic_out"],
        )

        idle_info = card.dispatch("info", {})
        self.assertEqual("ready", idle_info["state"])
        self.assertEqual("idle", idle_info["stream_state"])
        self.assertFalse(idle_info["running"])
        client.request.assert_not_called()

        # Explicit start begins read-only GET polling and publishes flat scalars.
        started = card.dispatch("start", {})
        self.assertEqual("running", started["state"])
        self.assertEqual(tool_def["topic_out"], started["topic_out"])
        self.assertTrue(received.wait(1.0))
        self.assertEqual("fresh", samples[-1]["data_status"])
        self.assertEqual(30.0, samples[-1]["raw_azimuth"])
        self.assertEqual(4.0, samples[-1]["raw_elevation"])
        self.assertEqual(10.0, samples[-1]["raw_absolute_zoom"])
        self.assertIsNone(samples[-1]["pan_deg"])
        self.assertNotIn("topic_out", samples[-1])

        running_info = card.dispatch("info", {})
        self.assertEqual("running", running_info["state"])
        self.assertTrue(running_info["running"])
        self.assertGreaterEqual(running_info["published_messages"], 1)

        # Disconnection clears previous position fields on the stream.
        client.request.side_effect = OSError("source disconnected")
        received.clear()
        self.assertTrue(received.wait(1.0))
        self.assertEqual("unavailable", samples[-1]["data_status"])
        self.assertFalse(samples[-1]["available"])
        self.assertIsNone(samples[-1]["raw_status"])
        self.assertIsNone(samples[-1]["raw_azimuth"])
        self.assertIsNone(samples[-1]["raw_elevation"])
        self.assertIsNone(samples[-1]["raw_absolute_zoom"])

        # Stop halts polling cleanly without leaking samples afterwards.
        self.assertEqual({"state": "idle"}, card.dispatch("stop", {}))
        count_after_stop = len(samples)
        received.clear()
        self.assertFalse(received.wait(0.2))
        self.assertEqual(count_after_stop, len(samples))

        # On-demand query works while idle and does not start streaming.
        client.request.side_effect = None
        queried = card.dispatch("query", {})
        self.assertEqual("fresh", queried["data_status"])
        self.assertEqual(30.0, queried["raw_status"]["azimuth"])
        self.assertEqual("idle", card.dispatch("info", {})["stream_state"])

        # Restart succeeds after stop.
        received.clear()
        self.assertEqual("running", card.dispatch("start", {})["state"])
        self.assertTrue(received.wait(1.0))
        self.assertTrue(card.dispatch("info", {})["running"])
        self.assertEqual({"state": "idle"}, card.dispatch("stop", {}))

        # Every single ISAPI request must be a read-only GET to /status.
        for call in client.request.call_args_list:
            self.assertEqual(("/ISAPI/PTZCtrl/channels/1/status",), call.args)
            self.assertEqual("GET", call.kwargs.get("method"))

    def test_stop_latches_stop_unconfirmed_on_worker_timeout_and_recovers(self):
        entered = threading.Event()
        release = threading.Event()

        def slow_get(*args, **kwargs):
            entered.set()
            release.wait(2.0)
            return RAW_NAMESPACED

        client = Mock()
        client.request.side_effect = slow_get
        card = PTZStatePlugin(
            {"enabled": True, "channel_id": 1, "frequency_hz": 10},
            client,
            publish=lambda _sample: None,
            stop_timeout_s=0.05,
        )
        self.addCleanup(release.set)
        self.addCleanup(card.stop)

        self.assertEqual("running", card.dispatch("start", {})["state"])
        self.assertTrue(entered.wait(1.0))

        # Stop times out while request is still blocked -> stop_unconfirmed latched.
        unconfirmed = card.dispatch("stop", {})
        self.assertEqual("error", unconfirmed["state"])
        self.assertEqual("stopping", unconfirmed["stream_state"])
        self.assertTrue(unconfirmed["stop_unconfirmed"])

        # Passive info reflects stopping state; restart is blocked until confirmed.
        info = card.dispatch("info", {})
        self.assertEqual("error", info["state"])
        self.assertEqual("stopping", info["stream_state"])
        self.assertTrue(info["stop_unconfirmed"])

        blocked_start = card.dispatch("start", {})
        self.assertEqual("error", blocked_start["state"])
        self.assertTrue(blocked_start["stop_unconfirmed"])

        # Once the blocked request finishes, retrying stop confirms idle and unlocks restart.
        release.set()
        self.assertEqual({"state": "idle"}, card.dispatch("stop", {}))
        self.assertEqual("ready", card.dispatch("info", {})["state"])
        self.assertFalse(card.dispatch("info", {})["stop_unconfirmed"])

    def test_stop_fences_bridge_publisher_and_handles_fence_timeout(self):
        client = Mock()
        client.request.return_value = RAW_NAMESPACED
        published: list[dict] = []
        received = threading.Event()
        fence_calls = {"count": 0, "fail": True}

        def publish_msg(msg):
            published.append(json.loads(msg.data))
            received.set()

        def fence():
            fence_calls["count"] += 1
            if fence_calls["fail"]:
                raise TimeoutError("Core DDS queue drain timed out")

        publisher = SimpleNamespace(publish=publish_msg, fence=fence)
        core = Mock()
        core.create_publisher.return_value = publisher
        nodes = SimpleNamespace(core=core)

        class FakeString:
            def __init__(self, data=""):
                self.data = data

        with patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=FakeString)}):
            card = PTZStatePlugin(
                {"enabled": True, "channel_id": 1, "frequency_hz": 10},
                client,
                nodes=nodes,
                namespace="lynx_m20",
            )
            card.prepare_publisher()
            self.addCleanup(card.stop)

            self.assertEqual("running", card.dispatch("start", {})["state"])
            self.assertTrue(received.wait(1.0))
            self.assertEqual(30.0, published[-1]["raw_azimuth"])

            # Fence timeout keeps stop_unconfirmed latched and prevents restart.
            first_stop = card.dispatch("stop", {})
            self.assertEqual("error", first_stop["state"])
            self.assertTrue(first_stop["stop_unconfirmed"])
            self.assertEqual(1, fence_calls["count"])
            self.assertEqual("stopping", card.dispatch("info", {})["stream_state"])
            self.assertEqual("error", card.dispatch("start", {})["state"])

            # Once fence succeeds, retry stop clears stop_unconfirmed and returns idle.
            fence_calls["fail"] = False
            self.assertEqual({"state": "idle"}, card.dispatch("stop", {}))
            self.assertEqual(2, fence_calls["count"])
            self.assertEqual("ready", card.dispatch("info", {})["state"])

        core.destroy_node.assert_not_called()

    def test_disabled_invalid_config_publish_error_and_unknown_action(self):
        client = Mock()
        disabled = PTZStatePlugin({}, client)
        self.assertEqual("error", disabled.dispatch("query", {})["state"])
        self.assertEqual("error", disabled.dispatch("info", {})["state"])
        self.assertEqual("error", disabled.dispatch("start", {})["state"])
        self.assertEqual({"state": "idle"}, disabled.dispatch("stop", {}))
        client.request.assert_not_called()

        with self.assertRaises(ValueError):
            disabled.dispatch("move", {})

        for bad_cfg in (
            "bad",
            {"frequency_hz": 0},
            {"frequency_hz": -1},
            {"frequency_hz": 11},
            {"frequency_hz": True},
            {"frequency_hz": float("nan")},
            {"request_timeout_s": 0},
            {"request_timeout_s": 3.5},
            {"request_timeout_s": False},
        ):
            with self.subTest(bad_cfg=bad_cfg):
                with self.assertRaises(ValueError):
                    PTZStatePlugin(bad_cfg, client)

        bad_channel = PTZStatePlugin(
            {"enabled": True, "channel_id": None},
            client,
            publish=lambda _s: None,
        )
        self.assertEqual("error", bad_channel.dispatch("start", {})["state"])
        self.assertEqual("unavailable", bad_channel.dispatch("query", {})["data_status"])
        client.request.assert_not_called()

        # Publish error is surfaced cleanly without killing the worker.
        client.request.return_value = RAW_NAMESPACED
        publish_called = threading.Event()

        def failing_publish(_payload):
            publish_called.set()
            raise RuntimeError("bridge down")

        card = PTZStatePlugin(
            {"enabled": True, "channel_id": 1, "frequency_hz": 10},
            client,
            publish=failing_publish,
        )
        self.addCleanup(card.stop)
        self.assertEqual("running", card.dispatch("start", {})["state"])
        self.assertTrue(publish_called.wait(1.0))
        info = card.dispatch("info", {})
        self.assertEqual("running", info["state"])
        self.assertEqual("RuntimeError", info["last_publish_error"])
        self.assertFalse(info["available"])
        self.assertEqual({"state": "idle"}, card.dispatch("stop", {}))

    def test_http_exception_recovery_info_copy_and_closed_guard(self):
        client = Mock()
        client.request.return_value = RAW_NAMESPACED
        samples: list[dict] = []
        received = threading.Event()

        def capture(sample: dict) -> None:
            samples.append(sample)
            received.set()

        card = PTZStatePlugin(
            {"enabled": True, "channel_id": 1, "frequency_hz": 10},
            client,
            publish=capture,
        )
        self.addCleanup(card.stop)

        self.assertEqual("running", card.dispatch("start", {})["state"])
        self.assertTrue(received.wait(1.0))

        # Mutating returned info must not corrupt internal cached raw_status.
        snapshot = card.dispatch("info", {})
        snapshot["raw_status"]["azimuth"] = -999.0
        self.assertEqual(30.0, card.dispatch("info", {})["raw_status"]["azimuth"])

        # http.client.HTTPException does not inherit OSError; worker must stay alive and recover.
        client.request.side_effect = http.client.IncompleteRead(b"<PTZ")
        received.clear()
        self.assertTrue(received.wait(1.0))
        self.assertEqual("unavailable", samples[-1]["data_status"])
        self.assertIsNone(samples[-1]["raw_azimuth"])

        client.request.side_effect = http.client.BadStatusLine("HTTP/1.1")
        received.clear()
        self.assertTrue(received.wait(1.0))
        self.assertEqual("unavailable", samples[-1]["data_status"])

        client.request.side_effect = None
        received.clear()
        self.assertTrue(received.wait(1.0))
        self.assertEqual("fresh", samples[-1]["data_status"])
        self.assertEqual(30.0, samples[-1]["raw_azimuth"])

        # Bundle shutdown closes the plugin and blocks further queries/starts without network I/O.
        self.assertEqual({"state": "idle"}, card.stop())
        calls_after_close = client.request.call_count
        self.assertEqual({"state": "error", "error": "plugin closed"}, card.dispatch("query", {}))
        self.assertEqual({"state": "error", "error": "plugin closed"}, card.dispatch("start", {}))
        closed_info = card.dispatch("info", {})
        self.assertEqual("closed", closed_info["state"])
        self.assertEqual("closed", closed_info["stream_state"])
        self.assertEqual(calls_after_close, client.request.call_count)


class PTZStateDeploymentTests(unittest.TestCase):
    def test_pro_only_opt_in_registration_and_deployment_assets(self):
        shipped_cfg = yaml.safe_load((DRIVER / "config.yaml").read_text(encoding="utf-8"))
        manifest = yaml.safe_load((DRIVER / "driver.yaml").read_text(encoding="utf-8"))
        self.assertFalse(shipped_cfg["ptz_state"]["enabled"])
        self.assertNotIn("ptz_state", {card["name"] for card in manifest["cards"]})

        dockerfile = (DRIVER / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("hikvision_client.py", dockerfile)
        self.assertIn("ptz_state.py", dockerfile)
        self.assertNotIn("ptz_isapi.py", dockerfile)
        self.assertNotIn("ptz_state_plugin.py", dockerfile)

        override = yaml.safe_load(
            (DRIVER / "deploy/hikvision.override.yml").read_text(encoding="utf-8")
        )
        svc = override["services"]["deep-robotics-lynx-m20"]
        self.assertEqual("pro", svc["environment"]["M20_MODEL_VARIANT"])
        self.assertEqual(
            "/run/secrets/m20_hikvision_driver.yaml",
            svc["environment"]["CONFIG_PATH"],
        )
        self.assertEqual(3, len(svc["volumes"]))
        for mount in svc["volumes"]:
            self.assertTrue(mount["read_only"])
            self.assertFalse(mount["bind"]["create_host_path"])
            self.assertTrue(mount["target"].startswith("/run/secrets/"))

        fake_string = type("String", (), {})

        # Standard ignores ptz_state.enabled=True; Pro ignores default enabled=False.
        for variant, enabled, should_register in (
            ("standard", True, False),
            ("pro", False, False),
            ("pro", True, True),
        ):
            with self.subTest(variant=variant, enabled=enabled):
                nodes = Mock(is_pro=(variant == "pro"))
                nodes.core = Mock()
                nodes.robot = Mock()
                cfg = dict(shipped_cfg)
                cfg["model_variant"] = variant
                cfg["battery"] = {"enabled": False}
                cfg["ptz_state"] = dict(shipped_cfg["ptz_state"], enabled=enabled)
                with (
                    patch.dict(os.environ, {}, clear=True),
                    patch.object(m20_device, "M20Nodes", return_value=nodes),
                    patch.dict(sys.modules, {"std_msgs.msg": SimpleNamespace(String=fake_string)}),
                ):
                    plugins = m20_device.build_plugins(cfg, "lynx_m20", Mock())
                ptz_plugins = [p for p in plugins if isinstance(p, PTZStatePlugin)]
                self.assertEqual(1 if should_register else 0, len(ptz_plugins))
                if should_register:
                    # Publisher lane must be registered before CoreBridge starts.
                    method_names = [call[0] for call in nodes.core.method_calls]
                    self.assertEqual(["create_publisher", "start"], method_names)
                    self.assertEqual(
                        "/lynx_m20/lynx_m20/ptz_state",
                        nodes.core.create_publisher.call_args.args[1],
                    )
                    bundle = DriverBundle(ptz_plugins)
                    self.addCleanup(bundle.stop_all)
                    self.assertEqual("ready", bundle.dispatch("ptz_state", {"action": "info"})["state"])
                    self.assertEqual("idle", bundle.dispatch("ptz_state", {"action": "stop"})["state"])

        # Non-mapping ptz_state config fails closed and cleans up nodes.
        nodes = Mock(is_pro=True)
        with (
            patch.dict(os.environ, {}, clear=True),
            patch.object(m20_device, "M20Nodes", return_value=nodes),
        ):
            with self.assertRaisesRegex(ValueError, "ptz_state config must be a mapping"):
                m20_device.build_plugins(
                    {"model_variant": "pro", "battery": {"enabled": False}, "ptz_state": "bad"},
                    "lynx_m20",
                    Mock(),
                )
        nodes.close.assert_called_once_with(stop_motion=False)


if __name__ == "__main__":
    unittest.main()
