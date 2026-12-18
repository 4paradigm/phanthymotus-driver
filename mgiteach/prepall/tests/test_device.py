"""Unit tests for MGI PrepALL P8 driver safety gates, ISW client, and simulator."""

from __future__ import annotations

import http.client
import io
import json
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import patch
from urllib.error import URLError
from urllib.parse import parse_qs, urlsplit
from urllib.request import ProxyHandler

REPO_ROOT = Path(__file__).resolve().parents[3]
DRIVER_DIR = Path(__file__).resolve().parents[1]
for path in (str(REPO_ROOT), str(DRIVER_DIR)):
    if path not in sys.path:
        sys.path.insert(0, path)

import device  # noqa: E402


class StubResponse(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


class StubOpener:
    def __init__(self, handler):
        self.handler = handler
        self.calls = []

    def open(self, url, timeout=None):
        parsed = urlsplit(url)
        params = {k: v[0] if len(v) == 1 else v for k, v in parse_qs(parsed.query, keep_blank_values=True).items()}
        self.calls.append((parsed.path, params, timeout))
        result = self.handler(parsed.path, params)
        if isinstance(result, Exception):
            raise result
        return StubResponse(json.dumps(result).encode("utf-8"))


def make_client(handler):
    client = device.ISWClient("http://192.168.1.10:10090", 5.0)
    opener = StubOpener(handler)
    client.opener = opener
    return client, opener


class TestISWClientAndBool(unittest.TestCase):
    def test_as_bool_normalizes_variants(self):
        for val in (True, 1, "1", "true", "True", " TRUE "):
            self.assertIs(device.as_bool(val), True)
        for val in (False, 0, "0", "false", "False", " FALSE "):
            self.assertIs(device.as_bool(val), False)
        for val in (None, 2, 1.0, 0.0, "yes", ""):
            self.assertIsNone(device.as_bool(val))

    def test_request_rejects_non_truthy_issuccess_and_escapes_message(self):
        for bad in (False, 0, "0", "false", "False", "OK", 2, None):
            client, _ = make_client(lambda *_: {"id": 0, "isSuccess": bad, "message": "bad\nline\x1b[31m" + "x" * 250})
            with self.assertRaises(RuntimeError) as ctx:
                client.read("device_status")
            text = str(ctx.exception)
            self.assertNotIn("\n", text)
            self.assertNotIn("\x1b", text)
            self.assertIn("\\n", text)
            self.assertLessEqual(len(text.split("：", 1)[1]), 200)

        # Read endpoints that omit isSuccess entirely (e.g. GetAllWorkstationNames) still pass.
        client, _ = make_client(lambda *_: {"id": 0, "names": ["Config1"]})
        self.assertEqual(client.read("list_workstations")["names"], ["Config1"])

    def test_request_accepts_truthy_issuccess_and_null_code(self):
        for good in (True, 1, "1", "true", "True"):
            client, _ = make_client(lambda *_: {"id": 0, "isSuccess": good, "code": None, "Status": "Idle"})
            reply = client.read("device_status")
            self.assertEqual(reply["Status"], "Idle")

    def test_client_bypasses_env_proxy(self):
        with patch.dict(os.environ, {"http_proxy": "http://127.0.0.1:9999", "https_proxy": "http://127.0.0.1:9999"}):
            client = device.ISWClient("http://192.168.1.10:10090", 5.0)
        proxy_handlers = [h for h in client.opener.handlers if isinstance(h, ProxyHandler)]
        self.assertTrue(all(not h.proxies for h in proxy_handlers))

    def test_client_validates_url_and_timeout(self):
        with self.assertRaises(ValueError):
            device.ISWClient("", 5.0)
        with self.assertRaises(ValueError):
            device.ISWClient("http://192.168.1.10:10090/extra", 5.0)
        with self.assertRaises(ValueError):
            device.ISWClient("http://192.168.1.10:10090", 0)
        with self.assertRaises(ValueError):
            device.ISWClient("http://192.168.1.10:10090", 5.0, control_timeout=0)
        with self.assertRaises(ValueError):
            device.ISWClient("http://192.168.1.10:10090", 5.0, control_timeout=45)
        with self.assertRaises(ValueError):
            device.ISWClient("http://192.168.1.10:10090", 4.9, control_timeout=40)
        with self.assertRaises(ValueError):
            device.ISWClient("http://192.168.1.10:10090", 10.0, control_timeout=30)


class TestISWDeviceSafety(unittest.TestCase):
    def test_readonly_blocks_controls_and_allows_reads(self):
        client, opener = make_client(lambda *_: {"id": 0, "Status": "Idle", "IsSuccess": True})
        dev = device.ISWDevice(client, readonly=True)

        self.assertEqual(dev.dispatch("device_status", {})["Status"], "Idle")
        with self.assertRaises(ValueError):
            dev.dispatch("initialize", {})
        with self.assertRaises(ValueError):
            dev.dispatch("switch_workstation", {"name": "Config1"})
        self.assertEqual(len(opener.calls), 1)

    def test_non_blocking_lock_rejects_concurrent_control(self):
        client, opener = make_client(lambda *_: {"id": 0, "Status": "Idle", "IsSuccess": True})
        dev = device.ISWDevice(client, readonly=False)

        self.assertTrue(dev.lock.acquire(blocking=False))
        try:
            with self.assertRaises(ValueError):
                dev.dispatch("initialize", {})
            # Status reads must remain available while a prepare lock is held.
            self.assertEqual(dev.dispatch("device_status", {})["Status"], "Idle")
        finally:
            dev.lock.release()
        self.assertEqual(len(opener.calls), 1)

    def test_initialize_short_circuits_when_already_initialized_numeric_or_str(self):
        for truthy in (True, 1, "true"):
            client, opener = make_client(lambda *_: {"id": 0, "Status": truthy, "IsSuccess": True})
            dev = device.ISWDevice(client, readonly=False)
            res = dev.dispatch("initialize", {})
            self.assertEqual(res["state"], "confirmed")
            self.assertEqual(len(opener.calls), 1)

    def test_initialize_rejects_busy_or_error_status(self):
        for status in (300, 400, 500, 600, 700, "Running"):
            def handler(path, _params):
                if path.endswith("GetInitializeStatus"):
                    return {"id": 0, "Status": False, "IsSuccess": True}
                return {"id": 0, "Status": status, "IsSuccess": True}

            client, opener = make_client(handler)
            dev = device.ISWDevice(client, readonly=False)
            with self.assertRaises(ValueError):
                dev.dispatch("initialize", {})
            self.assertFalse(any("Initialize?" in c[0] or c[0].endswith("/Initialize") for c in opener.calls))

    def test_initialize_accepts_1_and_str_true_from_control_and_readback(self):
        init_calls = 0

        def handler(path, _params):
            nonlocal init_calls
            if path.endswith("GetInitializeStatus"):
                init_calls += 1
                return {"id": 0, "Status": False if init_calls == 1 else "true", "IsSuccess": True}
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": 100, "IsSuccess": True}
            if path.endswith("/Initialize"):
                return {"id": 0, "isSuccess": 1, "message": ""}
            raise AssertionError(path)

        client, _ = make_client(handler)
        dev = device.ISWDevice(client, readonly=False)
        res = dev.dispatch("initialize", {})
        self.assertEqual(res["state"], "confirmed")

    def test_switch_workstation_refuses_when_not_idle(self):
        for status in (100, 300, 400, 500, 600, 700, "Running"):
            client, opener = make_client(lambda *_: {"id": 0, "Status": status, "IsSuccess": True})
            dev = device.ISWDevice(client, readonly=False)
            with self.assertRaises(ValueError):
                dev.dispatch("switch_workstation", {"name": "Config1"})
            self.assertEqual(len(opener.calls), 1)

    def test_switch_workstation_validates_list_and_sends_sync_false(self):
        current_ws = "Config1"

        def handler(path, params):
            nonlocal current_ws
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": 200, "IsSuccess": True}
            if path.endswith("GetAllWorkstationNames"):
                return {"id": 0, "names": ["Config1", "Config2"]}
            if path.endswith("GetCurrentUsedWorkstationName"):
                return {"id": 0, "usedWorkstationName": current_ws}
            if path.endswith("SwitchWorkstation"):
                self.assertEqual(params["configName"], "Config2")
                self.assertEqual(params["isSyncCalibrator"], "false")
                current_ws = "Config2"
                return {"id": 0, "isSuccess": "true", "message": ""}
            raise AssertionError(path)

        client, opener = make_client(handler)
        client.control_timeout = 30.0
        dev = device.ISWDevice(client, readonly=False)
        with self.assertRaises(ValueError):
            dev.dispatch("switch_workstation", {"name": "Unknown"})

        opener.calls.clear()
        res = dev.dispatch("switch_workstation", {"name": "Config2"})
        self.assertEqual(res["state"], "confirmed")
        self.assertEqual(res["current_workstation"]["usedWorkstationName"], "Config2")
        # Worst-case switch_workstation executes 4 reads + 1 control within the 55 s synchronous budget.
        self.assertEqual(len(opener.calls), 5)
        self.assertLess(sum(call[2] for call in opener.calls), 55.0)

    def test_readback_returns_accepted_on_mismatch_or_error(self):
        client, _ = make_client(lambda *_: {"id": 0, "usedWorkstationName": "Config1"})
        dev = device.ISWDevice(client, readonly=False)
        self.assertEqual(dev.readback("current_workstation", "usedworkstationname", "Config2")["state"], "accepted")

        err_client, _ = make_client(lambda *_: OSError("timeout"))
        err_dev = device.ISWDevice(err_client, readonly=False)
        res = err_dev.readback("current_workstation", "usedworkstationname", "Config2")
        self.assertEqual(res["state"], "accepted")
        self.assertIn("readback_error", res)

    def test_control_timeout_falls_through_to_readback_without_retry(self):
        init_calls = 0

        def handler(path, _params):
            nonlocal init_calls
            if path.endswith("GetInitializeStatus"):
                init_calls += 1
                return {"id": 0, "Status": False, "IsSuccess": True}
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": 100, "IsSuccess": True}
            if path.endswith("/Initialize"):
                return TimeoutError("read timed out")
            raise AssertionError(path)

        client, opener = make_client(handler)
        client.control_timeout = 30.0
        dev = device.ISWDevice(client, readonly=False)
        res = dev.dispatch("initialize", {})
        self.assertEqual(res["state"], "accepted")
        self.assertTrue(res["control_timeout"])
        # Control request was issued exactly once with control_timeout and never retried.
        ctrl_calls = [c for c in opener.calls if c[0].endswith("/Initialize")]
        self.assertEqual(len(ctrl_calls), 1)
        self.assertEqual(ctrl_calls[0][2], 30.0)

    def test_control_transport_reset_falls_through_to_readback_without_retry(self):
        for exc in (
            URLError(ConnectionResetError("RemoteDisconnected")),
            http.client.IncompleteRead(b"partial"),
            http.client.BadStatusLine(""),
        ):
            def handler(path, _params, err=exc):
                if path.endswith("GetInitializeStatus"):
                    return {"id": 0, "Status": False, "IsSuccess": True}
                if path.endswith("GetInstrumentDeviceStatus"):
                    return {"id": 0, "Status": 100, "IsSuccess": True}
                if path.endswith("/Initialize"):
                    return err
                raise AssertionError(path)

            client, opener = make_client(handler)
            client.control_timeout = 30.0
            dev = device.ISWDevice(client, readonly=False)
            res = dev.dispatch("initialize", {})
            self.assertEqual(res["state"], "accepted")
            self.assertTrue(res["control_transport_error"])
            ctrl_calls = [c for c in opener.calls if c[0].endswith("/Initialize")]
            self.assertEqual(len(ctrl_calls), 1)

    def test_switch_workstation_fails_closed_when_current_name_missing(self):
        def handler(path, _params):
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": 200, "IsSuccess": True}
            if path.endswith("GetAllWorkstationNames"):
                return {"id": 0, "names": ["Config1", "Config2"]}
            if path.endswith("GetCurrentUsedWorkstationName"):
                return {"id": 0}
            raise AssertionError(path)

        client, opener = make_client(handler)
        dev = device.ISWDevice(client, readonly=False)
        with self.assertRaises(RuntimeError):
            dev.dispatch("switch_workstation", {"name": "Config2"})
        self.assertFalse(any("SwitchWorkstation" in c[0] for c in opener.calls))

    def test_stop_dispatch_reports_busy_while_control_lock_held(self):
        client, _ = make_client(lambda *_: {"id": 0, "Status": "Idle", "IsSuccess": True})
        dev = device.ISWDevice(client, readonly=False)
        card = device.PrepALLCard("prepall_device", device.DEVICE, dev, "live")

        self.assertEqual(card.dispatch("stop", {}), {"state": "idle", "busy": False, "mode": "live"})
        self.assertTrue(dev.lock.acquire(blocking=False))
        try:
            self.assertEqual(card.dispatch("stop", {}), {"state": "idle", "busy": True, "mode": "live"})
        finally:
            dev.lock.release()
        self.assertEqual(card.dispatch("stop", {}), {"state": "idle", "busy": False, "mode": "live"})


class TestSimulatorAndPlugins(unittest.TestCase):
    def test_simulator_enforces_deck_tip_pipette_order(self):
        sim = device.PrepALLSimulator()
        with self.assertRaises(ValueError):
            sim.dispatch("load_deck", {"name": "deck-a"})

        sim.dispatch("initialize", {})
        with self.assertRaises(ValueError):
            sim.dispatch("load_tip", {})

        sim.dispatch("switch_workstation", {"name": "Demo-A"})
        with self.assertRaises(ValueError):
            sim.dispatch("load_deck", {"name": "deck-b"})

        sim.dispatch("load_deck", {"name": "deck-a"})
        with self.assertRaises(ValueError):
            sim.dispatch("aspirate", {})

        sim.dispatch("load_tip", {})
        with self.assertRaises(ValueError):
            sim.dispatch("load_tip", {})

        res = sim.dispatch("aspirate", {})
        self.assertEqual(res["state"], "completed")
        self.assertTrue(res["tip_loaded"])

        sim.dispatch("unload_tip", {})
        with self.assertRaises(ValueError):
            sim.dispatch("dispense", {})

        # Switching workstation resets loaded deck and tip state.
        sim.dispatch("load_tip", {})
        sim.dispatch("switch_workstation", {"name": "Demo-B"})
        with self.assertRaises(ValueError):
            sim.dispatch("load_tip", {})

    def test_build_plugins_modes_and_fail_closed_default(self):
        with patch.dict(os.environ, {}, clear=True):
            # Default (unset mode) fails closed to live_readonly and refuses to start without ISW URL.
            with self.assertRaises(ValueError) as ctx:
                device.build_plugins({})
            self.assertIn("live_readonly", str(ctx.exception))
            self.assertIn("PREPALL_ISW_URL", str(ctx.exception))

            sim_cards = device.build_plugins({"mode": "simulation"})
            self.assertEqual(len(sim_cards), 5)

            live_cards = device.build_plugins({"mode": "live", "isw_url": "http://127.0.0.1:10090"})
            self.assertEqual([c.name for c in live_cards], ["prepall_device", "prepall_worktable"])
            all_live_actions = set()
            for card in live_cards:
                all_live_actions.update(card.actions.keys())
            self.assertIn("initialize", all_live_actions)
            self.assertIn("switch_workstation", all_live_actions)
            for sim_only in ("aspirate", "dispense", "move", "scan", "heat", "shake"):
                self.assertNotIn(sim_only, all_live_actions)

            with self.assertRaises(ValueError) as ctx:
                device.build_plugins({"mode": "live", "isw_url": ""})
            self.assertIn("PREPALL_ISW_URL", str(ctx.exception))

    def test_card_plugin_contract_and_dispatch_lifecycle(self):
        with patch.dict(os.environ, {}, clear=True):
            cards = {c.name: c for c in device.build_plugins({"mode": "simulation"})}
        dev_card = cards["prepall_device"]
        wt_card = cards["prepall_worktable"]
        self.assertEqual(dev_card.PREFIX, dev_card.name)

        dev_card.start()
        self.assertEqual(dev_card.dispatch("start", {}), {"state": "ready", "mode": "simulation"})
        self.assertEqual(dev_card.dispatch("info", {}), {"state": "ready", "mode": "simulation"})
        with self.assertRaises(ValueError):
            dev_card.dispatch("nonexistent_action", {})

        # Stopping one card must not stop sibling cards sharing the same backend.
        self.assertEqual(wt_card.dispatch("stop", {}), {"state": "idle", "busy": False, "mode": "simulation"})
        self.assertEqual(wt_card.dispatch("info", {}), {"state": "idle", "mode": "simulation"})
        with self.assertRaises(ValueError):
            wt_card.dispatch("list_workstations", {})
        self.assertEqual(dev_card.dispatch("device_status", {})["result"]["Status"], 100)

        # start() / dispatch("start") must cleanly recover a stopped card.
        self.assertEqual(wt_card.dispatch("start", {}), {"state": "ready", "mode": "simulation"})
        self.assertIn("names", wt_card.dispatch("list_workstations", {})["result"])

        # Plugin-level stop/start are also per-card and reversible.
        dev_card.stop()
        with self.assertRaises(ValueError):
            dev_card.dispatch("device_status", {})
        dev_card.start()
        self.assertEqual(dev_card.dispatch("device_status", {})["result"]["Status"], 100)


if __name__ == "__main__":
    unittest.main()
