"""Unit tests for MGI PrepALL P8 12-card driver (5 sensor + 5 hardware actuators + history actuator + script upload, ISW V16 HTTP, ACP async)."""

from __future__ import annotations

import http.client
import io
import json
import os
import re
import ssl
import sys
import tempfile
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest.mock import patch
from urllib.error import URLError
from urllib.parse import parse_qs, urlsplit
from urllib.request import ProxyHandler, Request

import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
DRIVER_DIR = Path(__file__).resolve().parents[1]
for path in (str(REPO_ROOT), str(DRIVER_DIR)):
    if path not in sys.path:
        sys.path.insert(0, path)

from common.vendor_runtime import DriverBundle, make_handler, marked_strings  # noqa: E402
import device  # noqa: E402


SENSOR_CARDS = (
    "safety_interlock",
    "device_status",
    "worktable_state",
    "pipette_sensors",
    "module_telemetry",
)
ACTUATOR_CARDS = ("device", "worktable", "pipette", "labware", "modules")


class StubResponse(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


class StubOpener:
    def __init__(self, handler):
        self.handler = handler
        self.calls = []

    def open(self, target, timeout=None):
        if isinstance(target, Request):
            method = target.get_method()
            parsed = urlsplit(target.full_url)
            body = json.loads(target.data.decode("utf-8")) if target.data else None
        else:
            method = "GET"
            parsed = urlsplit(target)
            body = None
        params = {k: v[0] if len(v) == 1 else v for k, v in parse_qs(parsed.query, keep_blank_values=True).items()}
        self.calls.append((method, parsed.path, params, body, timeout))
        result = self.handler(method, parsed.path, params, body)
        if isinstance(result, Exception):
            raise result
        return StubResponse(json.dumps(result).encode("utf-8"))


def make_client(handler, *, timeout=5.0, control_timeout=120.0):
    client = device.ISWClient("http://192.168.1.10:10090", timeout, control_timeout=control_timeout)
    opener = StubOpener(handler)
    client.opener = opener
    return client, opener


class ACPCollector:
    """Captures ACP callbacks and lets tests deterministically wait for completion."""

    def __init__(self):
        self.events = []
        self._cond = threading.Condition()

    def __call__(self, action_id: str, status: str, result: dict, tool_name: str):
        with self._cond:
            self.events.append((action_id, status, result, tool_name))
            self._cond.notify_all()

    def wait_for(self, action_id: str, timeout: float = 3.0):
        with self._cond:
            ok = self._cond.wait_for(
                lambda: any(evt[0] == action_id for evt in self.events),
                timeout=timeout,
            )
            if not ok:
                raise AssertionError(f"Timed out waiting for ACP completion callback for {action_id}")
            return next(evt for evt in self.events if evt[0] == action_id)


def run_async_action(dev: device.ISWDevice, acp: ACPCollector, tool_name: str, action: str, args: dict):
    reply = dev.dispatch(tool_name, action, args)
    if "action_id" not in reply:
        return reply, None
    action_id = reply["action_id"]
    dev.response_sent(action_id)
    event = acp.wait_for(action_id)
    return reply, event


class TestISWClientAndValidation(unittest.TestCase):
    def test_as_bool_normalizes_variants(self):
        for val in (True, 1, "1", "true", "True", " TRUE "):
            self.assertIs(device.as_bool(val), True)
        for val in (False, 0, "0", "false", "False", " FALSE "):
            self.assertIs(device.as_bool(val), False)
        for val in (None, 2, 1.0, 0.0, "yes", ""):
            self.assertIsNone(device.as_bool(val))

    def test_request_get_post_and_error_escaping(self):
        for bad in (False, 0, "0", "false", "False", "OK", 2, None):
            client, _ = make_client(
                lambda *_: {"id": 0, "isSuccess": bad, "message": "bad\nline\x1b[31m" + "x" * 250}
            )
            with self.assertRaises(RuntimeError) as ctx:
                client.request("LhsInstrument/GetInstrumentDeviceStatus")
            text = str(ctx.exception)
            self.assertNotIn("\n", text)
            self.assertNotIn("\x1b", text)
            self.assertIn("\\n", text)
            self.assertLessEqual(len(text.split("：", 1)[1]), 200)

        client, opener = make_client(lambda *_: {"id": 0, "isSuccess": True})
        client.request("DeckApi/SwitchWorkstation", configName="Config1", isSyncCalibrator=False)
        client.request("DeckApi/LoadDeck", method="POST", body={"deckJsonValue": '{"Labwares": []}'})
        self.assertEqual(opener.calls[0][0], "GET")
        self.assertEqual(opener.calls[0][2]["isSyncCalibrator"], "false")
        self.assertEqual(opener.calls[1][0], "POST")
        self.assertEqual(opener.calls[1][3], {"id": 0, "deckJsonValue": '{"Labwares": []}'})

    def test_client_bypasses_env_proxy(self):
        with patch.dict(os.environ, {"http_proxy": "http://127.0.0.1:9999", "https_proxy": "http://127.0.0.1:9999"}):
            client = device.ISWClient("http://192.168.1.10:10090", 5.0)
        proxy_handlers = [h for h in client.opener.handlers if isinstance(h, ProxyHandler)]
        self.assertTrue(all(not h.proxies for h in proxy_handlers))

    def test_client_validates_url_and_timeouts(self):
        with self.assertRaises(ValueError):
            device.ISWClient("", 5.0)
        with self.assertRaises(ValueError):
            device.ISWClient("http://192.168.1.10:10090/extra", 5.0)
        with self.assertRaises(ValueError):
            device.ISWClient("http://192.168.1.10:10090", 0)
        with self.assertRaises(ValueError):
            device.ISWClient("http://192.168.1.10:10090", 6.0)
        with self.assertRaises(ValueError):
            device.ISWClient("http://192.168.1.10:10090", 5.0, control_timeout=0)
        with self.assertRaises(ValueError):
            device.ISWClient("http://192.168.1.10:10090", 5.0, control_timeout=301)
        valid = device.ISWClient("http://192.168.1.10:10090", 5.5, control_timeout=300.0)
        self.assertEqual(valid.stop_timeout, 5.0)
        self.assertLess(valid.timeout * 5, 30.0)

    def test_channel_and_labware_helpers(self):
        self.assertEqual(device._normalize_channels("1, 2, 8"), "1,2,8")
        self.assertEqual(device._normalize_channels([3, 4]), "3,4")
        with self.assertRaises(ValueError):
            device._normalize_channels("0")
        with self.assertRaises(ValueError):
            device._normalize_channels("9")
        with self.assertRaises(ValueError):
            device._normalize_channels("1,1")

        self.assertEqual(device._format_labware_json("uuid-123"), '{"LabwareId": "uuid-123"}')
        self.assertEqual(device._format_labware_json('{"LabwareId": "uuid-123"}'), '{"LabwareId": "uuid-123"}')
        with self.assertRaises(ValueError):
            device._format_labware_json("{bad-json")
        # _require_number accepts numeric strings consistently with _require_int.
        self.assertEqual(device._require_number("37.5", "temp", minimum=4, maximum=105), 37.5)
        with self.assertRaises(ValueError):
            device._require_number("not-a-num", "temp")


class TestISWSensorsAndReadonly(unittest.TestCase):
    def test_readonly_allows_all_5_sensor_snapshots_and_actuator_readonly_queries_while_blocking_writes(self):
        def handler(method, path, params, body):
            if path.endswith("GetChanelTemp"):
                self.assertEqual(method, "POST")
                self.assertTrue(all(1 <= c <= 8 for c in body["Chanels"]))
                return {"id": 0, "Temp": {str(c): 25.0 for c in body["Chanels"]}, "IsSuccess": True}
            if path.endswith("TempAndShaker/Query"):
                self.assertEqual(params["tempname"], "HeatShaker1")
                return {"id": 0, "resultValue": 37.0, "isSuccess": True}
            if path.endswith("TempAndShaker/IsRunningStatus"):
                self.assertEqual(params["shakername"], "HeatShaker1")
                return {"id": 0, "isRunning": True, "isSuccess": True}
            if path.endswith("Pcr/GetPcrOperation"):
                self.assertEqual(params["PcrName"], "PCR1")
                return {"id": 0, "State": "Idle", "Temperature": 25.0, "IsSuccess": True}
            if path.endswith("Pcr/GetAllMethods"):
                self.assertEqual(params["PcrName"], "PCR1")
                return {"id": 0, "PcrMethodName": ["M1"], "IsSuccess": True}
            if path.endswith("QueryTemp"):
                self.assertEqual(params["tempName"], "TempControl1")
                return {"id": 0, "resultValue": 25.0, "isSuccess": True}
            return {"id": 0, "Status": "Idle", "State": False, "IsSuccess": True}

        client, _ = make_client(handler)
        dev = device.ISWDevice(client, readonly=True)

        # All 6 pure sensor cards return aggregated domain snapshots when called directly.
        interlock = dev.dispatch("safety_interlock", "safety_interlock", {})
        self.assertEqual(set(interlock), {"emergency_stop", "sliding_door", "flip_door"})
        self.assertTrue(interlock["emergency_stop"]["IsSuccess"])

        dev_snap = dev.dispatch("device_status", "device_status", {})
        self.assertEqual(set(dev_snap), {"device_status", "initialization_status", "module_modes", "module_positions", "sample_flux"})
        self.assertEqual(dev_snap["device_status"]["Status"], "Idle")

        wt_snap = dev.dispatch("worktable_state", "worktable_state", {})
        self.assertEqual(set(wt_snap), {"workstations", "current_workstation", "labware"})

        with self.assertRaises(ValueError):
            dev.dispatch("labware_catalog", "labware_catalog", {})

        pip_snap = dev.dispatch("pipette_sensors", "pipette_sensors", {})
        self.assertEqual(set(pip_snap), {"tips_status", "channel_temp"})
        self.assertEqual(pip_snap["channel_temp"]["Temp"]["1"], 25.0)

        mod_snap = dev.dispatch("module_telemetry", "module_telemetry", {})
        self.assertEqual(set(mod_snap), {"temp", "heater_shaker", "pcr"})
        self.assertEqual(mod_snap["heater_shaker"]["HeatShaker1"]["temp"]["resultValue"], 37.0)
        self.assertTrue(mod_snap["heater_shaker"]["HeatShaker1"]["running"]["isRunning"])
        self.assertEqual(mod_snap["pcr"]["PCR1"]["State"], "Idle")

        # Pure sensor cards reject unexpected action names.
        with self.assertRaises(ValueError):
            dev.dispatch("safety_interlock", "temp_query", {"temp_module": "TempControl1"})

        # Parameterized read-only queries on actuator cards succeed in live_readonly mode.
        self.assertTrue(dev.dispatch("worktable", "compatible_locations", {"alias": "Plate1"})["IsSuccess"])
        self.assertTrue(dev.dispatch("pipette", "tip_status", {"channel_no": "1"})["IsSuccess"])
        self.assertEqual(dev.dispatch("pipette", "channel_temp", {"channels": "1,2"})["Temp"]["2"], 25.0)
        self.assertEqual(dev.dispatch("modules", "temp_query", {"temp_module": "TempControl1"})["resultValue"], 25.0)
        self.assertEqual(dev.dispatch("modules", "heater_shaker_query", {"shaker_module": "HeatShaker1"})["resultValue"], 37.0)
        self.assertTrue(dev.dispatch("modules", "heater_shaker_running", {"shaker_module": "HeatShaker1"})["isRunning"])
        self.assertEqual(dev.dispatch("modules", "pcr_methods", {"pcr_name": "PCR1"})["PcrMethodName"], ["M1"])
        self.assertEqual(dev.dispatch("modules", "pcr_status", {"pcr_name": "PCR1"})["State"], "Idle")

        # channel_temp reuses strict 1..8 non-duplicate channel validation.
        for bad_channels in ("0", "1,1", "9", [0], [1, 1]):
            with self.assertRaises(ValueError):
                dev.dispatch("pipette", "channel_temp", {"channels": bad_channels})

        # All write actions across all 5 hardware actuator cards fail closed in live_readonly.
        for tool_name, action in (
            ("device", "initialize"),
            ("device", "stop_all_device"),
            ("worktable", "switch_workstation"),
            ("pipette", "aspirate"),
            ("labware", "transfer"),
            ("modules", "temp_set"),
        ):
            with self.assertRaises(ValueError) as ctx:
                dev.dispatch(tool_name, action, {})
            self.assertIn("live_readonly", str(ctx.exception))

    def test_sensor_snapshot_partial_failure_preserves_healthy_readings(self):
        def partial_handler(_m, path, _p, _b):
            if path.endswith("GetModuleModeSetting"):
                return URLError("module modes unavailable")
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": "Idle", "IsSuccess": True}
            return {"id": 0, "Status": True, "IsSuccess": True}

        client, _ = make_client(partial_handler)
        dev = device.ISWDevice(client, readonly=True)
        snap = dev.dispatch("device_status", "device_status", {})
        self.assertEqual(snap["device_status"]["Status"], "Idle")
        self.assertTrue(snap["initialization_status"]["Status"])
        self.assertIn("error", snap["module_modes"])


class TestISWLiveActuatorsAndACP(unittest.TestCase):
    def test_initialize_short_circuits_and_async_acp_completion(self):
        client, opener = make_client(lambda *_: {"id": 0, "Status": "true", "IsSuccess": True})
        acp = ACPCollector()
        dev = device.ISWDevice(client, readonly=False, acp_callback=acp)
        res, evt = run_async_action(dev, acp, "device", "initialize", {})
        self.assertEqual(res["state"], "confirmed")
        self.assertIsNone(evt)
        self.assertEqual(len(opener.calls), 1)

        init_reads = 0

        def handler(_m, path, params, _b):
            nonlocal init_reads
            if path.endswith("GetInitializeStatus"):
                init_reads += 1
                return {"id": 0, "Status": False if init_reads == 1 else True, "IsSuccess": True}
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": 100, "IsSuccess": True}
            if path.endswith("/Initialize"):
                self.assertEqual(params["Instrumentname"], "")
                return {"id": 0, "isSuccess": 1, "message": ""}
            raise AssertionError(path)

        client, _ = make_client(handler)
        acp = ACPCollector()
        dev = device.ISWDevice(client, readonly=False, acp_callback=acp)
        reply = dev.dispatch("device", "initialize", {})
        self.assertEqual(reply["state"], "running")
        self.assertEqual(marked_strings(reply), [reply["action_id"]])
        dev.response_sent(reply["action_id"])
        action_id, status, result, tool_name = acp.wait_for(reply["action_id"])
        self.assertEqual(action_id, reply["action_id"])
        self.assertEqual(status, "completed")
        self.assertEqual(result["state"], "confirmed")
        self.assertEqual(result["response"]["isSuccess"], 1)
        self.assertEqual(tool_name, "device")
        self.assertFalse(dev.is_busy())

    def test_emergency_stop_and_resolve_dialog_bypass_busy_lock_and_idle_gate(self):
        def handler(_m, path, params, _b):
            if path.endswith("StopAllDevice"):
                return {"id": 0, "isSuccess": True, "message": ""}
            if path.endswith("SetDialogDealInfo"):
                self.assertEqual(params["UserSelection"], "3")
                return {"id": 0, "isSuccess": True, "message": ""}
            return {"id": 0, "Status": 700, "IsSuccess": True}

        client, opener = make_client(handler, timeout=5.0, control_timeout=120.0)
        dev = device.ISWDevice(client, readonly=False)
        self.assertTrue(dev.lock.acquire(blocking=False))
        try:
            with self.assertRaises(ValueError):
                dev.dispatch("device", "home_all", {})
            stop_res = dev.dispatch("device", "stop_all_device", {})
            self.assertEqual(stop_res["state"], "confirmed")
            dlg_res = dev.dispatch("device", "resolve_dialog", {"user_selection": 3})
            self.assertEqual(dlg_res["state"], "confirmed")
            with self.assertRaises(ValueError):
                dev.dispatch("device", "resolve_dialog", {"user_selection": "0"})
            before = len(opener.calls)
            with self.assertRaises(ValueError):
                dev.dispatch("device", "resolve_dialog", {})
            self.assertEqual(len(opener.calls), before)
            # Stop/unblock hooks must use short stop_timeout (<= 5 s).
            self.assertEqual(opener.calls[-2][4], 5.0)
            self.assertEqual(opener.calls[-1][4], 5.0)
        finally:
            dev.lock.release()

        # Timeout on lock-free stop returns immediately without a second blocking device_status read.
        def timeout_stop_handler(_m, path, _p, _b):
            if path.endswith("StopAllDevice"):
                return TimeoutError("stop timed out")
            raise AssertionError(f"unexpected follow-up read: {path}")

        t_client, t_opener = make_client(timeout_stop_handler)
        t_dev = device.ISWDevice(t_client, readonly=False)
        res = t_dev.dispatch("device", "stop_all_device", {})
        self.assertEqual(res, {"state": "accepted", "control_timeout": True})
        self.assertEqual(len(t_opener.calls), 1)

    def test_switch_workstation_and_load_deck_post(self):
        current_ws = "Config1"

        def handler(method, path, params, body):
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
                return {"id": 0, "isSuccess": True, "message": ""}
            if path.endswith("LoadDeck"):
                self.assertEqual(method, "POST")
                self.assertIn("Labwares", json.loads(body["deckJsonValue"]))
                return {"id": 0, "isSuccess": True, "message": ""}
            if path.endswith("LoadDeckByPath"):
                self.assertEqual(params["runProjectName"], "Proj1")
                self.assertEqual(params["runProjectType"], "LhsLibrary")
                return {"id": 0, "isSuccess": True, "message": ""}
            if path.endswith("ResetDeck"):
                return {"id": 0, "isSuccess": True, "message": ""}
            raise AssertionError(path)

        client, _ = make_client(handler)
        acp = ACPCollector()
        dev = device.ISWDevice(client, readonly=False, acp_callback=acp)

        _, evt = run_async_action(dev, acp, "worktable", "switch_workstation", {"name": "Config2"})
        self.assertEqual(evt[1], "completed")
        self.assertEqual(evt[2]["state"], "confirmed")
        self.assertTrue(evt[2]["response"]["isSuccess"])
        self.assertEqual(evt[2]["current_workstation"]["usedWorkstationName"], "Config2")

        _, evt = run_async_action(dev, acp, "worktable", "load_deck", {"deck_json": {"Labwares": []}})
        self.assertEqual(evt[1], "completed")
        self.assertEqual(evt[2]["state"], "confirmed")
        _, evt = run_async_action(dev, acp, "worktable", "load_deck_by_path", {"run_project_name": "Proj1", "run_project_type": "LhsLibrary"})
        self.assertEqual(evt[1], "completed")
        self.assertEqual(evt[2]["state"], "confirmed")
        for bad_path in ("../secret.json", "/etc/passwd", "sub\\deck.json"):
            with self.assertRaises(ValueError):
                dev.dispatch("worktable", "load_deck_by_path", {"deck_json_path": bad_path})
            with self.assertRaises(ValueError):
                dev.dispatch("worktable", "load_deck_by_path", {"deck_json_path": "Deck.json", "user_name": bad_path})
        _, evt = run_async_action(dev, acp, "worktable", "reset_deck", {})
        self.assertEqual(evt[1], "completed")
        self.assertEqual(evt[2]["state"], "confirmed")

    def test_switch_workstation_fails_closed_when_current_name_missing(self):
        def handler(_m, path, _p, _b):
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
            dev.dispatch("worktable", "switch_workstation", {"name": "Config2"})
        self.assertFalse(any("SwitchWorkstation" in c[1] for c in opener.calls))

    def test_readback_disagreement_after_issuccess_reports_acp_error(self):
        def mismatched_handler(_m, path, _p, _b):
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": 200, "IsSuccess": True}
            if path.endswith("GetAllWorkstationNames"):
                return {"id": 0, "names": ["Config1", "Config2"]}
            if path.endswith("GetCurrentUsedWorkstationName"):
                # Always remains Config1 even after SwitchWorkstation claims isSuccess=True.
                return {"id": 0, "usedWorkstationName": "Config1"}
            if path.endswith("SwitchWorkstation"):
                return {"id": 0, "isSuccess": True, "message": ""}
            raise AssertionError(path)

        client, _ = make_client(mismatched_handler)
        acp = ACPCollector()
        dev = device.ISWDevice(client, readonly=False, acp_callback=acp)
        _, evt = run_async_action(dev, acp, "worktable", "switch_workstation", {"name": "Config2"})
        self.assertEqual(evt[1], "error")
        self.assertEqual(evt[2]["state"], "accepted")
        self.assertEqual(evt[2]["current_workstation"]["usedWorkstationName"], "Config1")

    def test_pipette_labware_and_modules_v16_contracts(self):
        def handler(_m, path, params, _b):
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": "Idle", "IsSuccess": True}
            if path.endswith("LHSSingleStep_LoadTips"):
                self.assertEqual(params["Channel"], "1,2")
                self.assertEqual(params["IsAutoStep"], "true")
                return {"id": 0, "IsSuccess": True, "Message": ""}
            if path.endswith("LHSSingleStep_Aspirate"):
                self.assertEqual(json.loads(params["Labware"]), {"LabwareId": "plate-uuid"})
                self.assertEqual(params["AspirateVolume"], "50.0")
                return {"id": 0, "IsSuccess": True, "Message": ""}
            if path.endswith("LHSSingleStep_Dispense"):
                self.assertEqual(params["DispenseMode"], "empty")
                return {"id": 0, "IsSuccess": True, "Message": ""}
            if path.endswith("LhsSingleStep_Mix"):
                self.assertEqual(params["MixTimes"], "3")
                return {"id": 0, "IsSuccess": True, "Message": ""}
            if path.endswith("LhsSingleStep_Transfer"):
                self.assertEqual(params["SourcePOSoSourceLevel"], "L1")
                self.assertEqual(params["TargetPOSOrTargetLevel"], "POS2")
                self.assertEqual(json.loads(params["Labware"]), {"LabwareId": "plate-1"})
                self.assertEqual(json.loads(params["TargetLabware"]), {"LabwareId": "plate-1"})
                return {"id": 0, "IsSuccess": True, "Message": ""}
            if path.endswith("RobotScan"):
                return {"id": 0, "Bacode": "BC-001", "IsSuccess": True, "Message": ""}
            if path.endswith("HeaterShakerSet"):
                expected_speed = "1200" if params["IsSetShaker"] == "true" else "0"
                self.assertEqual(params["Speed"], expected_speed)
                return {"id": 0, "isSuccess": True, "message": ""}
            if path.endswith("Pcr/RunMethod"):
                self.assertEqual(params["PcrName"], "PCR1")
                self.assertEqual(params["methodName"], "START_85")
                return {"id": 0, "isSuccess": True, "message": ""}
            if path.endswith("Pcr/StopMethod"):
                return {"id": 0, "isSuccess": True, "message": ""}
            raise AssertionError(path)

        client, _ = make_client(handler)
        acp = ACPCollector()
        dev = device.ISWDevice(client, readonly=False, acp_callback=acp)

        _, evt = run_async_action(
            dev, acp, "pipette", "load_tip",
            {"lane": "Lane1", "pos": "POS1", "labware": "tip-uuid", "start_well": "A1", "channel": "1,2"},
        )
        self.assertEqual(evt[1], "completed")

        _, evt = run_async_action(
            dev, acp, "pipette", "aspirate",
            {
                "lane": "Lane2", "pos": "POS1", "labware": "plate-uuid", "start_well": "A1",
                "channel": "1,2", "volume": 50, "liquid_class": "lc-uuid", "tip_type": "tip-uuid",
            },
        )
        self.assertEqual(evt[1], "completed")

        _, evt = run_async_action(
            dev, acp, "pipette", "dispense",
            {
                "lane": "Lane3", "pos": "POS1", "labware": "BBP-1", "start_well": "A1", "wells": "1,2",
                "channel": "1,2", "dispense_mode": "empty", "volume": 0, "liquid_class": "lc-uuid", "tip_type": "tip-uuid",
            },
        )
        self.assertEqual(evt[1], "completed")

        _, evt = run_async_action(
            dev, acp, "pipette", "mix",
            {
                "lane": "Lane3", "pos": "POS1", "labware": "BBP-1", "start_well": "A1",
                "channel": "1", "mix_times": 3, "volume": 20, "liquid_class": "lc-uuid", "tip_type": "tip-uuid",
            },
        )
        self.assertEqual(evt[1], "completed")

        # Verify documented V16 Labware wire formats per pipette action (raw vs JSON-wrapped).
        by_path = {c[1].rsplit("/", 1)[-1]: c[2] for c in client.opener.calls}
        self.assertEqual(by_path["LHSSingleStep_LoadTips"]["Labware"], "tip-uuid")
        self.assertEqual(json.loads(by_path["LHSSingleStep_Aspirate"]["Labware"]), {"LabwareId": "plate-uuid"})
        self.assertEqual(by_path["LHSSingleStep_Dispense"]["Labware"], "BBP-1")
        self.assertEqual(by_path["LhsSingleStep_Mix"]["Labware"], "BBP-1")

        _, evt = run_async_action(
            dev, acp, "labware", "transfer",
            {
                "source_area": "Stack", "source_lane_or_stack": "Stack1", "source_pos_or_level": "L1",
                "source_stack_type": "stack type f", "labware": "plate-1",
                "target_area": "Deck", "target_lane_or_stack": "Lane1", "target_pos_or_level": "POS2",
            },
        )
        self.assertEqual(evt[1], "completed")

        _, evt = run_async_action(
            dev, acp, "modules", "scan",
            {"area": "Deck", "lane_or_stack": "Lane4", "pos_or_level": "POS1", "labware": "plate-1"},
        )
        self.assertEqual(evt[2]["response"]["Bacode"], "BC-001")

        _, evt = run_async_action(
            dev, acp, "modules", "heater_shaker_set",
            {"shaker_module": "HeatShaker1", "is_set_heater": True, "temp": "37", "is_set_shaker": True, "direction": "1", "speed": 1200},
        )
        self.assertEqual(evt[1], "completed")

        # Heating-only (default "" / omitted toggles => shaker off) and shaking-only (heater off).
        _, evt = run_async_action(
            dev, acp, "modules", "heater_shaker_set",
            {"shaker_module": "HeatShaker1", "is_set_heater": "", "is_set_shaker": "", "temp": 42},
        )
        self.assertEqual(evt[1], "completed")
        _, evt = run_async_action(
            dev, acp, "modules", "heater_shaker_set",
            {"shaker_module": "HeatShaker1", "is_set_heater": "", "is_set_shaker": "", "speed": 1200},
        )
        self.assertEqual(evt[1], "completed")
        # Omitting both setpoints and toggles fails closed.
        with self.assertRaises(ValueError):
            dev.dispatch("modules", "heater_shaker_set", {"shaker_module": "HeatShaker1"})

        _, evt = run_async_action(
            dev, acp, "modules", "pcr_run",
            {"pcr_name": "PCR1", "method_name": "START_85"},
        )
        self.assertEqual(evt[1], "completed")

        stop_res = dev.dispatch("modules", "pcr_stop", {"pcr_name": "PCR1", "method_name": "START_85"})
        self.assertEqual(stop_res["state"], "confirmed")

        with self.assertRaises(ValueError):
            dev.dispatch("modules", "temp_set", {"temp_module": "TempControl1", "temp": 200})
        with self.assertRaises(ValueError):
            dev.dispatch("modules", "heater_shaker_set", {"shaker_module": "HeatShaker1", "is_set_heater": False, "is_set_shaker": False})
        with self.assertRaises(ValueError):
            dev.dispatch("labware", "pickup", {"area": "Stack", "lane_or_stack": "Stack1", "pos_or_level": "L1", "labware": "x"})

    def test_minimal_declared_required_params_succeed_for_every_actuator_action(self):
        state = {"initialized": False, "ws": "Config1"}

        def handler(_m, path, params, _b):
            if path.endswith("GetInitializeStatus"):
                return {"id": 0, "Status": state["initialized"], "IsSuccess": True}
            if path.endswith("/Initialize"):
                state["initialized"] = True
                return {"id": 0, "isSuccess": True, "message": ""}
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": "Idle", "IsSuccess": True}
            if path.endswith("GetAllWorkstationNames"):
                return {"id": 0, "names": ["Config1", "Config2"]}
            if path.endswith("GetCurrentUsedWorkstationName"):
                return {"id": 0, "usedWorkstationName": state["ws"]}
            if path.endswith("SwitchWorkstation"):
                state["ws"] = params["configName"]
                return {"id": 0, "isSuccess": True, "message": ""}
            return {"id": 0, "isSuccess": True, "IsSuccess": True, "Message": "", "message": ""}

        client, _ = make_client(handler)
        acp = ACPCollector()
        dev = device.ISWDevice(client, readonly=False, acp_callback=acp)
        minimal_args = {
            ("device", "initialize"): {},
            ("device", "home_all"): {},
            ("device", "move_robot_to_safe"): {},
            ("device", "move_claw_to_safe"): {},
            ("device", "initialize_data"): {},
            ("device", "stop_all_device"): {},
            ("device", "resolve_dialog"): {"user_selection": "3"},
            ("worktable", "compatible_locations"): {"alias": "Plate1"},
            ("worktable", "switch_workstation"): {"name": "Config2"},
            ("worktable", "load_deck"): {"deck_json": '{"Labwares": []}'},
            ("worktable", "load_deck_by_path"): {"deck_json_path": "Deck.json"},
            ("worktable", "reset_deck"): {},
            ("pipette", "tip_status"): {"channel_no": "1"},
            ("pipette", "channel_temp"): {},
            ("pipette", "load_tip"): {"lane": "Lane1", "pos": "POS1", "labware": "tip-1", "start_well": "A1", "channel": "1"},
            ("pipette", "unload_tip"): {"lane": "Lane1", "pos": "POS1", "labware": "tip-1", "start_well": "A1", "channel": "1"},
            ("pipette", "aspirate"): {"lane": "Lane1", "pos": "POS1", "labware": "plate-1", "start_well": "A1", "channel": "1", "volume": 10, "liquid_class": "lc-1", "tip_type": "tip-1"},
            ("pipette", "dispense"): {"lane": "Lane1", "pos": "POS1", "labware": "plate-1", "start_well": "A1", "channel": "1", "dispense_mode": "volume", "volume": 10, "liquid_class": "lc-1", "tip_type": "tip-1"},
            ("pipette", "mix"): {"lane": "Lane1", "pos": "POS1", "labware": "plate-1", "start_well": "A1", "channel": "1", "mix_times": 2, "volume": 10, "liquid_class": "lc-1", "tip_type": "tip-1"},
            ("pipette", "goto"): {"target": "Home"},
            ("labware", "transfer"): {"source_area": "Deck", "source_lane_or_stack": "Lane1", "source_pos_or_level": "POS1", "labware": "p-1", "target_area": "Deck", "target_lane_or_stack": "Lane2", "target_pos_or_level": "POS2"},
            ("labware", "pickup"): {"area": "Deck", "lane_or_stack": "Lane1", "pos_or_level": "POS1", "labware": "p-1"},
            ("labware", "putdown"): {"area": "Deck", "lane_or_stack": "Lane1", "pos_or_level": "POS1", "labware": "p-1"},
            ("modules", "temp_query"): {"temp_module": "TempControl1"},
            ("modules", "heater_shaker_query"): {"shaker_module": "HeatShaker1"},
            ("modules", "heater_shaker_running"): {"shaker_module": "HeatShaker1"},
            ("modules", "pcr_methods"): {"pcr_name": "PCR1"},
            ("modules", "pcr_status"): {"pcr_name": "PCR1"},
            ("modules", "scan"): {"area": "Deck", "lane_or_stack": "Lane4", "pos_or_level": "POS1", "labware": "p-1"},
            ("modules", "stop_scan"): {},
            ("modules", "temp_set"): {"temp_module": "TempControl1", "temp": 37},
            ("modules", "temp_stop"): {"temp_module": "TempControl1"},
            ("modules", "heater_shaker_set"): {"shaker_module": "HeatShaker1", "temp": 37, "speed": 1200},
            ("modules", "heater_shaker_stop"): {"shaker_module": "HeatShaker1"},
            ("modules", "pcr_door"): {"pcr_name": "PCR1", "open": True},
            ("modules", "pcr_run"): {"pcr_name": "PCR1", "method_name": "M1"},
            ("modules", "pcr_stop"): {"pcr_name": "PCR1"},
        }
        # Actions whose additional requirements depend on mutually-exclusive or toggle parameters
        # (explicitly documented in each action's x-action-params description).
        conditional_required = {
            ("worktable", "load_deck_by_path"),
            ("modules", "heater_shaker_set"),
        }
        for card_name in ACTUATOR_CARDS:
            spec = device.CARD_SPECS[card_name]
            readonly_actions = set(spec.get("readonly_actions", ()))
            for act_name, (_, req, _) in spec["actions"].items():
                args = minimal_args[(card_name, act_name)]
                if (card_name, act_name) not in conditional_required:
                    self.assertEqual(set(args.keys()), set(req), f"{card_name}.{act_name} test keys must match declared required")
                else:
                    self.assertTrue(set(req).issubset(set(args.keys())))
                res, evt = run_async_action(dev, acp, card_name, act_name, args)
                if evt is not None:
                    self.assertEqual(evt[1], "completed", f"{card_name}.{act_name} ACP failed: {evt}")
                elif act_name in readonly_actions:
                    self.assertIsInstance(res, dict)
                else:
                    self.assertIn(res["state"], ("confirmed", "accepted"))

    def test_async_control_timeout_transport_and_ambiguous_reply_fall_through_without_retry(self):
        cases = [
            (TimeoutError("read timed out"), "control_timeout"),
            (URLError(ConnectionResetError("reset")), "control_transport_error"),
            (http.client.IncompleteRead(b"partial"), "control_transport_error"),
            (http.client.BadStatusLine(""), "control_transport_error"),
            ({"id": 0}, "ambiguous_reply"),
        ]
        for outcome, expected_flag in cases:
            def handler(_m, path, _p, _b, result=outcome):
                if path.endswith("GetInitializeStatus"):
                    return {"id": 0, "Status": False, "IsSuccess": True}
                if path.endswith("GetInstrumentDeviceStatus"):
                    return {"id": 0, "Status": 100, "IsSuccess": True}
                if path.endswith("/Initialize"):
                    return result
                raise AssertionError(path)

            client, opener = make_client(handler, control_timeout=45.0)
            acp = ACPCollector()
            dev = device.ISWDevice(client, readonly=False, acp_callback=acp)
            _, evt = run_async_action(dev, acp, "device", "initialize", {})
            self.assertEqual(evt[1], "error")
            self.assertEqual(evt[2]["state"], "accepted")
            self.assertTrue(evt[2][expected_flag])
            ctrl_calls = [c for c in opener.calls if c[1].endswith("/Initialize")]
            self.assertEqual(len(ctrl_calls), 1)
            self.assertEqual(ctrl_calls[0][4], 45.0)
            self.assertFalse(dev.is_busy())

        # If control times out but readback confirms the target state, ACP reports "completed".
        init_reads = 0

        def confirmed_after_timeout(_m, path, _p, _b):
            nonlocal init_reads
            if path.endswith("GetInitializeStatus"):
                init_reads += 1
                return {"id": 0, "Status": False if init_reads == 1 else True, "IsSuccess": True}
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": 100, "IsSuccess": True}
            if path.endswith("/Initialize"):
                return TimeoutError("read timed out")
            raise AssertionError(path)

        client, _ = make_client(confirmed_after_timeout, control_timeout=45.0)
        acp = ACPCollector()
        dev = device.ISWDevice(client, readonly=False, acp_callback=acp)
        _, evt = run_async_action(dev, acp, "device", "initialize", {})
        self.assertEqual(evt[1], "completed")
        self.assertEqual(evt[2]["state"], "confirmed")
        self.assertTrue(evt[2]["control_timeout"])


class TestCardsSchemasAndManifest(unittest.TestCase):
    def test_manifest_matches_all_modes_and_schemas_are_valid(self):
        manifest = yaml.safe_load((DRIVER_DIR / "driver.yaml").read_text(encoding="utf-8"))
        manifest_cards = [(c["name"], c["type"]) for c in manifest["cards"]]
        self.assertEqual(len(manifest_cards), 12)
        self.assertIn(('experiment_history', 'actuator'), manifest_cards)
        self.assertIn(("experiment_script", "actuator"), manifest_cards)
        self.assertEqual([n for n, t in manifest_cards if t == "sensor"], list(SENSOR_CARDS))
        self.assertEqual([n for n, t in manifest_cards if t == "actuator"], [*ACTUATOR_CARDS, "experiment_history", "experiment_script"])

        with patch.dict(os.environ, {}, clear=True):
            # Default (unset mode + unset URL) stays up and reports state="error" so Agent Core
            # marks cards failed instead of falling through to "ready" on an unknown state string.
            unconfigured_plugins = device.build_plugins({})
            self.assertEqual([(p.get_tool()["name"], p.get_tool()["type"]) for p in unconfigured_plugins], manifest_cards)
            unconfigured_map = {p.name: p for p in unconfigured_plugins}
            start_reply = unconfigured_map["device_status"].dispatch("start", {})
            info_reply = unconfigured_map["device"].dispatch("info", {})
            self.assertEqual(start_reply["state"], "error")
            self.assertFalse(start_reply["configured"])
            self.assertEqual(info_reply["state"], "error")
            self.assertFalse(info_reply["configured"])
            self.assertIn("PREPALL_ISW_URL", info_reply["error"])
            with self.assertRaises(ValueError) as ctx:
                unconfigured_map["device_status"].dispatch("device_status", {})
            self.assertIn("PREPALL_ISW_URL", str(ctx.exception))
            with self.assertRaises(ValueError) as ctx:
                unconfigured_map["device"].dispatch("initialize", {})
            self.assertIn("PREPALL_ISW_URL", str(ctx.exception))

            # Configuring isw_url & mode on `device` hot-configures all device cards and history sync without restart.
            self.assertIn("configSchema", unconfigured_map["device"].get_tool())
            cfg_props = unconfigured_map["device"].get_tool()["configSchema"]["properties"]
            self.assertEqual(set(cfg_props), {"isw_url", "mode"})
            self.assertEqual(cfg_props["isw_url"]["scope"], "shared")
            self.assertEqual(cfg_props["mode"]["scope"], "shared")
            self.assertEqual(cfg_props["mode"]["enum"], ["live_readonly"])
            selection = unconfigured_map["device"].get_tool()["inputSchema"]["properties"]["user_selection"]
            self.assertNotIn("default", selection)
            self.assertEqual(selection["enum"][0], "")
            for other_name, other_card in unconfigured_map.items():
                if other_name != "device":
                    self.assertNotIn("configSchema", other_card.get_tool())
                    self.assertEqual(other_card.dispatch("config", {})["state"], "unsupported")

            # Empty config without env URL reports adapter_ok=False; invalid URL raises ValueError.
            with self.assertRaisesRegex(ValueError, "只读部署"):
                unconfigured_map["device"].dispatch("config", {"mode": "live"})
            with self.assertRaises(ValueError):
                unconfigured_map["device"].dispatch("config", {"isw_url": "ftp://bad-scheme"})

            # Valid config hot-applies to all device cards and history sync (device + sensors + other actuators).
            applied = unconfigured_map["device"].dispatch(
                "config",
                {"isw_url": "http://192.168.1.20:10090", "mode": "live_readonly"},
            )
            self.assertTrue(applied["adapter_ok"])
            self.assertEqual(applied["mode"], "live_readonly")
            self.assertEqual(applied["isw_url"], "http://192.168.1.20:10090")
            self.assertEqual(unconfigured_map["device"].dispatch("start", {})["state"], "ready")
            self.assertEqual(unconfigured_map["device_status"].dispatch("info", {})["state"], "idle")
            self.assertEqual(unconfigured_map["pipette"].dispatch("info", {})["mode"], "live_readonly")
            self.assertNotIn("x-hooks", unconfigured_map["device"].get_tool()["inputSchema"])

            # Refuses swapping ISW URL while a hardware action lock is actively held.
            self.assertTrue(unconfigured_map["device"].backend.lock.acquire(blocking=False))
            try:
                with self.assertRaises(ValueError):
                    unconfigured_map["device"].dispatch("config", {"isw_url": "http://192.168.1.99:10090"})
            finally:
                unconfigured_map["device"].backend.lock.release()

            # A mode-only change keeps the URL,
            # and re-locks all writes (including stop_all_device) at dispatch.
            relocked = unconfigured_map["device"].dispatch("config", {"mode": "live_readonly"})
            self.assertTrue(relocked["adapter_ok"])
            self.assertEqual(relocked["isw_url"], "http://192.168.1.20:10090")
            self.assertEqual(relocked["mode"], "live_readonly")
            self.assertNotIn("x-hooks", unconfigured_map["device"].get_tool()["inputSchema"])
            with self.assertRaises(ValueError):
                unconfigured_map["device"].dispatch("initialize", {})
            with self.assertRaises(ValueError):
                unconfigured_map["device"].dispatch("stop_all_device", {})

            # Unconfigured startup still enforces the 5 * timeout_s < 30 sensor budget.
            with self.assertRaises(ValueError):
                device.build_plugins({"timeout_s": 6})

            # Only live_readonly and live are supported (no in-image simulation mode).
            with self.assertRaises(ValueError):
                device.build_plugins({"mode": "simulation"})

            for cfg in (
                {"mode": "live_readonly", "isw_url": "http://127.0.0.1:10090", "timeout_s": 5, "control_timeout_s": 120},
                {"mode": "live", "isw_url": "http://127.0.0.1:10090", "timeout_s": 5, "control_timeout_s": 120},
            ):
                plugins = device.build_plugins(cfg)
                runtime_cards = [(p.get_tool()["name"], p.get_tool()["type"]) for p in plugins]
                self.assertEqual(runtime_cards, manifest_cards)

                tools = {p.get_tool()["name"]: p.get_tool() for p in plugins}
                cjk_re = re.compile(r"[\u4e00-\u9fff]")

                # Every tool definition and parameter interface must be English (no CJK characters).
                for name, t in tools.items():
                    serialized = json.dumps(t, ensure_ascii=False)
                    self.assertIsNone(cjk_re.search(serialized), f"{name} tool schema/description should be English only")

                # Pure sensor cards expose empty properties (no action enum => no Execute button on canvas).
                for name in SENSOR_CARDS:
                    sensor = tools[name]
                    self.assertEqual(sensor["type"], "sensor")
                    self.assertTrue(sensor["annotations"]["readOnlyHint"])
                    self.assertEqual(sensor["inputSchema"], {"type": "object", "properties": {}})
                    self.assertNotIn("action", sensor["inputSchema"]["properties"])
                    self.assertNotIn("x-action-params", sensor["inputSchema"])
                    self.assertNotIn("x-resource", sensor["inputSchema"])
                    self.assertNotIn("x-completion", sensor["inputSchema"])

                for name in ACTUATOR_CARDS:
                    t = tools[name]
                    schema = t["inputSchema"]
                    props = schema["properties"]
                    self.assertEqual(props["action"]["description"], "Action to perform")
                    self.assertNotIn("oneOf", props["action"])
                    # Every hardware actuator card declares lifecycle verbs so Agent Core mcp_manage probes info.
                    for sys_act in ("info", "start", "stop"):
                        self.assertIn(sys_act, props["action"]["enum"], f"{name} missing lifecycle verb {sys_act}")
                    for prop_name, prop_def in props.items():
                        self.assertIn("type", prop_def, f"{name}.{prop_name} missing JSON Schema type")
                        self.assertTrue(
                            isinstance(prop_def.get("description"), str) and prop_def["description"].strip(),
                            f"{name}.{prop_name} missing non-empty description",
                        )
                        # Every boolean property is exposed as a dropdown (enum) for the canvas UI.
                        if prop_def["type"] == "boolean":
                            self.assertEqual(set(prop_def.get("enum", [])), {True, False}, f"{name}.{prop_name} boolean missing dropdown enum")
                        if "enum" in prop_def and "oneOf" in prop_def:
                            self.assertEqual([o["const"] for o in prop_def["oneOf"]], prop_def["enum"])
                    readonly_expected = set(device.CARD_SPECS[name].get("readonly_actions", ())) | {"info"}
                    for act_name, meta in schema["x-action-params"].items():
                        for p in meta["params"]:
                            self.assertIn(p, props, f"{name}.{act_name} param {p} missing from properties")
                        for r in meta.get("required", []):
                            self.assertIn(r, meta["params"], f"{name}.{act_name} required {r} not in params")
                        if act_name in readonly_expected:
                            self.assertTrue(meta.get("readOnly"), f"{name}.{act_name} should mark readOnly=True")
                        else:
                            self.assertNotIn("readOnly", meta)

                # heater_shaker_set toggles default to "" (Auto) so single-axis calls work from Canvas.
                mod_props = tools["modules"]["inputSchema"]["properties"]
                self.assertEqual(mod_props["is_set_heater"]["default"], "")
                self.assertEqual(mod_props["is_set_shaker"]["default"], "")
                # channel_no default aligns with pipette_sensors snapshot (0 = all/default).
                self.assertEqual(tools["pipette"]["inputSchema"]["properties"]["channel_no"]["default"], "0")

                # Verify key finite-choice parameters are dropdowns (enum), not free-text inputs.
                for card_name, dropdown_fields in (
                    ("device", ("user_selection",)),
                    ("worktable", ("sync_calibrator", "run_project_type")),
                    ("pipette", ("channel_no", "lane", "pos", "dispense_mode", "target", "grid_or_pos")),
                    ("labware", ("source_area", "source_lane_or_stack", "source_pos_or_level", "source_stack_type", "target_area", "area")),
                    ("modules", ("area", "lane_or_stack", "pos_or_level", "stack_type", "scanner_name", "temp_module", "shaker_module", "direction", "open")),
                ):
                    props = tools[card_name]["inputSchema"]["properties"]
                    for field in dropdown_fields:
                        self.assertIn("enum", props[field], f"{card_name}.{field} should be a dropdown")

                for name in ACTUATOR_CARDS:
                    schema = tools[name]["inputSchema"]
                    self.assertEqual(schema["x-resource"], "prepall_deck")
                    self.assertTrue(schema["x-is-dangerous"])
                    self.assertTrue(schema["x-completion"]["actions"])
                    expected_acp = int(cfg["control_timeout_s"]) + int(cfg["timeout_s"]) + 30
                    self.assertEqual(schema["x-completion"]["timeout"], expected_acp)
                    self.assertGreater(schema["x-completion"]["timeout"], cfg["control_timeout_s"] + cfg["timeout_s"])
                    self.assertEqual(set(schema["properties"]["action"]["enum"]), set(schema["x-action-params"]))
                # Only global e-stop (stop_all_device) binds non-barge-in on_interrupt_motion;
                # resolve_dialog and scoped module stops omit x-hooks so they never cancel active pipetting.
                self.assertNotIn("x-hooks", tools["modules"]["inputSchema"])
                if cfg["mode"] == "live_readonly":
                    self.assertNotIn("x-hooks", tools["device"]["inputSchema"])
                    continue
                dev_hooks = tools["device"]["inputSchema"]["x-hooks"]
                self.assertEqual(dev_hooks, {"on_interrupt_motion": {"action": "stop_all_device", "params": {}}})
                self.assertNotIn("on_interrupt_all", dev_hooks)
                self.assertNotIn("on_interrupt_speak", dev_hooks)
                self.assertNotIn("on_interrupt_dialog", dev_hooks)
                if cfg["mode"] == "live":
                    # Every declared x-hooks binding must succeed when fired directly with only its params.
                    ok_client, _ = make_client(lambda *_: {"id": 0, "isSuccess": True, "message": ""})
                    ok_dev = device.ISWDevice(ok_client, readonly=False)
                    for binding in dev_hooks.values():
                        res = ok_dev.dispatch("device", binding["action"], dict(binding["params"]))
                        self.assertEqual(res["state"], "confirmed")

    def test_canvas_config_replay_does_not_block_stop_during_home(self):
        entered = threading.Event()
        release = threading.Event()

        def handler(_method, path, _params, _body):
            if path.endswith("/GetInstrumentDeviceStatus"):
                return {"Status": "Idle", "IsSuccess": True}
            if path.endswith("/HomeAll"):
                entered.set()
                self.assertTrue(release.wait(5))
            elif not path.endswith("/StopAllDevice"):
                raise AssertionError(path)
            return {"isSuccess": True}

        client, opener = make_client(handler)
        acp = ACPCollector()
        backend = device.ISWDevice(client, readonly=False, acp_callback=acp)
        card = device.PrepALLCard("device", device.CARD_SPECS["device"], backend)
        home = card.dispatch("home_all", {})
        card.response_sent(home["action_id"])
        try:
            self.assertTrue(entered.wait(3))
            # The canvas replays saved config before dispatching stop_all_device.
            for cfg in ({"isw_url": client.base_url, "mode": "live"},
                        {"isw_url": client.base_url + "/"}):
                self.assertEqual(card.dispatch("config", cfg), {
                    "status": "ok", "adapter_ok": True, "mode": "live", "isw_url": client.base_url})
            self.assertIs(backend.client, client)
            with self.assertRaises(ValueError):
                card.dispatch("config", {"isw_url": client.base_url, "mode": "live_readonly"})
            self.assertEqual(card.dispatch("stop_all_device", {})["result"]["state"], "confirmed")
            self.assertTrue(backend.is_busy())
            self.assertEqual([c[1] for c in opener.calls].count("/v1/LhsInstrument/StopAllDevice"), 1)
        finally:
            release.set()
            acp.wait_for(home["action_id"])

    def test_reconfigure_rejects_url_swap_while_async_control_is_in_flight(self):
        entered_control = threading.Event()
        release_control = threading.Event()
        init_reads = 0

        def blocking_handler(_m, path, _p, _b):
            nonlocal init_reads
            if path.endswith("GetInitializeStatus"):
                init_reads += 1
                return {"id": 0, "Status": False if init_reads == 1 else True, "IsSuccess": True}
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": 100, "IsSuccess": True}
            if path.endswith("/Initialize"):
                entered_control.set()
                self.assertTrue(release_control.wait(timeout=3.0))
                return {"id": 0, "isSuccess": True, "message": ""}
            raise AssertionError(path)

        orig_client, orig_opener = make_client(blocking_handler)
        acp = ACPCollector()
        backend = device.ISWDevice(orig_client, readonly=False, acp_callback=acp)
        dev_card = device.PrepALLCard("device", device.CARD_SPECS["device"], backend, acp_timeout=155)

        reply = dev_card.dispatch("initialize", {})
        self.assertEqual(reply["state"], "running")
        dev_card.response_sent(reply["action_id"])
        self.assertTrue(entered_control.wait(timeout=3.0), "async initialize worker never entered control request")

        try:
            with self.assertRaises(ValueError):
                dev_card.dispatch("config", {"isw_url": "http://192.168.1.99:10090"})
            # Switching mode to live_readonly without changing URL is still permitted to block new writes.
            mode_res = dev_card.dispatch("config", {"mode": "live_readonly"})
            self.assertTrue(mode_res["adapter_ok"])
            self.assertEqual(mode_res["mode"], "live_readonly")
            self.assertEqual(mode_res["isw_url"], orig_client.base_url)
        finally:
            release_control.set()

        _, status, result, tool_name = acp.wait_for(reply["action_id"])
        self.assertEqual(tool_name, "device")
        self.assertEqual(status, "completed")
        self.assertEqual(result["state"], "confirmed")
        self.assertIs(backend.client, orig_client)
        self.assertEqual(len(orig_opener.calls), 4)

    def test_url_only_config_preserves_current_mode(self):
        for readonly in (True, False):
            with self.subTest(readonly=readonly):
                backend = device.ISWDevice(None, readonly=readonly)
                card = device.PrepALLCard("device", device.CARD_SPECS["device"], backend)
                mode = card.get_tool()["configSchema"]["properties"]["mode"]
                self.assertNotIn("default", mode)
                expected = "live_readonly" if readonly else "live"
                self.assertEqual(card.dispatch("config", {"isw_url": "http://example.invalid"})["mode"], expected)
                self.assertEqual(card.dispatch("config", {"mode": ""})["mode"], expected)
                card.dispatch("config", {"mode": "live_readonly"})
                updated = card.dispatch("config", {"isw_url": "http://other.invalid"})
                self.assertEqual(updated["mode"], "live_readonly")

    def test_interrupt_schema_requires_writable_configured_device(self):
        backend = device.ISWDevice(None, readonly=False)
        card = device.PrepALLCard("device", device.CARD_SPECS["device"], backend)
        self.assertNotIn("x-hooks", card.get_tool()["inputSchema"])
        backend.reconfigure(isw_url="http://example.invalid")
        self.assertIn("x-hooks", card.get_tool()["inputSchema"])
        backend.reconfigure(mode="live_readonly")
        self.assertNotIn("x-hooks", card.get_tool()["inputSchema"])
        with self.assertRaises(ValueError):
            card.dispatch("stop_all_device", {})

    def test_clear_url_and_local_status(self):
        with patch.dict(os.environ, {"PREPALL_MODE": "", "PREPALL_ISW_URL": ""}):
            cards = {p.name: p for p in device.build_plugins({"isw_url": "http://localhost:10090"})}
        owner = cards["device"]
        for key in ("experiment_history", "experiment_script"):
            self.assertTrue(cards[key].dispatch("info", {})["configured"])
        with owner.backend.lock, self.assertRaises(ValueError):
            owner.dispatch("config", {"isw_url": ""})
        self.assertTrue(owner.backend.is_configured())
        cleared = owner.dispatch("config", {"isw_url": "  "})
        self.assertFalse(cleared["adapter_ok"])
        self.assertEqual(cleared["isw_url"], "")
        with self.assertRaises(ValueError):
            owner.backend.snapshot_client()
        for card in cards.values():
            for action in ("start", "info"):
                state = card.dispatch(action, {})
                self.assertFalse(state["configured"])
                self.assertEqual(state["state"], "error")

    @patch("sensor_stream.SensorStream.interval", 0.1)
    def test_five_sensor_streams_publish_independently(self):
        client, _ = make_client(lambda *_: {"id": 0, "Status": "Idle", "isSuccess": True})
        backend = device.ISWDevice(client, readonly=True)
        for name in SENSOR_CARDS:
            with self.subTest(name=name), patch("sensor_stream.JsonPublisher") as factory:
                card = device.PrepALLCard(name, device.CARD_SPECS[name], backend)
                self.addCleanup(card.stop)
                frames = []
                updated = threading.Event()

                def capture(frame):
                    frames.append(frame)
                    if len(frames) >= 2:
                        updated.set()

                factory.return_value.publish.side_effect = capture
                topic = f"/mgiteach/prepall/{name}"
                info = card.dispatch("start", {})
                self.assertEqual(info["topic_out"], [{"topic": topic, "format": "data/json"}])
                self.assertEqual(card.dispatch("info", {}), info)
                self.assertEqual(card.dispatch("start", {}), info)
                factory.assert_called_once_with(name, topic)
                self.assertTrue(updated.wait(2))
                card.dispatch("stop", {})
                factory.return_value.close.assert_called_once()
                self.assertEqual(card.dispatch("info", {})["state"], "idle")
                self.assertEqual(frames[0]["sensor"], name)
                self.assertEqual(frames[0]["result"], backend.dispatch(name, name, {}))
                self.assertGreater(frames[1]["timestamp"], frames[0]["timestamp"])

    @patch("sensor_stream.JsonPublisher")
    def test_sensor_stream_stop_drops_delayed_read_and_start_recovers(self, factory):
        client, _ = make_client(lambda *_: {"id": 0})
        backend = device.ISWDevice(client, readonly=True)
        card = device.PrepALLCard("device_status", device.CARD_SPECS["device_status"], backend)
        self.addCleanup(card.stop)
        factory.side_effect = RuntimeError("unavailable")
        with self.assertLogs(level="ERROR"):
            self.assertEqual(card.dispatch("start", {})["state"], "error")
        factory.side_effect = None
        started, release, received = threading.Event(), threading.Event(), threading.Event()

        def read(name, cancel, client):
            if not started.is_set():
                started.set()
                release.wait(2)
                return {"stale": True}
            return {"fresh": True}

        factory.return_value.publish.side_effect = lambda frame: received.set()
        with patch.object(backend, "_read_sensor_snapshot", side_effect=read):
            card.dispatch("start", {})
            self.assertTrue(started.wait(2))
            card.dispatch("stop", {})
            card.dispatch("start", {})
            release.set()
            self.assertTrue(received.wait(2))
            card.stop()
            for call in factory.return_value.publish.call_args_list:
                self.assertEqual(call.args[0]["result"], {"fresh": True})

    @patch("sensor_stream.JsonPublisher")
    def test_per_card_lifecycle_is_reversible_and_isolated(self, publisher):
        client, _ = make_client(lambda *_: {"id": 0, "Status": "Idle", "State": False, "isSuccess": True, "IsSuccess": True})
        acp = ACPCollector()
        backend = device.ISWDevice(client, readonly=False, acp_callback=acp)
        plugins = {
            name: device.PrepALLCard(name, spec, backend, acp_timeout=155)
            for name, spec in device.CARD_SPECS.items()
        }
        bundle = DriverBundle(list(plugins.values()))
        bundle.start_all()

        self.assertEqual(plugins["safety_interlock"].dispatch("start", {})["state"], "running")
        self.assertEqual(plugins["device_status"].dispatch("info", {})["topic_out"],
                         [{"topic": "/mgiteach/prepall/device_status", "format": "data/json"}])
        self.assertEqual(plugins["device"].dispatch("start", {})["state"], "ready")

        # Stopping worktable leaves sensors and other cards working, and start re-enables worktable.
        self.assertEqual(plugins["worktable"].dispatch("stop", {})["state"], "idle")
        with self.assertRaises(ValueError):
            plugins["worktable"].dispatch("reset_deck", {})
        self.assertEqual(bundle.dispatch("device_status", {})["result"]["device_status"]["Status"], "Idle")
        self.assertEqual(plugins["worktable"].dispatch("start", {})["state"], "ready")

        # Stopping a sensor card blocks it until restarted, without affecting other cards.
        self.assertEqual(plugins["safety_interlock"].dispatch("stop", {})["state"], "idle")
        with self.assertRaises(ValueError):
            bundle.dispatch("safety_interlock", {})
        self.assertEqual(plugins["safety_interlock"].dispatch("start", {})["state"], "running")
        self.assertTrue(bundle.dispatch("safety_interlock", {})["result"]["emergency_stop"]["isSuccess"])
        bundle.stop_all()

    def test_end_to_end_http_mcp_and_acp_callback_ordering(self):
        received = []
        done_evt = threading.Event()

        class MockAgentCoreHandler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):
                length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(length).decode("utf-8"))
                received.append((self.path, body))
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(json.dumps({"ok": True, "action_id": body["action_id"]}).encode("utf-8"))
                done_evt.set()

        init_reads = 0

        def isw_handler(_m, path, _p, _b):
            nonlocal init_reads
            if path.endswith("InstrumentGetEmergencyStopRealStatus"):
                return {"id": 0, "isSuccess": True}
            if path.endswith("GetSlidingDoorStatus") or path.endswith("GetFlipDoorStatus"):
                return {"id": 0, "State": False, "IsSuccess": True}
            if path.endswith("GetInitializeStatus"):
                init_reads += 1
                return {"id": 0, "Status": False if init_reads == 1 else True, "IsSuccess": True}
            if path.endswith("GetInstrumentDeviceStatus"):
                return {"id": 0, "Status": 100, "IsSuccess": True}
            if path.endswith("/Initialize"):
                return {"id": 0, "isSuccess": True, "message": ""}
            raise AssertionError(path)

        acp_server = ThreadingHTTPServer(("127.0.0.1", 0), MockAgentCoreHandler)
        acp_port = acp_server.server_address[1]
        threading.Thread(target=acp_server.serve_forever, daemon=True).start()

        client, _ = make_client(isw_handler)
        # Exercise real HTTP /api/acp/complete delivery on the loopback mock server;
        # TLS require_ca_cert=True + check_hostname=False on named Core is pinned in the test below.
        backend = device.ISWDevice(
            client,
            readonly=False,
            acp_callback=lambda aid, st, res, t: device.acp_notify(aid, st, res, t, verify_ack=True),
        )
        plugins = [device.PrepALLCard(name, spec, backend, acp_timeout=155) for name, spec in device.CARD_SPECS.items()]
        bundle = DriverBundle(plugins)
        mcp_server = ThreadingHTTPServer(
            ("127.0.0.1", 0),
            make_handler(lambda: bundle, "mgiteach-prepall", "mgiteach-prepall-driver", block_browser=True),
        )
        mcp_port = mcp_server.server_address[1]
        threading.Thread(target=mcp_server.serve_forever, daemon=True).start()

        try:
            with patch.dict(
                os.environ,
                {
                    "AGENT_CORE_URL": f"http://127.0.0.1:{acp_port}",
                    "no_proxy": "127.0.0.1,localhost",
                },
            ):
                opener = device.build_opener(ProxyHandler({}))

                # Cross-origin browser requests are blocked (block_browser=True).
                browser_req = Request(
                    f"http://127.0.0.1:{mcp_port}/mcp",
                    data=b'{"jsonrpc":"2.0","id":9,"method":"tools/list"}',
                    headers={"Content-Type": "text/plain", "Origin": "http://evil.example"},
                    method="POST",
                )
                with self.assertRaises(device.HTTPError) as ctx:
                    opener.open(browser_req, timeout=5)
                self.assertEqual(ctx.exception.code, 403)
                self.assertIsNone(ctx.exception.headers.get("Access-Control-Allow-Origin"))
                ctx.exception.close()

                # Missing CA cert or non-HTTPS URL in _acp_complete fails closed and never raises.
                with patch.dict(os.environ, {"AGENT_CORE_URL": "https://phanthy-motus:15678", "AGENT_CORE_CA_CERT": "/nonexistent/ca.pem"}):
                    self.assertFalse(device._acp_complete("act_bad_ca", "completed", {"obj": object()}, "device"))
                with patch.dict(os.environ, {"AGENT_CORE_URL": "http://phanthy-motus:15678"}):
                    self.assertFalse(device._acp_complete("act_http", "completed", {}, "device"))

                # Pure sensor card works over MCP with empty arguments {} (no action field).
                sensor_rpc = json.dumps({
                    "jsonrpc": "2.0",
                    "id": 0,
                    "method": "tools/call",
                    "params": {"name": "safety_interlock", "arguments": {}},
                }).encode("utf-8")
                sensor_req = Request(f"http://127.0.0.1:{mcp_port}/mcp", data=sensor_rpc, headers={"Content-Type": "application/json"}, method="POST")
                with opener.open(sensor_req, timeout=5) as resp:
                    sensor_reply = json.loads(resp.read().decode("utf-8"))
                sensor_payload = json.loads(sensor_reply["result"]["content"][0]["text"])
                self.assertEqual(sensor_payload["sensor"], "safety_interlock")
                self.assertEqual(set(sensor_payload["result"]), {"emergency_stop", "sliding_door", "flip_door"})

                rpc_body = json.dumps({
                    "jsonrpc": "2.0",
                    "id": 1,
                    "method": "tools/call",
                    "params": {"name": "device", "arguments": {"action": "initialize"}},
                }).encode("utf-8")
                req = Request(f"http://127.0.0.1:{mcp_port}/mcp", data=rpc_body, headers={"Content-Type": "application/json"}, method="POST")
                with opener.open(req, timeout=5) as resp:
                    rpc_reply = json.loads(resp.read().decode("utf-8"))
                payload = json.loads(rpc_reply["result"]["content"][0]["text"])
                self.assertEqual(payload["state"], "running")
                action_id = payload["action_id"]
                self.assertTrue(action_id.startswith("device_initialize_"))

                self.assertTrue(done_evt.wait(timeout=3.0), "ACP callback never arrived")
                self.assertEqual(len(received), 1)
                path, acp_body = received[0]
                self.assertEqual(path, "/api/acp/complete")
                self.assertEqual(acp_body["action_id"], action_id)
                self.assertEqual(acp_body["status"], "completed")
                self.assertEqual(acp_body["tool"], "device")
                self.assertEqual(acp_body["result"]["state"], "confirmed")
                self.assertIsInstance(acp_body["ts"], (int, float))
        finally:
            mcp_server.shutdown()
            mcp_server.server_close()
            acp_server.shutdown()
            acp_server.server_close()

    def test_acp_complete_enforces_ca_cert_with_check_hostname_false_on_named_core(self):
        import common.snapshot_archive as sa

        with tempfile.TemporaryDirectory() as tmpdir:
            dummy_ca = Path(tmpdir) / "cert.pem"
            dummy_ca.write_text("dummy", encoding="utf-8")
            fake_ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
            seen_cafile = []
            seen_contexts = []

            def fake_create_default_context(*, cafile=None):
                seen_cafile.append(cafile)
                return fake_ctx

            def fake_urlopen(request, timeout, context):
                seen_contexts.append((request.full_url, context))
                body = json.loads(request.data.decode("utf-8"))
                return StubResponse(json.dumps({"ok": True, "action_id": body["action_id"]}).encode("utf-8"))

            with patch.dict(
                os.environ,
                {
                    "AGENT_CORE_URL": "https://phanthy-motus:15678",
                    "AGENT_CORE_CA_CERT": str(dummy_ca),
                },
            ), patch.object(sa.ssl, "create_default_context", fake_create_default_context), patch.object(
                sa.urllib.request, "urlopen", fake_urlopen
            ):
                ok = device._acp_complete("dev_init_1234", "completed", {"state": "confirmed"}, "device")

            self.assertTrue(ok)
            self.assertEqual(seen_cafile, [str(dummy_ca)])
            self.assertEqual(len(seen_contexts), 1)
            url, ctx = seen_contexts[0]
            self.assertEqual(url, "https://phanthy-motus:15678/api/acp/complete")
            self.assertEqual(ctx.verify_mode, ssl.CERT_REQUIRED)
            self.assertFalse(ctx.check_hostname)


if __name__ == "__main__":
    unittest.main()
