"""MGI PrepALL P8 MCP driver: 6 sensor cards + 5 actuator cards over ISW V16 HTTP API with ACP."""

from __future__ import annotations

import http.client
import json
import os
import socket
import sys
import threading
import uuid
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode, urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

from common.snapshot_archive import acp_notify
from common.vendor_runtime import tool
from schemas import (
    CARD_SPECS,
    RESOURCE_DECK,
    _ALLOWED_AREAS,
    _ALLOWED_DISPENSE_MODES,
    _ALLOWED_PROJECT_TYPES,
    _ALLOWED_SCANNER_NAMES,
    _build_action_schema,
    _format_labware_json,
    _normalize_channels,
    _normalize_wells,
    _require_bool,
    _require_int,
    _require_number,
    _require_str,
    as_bool,
)
from simulator import PrepALLSimulator


class ISWTransportError(RuntimeError):
    """Raised when an ISW HTTP call fails at transport level after the request may have been sent."""


class ISWTimeoutError(ISWTransportError):
    """Raised when an ISW HTTP call times out after the request may have been sent."""


class _ActionId(str):
    """Marked action_id so common.vendor_runtime invokes response_sent() after HTTP write."""

    response_mark = "acp_action_id"


def _encode_query_value(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def _validate_timeouts(timeout: float, control_timeout: float | None = None) -> tuple[float, float]:
    """Validate read/control timeouts against Agent Core's 30 s sensor cap (5 serial reads) and ACP ceiling."""
    if not (0 < timeout and timeout * 5 < 30):
        raise ValueError("timeout_s 必须大于 0 秒且满足 5*timeout_s < 30（保障 5 路串行传感器快照低于 Agent Core 30 秒超时）")
    ctrl_timeout = timeout if control_timeout is None else control_timeout
    if not 0 < ctrl_timeout <= 300:
        raise ValueError("control_timeout_s 必须大于 0 秒且不超过 300 秒")
    return timeout, ctrl_timeout


def _acp_complete(action_id: str, status: str, result: dict, tool_name: str) -> bool:
    """Delegate ACP completion to common.snapshot_archive.acp_notify (never raises)."""
    return acp_notify(action_id, status, result, tool_name, retries=1, verify_hostname=True)


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class ISWClient:
    def __init__(self, base_url: str, timeout: float, control_timeout: float | None = None):
        url = urlsplit(base_url)
        if (
            url.scheme not in ("http", "https")
            or not url.hostname
            or url.username is not None
            or url.path not in ("", "/")
            or url.query
            or url.fragment
        ):
            raise ValueError("isw_url 必须是 ISW 的 HTTP(S) 主机地址和端口")
        timeout, ctrl_timeout = _validate_timeouts(timeout, control_timeout)
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout
        self.control_timeout = ctrl_timeout
        self.stop_timeout = min(timeout, 5.0)
        # Bypass container http_proxy/https_proxy env vars when talking to LAN ISW.
        self.opener = build_opener(ProxyHandler({}), NoRedirect())

    def request(
        self,
        endpoint: str,
        *,
        timeout: float | None = None,
        method: str = "GET",
        body: dict | None = None,
        **params,
    ) -> dict:
        action = endpoint.rsplit("/", 1)[-1]
        req_timeout = self.timeout if timeout is None else timeout
        if method.upper() == "POST":
            payload_bytes = json.dumps({"id": 0, **(body or {})}, ensure_ascii=False).encode("utf-8")
            target = Request(
                f"{self.base_url}/v1/{endpoint}",
                data=payload_bytes,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
        else:
            encoded = {"id": "0"}
            for key, value in params.items():
                if value is not None:
                    encoded[key] = _encode_query_value(value)
            query = urlencode(encoded)
            target = f"{self.base_url}/v1/{endpoint}?{query}"
        try:
            with self.opener.open(target, timeout=req_timeout) as response:
                limit = 4 * 1024 * 1024
                payload = response.read(limit + 1)
                if len(payload) > limit:
                    raise RuntimeError(f"ISW {action} 的响应超过大小限制")
                data = json.loads(payload)
        except HTTPError as exc:
            raise RuntimeError(f"ISW {action} 返回 HTTP {exc.code}") from exc
        except (TimeoutError, socket.timeout) as exc:
            raise ISWTimeoutError(f"ISW {action} 请求超时") from exc
        except URLError as exc:
            if isinstance(exc.reason, (TimeoutError, socket.timeout)):
                raise ISWTimeoutError(f"ISW {action} 请求超时") from exc
            raise ISWTransportError(f"无法完成 ISW {action} 请求") from exc
        except (OSError, http.client.HTTPException) as exc:
            raise ISWTransportError(f"无法完成 ISW {action} 请求") from exc
        except (ValueError, UnicodeError) as exc:
            raise RuntimeError(f"ISW {action} 返回了无效 JSON") from exc
        if not isinstance(data, dict):
            raise RuntimeError(f"ISW {action} 返回了非对象响应")
        fields = {name.lower(): value for name, value in data.items()}
        code = fields.get("code")
        # Some V16 read endpoints (e.g. GetAllWorkstationNames, GetTipsInfos) omit isSuccess;
        # when present, require a truthy boolean.
        if ("issuccess" in fields and as_bool(fields["issuccess"]) is not True) or (
            code is not None and code not in (0, "0")
        ):
            raw_msg = fields.get("message") or fields.get("errormsg") or ""
            msg = str(raw_msg).encode("unicode_escape").decode("ascii")[:200]
            raise RuntimeError(f"ISW {action} 请求失败：{msg}")
        return data


class ISWDevice:
    """Live MGI PrepALL P8 backend over ISW V16 HTTP API with ACP async execution."""

    def __init__(self, client: ISWClient | None, *, readonly: bool, acp_callback=None):
        self.client = client
        self.readonly = readonly
        self.mode = "live_readonly" if readonly else "live"
        self.lock = threading.Lock()
        self._acp_callback = acp_callback or _acp_complete
        self._events_lock = threading.Lock()
        self._response_events: dict[str, threading.Event] = {}

    def is_configured(self) -> bool:
        return self.client is not None

    def is_busy(self) -> bool:
        return self.lock.locked()

    def response_sent(self, action_id: str) -> None:
        with self._events_lock:
            event = self._response_events.get(action_id)
        if event is not None:
            event.set()

    def dispatch(self, tool_name: str, action: str, args: dict) -> dict:
        spec = CARD_SPECS.get(tool_name)
        if spec is None:
            raise ValueError(f"不支持的卡片 {tool_name}")
        if self.client is None:
            raise ValueError(f"尚未配置 ISW 地址（mode={self.mode}），请在 Agent Core 环境或 compose .env 中设置 PREPALL_ISW_URL")
        if spec["kind"] == "sensor":
            if action != tool_name:
                raise ValueError(f"{tool_name} 传感器不支持动作 {action}")
            return self._read_sensor_snapshot(tool_name)
        if action not in spec["actions"]:
            raise ValueError(f"{tool_name} 不支持动作 {action}")
        if action in spec.get("readonly_actions", ()):
            return self._dispatch_sensor(action, args)
        if self.readonly:
            # Deliberate safety policy: live_readonly forbids ALL writes (including stop_all_device)
            # so a read-only monitoring container cannot halt a protocol started by another operator.
            raise ValueError(f"当前为 {self.mode} 只读模式，禁止执行写控制动作 {action}")
        if tool_name == "device":
            return self._dispatch_device(action, args)
        if tool_name == "worktable":
            return self._dispatch_worktable(action, args)
        if tool_name == "pipette":
            return self._dispatch_pipette(action, args)
        if tool_name == "labware":
            return self._dispatch_labware(action, args)
        if tool_name == "modules":
            return self._dispatch_modules(action, args)
        raise ValueError(f"不支持的卡片 {tool_name}")

    def _safe_sensor_read(self, action: str, args: dict | None = None) -> dict:
        try:
            return self._dispatch_sensor(action, args or {})
        except RuntimeError as exc:
            return {"error": str(exc)}

    def _read_sensor_snapshot(self, tool_name: str) -> dict:
        """Read an aggregated domain snapshot for a pure sensor card (<= 5 ISW calls, partial-failure safe)."""
        if tool_name == "safety_interlock":
            return {
                "emergency_stop": self._safe_sensor_read("emergency_stop_status"),
                "sliding_door": self._safe_sensor_read("sliding_door_status"),
                "flip_door": self._safe_sensor_read("flip_door_status"),
            }
        if tool_name == "device_status":
            return {
                "device_status": self._safe_sensor_read("device_status"),
                "initialization_status": self._safe_sensor_read("initialization_status"),
                "module_modes": self._safe_sensor_read("module_modes"),
                "module_positions": self._safe_sensor_read("module_positions"),
                "sample_flux": self._safe_sensor_read("sample_flux"),
            }
        if tool_name == "worktable_state":
            return {
                "workstations": self._safe_sensor_read("list_workstations"),
                "current_workstation": self._safe_sensor_read("current_workstation"),
                "labware": self._safe_sensor_read("list_labware"),
            }
        if tool_name == "labware_catalog":
            return {
                "labware_definitions": self._safe_sensor_read("all_labware_definitions"),
                "tip_infos": self._safe_sensor_read("tip_infos"),
                "liquid_classes": self._safe_sensor_read("liquid_classes"),
            }
        if tool_name == "pipette_sensors":
            return {
                "tips_status": self._safe_sensor_read("tip_status", {"channel_no": 0}),
                "channel_temp": self._safe_sensor_read("channel_temp"),
            }
        if tool_name == "module_telemetry":
            return {
                "temp": {"TempControl1": self._safe_sensor_read("temp_query", {"temp_module": "TempControl1"})},
                "heater_shaker": {
                    "HeatShaker1": {
                        "temp": self._safe_sensor_read("heater_shaker_query", {"shaker_module": "HeatShaker1"}),
                        "running": self._safe_sensor_read("heater_shaker_running", {"shaker_module": "HeatShaker1"}),
                    },
                },
                "pcr": {"PCR1": self._safe_sensor_read("pcr_status", {"pcr_name": "PCR1"})},
            }
        raise ValueError(f"不支持的传感器卡片 {tool_name}")

    # ── Sensor / read-only endpoints (never acquire self.lock) ───────────────

    def _dispatch_sensor(self, action: str, args: dict) -> dict:
        if action == "device_status":
            return self.client.request("LhsInstrument/GetInstrumentDeviceStatus", Instrumentname="")
        if action == "initialization_status":
            return self.client.request("LhsInstrument/GetInitializeStatus", Instrumentname="")
        if action == "emergency_stop_status":
            return self.client.request("LhsInstrument/InstrumentGetEmergencyStopRealStatus", Instrumentname="")
        if action == "sliding_door_status":
            return self.client.request("LhsInstrument/GetSlidingDoorStatus", Instrumentname="")
        if action == "flip_door_status":
            return self.client.request("LhsInstrument/GetFlipDoorStatus", Instrumentname="")
        if action == "module_modes":
            return self.client.request("CustomSetting/GetModuleModeSetting")
        if action == "module_positions":
            return self.client.request("LhsInstrument/GetModulePosInfo", Instrumentname="")
        if action == "sample_flux":
            return self.client.request("LhsInstrument/GetSampleflux", Instrumentname="")
        if action == "list_workstations":
            return self.client.request("DeckApi/GetAllWorkstationNames")
        if action == "current_workstation":
            return self.client.request("DeckApi/GetCurrentUsedWorkstationName")
        if action == "list_labware":
            return self.client.request("DeckApi/GetAllExperimentLabware")
        if action == "all_labware_definitions":
            culture_name = str(args.get("culture_name", "") or "").strip()
            return self.client.request("LabwareApi/GetAllLabware", cultureName=culture_name)
        if action == "tip_infos":
            return self.client.request("LhsInstrument/GetTipsInfos")
        if action == "liquid_classes":
            params = {}
            if args.get("name"):
                params["Name"] = _require_str(args["name"], "name")
            if args.get("tip_volume") is not None:
                params["TipVolume"] = _require_int(args["tip_volume"], "tip_volume", minimum=1)
            if args.get("is_conductive") not in (None, ""):
                params["IsConductive"] = _require_bool(args["is_conductive"], "is_conductive")
            if args.get("is_filtered") not in (None, ""):
                params["IsFiltered"] = _require_bool(args["is_filtered"], "is_filtered")
            return self.client.request("LhsInstrument/GetAllLiquidClass", **params)
        if action == "compatible_locations":
            alias = _require_str(args.get("alias"), "alias")
            return self.client.request("DeckApi/GetAllCompatibleLocation", alias=alias)
        if action == "tip_status":
            channel_no = _require_int(args.get("channel_no"), "channel_no", minimum=0, maximum=8)
            return self.client.request("LhsInstrument/InstrumentGetTipsStatus", No=channel_no)
        if action == "channel_temp":
            raw_channels = args.get("channels")
            if raw_channels in (None, ""):
                channels = [1, 2, 3, 4, 5, 6, 7, 8]
            else:
                channels = [int(c) for c in _normalize_channels(raw_channels).split(",")]
            return self.client.request("LhsInstrument/GetChanelTemp", method="POST", body={"Chanels": channels})
        if action == "temp_query":
            module = _require_str(args.get("temp_module"), "temp_module")
            return self.client.request("LhsInstrument/QueryTemp", tempName=module)
        if action == "heater_shaker_query":
            module = _require_str(args.get("shaker_module"), "shaker_module")
            # V16 p.437 table spells query param as "tempname".
            return self.client.request("TempAndShaker/Query", tempname=module)
        if action == "heater_shaker_running":
            module = _require_str(args.get("shaker_module"), "shaker_module")
            return self.client.request("TempAndShaker/IsRunningStatus", shakername=module)
        if action == "pcr_methods":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            return self.client.request("Pcr/GetAllMethods", PcrName=pcr_name)
        if action == "pcr_status":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            return self.client.request("Pcr/GetPcrOperation", PcrName=pcr_name)
        raise ValueError(f"不支持的只读查询动作 {action}")

    # ── Device card ──────────────────────────────────────────────────────────

    def _dispatch_device(self, action: str, args: dict) -> dict:
        if action == "stop_all_device":
            # Emergency stop must bypass busy lock and idle gate.
            return self._sync_control_no_lock("LhsInstrument/StopAllDevice", Instrumentname="")
        if action == "resolve_dialog":
            # Dialog unblock (status 700) must bypass busy lock and idle gate (1=Ignore..5=Ok).
            dialog_id = str(args.get("dialog_id", "") or "").strip()
            selection = _require_int(args.get("user_selection"), "user_selection", minimum=1, maximum=5)
            content = str(args.get("user_content", "") or "")
            return self._sync_control_no_lock(
                "LhsInstrument/SetDialogDealInfo",
                DialogId=dialog_id,
                UserSelection=selection,
                UserContent=content,
            )
        if action == "initialize":
            status = self._dispatch_sensor("initialization_status", {})
            if as_bool(self.field(status, "status")) is True:
                return {"state": "confirmed", "initialization_status": status}
            # Status 100 (uninitialized/未复位) is permitted only here so a freshly powered-on P8 can initialize.
            self._require_device_status(("100", "200", "idle"), "仪器当前状态不允许初始化")
            # V16 p.93 spells the query key literally as "Instrumentname".
            return self._start_async_control(
                "device",
                "initialize",
                "LhsInstrument/Initialize",
                params={"Instrumentname": ""},
                readback=("initialization_status", "status", True),
            )
        if action == "home_all":
            self._require_device_status(("100", "200", "idle"), "仪器当前状态不允许全轴复位")
            return self._start_async_control(
                "device",
                "home_all",
                "LhsInstrument/HomeAll",
                params={"Instrumentname": ""},
            )
        if action == "move_robot_to_safe":
            self._require_device_status(("200", "idle"), "请在仪器空闲时将移液机械臂移至安全位")
            return self._start_async_control(
                "device",
                "move_robot_to_safe",
                "LhsInstrument/MoveRobotToSafe",
            )
        if action == "move_claw_to_safe":
            self._require_device_status(("200", "idle"), "请在仪器空闲时将夹爪移至安全位")
            return self._start_async_control(
                "device",
                "move_claw_to_safe",
                "LhsInstrument/MoveClawToSafe",
            )
        if action == "initialize_data":
            self._require_device_status(("200", "idle"), "请在仪器空闲时清理流程数据")
            return self._start_async_control(
                "device",
                "initialize_data",
                "LhsInstrument/InitializeData",
                params={"Instrumentname": ""},
            )
        raise ValueError(f"device 不支持动作 {action}")

    # ── Worktable card ───────────────────────────────────────────────────────

    def _dispatch_worktable(self, action: str, args: dict) -> dict:
        if action == "switch_workstation":
            name = _require_str(args.get("name"), "name")
            sync_calibrator = False
            if args.get("sync_calibrator") is not None:
                sync_calibrator = _require_bool(args["sync_calibrator"], "sync_calibrator")
            self._require_device_status(("200", "idle"), "请在仪器空闲时切换工作台")
            names = self.field(self._dispatch_sensor("list_workstations", {}), "names")
            if not isinstance(names, list) or name not in names:
                raise ValueError("所选工作台不在 ISW 当前列表中")
            current = self._dispatch_sensor("current_workstation", {})
            current_name = self.field(current, "usedworkstationname")
            if not isinstance(current_name, str) or not current_name.strip():
                raise RuntimeError("ISW 未返回有效的当前工作台名称")
            if current_name == name:
                return {"state": "confirmed", "current_workstation": current}
            # V16 p.56: default isSyncCalibrator=false avoids unintended calibration sync;
            # operator may explicitly set sync_calibrator=true once confirmed on-site.
            return self._start_async_control(
                "worktable",
                "switch_workstation",
                "DeckApi/SwitchWorkstation",
                params={"configName": name, "isSyncCalibrator": sync_calibrator},
                readback=("current_workstation", "usedworkstationname", name),
            )
        if action == "load_deck":
            raw_deck = args.get("deck_json")
            if isinstance(raw_deck, dict):
                deck_str = json.dumps(raw_deck, ensure_ascii=False)
            elif isinstance(raw_deck, str) and raw_deck.strip():
                try:
                    parsed = json.loads(raw_deck)
                except ValueError as exc:
                    raise ValueError("参数 deck_json 必须是合法的 JSON 对象字符串") from exc
                if not isinstance(parsed, dict):
                    raise ValueError("参数 deck_json 必须解析为 JSON 对象")
                deck_str = json.dumps(parsed, ensure_ascii=False)
            else:
                raise ValueError("参数 deck_json 必须为非空台面 JSON 对象或字符串")
            self._require_device_status(("200", "idle"), "请在仪器空闲时加载台面")
            return self._start_async_control(
                "worktable",
                "load_deck",
                "DeckApi/LoadDeck",
                method="POST",
                body={"deckJsonValue": deck_str},
            )
        if action == "load_deck_by_path":
            user_name = str(args.get("user_name", "admin") or "admin").strip()
            deck_path = str(args.get("deck_json_path", "") or "").strip()
            project_name = str(args.get("run_project_name", "") or "").strip()
            project_type = str(args.get("run_project_type", "") or "").strip()
            if not deck_path and not project_name:
                raise ValueError("参数 deck_json_path 与 run_project_name 至少需提供一个")
            if project_type not in _ALLOWED_PROJECT_TYPES:
                raise ValueError("参数 run_project_type 必须为 LhsLibrary、LhsWDDebug 或留空")
            self._require_device_status(("200", "idle"), "请在仪器空闲时加载台面")
            return self._start_async_control(
                "worktable",
                "load_deck_by_path",
                "DeckApi/LoadDeckByPath",
                params={
                    "userName": user_name,
                    "deckJsonPath": deck_path,
                    "runProjectName": project_name,
                    "runProjectType": project_type,
                },
            )
        if action == "reset_deck":
            self._require_device_status(("200", "idle"), "请在仪器空闲时卸载台面")
            return self._start_async_control(
                "worktable",
                "reset_deck",
                "DeckApi/ResetDeck",
            )
        raise ValueError(f"worktable 不支持动作 {action}")

    # ── Pipette card (8-channel stateless LHSSingleStep_*) ───────────────────

    def _dispatch_pipette(self, action: str, args: dict) -> dict:
        if action == "load_tip":
            lane = _require_str(args.get("lane"), "lane")
            pos = _require_str(args.get("pos"), "pos")
            # V16 p.222: LHSSingleStep_LoadTips takes raw tip labwareId string.
            labware = _require_str(args.get("labware"), "labware")
            channel = _normalize_channels(args.get("channel"))
            start_well, wells = _normalize_wells(args)
            is_auto_step = True if args.get("is_auto_step") is None else _require_bool(args["is_auto_step"], "is_auto_step")
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行扎吸头")
            return self._start_async_control(
                "pipette",
                "load_tip",
                "LhsInstrument/LHSSingleStep_LoadTips",
                params={
                    "Lane": lane,
                    "POS": pos,
                    "Labware": labware,
                    "StartWell": start_well,
                    "Wells": wells,
                    "IsAutoStep": is_auto_step,
                    "Channel": channel,
                },
            )
        if action == "unload_tip":
            lane = _require_str(args.get("lane"), "lane")
            pos = _require_str(args.get("pos"), "pos")
            # V16 p.227: LHSSingleStep_UnloadTips takes raw tip labwareId string.
            labware = _require_str(args.get("labware"), "labware")
            channel = _normalize_channels(args.get("channel"))
            start_well, wells = _normalize_wells(args)
            is_return = False if args.get("is_return") is None else _require_bool(args["is_return"], "is_return")
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行退吸头")
            return self._start_async_control(
                "pipette",
                "unload_tip",
                "LhsInstrument/LHSSingleStep_UnloadTips",
                params={
                    "isReturn": is_return,
                    "Lane": lane,
                    "POS": pos,
                    "Labware": labware,
                    "StartWell": start_well,
                    "Wells": wells,
                    "Channel": channel,
                },
            )
        if action == "aspirate":
            lane = _require_str(args.get("lane"), "lane")
            pos = _require_str(args.get("pos"), "pos")
            # V16 p.236/238: LHSSingleStep_Aspirate wraps Labware as '{"LabwareId": "..."}'.
            labware = _format_labware_json(args.get("labware"), "labware")
            channel = _normalize_channels(args.get("channel"))
            start_well, wells = _normalize_wells(args)
            volume = _require_number(args.get("volume"), "volume", exclusive_min=0)
            liquid_class = _require_str(args.get("liquid_class"), "liquid_class")
            tip_type = _require_str(args.get("tip_type"), "tip_type")
            is_auto_step = True if args.get("is_auto_step") is None else _require_bool(args["is_auto_step"], "is_auto_step")
            pre_air = 0.0 if args.get("pre_air_volume") is None else _require_number(args["pre_air_volume"], "pre_air_volume", minimum=0)
            height = 0.0 if args.get("height") is None else _require_number(args["height"], "height")
            rate = 100 if args.get("rate") is None else _require_int(args["rate"], "rate", minimum=1)
            delay = 0.0 if args.get("delay") is None else _require_number(args["delay"], "delay", minimum=0)
            post_air = 0.0 if args.get("post_air_volume") is None else _require_number(args["post_air_volume"], "post_air_volume", minimum=0, maximum=1032.0)
            offset_x = 0.0 if args.get("offset_x") is None else _require_number(args["offset_x"], "offset_x")
            offset_y = 0.0 if args.get("offset_y") is None else _require_number(args["offset_y"], "offset_y")
            touch_times = 0 if args.get("tip_touch_times") is None else _require_int(args["tip_touch_times"], "tip_touch_times", minimum=0)
            touch_height = 0.0 if args.get("tip_touch_height") is None else _require_number(args["tip_touch_height"], "tip_touch_height")
            touch_offset = 0.0 if args.get("tip_touch_offset") is None else _require_number(args["tip_touch_offset"], "tip_touch_offset")
            is_in_run = True if args.get("is_in_run") is None else _require_bool(args["is_in_run"], "is_in_run")
            pos_well = str(args.get("pos_well", "") or "").strip()
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行吸液")
            return self._start_async_control(
                "pipette",
                "aspirate",
                "LhsInstrument/LHSSingleStep_Aspirate",
                params={
                    "Lane": lane,
                    "POS": pos,
                    "Labware": labware,
                    "StartWell": start_well,
                    "Wells": wells,
                    "IsAutoStep": is_auto_step,
                    "Channel": channel,
                    "PreAirVolume": pre_air,
                    "AspirateVolume": volume,
                    "AspirateHeight": height,
                    "LiquidClass": liquid_class,
                    "AspirateRate": rate,
                    "DelayAfterAspirate": delay,
                    "PostAirVolume": post_air,
                    "AspirateOffsetOfX": offset_x,
                    "AspirateOffsetOfY": offset_y,
                    "TipTouchTimes": touch_times,
                    "TipTouchHeight": touch_height,
                    "TipTouchOffset": touch_offset,
                    "IsInRun": is_in_run,
                    "TipType": tip_type,
                    "PosWell": pos_well,
                },
            )
        if action == "dispense":
            lane = _require_str(args.get("lane"), "lane")
            pos = _require_str(args.get("pos"), "pos")
            # V16 p.246/248: LHSSingleStep_Dispense takes raw labware string/alias (pending P8 confirmation).
            labware = _require_str(args.get("labware"), "labware")
            channel = _normalize_channels(args.get("channel"))
            start_well, wells = _normalize_wells(args)
            mode = _require_str(args.get("dispense_mode", "volume"), "dispense_mode").lower()
            if mode not in _ALLOWED_DISPENSE_MODES:
                raise ValueError("参数 dispense_mode 必须为 volume 或 empty")
            if mode == "volume":
                volume = _require_number(args.get("volume"), "volume", exclusive_min=0)
            else:
                volume = 0.0 if args.get("volume") is None else _require_number(args["volume"], "volume", minimum=0)
            liquid_class = _require_str(args.get("liquid_class"), "liquid_class")
            tip_type = _require_str(args.get("tip_type"), "tip_type")
            is_auto_step = True if args.get("is_auto_step") is None else _require_bool(args["is_auto_step"], "is_auto_step")
            height = 0.0 if args.get("height") is None else _require_number(args["height"], "height")
            rate = 100 if args.get("rate") is None else _require_int(args["rate"], "rate", minimum=1)
            delay = 0.0 if args.get("delay") is None else _require_number(args["delay"], "delay", minimum=0)
            offset_x = 0.0 if args.get("offset_x") is None else _require_number(args["offset_x"], "offset_x")
            offset_y = 0.0 if args.get("offset_y") is None else _require_number(args["offset_y"], "offset_y")
            touch_times = 0 if args.get("tip_touch_times") is None else _require_int(args["tip_touch_times"], "tip_touch_times", minimum=0)
            touch_height = 0.0 if args.get("tip_touch_height") is None else _require_number(args["tip_touch_height"], "tip_touch_height")
            touch_offset = 0.0 if args.get("tip_touch_offset") is None else _require_number(args["tip_touch_offset"], "tip_touch_offset")
            is_in_run = True if args.get("is_in_run") is None else _require_bool(args["is_in_run"], "is_in_run")
            pos_well = str(args.get("pos_well", "") or "").strip()
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行排液")
            return self._start_async_control(
                "pipette",
                "dispense",
                "LhsInstrument/LHSSingleStep_Dispense",
                params={
                    "Lane": lane,
                    "POS": pos,
                    "Labware": labware,
                    "StartWell": start_well,
                    "Wells": wells,
                    "IsAutoStep": is_auto_step,
                    "Channel": channel,
                    "DispenseMode": mode,
                    "DispenseVolume": volume,
                    "DispenseHeight": height,
                    "LiquidClass": liquid_class,
                    "DispenseRate": rate,
                    "DelayAfterDispense": delay,
                    "DispenseOffsetOfX": offset_x,
                    "DispenseOffsetOfY": offset_y,
                    "TipTouchTimes": touch_times,
                    "TipTouchHeight": touch_height,
                    "TipTouchOffset": touch_offset,
                    "IsInRun": is_in_run,
                    "TipType": tip_type,
                    "PosWell": pos_well,
                },
            )
        if action == "mix":
            lane = _require_str(args.get("lane"), "lane")
            pos = _require_str(args.get("pos"), "pos")
            # V16 p.257/259: LhsSingleStep_Mix takes raw labware string/alias (pending P8 confirmation).
            labware = _require_str(args.get("labware"), "labware")
            channel = _normalize_channels(args.get("channel"))
            start_well, wells = _normalize_wells(args)
            mix_times = _require_int(args.get("mix_times"), "mix_times", minimum=1)
            volume = _require_number(args.get("volume"), "volume", exclusive_min=0)
            liquid_class = _require_str(args.get("liquid_class"), "liquid_class")
            tip_type = _require_str(args.get("tip_type"), "tip_type")
            pre_air = 0.0 if args.get("pre_air_volume") is None else _require_number(args["pre_air_volume"], "pre_air_volume", minimum=0)
            asp_h = 0.0 if args.get("aspirate_height") is None else _require_number(args["aspirate_height"], "aspirate_height")
            disp_h = 0.0 if args.get("dispense_height") is None else _require_number(args["dispense_height"], "dispense_height")
            empty_h = 0.0 if args.get("empty_height") is None else _require_number(args["empty_height"], "empty_height")
            asp_rate = 100 if args.get("aspirate_rate") is None else _require_int(args["aspirate_rate"], "aspirate_rate", minimum=1)
            disp_rate = 100.0 if args.get("dispense_rate") is None else _require_number(args["dispense_rate"], "dispense_rate", exclusive_min=0)
            empty_rate = 100.0 if args.get("empty_rate") is None else _require_number(args["empty_rate"], "empty_rate", exclusive_min=0)
            d_asp = 0.0 if args.get("delay_after_aspirate") is None else _require_number(args["delay_after_aspirate"], "delay_after_aspirate", minimum=0)
            d_disp = 0.0 if args.get("delay_after_dispense") is None else _require_number(args["delay_after_dispense"], "delay_after_dispense", minimum=0)
            d_empty = 0.0 if args.get("delay_after_empty") is None else _require_number(args["delay_after_empty"], "delay_after_empty", minimum=0)
            d_loop = 0.0 if args.get("delay_after_loop") is None else _require_number(args["delay_after_loop"], "delay_after_loop", minimum=0)
            touch_times = 0 if args.get("tip_touch_times") is None else _require_int(args["tip_touch_times"], "tip_touch_times", minimum=0)
            touch_height = 0.0 if args.get("tip_touch_height") is None else _require_number(args["tip_touch_height"], "tip_touch_height")
            touch_offset = 0.0 if args.get("tip_touch_offset") is None else _require_number(args["tip_touch_offset"], "tip_touch_offset")
            is_in_run = True if args.get("is_in_run") is None else _require_bool(args["is_in_run"], "is_in_run")
            pos_well = str(args.get("pos_well", "") or "").strip()
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行混匀")
            return self._start_async_control(
                "pipette",
                "mix",
                "LhsInstrument/LhsSingleStep_Mix",
                params={
                    "Lane": lane,
                    "POS": pos,
                    "Labware": labware,
                    "StartWell": start_well,
                    "Wells": wells,
                    "Channel": channel,
                    "MixTimes": mix_times,
                    "PreAirVolume": pre_air,
                    "MixVolume": volume,
                    "MixAspirateHeight": asp_h,
                    "MixDispenseHeight": disp_h,
                    "MixEmptyHeight": empty_h,
                    "LiquidClass": liquid_class,
                    "MixAspirateRate": asp_rate,
                    "MixDispenseRate": disp_rate,
                    "MixEmptyRate": empty_rate,
                    "DelayAfterMixAspirate": d_asp,
                    "DelayAfterMixDispense": d_disp,
                    "DelayAfterMixEmpty": d_empty,
                    "DelayAfterMixLoop": d_loop,
                    "TipTouchTimes": touch_times,
                    "TipTouchHeight": touch_height,
                    "TipTouchOffset": touch_offset,
                    "IsInRun": is_in_run,
                    "TipType": tip_type,
                    "PosWell": pos_well,
                },
            )
        if action == "goto":
            target = _require_str(args.get("target"), "target")
            lane = str(args.get("lane", "") or "").strip()
            grid_or_pos = str(args.get("grid_or_pos", "") or "").strip()
            if target.lower() == "position" and (not lane or not grid_or_pos):
                raise ValueError("target=Position 时必须提供 lane 和 grid_or_pos")
            is_robot = False if args.get("is_robot") is None else _require_bool(args["is_robot"], "is_robot")
            is_goto_tool = False if args.get("is_goto_tool") is None else _require_bool(args["is_goto_tool"], "is_goto_tool")
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行移液器定位")
            return self._start_async_control(
                "pipette",
                "goto",
                "LhsInstrument/LhsSingleStep_GoTo",
                params={
                    "target": target,
                    "Lane": lane,
                    "GridOrPOS": grid_or_pos,
                    "isRobot": is_robot,
                    "IsGotoTool": is_goto_tool,
                },
            )
        raise ValueError(f"pipette 不支持动作 {action}")

    # ── Labware transfer card (gripper LhsSingleStep_*) ──────────────────────

    def _dispatch_labware(self, action: str, args: dict) -> dict:
        if action == "transfer":
            src_area = _require_str(args.get("source_area"), "source_area")
            dst_area = _require_str(args.get("target_area"), "target_area")
            if src_area not in _ALLOWED_AREAS or dst_area not in _ALLOWED_AREAS:
                raise ValueError("source_area 和 target_area 必须为 Deck 或 Stack")
            src_lane = _require_str(args.get("source_lane_or_stack"), "source_lane_or_stack")
            src_pos = _require_str(args.get("source_pos_or_level"), "source_pos_or_level")
            src_stack = str(args.get("source_stack_type", "") or "").strip()
            if src_area == "Stack" and not src_stack:
                raise ValueError("source_area=Stack 时必须提供 source_stack_type")
            dst_lane = _require_str(args.get("target_lane_or_stack"), "target_lane_or_stack")
            dst_pos = _require_str(args.get("target_pos_or_level"), "target_pos_or_level")
            dst_stack = str(args.get("target_stack_type", "") or "").strip()
            if dst_area == "Stack" and not dst_stack:
                raise ValueError("target_area=Stack 时必须提供 target_stack_type")
            labware = _format_labware_json(args.get("labware"), "labware")
            target_labware = _format_labware_json(args.get("target_labware") or args.get("labware"), "target_labware")
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行耗材搬运")
            # V16 p.268 spells source pos param literally as "SourcePOSoSourceLevel".
            return self._start_async_control(
                "labware",
                "transfer",
                "LhsInstrument/LhsSingleStep_Transfer",
                params={
                    "SourceArea": src_area,
                    "SourceLaneOrSourceStack": src_lane,
                    "SourcePOSoSourceLevel": src_pos,
                    "SourceStackType": src_stack,
                    "Labware": labware,
                    "TargetArea": dst_area,
                    "TargetLaneOrTargetStack": dst_lane,
                    "TargetPOSOrTargetLevel": dst_pos,
                    "TargetStackType": dst_stack,
                    "TargetLabware": target_labware,
                },
            )
        if action in ("pickup", "putdown"):
            area = _require_str(args.get("area"), "area")
            if area not in _ALLOWED_AREAS:
                raise ValueError("area 必须为 Deck 或 Stack")
            lane_or_stack = _require_str(args.get("lane_or_stack"), "lane_or_stack")
            pos_or_level = _require_str(args.get("pos_or_level"), "pos_or_level")
            stack_type = str(args.get("stack_type", "") or "").strip()
            if area == "Stack" and not stack_type:
                raise ValueError("area=Stack 时必须提供 stack_type")
            labware = _format_labware_json(args.get("labware"), "labware")
            endpoint = "LhsInstrument/LhsSingleStep_PickUp" if action == "pickup" else "LhsInstrument/LhsSingleStep_PutDown"
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行夹爪抓取/放置")
            return self._start_async_control(
                "labware",
                action,
                endpoint,
                params={
                    "Area": area,
                    "LaneOrStack": lane_or_stack,
                    "PosOrLevel": pos_or_level,
                    "StackType": stack_type,
                    "Labware": labware,
                },
            )
        raise ValueError(f"labware 不支持动作 {action}")

    # ── Modules card (scanner, temp, heater-shaker, PCR) ─────────────────────

    def _dispatch_modules(self, action: str, args: dict) -> dict:
        if action == "scan":
            area = _require_str(args.get("area"), "area")
            if area not in _ALLOWED_AREAS:
                raise ValueError("area 必须为 Deck 或 Stack")
            lane_or_stack = _require_str(args.get("lane_or_stack"), "lane_or_stack")
            pos_or_level = _require_str(args.get("pos_or_level"), "pos_or_level")
            stack_type = str(args.get("stack_type", "") or "").strip()
            if area == "Stack" and not stack_type:
                raise ValueError("area=Stack 时必须提供 stack_type")
            labware = _require_str(args.get("labware"), "labware")
            is_verify = False if args.get("is_verify") is None else _require_bool(args["is_verify"], "is_verify")
            verify_params = str(args.get("verify_params", "") or "")
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行扫码")
            return self._start_async_control(
                "modules",
                "scan",
                "LhsInstrument/RobotScan",
                params={
                    "Area": area,
                    "LaneOrStack": lane_or_stack,
                    "StackType": stack_type,
                    "PosOrLevel": pos_or_level,
                    "Labware": labware,
                    "IsVerify": is_verify,
                    "VerifyParams": verify_params,
                },
            )
        if action == "stop_scan":
            scanner = _require_str(args.get("scanner_name", "RobotScaner"), "scanner_name")
            if scanner not in _ALLOWED_SCANNER_NAMES:
                raise ValueError("scanner_name 必须为 TubeScaner 或 RobotScaner")
            return self._sync_control_no_lock("LhsInstrument/StopScan", ScanerName=scanner)
        if action == "temp_set":
            module = _require_str(args.get("temp_module"), "temp_module")
            temp = _require_number(args.get("temp"), "temp", minimum=4.0, maximum=105.0)
            duration = _require_number(args.get("duration", 0), "duration", minimum=0.0)
            self._require_device_status(("200", "idle"), "请在仪器空闲时设置温控")
            return self._start_async_control(
                "modules",
                "temp_set",
                "LhsInstrument/TempSet",
                params={"Module": module, "Temp": temp, "Duration": duration},
            )
        if action == "temp_stop":
            module = _require_str(args.get("temp_module"), "temp_module")
            return self._sync_control_no_lock("LhsInstrument/TempStop", Module=module)
        if action == "heater_shaker_set":
            module = _require_str(args.get("shaker_module"), "shaker_module")
            # Fail closed when a toggle is omitted: enable an axis only if its setpoint is supplied.
            is_heater = (args.get("temp") is not None) if args.get("is_set_heater") is None else _require_bool(args["is_set_heater"], "is_set_heater")
            is_shaker = (args.get("speed") is not None) if args.get("is_set_shaker") is None else _require_bool(args["is_set_shaker"], "is_set_shaker")
            if not is_heater and not is_shaker:
                raise ValueError("is_set_heater 与 is_set_shaker 至少需启用一项（或提供 temp / speed）")
            temp = _require_number(args.get("temp"), "temp", minimum=4.0, maximum=105.0) if is_heater else 0.0
            temp_duration = _require_number(args.get("temp_duration", 0), "temp_duration", minimum=0.0) if is_heater else 0.0
            direction = _require_int(args.get("direction", 1), "direction", minimum=1, maximum=6) if is_shaker else 0
            speed = _require_int(args.get("speed"), "speed", minimum=100, maximum=2000) if is_shaker else 0
            shaker_duration = _require_number(args.get("shaker_duration", 0), "shaker_duration", minimum=0.0) if is_shaker else 0.0
            self._require_device_status(("200", "idle"), "请在仪器空闲时设置温控振荡")
            return self._start_async_control(
                "modules",
                "heater_shaker_set",
                "LhsInstrument/HeaterShakerSet",
                params={
                    "Module": module,
                    "IsSetHeater": is_heater,
                    "Temp": temp,
                    "TempDuration": temp_duration,
                    "IsSetShaker": is_shaker,
                    "Direction": direction,
                    "Speed": speed,
                    "ShakerDuration": shaker_duration,
                },
            )
        if action == "heater_shaker_stop":
            module = _require_str(args.get("shaker_module"), "shaker_module")
            stop_temp = True if args.get("is_stop_temp") is None else _require_bool(args["is_stop_temp"], "is_stop_temp")
            stop_shaker = True if args.get("is_stop_shaker") is None else _require_bool(args["is_stop_shaker"], "is_stop_shaker")
            return self._sync_control_no_lock(
                "LhsInstrument/HeaterShakerStop",
                Module=module,
                IsStopTemp=stop_temp,
                IsStopShaker=stop_shaker,
            )
        if action == "pcr_door":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            open_door = _require_bool(args.get("open"), "open")
            endpoint = "Pcr/OpenDoor" if open_door else "Pcr/CloseDoor"
            self._require_device_status(("200", "idle"), "请在仪器空闲时操作 PCR 门")
            return self._start_async_control(
                "modules",
                "pcr_door",
                endpoint,
                params={"PcrName": pcr_name},
            )
        if action == "pcr_run":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            method_name = _require_str(args.get("method_name"), "method_name")
            self._require_device_status(("200", "idle"), "请在仪器空闲时启动 PCR 程序")
            return self._start_async_control(
                "modules",
                "pcr_run",
                "Pcr/RunMethod",
                params={"PcrName": pcr_name, "methodName": method_name},
            )
        if action == "pcr_stop":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            open_door = False if args.get("open_door") is None else _require_bool(args["open_door"], "open_door")
            method_name = str(args.get("method_name", "") or "").strip()
            if method_name and not open_door:
                return self._sync_control_no_lock("Pcr/StopMethod", PcrName=pcr_name, methodName=method_name)
            return self._sync_control_no_lock("Pcr/Stop", PcrName=pcr_name)
        raise ValueError(f"modules 不支持动作 {action}")

    # ── Execution & safety helpers ───────────────────────────────────────────

    def _require_device_status(self, allowed: tuple[str, ...], message: str) -> dict:
        device = self._dispatch_sensor("device_status", {})
        # V16 p.217-218: 100=未复位, 200/Idle=空闲, 300=运行, 400=暂停, 500=错误, 600=复位, 700=阻塞
        if str(self.field(device, "status")).lower() not in allowed:
            raise ValueError(message)
        return device

    def _sync_control_no_lock(self, endpoint: str, *, method: str = "GET", body: dict | None = None, **params) -> dict:
        # Stop / dialog-unblock endpoints use a short timeout so interrupt hooks never stall.
        return self._execute_control(endpoint, timeout=self.client.stop_timeout, method=method, body=body, **params)

    def _start_async_control(
        self,
        tool_name: str,
        action: str,
        endpoint: str,
        *,
        params: dict | None = None,
        method: str = "GET",
        body: dict | None = None,
        readback: tuple[str, str, object] | None = None,
    ) -> dict:
        if not self.lock.acquire(blocking=False):
            raise ValueError("另一个设备动作正在执行")
        action_id = f"{tool_name}_{action}_{uuid.uuid4().hex[:8]}"
        ready_event = threading.Event()
        with self._events_lock:
            self._response_events[action_id] = ready_event

        def worker():
            try:
                result = self._execute_control(
                    endpoint,
                    timeout=self.client.control_timeout,
                    method=method,
                    body=body,
                    readback=readback,
                    **(params or {}),
                )
                # Report "error" to ACP when a transport/timeout/ambiguous-reply issue remains unconfirmed
                # by readback so Agent Core/LLM sees uncertainty instead of assuming physical completion.
                uncertain = (
                    result.get("state") != "confirmed"
                    and any(result.get(k) for k in ("control_timeout", "control_transport_error", "ambiguous_reply"))
                )
                status = "error" if uncertain else "completed"
            except Exception as exc:  # noqa: BLE001 — ACP barrier must always be released
                result = {"state": "failed", "error": str(exc)[:300]}
                status = "error"
            finally:
                self.lock.release()
            # Wait for the HTTP dispatch reply carrying action_id to finish writing
            # so Agent Core registers the pending action before completion arrives.
            ready_event.wait(timeout=2.0)
            with self._events_lock:
                self._response_events.pop(action_id, None)
            self._acp_callback(action_id, status, result, tool_name)

        try:
            threading.Thread(target=worker, name=action_id, daemon=True).start()
        except Exception:
            self.lock.release()
            with self._events_lock:
                self._response_events.pop(action_id, None)
            raise
        return {"state": "running", "action_id": _ActionId(action_id)}

    def _execute_control(
        self,
        endpoint: str,
        *,
        timeout: float,
        method: str = "GET",
        body: dict | None = None,
        readback: tuple[str, str, object] | None = None,
        **params,
    ) -> dict:
        # State-changing ISW requests must NEVER be retried automatically on timeout
        # or post-send transport failures; fall through to status readback instead.
        transport_issue = None
        reply = None
        try:
            reply = self.client.request(endpoint, timeout=timeout, method=method, body=body, **params)
        except ISWTimeoutError:
            transport_issue = "timeout"
        except ISWTransportError:
            transport_issue = "transport_error"

        if reply is not None:
            # All V16 write/control endpoints explicitly return isSuccess/IsSuccess (unlike some read endpoints
            # that omit it); a missing/non-truthy isSuccess on a write falls through to readback as ambiguous_reply.
            confirmed_reply = as_bool(self.field(reply, "issuccess")) is True
            if readback is not None:
                rb_action, rb_key, rb_expected = readback
                rb_result = self.readback(
                    rb_action,
                    rb_key,
                    rb_expected,
                    transport_issue=None if confirmed_reply else "ambiguous_reply",
                    reply=reply,
                )
                return rb_result
            if not confirmed_reply:
                return self.readback("device_status", "status", None, transport_issue="ambiguous_reply", reply=reply)
            return {"state": "confirmed", "response": reply}

        if readback is not None:
            rb_action, rb_key, rb_expected = readback
            return self.readback(rb_action, rb_key, rb_expected, transport_issue=transport_issue)
        return self.readback("device_status", "status", None, transport_issue=transport_issue)

    def readback(
        self,
        action: str,
        key: str,
        expected,
        *,
        transport_issue: str | None = None,
        reply: dict | None = None,
    ) -> dict:
        extra: dict = {}
        if transport_issue == "timeout":
            extra["control_timeout"] = True
        elif transport_issue == "transport_error":
            extra["control_transport_error"] = True
        elif transport_issue == "ambiguous_reply":
            extra["ambiguous_reply"] = True
        if reply is not None:
            extra["response"] = reply
        try:
            status = self._dispatch_sensor(action, {})
        except RuntimeError as exc:
            return {"state": "accepted", **extra, "readback_error": str(exc)}
        if expected is None:
            return {"state": "accepted", **extra, action: status}
        value = self.field(status, key)
        confirmed = as_bool(value) is True if expected is True else value == expected
        return {"state": "confirmed" if confirmed else "accepted", **extra, action: status}

    @staticmethod
    def field(data: dict, name: str):
        return next((value for key, value in data.items() if key.lower() == name), None)


class PrepALLCard:
    PREFIX = ""

    def __init__(self, name: str, spec: dict, backend, mode: str, *, acp_timeout: int = 180):
        self.PREFIX = name
        self.name = name
        self.kind = spec["kind"]
        self.label = spec["label"]
        self.actions = spec.get("actions", {})
        self.properties = spec.get("properties", {})
        self.readonly_actions = tuple(spec.get("readonly_actions", ()))
        self.async_actions = list(spec.get("async_actions", []))
        self.backend = backend
        self.mode = mode
        self.acp_timeout = acp_timeout
        self._stopped = False

    def start(self) -> None:
        self._stopped = False

    def stop(self) -> None:
        self._stopped = True

    def response_sent(self, action_id: str) -> None:
        hook = getattr(self.backend, "response_sent", None)
        if callable(hook):
            hook(action_id)

    def get_tool(self) -> dict:
        if self.kind == "sensor":
            # Pure sensor cards expose no callable action in inputSchema so the canvas
            # renders them as telemetry/sensor cards without an Execute button.
            schema = {"type": "object", "properties": {}}
        else:
            schema = _build_action_schema(
                self.actions,
                self.properties,
                readonly_actions=self.readonly_actions,
            )
            schema["x-resource"] = RESOURCE_DECK
            if self.async_actions:
                schema["x-completion"] = {"actions": list(self.async_actions), "timeout": self.acp_timeout}
        mode_label = {"simulation": "simulation", "live_readonly": "ISW read-only", "live": "ISW live"}[self.mode]
        definition = tool(self.name, self.kind, f"PrepALL {self.label} ({mode_label})", schema)
        if self.kind == "sensor":
            definition["annotations"] = {"readOnlyHint": True}
        return definition

    def dispatch(self, action: str, args: dict) -> dict:
        busy_fn = getattr(self.backend, "is_busy", None)
        busy = bool(callable(busy_fn) and busy_fn())
        configured_fn = getattr(self.backend, "is_configured", None)
        configured = True if not callable(configured_fn) else bool(configured_fn())
        if action == "start":
            self._stopped = False
            if not configured:
                reply = {
                    "state": "unconfigured",
                    "error": f"mode={self.mode} 尚未配置 PREPALL_ISW_URL / isw_url",
                    "mode": self.mode,
                }
                if self.kind == "sensor":
                    reply["topic_out"] = []
                return reply
            return {"state": "running" if self.kind == "sensor" else "ready", "mode": self.mode}
        if action == "stop":
            self._stopped = True
            reply = {"state": "idle", "mode": self.mode}
            if self.kind == "actuator":
                reply["busy"] = busy
            return reply
        if action == "info":
            if not configured:
                reply = {
                    "state": "unconfigured",
                    "error": f"mode={self.mode} 尚未配置 PREPALL_ISW_URL / isw_url",
                    "mode": self.mode,
                }
                if self.kind == "sensor":
                    reply["topic_out"] = []
                else:
                    reply["busy"] = busy
                return reply
            if self.kind == "sensor":
                return {"state": "idle" if self._stopped else "running", "topic_out": [], "mode": self.mode}
            return {"state": "idle" if self._stopped else "ready", "busy": busy, "mode": self.mode}
        if self._stopped:
            raise ValueError(f"{self.name} 已停止，请先执行 start")
        if self.kind == "sensor":
            if action != self.name:
                raise ValueError(f"{self.name} 传感器不支持动作 {action}")
            result = self.backend.dispatch(self.name, self.name, args)
            return {"mode": self.mode, "sensor": self.name, "result": result}
        if action not in self.actions:
            raise ValueError(f"{self.name} 不支持动作 {action}")
        result = self.backend.dispatch(self.name, action, args)
        response = {"mode": self.mode, "action": action, "result": result}
        if isinstance(result, dict) and "action_id" in result:
            action_id = result["action_id"]
            response["state"] = result.get("state", "running")
            response["action_id"] = action_id
            response["result"] = {**result, "action_id": str(action_id)}
        return response


def build_plugins(config: dict) -> list[PrepALLCard]:
    # Fail closed: require explicit PREPALL_MODE=simulation to expose in-memory simulator backend.
    mode = os.environ.get("PREPALL_MODE") or config.get("mode", "live_readonly")
    acp_timeout = 180
    if mode == "simulation":
        if (os.environ.get("PREPALL_ISW_URL") or config.get("isw_url", "") or "").strip():
            raise ValueError("PREPALL_MODE=simulation 不能与 PREPALL_ISW_URL / isw_url 同时配置，防止实机环境误入模拟模式")
        backend = PrepALLSimulator()
    elif mode in ("live", "live_readonly"):
        timeout_s = float(config.get("timeout_s", 5))
        control_timeout_s = float(config.get("control_timeout_s", 120))
        url = (os.environ.get("PREPALL_ISW_URL") or config.get("isw_url", "") or "").strip()
        if url:
            client = ISWClient(url, timeout_s, control_timeout=control_timeout_s)
        else:
            # Stay up and register in fail-closed unconfigured state instead of crash-looping under restart: always.
            _validate_timeouts(timeout_s, control_timeout_s)
            client = None
            print(
                f"[prepall] mode={mode} started unconfigured: set PREPALL_ISW_URL or config isw_url",
                file=sys.stderr,
                flush=True,
            )
        backend = ISWDevice(client, readonly=mode == "live_readonly")
        acp_timeout = int(control_timeout_s) + int(timeout_s) + 30
    else:
        raise ValueError("mode 必须为 simulation、live 或 live_readonly")
    return [PrepALLCard(name, spec, backend, mode, acp_timeout=acp_timeout) for name, spec in CARD_SPECS.items()]
