"""MGI PrepALL P8 MCP driver: 5 sensor cards + 5 hardware actuator cards + history actuator + script upload over ISW V16 HTTP API with ACP."""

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
from experiment_history import HistoryCard
from experiment_script import ScriptCard
from sensor_stream import SensorStream
from schemas import (
    CARD_SPECS,
    RESOURCE_DECK,
    _build_action_schema,
    _format_labware_json,
    _normalize_channels,
    _require_bool,
    _require_int,
    _require_number,
    _require_str,
    as_bool,
    build_sensor_snapshot,
    build_shared_config_schema,
    validate_area_location,
    validate_aspirate,
    validate_dispense,
    validate_goto,
    validate_heater_shaker_set,
    validate_load_deck,
    validate_load_deck_by_path,
    validate_load_tip,
    validate_mix,
    validate_scanner_name,
    validate_unload_tip,
)


class ISWTransportError(RuntimeError):
    """Raised when an ISW HTTP call fails at transport level after the request may have been sent."""


class ISWTimeoutError(ISWTransportError):
    """Raised when an ISW HTTP call times out after the request may have been sent."""


class ISWResponseTooLarge(RuntimeError):
    """Response exceeded the common ISW payload bound."""


class ISWInvalidResponse(RuntimeError):
    """ISW returned malformed JSON or a non-object response."""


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
    """Delegate ACP completion to common.snapshot_archive.acp_notify (never raises).

    Matches qarmbot/armcafe and realman/rm75_6f_v: require_ca_cert=True enforces
    HTTPS + CERT_REQUIRED against AGENT_CORE_CA_CERT with check_hostname=False
    because Agent Core's self-signed certificate has no SAN.
    """
    return acp_notify(
        action_id,
        status,
        result,
        tool_name,
        retries=2,
        verify_ack=True,
        require_ca_cert=True,
    )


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

    def history_records(self, start, end):
        """Read history summaries without exposing server messages in offline warnings."""
        try:
            data = self.request("ExperimentalDataApi/GetAllExperimentMain", method="POST",
                                year=start.year, StartTime=start.isoformat(), EndTime=end.isoformat())
        except ISWTransportError:
            raise ValueError("无法连接仪器或读取超时，请检查 ISW 地址和网络") from None
        except ISWResponseTooLarge:
            raise ValueError("响应超过 4 MiB，请缩短日期范围") from None
        except ISWInvalidResponse:
            raise ValueError("仪器返回的历史数据格式无效") from None
        except RuntimeError:
            raise ValueError("仪器报告查询失败") from None
        if not isinstance(data.get("ExperimentMainList"), list):
            raise ValueError("仪器未返回历史列表")
        return data["ExperimentMainList"]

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
        if method.upper() == "POST" and body is not None:
            payload_bytes = json.dumps({"id": 0, **(body or {})}, ensure_ascii=False).encode("utf-8")
            target = Request(
                f"{self.base_url}/v1/{endpoint}",
                data=payload_bytes,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
        else:
            encoded = {"id": 0}
            for key, value in params.items():
                if value is not None:
                    encoded[key] = _encode_query_value(value)
            query = urlencode(encoded)
            target = f"{self.base_url}/v1/{endpoint}?{query}"
            if method.upper() == "POST":
                target = Request(target, data=b"", method="POST")
        try:
            with self.opener.open(target, timeout=req_timeout) as response:
                limit = 4 * 1024 * 1024
                payload = response.read(limit + 1)
                if len(payload) > limit:
                    raise ISWResponseTooLarge(f"ISW {action} 的响应超过大小限制")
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
        except (ValueError, RecursionError) as exc:
            raise ISWInvalidResponse(f"ISW {action} 返回了无效 JSON") from exc
        if not isinstance(data, dict):
            raise ISWInvalidResponse(f"ISW {action} 返回了非对象响应")
        fields = {name.lower(): value for name, value in data.items()}
        code = fields.get("code")
        # Some V16 read endpoints (e.g. GetAllWorkstationNames) omit isSuccess;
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

    def __init__(
        self,
        client: ISWClient | None,
        *,
        readonly: bool = True,
        acp_callback=None,
        timeout_s: float = 5.0,
        control_timeout_s: float = 120.0,
    ):
        self.client = client
        self.readonly = readonly
        self.live_allowed = not readonly
        self.mode = "live_readonly" if readonly else "live"
        self._timeout_s = client.timeout if client is not None else float(timeout_s)
        self._control_timeout_s = client.control_timeout if client is not None else float(control_timeout_s)
        self.lock = threading.Lock()
        self._cfg_lock = threading.Lock()
        self._acp_callback = acp_callback or _acp_complete
        self._events_lock = threading.Lock()
        self._response_events: dict[str, threading.Event] = {}

    def is_configured(self) -> bool:
        with self._cfg_lock:
            return self.client is not None

    def snapshot_client(self) -> ISWClient:
        with self._cfg_lock:
            client = self.client
            mode = self.mode
        if client is None:
            raise ValueError(
                f"尚未配置 ISW 地址（mode={mode}），请在 Agent Core Web UI 的 device 卡片配置或设置 PREPALL_ISW_URL"
            )
        return client

    def reconfigure(self, *, isw_url=None, mode=None) -> dict:
        """Hot-update shared ISW URL and/or operating mode for all device cards and history sync."""
        new_url = None if isw_url is None else str(isw_url).strip()
        new_mode = None if mode is None else str(mode).strip()
        if new_mode == "":
            new_mode = None
        if new_mode is not None and new_mode not in ("live_readonly", "live"):
            raise ValueError("mode 必须为 live_readonly 或 live")
        if new_mode == "live" and not self.live_allowed:
            raise ValueError("只读部署不允许通过配置切换到 live")
        # Agent Core replays shared config before stop_all_device. An unchanged
        # endpoint and mode need neither a new client nor the busy action lock.
        if new_url:
            with self._cfg_lock:
                if (self.client is not None and new_mode in (None, self.mode)
                        and new_url in (self.client.base_url, self.client.base_url + "/")):
                    return {"status": "ok", "adapter_ok": True, "mode": self.mode,
                            "isw_url": self.client.base_url}
        new_client = ISWClient(new_url, self._timeout_s, control_timeout=self._control_timeout_s) if new_url else None
        acquired_write_lock = False
        if new_url is not None:
            # Acquire self.lock non-blockingly before _cfg_lock (same lock order as _start_async_control)
            # so an in-flight write can never race with swapping the target ISW endpoint.
            acquired_write_lock = self.lock.acquire(blocking=False)
            if not acquired_write_lock:
                raise ValueError("设备动作正在执行，无法切换 ISW 地址")
        try:
            with self._cfg_lock:
                if new_url is not None:
                    self.client = new_client
                if new_mode is not None:
                    self.readonly = new_mode == "live_readonly"
                    self.mode = new_mode
                return {
                    "status": "ok",
                    "adapter_ok": self.client is not None,
                    "mode": self.mode,
                    "isw_url": self.client.base_url if self.client is not None else "",
                }
        finally:
            if acquired_write_lock:
                self.lock.release()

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
        with self._cfg_lock:
            client = self.client
            mode = self.mode
            readonly = self.readonly
        if client is None:
            raise ValueError(
                f"尚未配置 ISW 地址（mode={mode}），请在 Agent Core Web UI 的 device 卡片配置或设置 PREPALL_ISW_URL"
            )
        if spec["kind"] == "sensor":
            if action != tool_name:
                raise ValueError(f"{tool_name} 传感器不支持动作 {action}")
            return self._read_sensor_snapshot(tool_name)
        if action not in spec["actions"]:
            raise ValueError(f"{tool_name} 不支持动作 {action}")
        if action in spec.get("readonly_actions", ()):
            return self._dispatch_sensor(action, args)
        if readonly:
            # Deliberate safety policy: live_readonly forbids ALL writes (including stop_all_device)
            # so a read-only monitoring container cannot halt a protocol started by another operator.
            raise ValueError(f"当前为 {mode} 只读模式，禁止执行写控制动作 {action}（本模式只读，请勿重试）")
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

    def _safe_sensor_read(self, action: str, args: dict | None = None, *, client=None) -> dict:
        try:
            return self._dispatch_sensor(action, args or {}, client=client)
        except (RuntimeError, ValueError) as exc:
            return {"error": str(exc)}

    def _read_sensor_snapshot(self, tool_name: str, cancel=None, client=None) -> dict:
        """Read an aggregated domain snapshot for a pure sensor card (<= 5 ISW calls, partial-failure safe)."""
        def read(action, args=None):
            if cancel is not None and (cancel.is_set() or client is not self.client):
                return {}
            return self._safe_sensor_read(action, args, client=client)

        return build_sensor_snapshot(tool_name, read)

    # ── Sensor / read-only endpoints (never acquire self.lock) ───────────────

    def _dispatch_sensor(self, action: str, args: dict, *, client: ISWClient | None = None) -> dict:
        active_client = client if client is not None else self.snapshot_client()
        if action == "device_status":
            return active_client.request("LhsInstrument/GetInstrumentDeviceStatus", Instrumentname="")
        if action == "initialization_status":
            return active_client.request("LhsInstrument/GetInitializeStatus", Instrumentname="")
        if action == "emergency_stop_status":
            return active_client.request("LhsInstrument/InstrumentGetEmergencyStopRealStatus", Instrumentname="")
        if action == "sliding_door_status":
            return active_client.request("LhsInstrument/GetSlidingDoorStatus", Instrumentname="")
        if action == "flip_door_status":
            return active_client.request("LhsInstrument/GetFlipDoorStatus", Instrumentname="")
        if action == "module_modes":
            return active_client.request("CustomSetting/GetModuleModeSetting")
        if action == "module_positions":
            return active_client.request("LhsInstrument/GetModulePosInfo", Instrumentname="")
        if action == "sample_flux":
            return active_client.request("LhsInstrument/GetSampleflux", Instrumentname="")
        if action == "list_workstations":
            return active_client.request("DeckApi/GetAllWorkstationNames")
        if action == "current_workstation":
            return active_client.request("DeckApi/GetCurrentUsedWorkstationName")
        if action == "list_labware":
            return active_client.request("DeckApi/GetAllExperimentLabware")
        if action == "compatible_locations":
            alias = _require_str(args.get("alias"), "alias")
            return active_client.request("DeckApi/GetAllCompatibleLocation", alias=alias)
        if action == "tip_status":
            channel_no = _require_int(args.get("channel_no"), "channel_no", minimum=0, maximum=8)
            return active_client.request("LhsInstrument/InstrumentGetTipsStatus", No=channel_no)
        if action == "channel_temp":
            raw_channels = args.get("channels")
            if raw_channels in (None, ""):
                channels = [1, 2, 3, 4, 5, 6, 7, 8]
            else:
                channels = [int(c) for c in _normalize_channels(raw_channels).split(",")]
            return active_client.request("LhsInstrument/GetChanelTemp", method="POST", body={"Chanels": channels})
        if action == "temp_query":
            module = _require_str(args.get("temp_module"), "temp_module")
            return active_client.request("LhsInstrument/QueryTemp", tempName=module)
        if action == "heater_shaker_query":
            module = _require_str(args.get("shaker_module"), "shaker_module")
            # V16 p.437 table spells query param as "tempname".
            return active_client.request("TempAndShaker/Query", tempname=module)
        if action == "heater_shaker_running":
            module = _require_str(args.get("shaker_module"), "shaker_module")
            return active_client.request("TempAndShaker/IsRunningStatus", shakername=module)
        if action == "pcr_methods":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            return active_client.request("Pcr/GetAllMethods", PcrName=pcr_name)
        if action == "pcr_status":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            return active_client.request("Pcr/GetPcrOperation", PcrName=pcr_name)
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
            # V16 p.94 response example: {"id": 0, "Status": true, "IsSuccess": true, "Message": ""}
            status = self._dispatch_sensor("initialization_status", {})
            if as_bool(self.field(status, "status")) is True:
                # Short-circuit returns no action_id so Agent Core does not register an ACP pending.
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
            # V16 p.59 response example: {"id": 0, "usedWorkstationName": "Config1", "usedWorkstationContent": {...}}
            current = self._dispatch_sensor("current_workstation", {})
            current_name = self.field(current, "usedworkstationname")
            if not isinstance(current_name, str) or not current_name.strip():
                raise RuntimeError("ISW 未返回有效的当前工作台名称")
            if current_name == name:
                # Short-circuit returns no action_id so Agent Core does not register an ACP pending.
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
            deck_str = validate_load_deck(args)
            self._require_device_status(("200", "idle"), "请在仪器空闲时加载台面")
            return self._start_async_control(
                "worktable",
                "load_deck",
                "DeckApi/LoadDeck",
                method="POST",
                body={"deckJsonValue": deck_str},
            )
        if action == "load_deck_by_path":
            user_name, deck_path, project_name, project_type = validate_load_deck_by_path(args)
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
            params = validate_load_tip(args)
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行扎吸头")
            return self._start_async_control("pipette", "load_tip", "LhsInstrument/LHSSingleStep_LoadTips", params=params)
        if action == "unload_tip":
            params = validate_unload_tip(args)
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行退吸头")
            return self._start_async_control("pipette", "unload_tip", "LhsInstrument/LHSSingleStep_UnloadTips", params=params)
        if action == "aspirate":
            params = validate_aspirate(args)
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行吸液")
            return self._start_async_control("pipette", "aspirate", "LhsInstrument/LHSSingleStep_Aspirate", params=params)
        if action == "dispense":
            params = validate_dispense(args)
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行排液")
            return self._start_async_control("pipette", "dispense", "LhsInstrument/LHSSingleStep_Dispense", params=params)
        if action == "mix":
            params = validate_mix(args)
            self._require_device_status(("200", "idle"), "请在仪器空闲时执行混匀")
            return self._start_async_control("pipette", "mix", "LhsInstrument/LhsSingleStep_Mix", params=params)
        if action == "goto":
            target, lane, grid_or_pos, is_robot, is_goto_tool = validate_goto(args)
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
            src_area, src_lane, src_pos, src_stack = validate_area_location(args, "source_")
            dst_area, dst_lane, dst_pos, dst_stack = validate_area_location(args, "target_")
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
            area, lane_or_stack, pos_or_level, stack_type = validate_area_location(args)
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
            area, lane_or_stack, pos_or_level, stack_type = validate_area_location(args)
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
            scanner = validate_scanner_name(args)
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
            params = validate_heater_shaker_set(args)
            self._require_device_status(("200", "idle"), "请在仪器空闲时设置温控振荡")
            return self._start_async_control(
                "modules",
                "heater_shaker_set",
                "LhsInstrument/HeaterShakerSet",
                params=params,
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
            method_name = str(args.get("method_name", "") or "").strip()
            if method_name:
                return self._sync_control_no_lock("Pcr/StopMethod", PcrName=pcr_name, methodName=method_name)
            return self._sync_control_no_lock("Pcr/Stop", PcrName=pcr_name)
        raise ValueError(f"modules 不支持动作 {action}")

    # ── Execution & safety helpers ───────────────────────────────────────────

    def run_script(self, path):
        def prepare():
            if self.readonly:
                raise ValueError("当前为只读模式，禁止执行脚本")
            try:
                content = path.read_bytes().decode("utf-8-sig")
            except UnicodeDecodeError:
                raise ValueError("请上传 UTF-8 编码的脚本") from None
            except OSError:
                raise ValueError("无法读取已上传的脚本") from None
            if not content.strip() or "\x00" in content:
                raise ValueError("脚本为空或含有无效字符")
            self._require_device_status(("200", "idle"), "仪器未空闲，禁止执行脚本")
            if self.readonly:
                raise ValueError("当前为只读模式，禁止执行脚本")
            return {"language": "", "scriptName": path.name, "scriptContent": content}

        return self._start_async_control(
            "experiment_script", "run_script", "LhsInstrument/RunScriptByContent",
            method="POST", prepare_params=prepare,
        )

    def _require_device_status(self, allowed: tuple[str, ...], message: str) -> dict:
        device = self._dispatch_sensor("device_status", {})
        # V16 p.217-218: 100=未复位, 200/Idle=空闲, 300=运行, 400=暂停, 500=错误, 600=复位, 700=阻塞
        if str(self.field(device, "status")).lower() not in allowed:
            raise ValueError(message)
        return device

    def _sync_control_no_lock(self, endpoint: str, *, method: str = "GET", body: dict | None = None, **params) -> dict:
        # Stop / dialog-unblock endpoints use a short timeout and skip follow-up device_status
        # readback on timeout/error so an e-stop never stalls on a second blocking endpoint.
        client = self.snapshot_client()
        return self._execute_control(
            endpoint,
            timeout=client.stop_timeout,
            client=client,
            method=method,
            body=body,
            skip_readback=True,
            **params,
        )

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
        prepare_params=None,
    ) -> dict:
        if not self.lock.acquire(blocking=False):
            raise ValueError("另一个设备动作正在执行")
        try:
            # Capture the target client while holding self.lock so reconfigure() cannot swap
            # self.client underneath an in-flight write or its follow-up readback.
            client = self.snapshot_client()
            if prepare_params is not None:
                params = prepare_params()
        except Exception:
            self.lock.release()
            raise
        action_id = f"{tool_name}_{action}_{uuid.uuid4().hex[:8]}"
        ready_event = threading.Event()
        with self._events_lock:
            self._response_events[action_id] = ready_event

        def worker():
            try:
                result = self._execute_control(
                    endpoint,
                    timeout=client.control_timeout,
                    client=client,
                    method=method,
                    body=body,
                    readback=readback,
                    **(params or {}),
                )
                # Only an explicitly confirmed result (matching readback when configured)
                # reports "completed" to ACP; any unconfirmed "accepted" state — including
                # timeout, transport reset, ambiguous reply, or post-write readback mismatch —
                # reports "error" so the LLM never proceeds on unverified hardware state.
                status = "completed" if result.get("state") == "confirmed" else "error"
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
        client: ISWClient | None = None,
        method: str = "GET",
        body: dict | None = None,
        readback: tuple[str, str, object] | None = None,
        skip_readback: bool = False,
        **params,
    ) -> dict:
        # State-changing ISW requests must NEVER be retried automatically on timeout
        # or post-send transport failures; fall through to status readback instead.
        active_client = client if client is not None else self.snapshot_client()
        transport_issue = None
        reply = None
        try:
            reply = active_client.request(endpoint, timeout=timeout, method=method, body=body, **params)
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
                    client=active_client,
                    transport_issue=None if confirmed_reply else "ambiguous_reply",
                    reply=reply,
                )
                return rb_result
            if not confirmed_reply:
                if skip_readback:
                    return {"state": "accepted", "ambiguous_reply": True, "response": reply}
                return self.readback(
                    "device_status",
                    "status",
                    None,
                    client=active_client,
                    transport_issue="ambiguous_reply",
                    reply=reply,
                )
            return {"state": "confirmed", "response": reply}

        if skip_readback:
            flag = "control_timeout" if transport_issue == "timeout" else "control_transport_error"
            return {"state": "accepted", flag: True}
        if readback is not None:
            rb_action, rb_key, rb_expected = readback
            return self.readback(rb_action, rb_key, rb_expected, client=active_client, transport_issue=transport_issue)
        return self.readback("device_status", "status", None, client=active_client, transport_issue=transport_issue)

    def readback(
        self,
        action: str,
        key: str,
        expected,
        *,
        client: ISWClient | None = None,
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
            status = self._dispatch_sensor(action, {}, client=client)
        except RuntimeError as exc:
            return {"state": "accepted", **extra, "readback_error": str(exc)}
        if expected is None:
            # Deliberately fail-closed: without a verifiable expected readback value,
            # an unconfirmed write stays "accepted" (so ACP receives status="error").
            return {"state": "accepted", **extra, action: status}
        value = self.field(status, key)
        if expected is True:
            confirmed = as_bool(value) is True
        elif isinstance(expected, str) and isinstance(value, str):
            confirmed = value.strip().lower() == expected.strip().lower()
        else:
            confirmed = value == expected
        return {"state": "confirmed" if confirmed else "accepted", **extra, action: status}

    @staticmethod
    def field(data: dict, name: str):
        return next((value for key, value in data.items() if key.lower() == name), None)


class PrepALLCard:
    PREFIX = ""

    def __init__(self, name: str, spec: dict, backend, *, acp_timeout: int = 180):
        self.PREFIX = name
        self.name = name
        self.kind = spec["kind"]
        self.label = spec["label"]
        self.actions = spec.get("actions", {})
        self.properties = spec.get("properties", {})
        self.readonly_actions = tuple(spec.get("readonly_actions", ()))
        self.async_actions = list(spec.get("async_actions", []))
        self.hooks = spec.get("hooks")
        self.backend = backend
        self.acp_timeout = acp_timeout
        self.stream = SensorStream(name, backend) if self.kind == "sensor" else None
        self._stopped = False

    @property
    def mode(self) -> str:
        return self.backend.mode

    def start(self) -> None:
        self._stopped = False

    def stop(self) -> None:
        self._stopped = True
        if self.stream:
            self.stream.stop()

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
            # Marked consistently across live_readonly and live for uniform tool schema
            # (live_readonly still rejects all write actions at dispatch).
            schema["x-is-dangerous"] = True
            if self.async_actions:
                schema["x-completion"] = {"actions": list(self.async_actions), "timeout": self.acp_timeout}
            # Never advertise an interrupt the current mode refuses.
            if self.hooks and self.mode == "live" and self.backend.is_configured():
                schema["x-hooks"] = dict(self.hooks)
        mode_label = {"live_readonly": "ISW read-only", "live": "ISW live"}[self.mode]
        definition = tool(self.name, self.kind, f"PrepALL {self.label} ({mode_label})", schema)
        if self.name == "device":
            definition["configSchema"] = build_shared_config_schema(live_allowed=self.backend.live_allowed)
        if self.kind == "sensor":
            definition["annotations"] = {"readOnlyHint": True}
        return definition

    def dispatch(self, action: str, args: dict) -> dict:
        busy_fn = getattr(self.backend, "is_busy", None)
        busy = bool(callable(busy_fn) and busy_fn())
        configured_fn = getattr(self.backend, "is_configured", None)
        configured = True if not callable(configured_fn) else bool(configured_fn())
        if action == "config":
            if self.name != "device":
                return {
                    "state": "unsupported",
                    "message": f"action='config' is only supported on device, not {self.name}",
                }
            return self.backend.reconfigure(isw_url=args.get("isw_url"), mode=args.get("mode"))
        if action == "start":
            self._stopped = False
            if not configured:
                # Report state="error" so Agent Core's tool_state_of() marks the card failed
                # instead of falling through to "ready" on an unrecognised state string.
                reply = {
                    "state": "error",
                    "configured": False,
                    "error": f"mode={self.mode} 尚未配置 PREPALL_ISW_URL / isw_url",
                    "mode": self.mode,
                }
                if self.kind == "sensor":
                    reply["topic_out"] = []
                return reply
            if self.stream:
                return self.stream.start()
            return {"state": "ready", "mode": self.mode}
        if action == "stop":
            self.stop()
            reply = {"state": "idle", "mode": self.mode}
            if self.kind == "actuator":
                reply["busy"] = busy
            return reply
        if action == "info":
            if not configured:
                reply = {
                    "state": "error",
                    "configured": False,
                    "error": f"mode={self.mode} 尚未配置 PREPALL_ISW_URL / isw_url",
                    "mode": self.mode,
                }
                if self.kind == "sensor":
                    reply["topic_out"] = []
                else:
                    reply["busy"] = busy
                return reply
            if self.kind == "sensor":
                return self.stream.info()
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
    # Fail closed: default to live_readonly; require explicit PREPALL_MODE=live to enable writes.
    mode = os.environ.get("PREPALL_MODE") or config.get("mode", "live_readonly")
    if mode not in ("live", "live_readonly"):
        raise ValueError("mode 必须为 live_readonly 或 live")
    timeout_s = float(config.get("timeout_s", 5))
    control_timeout_s = float(config.get("control_timeout_s", 120))
    url = (os.environ.get("PREPALL_ISW_URL") or config.get("isw_url", "") or "").strip()
    if url:
        client = ISWClient(url, timeout_s, control_timeout=control_timeout_s)
    else:
        # Stay up and register in fail-closed unconfigured state instead of crash-looping under restart: always.
        _validate_timeouts(timeout_s, control_timeout_s)
        client = None
        level = "WARNING" if mode == "live" else "INFO"
        print(
            f"[prepall] {level} mode={mode} started unconfigured (instrument calls refused): "
            "set PREPALL_ISW_URL or config isw_url",
            file=sys.stderr,
            flush=True,
        )
    backend = ISWDevice(
        client,
        readonly=mode == "live_readonly",
        timeout_s=timeout_s,
        control_timeout_s=control_timeout_s,
    )
    acp_timeout = int(control_timeout_s) + int(timeout_s) + 30
    return [PrepALLCard(name, spec, backend, acp_timeout=acp_timeout) for name, spec in CARD_SPECS.items()] + [HistoryCard(backend), ScriptCard(backend, acp_timeout)]
