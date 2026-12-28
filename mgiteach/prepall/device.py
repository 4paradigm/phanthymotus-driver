"""MGI PrepALL P8 MCP driver: 6 sensor cards + 5 actuator cards over ISW V16 HTTP API with ACP."""

from __future__ import annotations

import http.client
import json
import math
import os
import socket
import ssl
import sys
import threading
import time
import urllib.request
import uuid
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode, urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

from common.vendor_runtime import action_schema, tool


RESOURCE_DECK = "prepall_deck"
_ALLOWED_AREAS = ("Deck", "Stack")
_ALLOWED_SCANNER_NAMES = ("TubeScaner", "RobotScaner")
_ALLOWED_PROJECT_TYPES = ("", "LhsLibrary", "LhsWDDebug")
_ALLOWED_DISPENSE_MODES = ("volume", "empty")


class ISWTransportError(RuntimeError):
    """Raised when an ISW HTTP call fails at transport level after the request may have been sent."""


class ISWTimeoutError(ISWTransportError):
    """Raised when an ISW HTTP call times out after the request may have been sent."""


class _ActionId(str):
    """Marked action_id so common.vendor_runtime invokes response_sent() after HTTP write."""

    response_mark = "acp_action_id"


def as_bool(value):
    """Normalize JSON/ISW boolean flags that may arrive as bool, int 0/1, or strings."""
    if isinstance(value, bool):
        return value
    if isinstance(value, int) and value in (0, 1):
        return bool(value)
    if isinstance(value, str):
        text = value.strip().lower()
        if text in ("true", "1"):
            return True
        if text in ("false", "0"):
            return False
    return None


def _require_str(value, label: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"参数 {label} 必须为非空字符串")
    return value.strip()


def _require_bool(value, label: str) -> bool:
    parsed = as_bool(value)
    if parsed is None:
        raise ValueError(f"参数 {label} 必须为布尔值")
    return parsed


def _require_int(value, label: str, *, minimum: int | None = None, maximum: int | None = None) -> int:
    if isinstance(value, bool):
        raise ValueError(f"参数 {label} 必须为整数")
    if isinstance(value, str):
        text = value.strip()
        if not text or not (text.isdigit() or (text.startswith("-") and text[1:].isdigit())):
            raise ValueError(f"参数 {label} 必须为整数")
        parsed = int(text)
    elif isinstance(value, int):
        parsed = value
    else:
        raise ValueError(f"参数 {label} 必须为整数")
    if minimum is not None and parsed < minimum:
        raise ValueError(f"参数 {label} 不能小于 {minimum}")
    if maximum is not None and parsed > maximum:
        raise ValueError(f"参数 {label} 不能大于 {maximum}")
    return parsed


def _require_number(
    value,
    label: str,
    *,
    minimum: float | None = None,
    maximum: float | None = None,
    exclusive_min: float | None = None,
) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"参数 {label} 必须为数值")
    num = float(value)
    if not math.isfinite(num):
        raise ValueError(f"参数 {label} 必须为有限数值")
    if minimum is not None and num < minimum:
        raise ValueError(f"参数 {label} 不能小于 {minimum}")
    if exclusive_min is not None and num <= exclusive_min:
        raise ValueError(f"参数 {label} 必须大于 {exclusive_min}")
    if maximum is not None and num > maximum:
        raise ValueError(f"参数 {label} 不能大于 {maximum}")
    return num


def _normalize_channels(value) -> str:
    """Validate 8-channel PrepALL P8 channel specification (1..8)."""
    if isinstance(value, bool):
        raise ValueError("参数 channel 必须为 1~8 的通道编号（如 '1,2,3,4'）")
    if isinstance(value, int):
        items = [value]
    elif isinstance(value, (list, tuple)):
        items = list(value)
    elif isinstance(value, str):
        parts = [p.strip() for p in value.split(",") if p.strip()]
        if not parts:
            raise ValueError("参数 channel 不能为空")
        items = []
        for part in parts:
            if not part.isdigit():
                raise ValueError(f"无效的通道编号：{part}")
            items.append(int(part))
    else:
        raise ValueError("参数 channel 必须为 1~8 的通道编号（如 '1,2,3,4'）")
    seen: set[int] = set()
    normalized: list[str] = []
    for ch in items:
        if isinstance(ch, bool) or not isinstance(ch, int) or not 1 <= ch <= 8:
            raise ValueError(f"PrepALL P8 通道编号必须在 1~8 之间，收到：{ch}")
        if ch in seen:
            raise ValueError(f"通道编号重复：{ch}")
        seen.add(ch)
        normalized.append(str(ch))
    if not normalized:
        raise ValueError("参数 channel 不能为空")
    return ",".join(normalized)


def _normalize_wells(args: dict) -> tuple[str, str]:
    start_well = str(args.get("start_well", "") or "").strip()
    wells = str(args.get("wells", "") or "").strip()
    if not start_well and not wells:
        raise ValueError("参数 start_well 与 wells 至少需提供一个")
    return start_well, wells


def _format_labware_json(value: str, label: str = "labware") -> str:
    """Wrap raw labwareId as V16 '{"LabwareId": "..."}' JSON string when needed."""
    text = _require_str(value, label)
    if text.startswith("{"):
        try:
            parsed = json.loads(text)
        except ValueError as exc:
            raise ValueError(f"参数 {label} 不是合法的 JSON 字符串") from exc
        if not isinstance(parsed, dict) or not any(k.lower() == "labwareid" and str(v).strip() for k, v in parsed.items()):
            raise ValueError(f"参数 {label} JSON 对象缺少非空的 LabwareId")
        return json.dumps(parsed, ensure_ascii=False)
    return json.dumps({"LabwareId": text}, ensure_ascii=False)


def _encode_query_value(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def _validate_timeouts(timeout: float, control_timeout: float | None = None) -> tuple[float, float, float]:
    """Validate read/control/sync timeouts against Agent Core's 60 s HTTP cap and ACP ceiling."""
    if not 0 < timeout <= 15:
        raise ValueError("timeout_s 必须大于 0 秒且不超过 15 秒（保障同步预检低于 Agent Core 60 秒超时）")
    ctrl_timeout = timeout if control_timeout is None else control_timeout
    if not 0 < ctrl_timeout <= 300:
        raise ValueError("control_timeout_s 必须大于 0 秒且不超过 300 秒")
    sync_ctrl_timeout = min(ctrl_timeout, 25.0)
    if timeout * 3 >= 55 or timeout + sync_ctrl_timeout >= 55:
        raise ValueError("同步超时预算须满足 3*timeout_s < 55 且 timeout_s + sync_control_timeout < 55")
    return timeout, ctrl_timeout, sync_ctrl_timeout


def _acp_complete(action_id: str, status: str, result: dict, tool_name: str) -> None:
    """POST async action completion to Agent Core (README_dev § ACP)."""
    url = os.environ.get("AGENT_CORE_URL", "https://localhost:15678").rstrip("/") + "/api/acp/complete"
    parsed = urlsplit(url)
    ca_cert = os.environ.get("AGENT_CORE_CA_CERT") or None
    ctx = ssl.create_default_context(cafile=ca_cert)
    # Only skip TLS cert verification when no CA cert is configured and the target is loopback.
    if not ca_cert and parsed.hostname in ("localhost", "127.0.0.1", "::1"):
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
    body = json.dumps(
        {
            "action_id": action_id,
            "status": status,
            "result": result,
            "tool": tool_name,
            "ts": time.time(),
        },
        ensure_ascii=False,
    ).encode("utf-8")
    opener = build_opener(ProxyHandler({}), urllib.request.HTTPSHandler(context=ctx))
    try:
        req = Request(url, data=body, headers={"Content-Type": "application/json"}, method="POST")
        with opener.open(req, timeout=5):
            pass
    except Exception as exc:  # noqa: BLE001 — log bounded exception type per vendor_runtime.py
        kind = type(exc).__name__[:80]
        print(f"[ACP] callback failed for {action_id} ({kind})", file=sys.stderr, flush=True)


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
        timeout, ctrl_timeout, sync_ctrl_timeout = _validate_timeouts(timeout, control_timeout)
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout
        self.control_timeout = ctrl_timeout
        self.sync_control_timeout = sync_ctrl_timeout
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
        if action not in spec["actions"]:
            raise ValueError(f"{tool_name} 不支持动作 {action}")
        if self.client is None:
            raise ValueError(f"尚未配置 ISW 地址（mode={self.mode}），请在 Agent Core 环境或 compose .env 中设置 PREPALL_ISW_URL")
        if spec["kind"] == "sensor":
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
            module = _require_str(args.get("temp_module") or args.get("module"), "temp_module")
            return self.client.request("LhsInstrument/QueryTemp", tempName=module)
        if action == "heater_shaker_query":
            module = _require_str(args.get("shaker_module") or args.get("module"), "shaker_module")
            # V16 p.437 table spells query param as "tempname".
            return self.client.request("TempAndShaker/Query", tempname=module)
        if action == "heater_shaker_running":
            module = _require_str(args.get("shaker_module") or args.get("module"), "shaker_module")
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
            # Dialog unblock (status 700) must bypass busy lock and idle gate.
            dialog_id = str(args.get("dialog_id", "") or "").strip()
            selection = _require_int(args.get("user_selection"), "user_selection", minimum=0, maximum=5)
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
            return self._sync_control_locked("LhsInstrument/InitializeData", Instrumentname="")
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
            return self._sync_control_locked(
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
            return self._sync_control_locked(
                "DeckApi/LoadDeckByPath",
                userName=user_name,
                deckJsonPath=deck_path,
                runProjectName=project_name,
                runProjectType=project_type,
            )
        if action == "reset_deck":
            self._require_device_status(("200", "idle"), "请在仪器空闲时卸载台面")
            return self._sync_control_locked("DeckApi/ResetDeck")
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
            module = _require_str(args.get("temp_module") or args.get("module"), "temp_module")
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
            module = _require_str(args.get("temp_module") or args.get("module"), "temp_module")
            return self._sync_control_no_lock("LhsInstrument/TempStop", Module=module)
        if action == "heater_shaker_set":
            module = _require_str(args.get("shaker_module") or args.get("module"), "shaker_module")
            is_heater = True if args.get("is_set_heater") is None else _require_bool(args["is_set_heater"], "is_set_heater")
            is_shaker = True if args.get("is_set_shaker") is None else _require_bool(args["is_set_shaker"], "is_set_shaker")
            if not is_heater and not is_shaker:
                raise ValueError("is_set_heater 与 is_set_shaker 至少需启用一项")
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
            module = _require_str(args.get("shaker_module") or args.get("module"), "shaker_module")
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

    def _sync_control_locked(self, endpoint: str, *, method: str = "GET", body: dict | None = None, **params) -> dict:
        if not self.lock.acquire(blocking=False):
            raise ValueError("另一个设备动作正在执行")
        try:
            return self._execute_control(endpoint, timeout=self.client.sync_control_timeout, method=method, body=body, **params)
        finally:
            self.lock.release()

    def _sync_control_no_lock(self, endpoint: str, *, method: str = "GET", body: dict | None = None, **params) -> dict:
        # Stop / dialog-unblock endpoints use a short timeout so interrupt hooks never stall for 25 s.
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


class PrepALLSimulator:
    """In-memory simulator mirroring all 11 cards for hardware-free canvas validation."""

    layout = {"Demo-A": ("deck-a",), "Demo-B": ("deck-b",)}

    def __init__(self):
        self.lock = threading.Lock()
        self.initialized = False
        self.workstation = "Demo-A"
        self.deck = None
        self.tip_loaded: set[int] = set()
        self.temps: dict[str, float] = {"TempControl1": 25.0, "TempControl2": 25.0}
        self.shaker_temp: dict[str, float] = {"HeatShaker1": 25.0, "HeatShaker2": 25.0}
        self.shaker_running: dict[str, bool] = {"HeatShaker1": False, "HeatShaker2": False}
        self.pcr_state: dict[str, dict] = {
            "PCR1": {"State": "Idle", "DoorOpen": False, "CurrentMethod": "", "Temperature": 25.0},
        }
        self.sequence = 0

    def is_busy(self) -> bool:
        return self.lock.locked()

    def dispatch(self, tool_name: str, action: str, args: dict) -> dict:
        spec = CARD_SPECS.get(tool_name)
        if spec is None:
            raise ValueError(f"不支持的卡片 {tool_name}")
        if action not in spec["actions"]:
            raise ValueError(f"{tool_name} 不支持动作 {action}")
        with self.lock:
            if spec["kind"] == "sensor":
                return self._dispatch_sensor(action, args)
            return self._dispatch_actuator(tool_name, action, args)

    def _dispatch_sensor(self, action: str, args: dict) -> dict:
        if action == "device_status":
            return {"Status": "Idle" if self.initialized else 100}
        if action == "initialization_status":
            return {"Status": self.initialized}
        if action == "emergency_stop_status":
            return {"isSuccess": True, "triggered": False}
        if action == "sliding_door_status":
            return {"State": False, "IsSuccess": True}
        if action == "flip_door_status":
            return {"State": False, "IsSuccess": True}
        if action == "module_modes":
            return {"pipette": True, "gripper": True, "PCR": True, "heatShaker": True, "deckScanner": True}
        if action == "module_positions":
            return {"ModulePosInfos": [{"ModuleName": "HeatShaker1", "Pos": "Lane4_POS2"}], "IsSuccess": True}
        if action == "sample_flux":
            return {"Sampleflux": 8, "isSuccess": True}
        if action == "list_workstations":
            return {"names": list(self.layout)}
        if action == "current_workstation":
            return {"usedWorkstationName": self.workstation, "deck": self.deck}
        if action == "list_labware":
            return {"ExperimentLabwares": ["demo-tips", "demo-source", "demo-target"] if self.deck else []}
        if action == "all_labware_definitions":
            return {"LabwareList": [{"Id": "demo-plate-96", "Name": "96-Well Plate"}], "isSuccess": True}
        if action == "tip_infos":
            return {"infos": [{"id": "demo-tip-300", "name": "Boxed Tips, 300uL", "rowCount": 8, "colCount": 12}]}
        if action == "liquid_classes":
            return {"liquidClassList": [{"id": "demo-water", "name": "Water", "isHidden": False}]}
        if action == "compatible_locations":
            alias = _require_str(args.get("alias"), "alias")
            return {"alias": alias, "locations": [{"alias": "Lane2_POS1", "well": "A1"}]}
        if action == "tip_status":
            ch = _require_int(args.get("channel_no"), "channel_no", minimum=0, maximum=8)
            loaded = bool(self.tip_loaded) if ch == 0 else (ch in self.tip_loaded)
            return {"No": ch, "Status": 1 if loaded else 0, "IsSuccess": True}
        if action == "channel_temp":
            raw_channels = args.get("channels")
            if raw_channels in (None, ""):
                channels = [1, 2, 3, 4, 5, 6, 7, 8]
            else:
                channels = [int(c) for c in _normalize_channels(raw_channels).split(",")]
            return {"Temp": {str(c): 24.5 for c in channels}, "IsSuccess": True}
        if action == "temp_query":
            module = _require_str(args.get("temp_module") or args.get("module"), "temp_module")
            return {"isSuccess": True, "resultValue": self.temps.get(module, 25.0)}
        if action == "heater_shaker_query":
            module = _require_str(args.get("shaker_module") or args.get("module"), "shaker_module")
            return {"isSuccess": True, "resultValue": self.shaker_temp.get(module, 25.0)}
        if action == "heater_shaker_running":
            module = _require_str(args.get("shaker_module") or args.get("module"), "shaker_module")
            return {"isSuccess": True, "isRunning": self.shaker_running.get(module, False)}
        if action == "pcr_methods":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            return {"PcrName": pcr_name, "PcrMethodName": ["DEMO_PCR_30C"], "IsSuccess": True}
        if action == "pcr_status":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            info = self.pcr_state.get(pcr_name, {"State": "Idle", "DoorOpen": False, "CurrentMethod": "", "Temperature": 25.0})
            return {"PcrName": pcr_name, **info, "IsSuccess": True}
        raise ValueError(f"不支持的模拟查询动作 {action}")

    def _dispatch_actuator(self, tool_name: str, action: str, args: dict) -> dict:
        if action == "stop_all_device":
            for k in self.shaker_running:
                self.shaker_running[k] = False
            for info in self.pcr_state.values():
                info["State"] = "Idle"
        elif action == "resolve_dialog":
            _require_int(args.get("user_selection"), "user_selection", minimum=0, maximum=5)
        elif action == "initialize":
            self.initialized = True
        elif action == "home_all":
            self.initialized = True
        elif not self.initialized:
            raise ValueError("请先执行模拟初始化")
        elif action in ("move_robot_to_safe", "move_claw_to_safe", "initialize_data"):
            if action == "initialize_data":
                self.deck = None
                self.tip_loaded.clear()
        elif action == "switch_workstation":
            name = _require_str(args.get("name"), "name")
            if name not in self.layout:
                raise ValueError("请选择模拟工作台列表中的名称")
            self.workstation = name
            self.deck = None
            self.tip_loaded.clear()
        elif action == "load_deck":
            if not args.get("deck_json"):
                raise ValueError("参数 deck_json 不能为空")
            self.deck = "inline-deck"
            self.tip_loaded.clear()
        elif action == "load_deck_by_path":
            path = str(args.get("deck_json_path", "") or "").strip()
            proj = str(args.get("run_project_name", "") or "").strip()
            if not path and not proj:
                raise ValueError("参数 deck_json_path 与 run_project_name 至少需提供一个")
            self.deck = path or proj
            self.tip_loaded.clear()
        elif action == "reset_deck":
            self.deck = None
            self.tip_loaded.clear()
        elif self.deck is None and tool_name in ("pipette", "labware"):
            raise ValueError("请先加载模拟台面")
        elif action == "load_tip":
            channels = {int(c) for c in _normalize_channels(args.get("channel", "1")).split(",")}
            _normalize_wells(args)
            if self.tip_loaded & channels:
                raise ValueError("所选通道模拟吸头已装载")
            self.tip_loaded |= channels
        elif action == "unload_tip":
            channels = {int(c) for c in _normalize_channels(args.get("channel", "1")).split(",")}
            _normalize_wells(args)
            if not channels.issubset(self.tip_loaded):
                raise ValueError("请先装载模拟吸头")
            self.tip_loaded -= channels
        elif action in ("aspirate", "dispense", "mix"):
            channels = {int(c) for c in _normalize_channels(args.get("channel", "1")).split(",")}
            _normalize_wells(args)
            if not channels.issubset(self.tip_loaded):
                raise ValueError("请先装载模拟吸头")
        elif action == "goto":
            _require_str(args.get("target"), "target")
        elif action in ("transfer", "pickup", "putdown"):
            _require_str(args.get("labware"), "labware")
        elif action == "scan":
            _require_str(args.get("labware"), "labware")
        elif action == "stop_scan":
            pass
        elif action == "temp_set":
            module = _require_str(args.get("temp_module") or args.get("module"), "temp_module")
            self.temps[module] = _require_number(args.get("temp"), "temp", minimum=4.0, maximum=105.0)
        elif action == "temp_stop":
            module = _require_str(args.get("temp_module") or args.get("module"), "temp_module")
            self.temps[module] = 25.0
        elif action == "heater_shaker_set":
            module = _require_str(args.get("shaker_module") or args.get("module"), "shaker_module")
            is_heater = True if args.get("is_set_heater") is None else _require_bool(args["is_set_heater"], "is_set_heater")
            is_shaker = True if args.get("is_set_shaker") is None else _require_bool(args["is_set_shaker"], "is_set_shaker")
            if not is_heater and not is_shaker:
                raise ValueError("is_set_heater 与 is_set_shaker 至少需启用一项")
            if is_heater:
                self.shaker_temp[module] = _require_number(args.get("temp"), "temp", minimum=4.0, maximum=105.0)
            if is_shaker:
                _require_int(args.get("speed"), "speed", minimum=100, maximum=2000)
                self.shaker_running[module] = True
        elif action == "heater_shaker_stop":
            module = _require_str(args.get("shaker_module") or args.get("module"), "shaker_module")
            self.shaker_running[module] = False
        elif action == "pcr_door":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            open_door = _require_bool(args.get("open"), "open")
            self.pcr_state.setdefault(pcr_name, {"State": "Idle", "DoorOpen": False, "CurrentMethod": "", "Temperature": 25.0})["DoorOpen"] = open_door
        elif action == "pcr_run":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            method_name = _require_str(args.get("method_name"), "method_name")
            self.pcr_state[pcr_name] = {"State": "Running", "DoorOpen": False, "CurrentMethod": method_name, "Temperature": 95.0}
        elif action == "pcr_stop":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            entry = self.pcr_state.setdefault(pcr_name, {"State": "Idle", "DoorOpen": False, "CurrentMethod": "", "Temperature": 25.0})
            entry["State"] = "Idle"
            if args.get("open_door"):
                entry["DoorOpen"] = True

        self.sequence += 1
        return {
            "state": "completed",
            "sequence": self.sequence,
            "workstation": self.workstation,
            "deck": self.deck,
            "tips_loaded": sorted(self.tip_loaded),
        }


# ── Card specifications (shared across live, live_readonly and simulation) ────

def _str_select(options: list[tuple[str, str]], description: str, *, default: str | None = None) -> dict:
    """Build a JSON Schema string dropdown (enum + oneOf titles) compatible with Agent Core canvas."""
    prop: dict = {
        "type": "string",
        "enum": [value for value, _ in options],
        "oneOf": [{"const": value, "title": title} for value, title in options],
        "description": description,
    }
    if default is not None:
        prop["default"] = default
    return prop


def _bool_select(
    default: bool,
    description: str,
    *,
    true_title: str = "是 (true)",
    false_title: str = "否 (false)",
) -> dict:
    """Build a JSON Schema boolean dropdown whose first option matches the safe default."""
    ordered = [(True, true_title), (False, false_title)] if default else [(False, false_title), (True, true_title)]
    return {
        "type": "boolean",
        "enum": [value for value, _ in ordered],
        "oneOf": [{"const": value, "title": title} for value, title in ordered],
        "default": default,
        "description": description,
    }


_LANE_OPTIONS = [("Lane1", "轨道 1 (Lane1)"), ("Lane2", "轨道 2 (Lane2)"), ("Lane3", "轨道 3 (Lane3)"), ("Lane4", "轨道 4 (Lane4)")]
_POS_OPTIONS = [("POS1", "板位 1 (POS1)"), ("POS2", "板位 2 (POS2)"), ("POS3", "板位 3 (POS3)"), ("POS4", "板位 4 (POS4)")]
_AREA_OPTIONS = [("Deck", "台面 (Deck)"), ("Stack", "堆栈 (Stack)")]
_LANE_OR_STACK_OPTIONS = [
    *_LANE_OPTIONS,
    ("Stack1", "堆栈 1 (Stack1)"),
    ("Stack2", "堆栈 2 (Stack2)"),
    ("Stack3", "堆栈 3 (Stack3)"),
    ("Stack4", "堆栈 4 (Stack4)"),
    ("Stack5", "堆栈 5 (Stack5)"),
]
_POS_OR_LEVEL_OPTIONS = [
    *_POS_OPTIONS,
    ("L1", "堆栈第 1 层 (L1)"),
    ("L2", "堆栈第 2 层 (L2)"),
    ("L3", "堆栈第 3 层 (L3)"),
    ("L4", "堆栈第 4 层 (L4)"),
    ("L5", "堆栈第 5 层 (L5)"),
]
_STACK_TYPE_OPTIONS = [
    ("", "不指定（Deck 时留空）"),
    ("stack type d", "堆栈载架 D (stack type d)"),
    ("stack type e", "堆栈载架 E (stack type e)"),
    ("stack type f", "堆栈载架 F (stack type f)"),
]
_TEMP_MODULE_OPTIONS = [
    ("TempControl1", "温控模块 1 (TempControl1)"),
    ("TempControl2", "温控模块 2 (TempControl2)"),
    ("TempControl3", "温控模块 3 (TempControl3)"),
    ("TempControl4", "温控模块 4 (TempControl4)"),
]
_SHAKER_MODULE_OPTIONS = [
    ("HeatShaker1", "热振荡模块 1 (HeatShaker1)"),
    ("HeatShaker2", "热振荡模块 2 (HeatShaker2)"),
]
_OPT_BOOL_FILTER_OPTIONS = [("", "不筛选（默认）"), ("true", "仅筛选是 (true)"), ("false", "仅筛选否 (false)")]
_DIALOG_SELECTION_OPTIONS = [
    ("3", "3 - Stop（停止并恢复空闲）"),
    ("5", "5 - Ok（确认）"),
    ("1", "1 - Ignore（忽略）"),
    ("2", "2 - Retry（重试）"),
    ("4", "4 - TimeOut（超时）"),
    ("0", "0 - None（无操作）"),
]
_CHANNEL_NO_OPTIONS = [
    ("0", "0 - 全部/默认通道"),
    *[(str(i), f"通道 {i}") for i in range(1, 9)],
]
_SHAKER_DIRECTION_OPTIONS = [
    ("1", "1 - 逆时针 (Counterclockwise)"),
    ("2", "2 - 顺时针 (Clockwise)"),
    ("3", "3 - 左下向右上 (RightUp)"),
    ("4", "4 - 左上向右下 (RightDown)"),
    ("5", "5 - 上下运动 (UpDown)"),
    ("6", "6 - 左右运动 (LeftRight)"),
]


def _build_action_schema(actions: dict, properties: dict, *, read_only: bool = False) -> dict:
    """Wrap common.vendor_runtime.action_schema with per-action required, readOnly, and UI oneOf titles."""
    base_actions = {name: (spec[0], spec[2]) for name, spec in actions.items()}
    schema = action_schema(base_actions, properties)
    schema["properties"]["action"]["description"] = "选择要执行的动作"
    schema["properties"]["action"]["oneOf"] = [
        {"const": name, "title": f"{spec[2].split('（', 1)[0]} ({name})"}
        for name, spec in actions.items()
    ]
    for name, (_, req, _) in actions.items():
        entry = schema["x-action-params"][name]
        entry["required"] = list(req)
        if read_only:
            entry["readOnly"] = True
    return schema


CARD_SPECS: dict[str, dict] = {
    "safety_interlock": {
        "kind": "sensor",
        "label": "安全联锁传感器（急停/推拉门/翻盖门）",
        "actions": {
            "emergency_stop_status": ([], [], "查询急停开关实时状态"),
            "sliding_door_status": ([], [], "查询推拉门开关状态"),
            "flip_door_status": ([], [], "查询翻盖门开关状态"),
        },
        "properties": {},
        "async_actions": [],
    },
    "device_status": {
        "kind": "sensor",
        "label": "整机运行状态传感",
        "actions": {
            "device_status": ([], [], "查询仪器设备状态（100未复位/200空闲/300运行/400暂停/500错误/600复位/700阻塞）"),
            "initialization_status": ([], [], "查询仪器初始化状态"),
            "module_modes": ([], [], "查询各模块仿真/实机工作模式"),
            "module_positions": ([], [], "查询功能模块板位 POS 信息"),
            "sample_flux": ([], [], "查询仪器样本通量（P8 为 8 通道）"),
        },
        "properties": {},
        "async_actions": [],
    },
    "worktable_state": {
        "kind": "sensor",
        "label": "工作台与台面实时状态",
        "actions": {
            "list_workstations": ([], [], "列出仪器保存的全部工作台配置名称"),
            "current_workstation": ([], [], "读取当前使用的工作台名称与内容"),
            "list_labware": ([], [], "读取当前已加载台面上的实验器具"),
            "compatible_locations": (["alias"], ["alias"], "查询耗材别名对应的所有兼容放置位置"),
        },
        "properties": {
            "alias": {"type": "string", "description": "台面 Deck.json 中的耗材别名（可通过 worktable_state.list_labware 获取）"},
        },
        "async_actions": [],
    },
    "labware_catalog": {
        "kind": "sensor",
        "label": "耗材与液体类静态基础库",
        "actions": {
            "all_labware_definitions": (["culture_name"], [], "查询系统耗材库定义"),
            "tip_infos": ([], [], "查询可用吸头耗材定义与 UUID"),
            "liquid_classes": (["name", "tip_volume", "is_conductive", "is_filtered"], [], "查询液体类库与 UUID"),
        },
        "properties": {
            "culture_name": _str_select([("", "默认语言"), ("zh-CN", "中文 (zh-CN)"), ("en-US", "英文 (en-US)")], "耗材库语言区域代码，可选", default=""),
            "name": {"type": "string", "description": "液体类名称关键字过滤，可选，留空返回全部"},
            "tip_volume": {"type": "integer", "minimum": 1, "description": "吸头量程过滤（单位：μL，常见 50/200/300/1000），可选"},
            "is_conductive": _str_select(_OPT_BOOL_FILTER_OPTIONS, "是否筛选导电吸头，可选", default=""),
            "is_filtered": _str_select(_OPT_BOOL_FILTER_OPTIONS, "是否筛选带滤芯吸头，可选", default=""),
        },
        "async_actions": [],
    },
    "pipette_sensors": {
        "kind": "sensor",
        "label": "移液器硬件传感器（吸头在位/通道温度）",
        "actions": {
            "tip_status": (["channel_no"], ["channel_no"], "查询指定通道（0~8）的吸头在位状态"),
            "channel_temp": (["channels"], [], "查询移液器各通道温度"),
        },
        "properties": {
            "channel_no": _str_select(_CHANNEL_NO_OPTIONS, "选择要查询吸头在位状态的移液通道（0~8）", default="1"),
            "channels": {"type": "string", "default": "1,2,3,4,5,6,7,8", "description": "查询温度的移液通道编号（1~8，逗号分隔，如 1,2,3,4；留空默认全部 8 通道）"},
        },
        "async_actions": [],
    },
    "module_telemetry": {
        "kind": "sensor",
        "label": "选配模块遥测（温控/热振荡/PCR）",
        "actions": {
            "temp_query": (["temp_module"], ["temp_module"], "查询温控模块当前温度（TempControl1~4）"),
            "heater_shaker_query": (["shaker_module"], ["shaker_module"], "查询热振荡模块当前温度（HeatShaker1~2）"),
            "heater_shaker_running": (["shaker_module"], ["shaker_module"], "查询热振荡模块是否正在运行"),
            "pcr_methods": (["pcr_name"], ["pcr_name"], "查询 PCR 模块可用程序列表"),
            "pcr_status": (["pcr_name"], ["pcr_name"], "查询 PCR 模块运行状态、温度与耗时"),
        },
        "properties": {
            "temp_module": _str_select(_TEMP_MODULE_OPTIONS, "选择温控模块名称（来自 TempConfig.json）", default="TempControl1"),
            "shaker_module": _str_select(_SHAKER_MODULE_OPTIONS, "选择热振荡模块名称（来自 ShakerAndTemp.json）", default="HeatShaker1"),
            "pcr_name": {"type": "string", "default": "PCR1", "description": "PCR 模块名称（来自 PcrConfig.json，默认 PCR1）"},
        },
        "async_actions": [],
    },
    "device": {
        "kind": "actuator",
        "label": "设备整机控制",
        "actions": {
            "initialize": ([], [], "初始化仪器并回读状态（ACP 异步完成，若已初始化则立即确认）"),
            "home_all": ([], [], "所有电机轴复位（ACP 异步完成）"),
            "move_robot_to_safe": ([], [], "移动移液机械臂至安全位（ACP 异步完成）"),
            "move_claw_to_safe": ([], [], "移动夹爪至安全位（ACP 异步完成）"),
            "initialize_data": ([], [], "清除上一次实验流程残留的台面、样本和吸头数据"),
            "stop_all_device": ([], [], "紧急停止所有硬件（免 ACP 屏障，立即可调用）"),
            "resolve_dialog": (["dialog_id", "user_selection", "user_content"], ["user_selection"], "处理阻塞对话框以恢复仪器空闲（0=None..3=Stop..5=Ok）"),
        },
        "properties": {
            "dialog_id": {"type": "string", "description": "阻塞对话框 ID，留空默认匹配当前所有指令"},
            "user_selection": _str_select(_DIALOG_SELECTION_OPTIONS, "选择阻塞对话框的处理动作（解除阻塞常用 3 - Stop）", default="3"),
            "user_content": {"type": "string", "description": "附加回调内容，可选，一般留空"},
        },
        "async_actions": ["initialize", "home_all", "move_robot_to_safe", "move_claw_to_safe"],
        "hooks": {"on_interrupt_all": {"action": "stop_all_device"}},
    },
    "worktable": {
        "kind": "actuator",
        "label": "工作台与台面管理",
        "actions": {
            "switch_workstation": (["name", "sync_calibrator"], ["name"], "切换至已保存工作台并回读确认（ACP 异步完成；默认不同步校准）"),
            "load_deck": (["deck_json"], ["deck_json"], "通过 JSON 内容加载台面布局（POST /v1/DeckApi/LoadDeck）"),
            "load_deck_by_path": (["user_name", "deck_json_path", "run_project_name", "run_project_type"], [], "按仪器端路径或工程名加载台面文件"),
            "reset_deck": ([], [], "卸载当前台面，恢复初始仪器布局"),
        },
        "properties": {
            "name": {"type": "string", "description": "已保存的工作台配置名称（如 Config1，先通过 worktable_state.list_workstations 查询）"},
            "sync_calibrator": _bool_select(False, "切换工作台时是否同步校准/位置学习数据（默认否，避免误覆盖；需现场确认方向）"),
            "deck_json": {"type": "string", "description": "台面 Deck.json 完整 JSON 字符串（含 Labwares 等字段）"},
            "user_name": {"type": "string", "default": "admin", "description": "仪器端用户名，默认 admin"},
            "deck_json_path": {"type": "string", "description": "Custom/Deck 目录下的台面文件名（含 .json 后缀）；填写 run_project_name 时可留空"},
            "run_project_name": {"type": "string", "description": "工程文件夹名；非空时自动加载该工程目录下的 Deck.json"},
            "run_project_type": _str_select(
                [("", "不指定（按 deck_json_path 加载）"), ("LhsLibrary", "标准工程库 (LhsLibrary)"), ("LhsWDDebug", "调试工程库 (LhsWDDebug)")],
                "工程库类型（按 run_project_name 加载时选择）",
                default="",
            ),
        },
        "async_actions": ["switch_workstation"],
    },
    "pipette": {
        "kind": "actuator",
        "label": "8 通道移液控制",
        "actions": {
            "load_tip": (["lane", "pos", "labware", "start_well", "wells", "is_auto_step", "channel"], ["lane", "pos", "labware", "start_well", "channel"], "8 通道单步扎吸头（ACP 异步完成）"),
            "unload_tip": (["is_return", "lane", "pos", "labware", "start_well", "wells", "channel"], ["lane", "pos", "labware", "start_well", "channel"], "8 通道单步退吸头（ACP 异步完成）"),
            "aspirate": (
                [
                    "lane", "pos", "labware", "start_well", "wells", "is_auto_step", "channel",
                    "volume", "liquid_class", "tip_type", "pre_air_volume", "height", "rate",
                    "delay", "post_air_volume", "offset_x", "offset_y", "tip_touch_times",
                    "tip_touch_height", "tip_touch_offset", "is_in_run", "pos_well",
                ],
                ["lane", "pos", "labware", "start_well", "channel", "volume", "liquid_class", "tip_type"],
                "8 通道单步吸液（ACP 异步完成）",
            ),
            "dispense": (
                [
                    "lane", "pos", "labware", "start_well", "wells", "is_auto_step", "channel",
                    "dispense_mode", "volume", "liquid_class", "tip_type", "height", "rate",
                    "delay", "offset_x", "offset_y", "tip_touch_times", "tip_touch_height",
                    "tip_touch_offset", "is_in_run", "pos_well",
                ],
                ["lane", "pos", "labware", "start_well", "channel", "dispense_mode", "volume", "liquid_class", "tip_type"],
                "8 通道单步排液（ACP 异步完成；volume 模式需传大于 0 的 volume，empty 模式可传 0）",
            ),
            "mix": (
                [
                    "lane", "pos", "labware", "start_well", "wells", "channel", "mix_times",
                    "volume", "liquid_class", "tip_type", "pre_air_volume", "aspirate_height",
                    "dispense_height", "empty_height", "aspirate_rate", "dispense_rate",
                    "empty_rate", "delay_after_aspirate", "delay_after_dispense",
                    "delay_after_empty", "delay_after_loop", "tip_touch_times",
                    "tip_touch_height", "tip_touch_offset", "is_in_run", "pos_well",
                ],
                ["lane", "pos", "labware", "start_well", "channel", "mix_times", "volume", "liquid_class", "tip_type"],
                "8 通道单步混匀（ACP 异步完成）",
            ),
            "goto": (["target", "lane", "grid_or_pos", "is_robot", "is_goto_tool"], ["target"], "移动移液器或机械臂至指定板位或回 Home（ACP 异步完成）"),
        },
        "properties": {
            "lane": _str_select(_LANE_OPTIONS, "选择底板轨道（Lane1~Lane4）", default="Lane1"),
            "pos": _str_select(_POS_OPTIONS, "选择板位（POS1~POS4）", default="POS1"),
            "labware": {"type": "string", "description": "实验器材 ID（UUID，如吸头盒/微孔板 LabwareId）或别名（可从 worktable_state.list_labware 获取）"},
            "start_well": {"type": "string", "description": "起始孔位（如 A1 或 1，必填；若同时填了 wells 则优先以 wells 为准）"},
            "wells": {"type": "string", "description": "多通道孔位列表（如 1,2,3,4，数量需与 channel 一致），非空时优先于 start_well"},
            "is_auto_step": _bool_select(True, "仅填 start_well 时是否按通道自动步进（默认是）"),
            "channel": {"type": "string", "default": "1", "description": "启用的移液通道列表（1~8 逗号分隔，如 1 或 1,2,3,4,5,6,7,8）"},
            "is_return": _bool_select(False, "退吸头时是否放回原吸头盒（默认否，直接丢弃到废料槽）"),
            "volume": {"type": "number", "minimum": 0, "description": "移液/排液/混匀体积（单位：μL；吸液/混匀与 volume 排液须大于 0，empty 排空可传 0）"},
            "dispense_mode": _str_select([("volume", "按体积排液 (volume)"), ("empty", "全部排空 (empty)")], "选择排液模式", default="volume"),
            "liquid_class": {"type": "string", "description": "液体类 UUID（通过 labware_catalog.liquid_classes 查询获取）"},
            "tip_type": {"type": "string", "description": "吸头类型 UUID 或别名（通过 labware_catalog.tip_infos 查询获取）"},
            "pre_air_volume": {"type": "number", "minimum": 0, "description": "前吸空气体积（单位：μL，>=0，默认 0）"},
            "post_air_volume": {"type": "number", "minimum": 0, "maximum": 1032, "description": "后吸空气体积（单位：μL，范围 0~1032，默认 0）"},
            "height": {"type": "number", "description": "吸液/排液 Z 轴高度（单位：mm，默认 0）"},
            "rate": {"type": "integer", "minimum": 1, "description": "吸液/排液速率（正整数，默认 100）"},
            "delay": {"type": "number", "minimum": 0, "description": "吸液/排液结束后等待时间（单位：s，>=0，默认 0）"},
            "offset_x": {"type": "number", "description": "孔位 X 轴偏移（单位：mm，默认 0）"},
            "offset_y": {"type": "number", "description": "孔位 Y 轴偏移（单位：mm，默认 0）"},
            "tip_touch_times": {"type": "integer", "minimum": 0, "description": "吸/排液后靠壁次数（>=0，默认 0）"},
            "tip_touch_height": {"type": "number", "description": "靠壁高度（单位：mm，默认 0）"},
            "tip_touch_offset": {"type": "number", "description": "靠壁偏移（单位：mm，默认 0）"},
            "is_in_run": _bool_select(True, "是否按运行态执行（默认是）"),
            "pos_well": {"type": "string", "description": "附加位置孔位标识，可选，一般留空"},
            "mix_times": {"type": "integer", "minimum": 1, "description": "混匀往复次数（正整数，>=1）"},
            "aspirate_height": {"type": "number", "description": "混匀吸液高度（单位：mm，默认 0）"},
            "dispense_height": {"type": "number", "description": "混匀排液高度（单位：mm，默认 0）"},
            "empty_height": {"type": "number", "description": "混匀排空高度（单位：mm，默认 0）"},
            "aspirate_rate": {"type": "integer", "minimum": 1, "description": "混匀吸液速度（单位：μL/s，默认 100）"},
            "dispense_rate": {"type": "number", "exclusiveMinimum": 0, "description": "混匀排液速度（单位：μL/s，默认 100）"},
            "empty_rate": {"type": "number", "exclusiveMinimum": 0, "description": "混匀排空速度（单位：μL/s，默认 100）"},
            "delay_after_aspirate": {"type": "number", "minimum": 0, "description": "混匀吸液后等待时间（单位：s，>=0，默认 0）"},
            "delay_after_dispense": {"type": "number", "minimum": 0, "description": "混匀排液后等待时间（单位：s，>=0，默认 0）"},
            "delay_after_empty": {"type": "number", "minimum": 0, "description": "混匀排空后等待时间（单位：s，>=0，默认 0）"},
            "delay_after_loop": {"type": "number", "minimum": 0, "description": "混匀循环后等待时间（单位：s，>=0，默认 0）"},
            "target": _str_select([("Home", "回到原点 (Home)"), ("Position", "移动到指定板位 (Position)")], "选择定位目标类型（选 Position 时须同时提供 lane 和 grid_or_pos）", default="Home"),
            "grid_or_pos": _str_select(
                [("", "不指定（Home 时留空）"), *_POS_OPTIONS, ("1", "A 型底板网格 1"), ("2", "A 型底板网格 2"), ("3", "A 型底板网格 3"), ("4", "A 型底板网格 4"), ("5", "A 型底板网格 5")],
                "选择目标网格或板位（target=Position 时必填；BCD 底板选 POS1~POS4，A 底板选 1~5）",
                default="",
            ),
            "is_robot": _bool_select(False, "是否使用机械臂（默认否，移动移液器）"),
            "is_goto_tool": _bool_select(False, "是否移动到工具位（默认否）"),
        },
        "async_actions": ["load_tip", "unload_tip", "aspirate", "dispense", "mix", "goto"],
    },
    "labware": {
        "kind": "actuator",
        "label": "夹爪耗材搬运",
        "actions": {
            "transfer": (
                [
                    "source_area", "source_lane_or_stack", "source_pos_or_level", "source_stack_type",
                    "labware", "target_area", "target_lane_or_stack", "target_pos_or_level",
                    "target_stack_type", "target_labware",
                ],
                [
                    "source_area", "source_lane_or_stack", "source_pos_or_level", "labware",
                    "target_area", "target_lane_or_stack", "target_pos_or_level",
                ],
                "单步将耗材从源位置搬运至目标位置（ACP 异步完成）",
            ),
            "pickup": (["area", "lane_or_stack", "pos_or_level", "stack_type", "labware"], ["area", "lane_or_stack", "pos_or_level", "labware"], "单步抓取指定位置耗材（ACP 异步完成）"),
            "putdown": (["area", "lane_or_stack", "pos_or_level", "stack_type", "labware"], ["area", "lane_or_stack", "pos_or_level", "labware"], "单步放置耗材到指定位置（ACP 异步完成）"),
        },
        "properties": {
            "source_area": _str_select(_AREA_OPTIONS, "选择源区域（台面 Deck 或堆栈 Stack）", default="Deck"),
            "source_lane_or_stack": _str_select(_LANE_OR_STACK_OPTIONS, "选择源轨道（Lane1~4）或源堆栈（Stack1~5）", default="Lane1"),
            "source_pos_or_level": _str_select(_POS_OR_LEVEL_OPTIONS, "选择源板位（POS1~4）或源堆栈层（L1~L5）", default="POS1"),
            "source_stack_type": _str_select(_STACK_TYPE_OPTIONS, "选择源堆栈类别（source_area=Stack 时必填，Deck 时留空）", default=""),
            "target_area": _str_select(_AREA_OPTIONS, "选择目标区域（台面 Deck 或堆栈 Stack）", default="Deck"),
            "target_lane_or_stack": _str_select(_LANE_OR_STACK_OPTIONS, "选择目标轨道（Lane1~4）或目标堆栈（Stack1~5）", default="Lane2"),
            "target_pos_or_level": _str_select(_POS_OR_LEVEL_OPTIONS, "选择目标板位（POS1~4）或目标堆栈层（L1~L5）", default="POS1"),
            "target_stack_type": _str_select(_STACK_TYPE_OPTIONS, "选择目标堆栈类别（target_area=Stack 时必填，Deck 时留空）", default=""),
            "labware": {"type": "string", "description": "源耗材 LabwareId（UUID，可通过 worktable_state.list_labware 获取）"},
            "target_labware": {"type": "string", "description": "目标耗材 LabwareId（UUID），留空默认与 labware 相同"},
            "area": _str_select(_AREA_OPTIONS, "选择操作区域（台面 Deck 或堆栈 Stack）", default="Deck"),
            "lane_or_stack": _str_select(_LANE_OR_STACK_OPTIONS, "选择轨道（Lane1~4）或堆栈（Stack1~5）", default="Lane1"),
            "pos_or_level": _str_select(_POS_OR_LEVEL_OPTIONS, "选择板位（POS1~4）或堆栈层（L1~L5）", default="POS1"),
            "stack_type": _str_select(_STACK_TYPE_OPTIONS, "选择堆栈类别（area=Stack 时必填，Deck 时留空）", default=""),
        },
        "async_actions": ["transfer", "pickup", "putdown"],
    },
    "modules": {
        "kind": "actuator",
        "label": "扫码与温控振荡 PCR 模块",
        "actions": {
            "scan": (["area", "lane_or_stack", "pos_or_level", "stack_type", "labware", "is_verify", "verify_params"], ["area", "lane_or_stack", "pos_or_level", "labware"], "机械臂扫描耗材条码（ACP 异步完成，返回 Bacode）"),
            "stop_scan": (["scanner_name"], [], "停止扫码器（TubeScaner / RobotScaner）"),
            "temp_set": (["temp_module", "temp", "duration"], ["temp_module", "temp"], "设置温控模块目标温度（4~105℃）与持续时间（ACP 异步完成）"),
            "temp_stop": (["temp_module"], ["temp_module"], "停止指定温控模块"),
            "heater_shaker_set": (
                ["shaker_module", "is_set_heater", "temp", "temp_duration", "is_set_shaker", "direction", "speed", "shaker_duration"],
                ["shaker_module", "temp", "speed"],
                "设置热振荡模块加热/振荡参数（ACP 异步完成；默认同时启用加热与振荡，也可显式关闭其一）",
            ),
            "heater_shaker_stop": (["shaker_module", "is_stop_temp", "is_stop_shaker"], ["shaker_module"], "停止热振荡模块的加热和/或振荡"),
            "pcr_door": (["pcr_name", "open"], ["pcr_name", "open"], "控制 PCR 开关门（ACP 异步完成）"),
            "pcr_run": (["pcr_name", "method_name"], ["pcr_name", "method_name"], "启动指定 PCR 程序（ACP 异步完成）"),
            "pcr_stop": (["pcr_name", "method_name", "open_door"], ["pcr_name"], "停止 PCR 程序（未指定 method_name 或 open_door=true 时停止并开门）"),
        },
        "properties": {
            "area": _str_select(_AREA_OPTIONS, "选择扫码区域（台面 Deck 或堆栈 Stack）", default="Deck"),
            "lane_or_stack": _str_select(_LANE_OR_STACK_OPTIONS, "选择扫码轨道（Lane1~4）或堆栈（Stack1~5）", default="Lane4"),
            "pos_or_level": _str_select(_POS_OR_LEVEL_OPTIONS, "选择扫码板位（POS1~4）或堆栈层（L1~L5）", default="POS1"),
            "stack_type": _str_select(_STACK_TYPE_OPTIONS, "选择堆栈类别（area=Stack 时必填，Deck 时留空）", default=""),
            "labware": {"type": "string", "description": "待扫码耗材的 LabwareId（UUID）"},
            "is_verify": _bool_select(False, "是否启用条码校验（默认否）"),
            "verify_params": {"type": "string", "description": "条码校验规则参数（is_verify=true 时填写，否则留空）"},
            "scanner_name": _str_select([("RobotScaner", "移液机械臂扫码器 (RobotScaner)"), ("TubeScaner", "管架扫码器 (TubeScaner)")], "选择要停止的扫码器", default="RobotScaner"),
            "temp_module": _str_select(_TEMP_MODULE_OPTIONS, "选择温控模块名称（TempControl1~4）", default="TempControl1"),
            "shaker_module": _str_select(_SHAKER_MODULE_OPTIONS, "选择热振荡模块名称（HeatShaker1~2）", default="HeatShaker1"),
            "temp": {"type": "number", "minimum": 4, "maximum": 105, "description": "目标温度（单位：℃，范围 4~105）"},
            "duration": {"type": "number", "minimum": 0, "default": 0, "description": "温控持续时间（单位：s，>=0，0 表示持续控温）"},
            "is_set_heater": _bool_select(True, "是否启用加热功能（默认是；与 is_set_shaker 至少选一项为是）"),
            "temp_duration": {"type": "number", "minimum": 0, "default": 0, "description": "加热持续时间（单位：s，>=0）"},
            "is_set_shaker": _bool_select(True, "是否启用振荡功能（默认是；与 is_set_heater 至少选一项为是）"),
            "direction": _str_select(_SHAKER_DIRECTION_OPTIONS, "选择振荡方向（1~6）", default="1"),
            "speed": {"type": "integer", "minimum": 100, "maximum": 2000, "description": "振荡转速（单位：rpm，范围 100~2000，如 1200）"},
            "shaker_duration": {"type": "number", "minimum": 0, "default": 0, "description": "振荡持续时间（单位：s，>=0）"},
            "is_stop_temp": _bool_select(True, "是否停止加热（默认是）"),
            "is_stop_shaker": _bool_select(True, "是否停止振荡（默认是）"),
            "pcr_name": {"type": "string", "default": "PCR1", "description": "PCR 模块名称（来自 PcrConfig.json，默认 PCR1）"},
            "open": _bool_select(True, "选择 PCR 门动作", true_title="开门 (true)", false_title="关门 (false)"),
            "method_name": {"type": "string", "description": "PCR 方法名称（可通过 module_telemetry.pcr_methods 查询）"},
            "open_door": _bool_select(False, "停止 PCR 时是否同时开门（默认否）"),
        },
        "async_actions": ["scan", "temp_set", "heater_shaker_set", "pcr_door", "pcr_run"],
    },
}


class PrepALLCard:
    PREFIX = ""

    def __init__(self, name: str, spec: dict, backend, mode: str, *, acp_timeout: int = 180):
        self.PREFIX = name
        self.name = name
        self.kind = spec["kind"]
        self.label = spec["label"]
        self.actions = spec["actions"]
        self.properties = spec["properties"]
        self.async_actions = list(spec.get("async_actions", []))
        self.hooks = spec.get("hooks")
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
        schema = _build_action_schema(self.actions, self.properties, read_only=self.kind == "sensor")
        if self.kind == "actuator":
            schema["x-resource"] = RESOURCE_DECK
            if self.async_actions:
                schema["x-completion"] = {"actions": list(self.async_actions), "timeout": self.acp_timeout}
            if self.hooks and self.mode != "live_readonly":
                schema["x-hooks"] = dict(self.hooks)
        mode_label = {"simulation": "模拟", "live_readonly": "ISW 只读", "live": "ISW 实机"}[self.mode]
        definition = tool(self.name, self.kind, f"PrepALL {self.label}（{mode_label}）", schema)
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
