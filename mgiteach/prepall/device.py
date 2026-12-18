"""PrepALL actuator cards with ISW readback and an in-memory simulator."""

from __future__ import annotations

import http.client
import json
import os
import socket
from threading import Lock
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode, urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, build_opener

from common.vendor_runtime import action_schema, tool


class ISWTransportError(RuntimeError):
    """Raised when an ISW HTTP call fails at transport level after the request may have been sent."""


class ISWTimeoutError(ISWTransportError):
    """Raised when an ISW HTTP call times out after the request may have been sent."""


READ_ENDPOINTS = {
    "device_status": "LhsInstrument/GetInstrumentDeviceStatus",
    "initialization_status": "LhsInstrument/GetInitializeStatus",
    "module_modes": "CustomSetting/GetModuleModeSetting",
    "list_workstations": "DeckApi/GetAllWorkstationNames",
    "current_workstation": "DeckApi/GetCurrentUsedWorkstationName",
    "list_labware": "DeckApi/GetAllExperimentLabware",
}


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
        if not 0 < timeout < 60:
            raise ValueError("timeout_s 必须大于 0 秒且小于 60 秒")
        ctrl_timeout = timeout if control_timeout is None else control_timeout
        # Keep worst-case synchronous call (switch_workstation: 4 reads + 1 control) under Agent Core's 60 s MCP timeout.
        if not 0 < ctrl_timeout <= 40 or timeout * 4 + ctrl_timeout >= 55:
            raise ValueError("control_timeout_s 须大于 0 且与 4 次读超时之和小于 55 秒（低于 Agent Core 60 秒超时）")
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout
        self.control_timeout = ctrl_timeout
        # Bypass container http_proxy/https_proxy env vars when talking to LAN ISW.
        self.opener = build_opener(ProxyHandler({}), NoRedirect())

    def read(self, action: str) -> dict:
        return self.request(READ_ENDPOINTS[action])

    def request(self, endpoint: str, *, timeout: float | None = None, **params) -> dict:
        action = endpoint.rsplit("/", 1)[-1]
        query = urlencode({"id": 0, **params})
        req_timeout = self.timeout if timeout is None else timeout
        try:
            with self.opener.open(
                f"{self.base_url}/v1/{endpoint}?{query}", timeout=req_timeout
            ) as response:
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
        # Some V16 read endpoints (e.g. GetAllWorkstationNames) omit isSuccess; when present, require truthy.
        if ("issuccess" in fields and as_bool(fields["issuccess"]) is not True) or (
            code is not None and code not in (0, "0")
        ):
            msg = str(fields.get("message", "")).encode("unicode_escape").decode("ascii")[:200]
            raise RuntimeError(f"ISW {action} 请求失败：{msg}")
        return data


class ISWDevice:
    """Serialize physical preparation commands while allowing status reads."""

    def __init__(self, client, *, readonly):
        self.client = client
        self.readonly = readonly
        self.lock = Lock()

    def is_busy(self) -> bool:
        return self.lock.locked()

    def dispatch(self, action, args):
        if action in READ_ENDPOINTS:
            return self.client.read(action)
        if self.readonly or action not in ("initialize", "switch_workstation"):
            raise ValueError("实机模式不支持此动作")
        if not self.lock.acquire(blocking=False):
            raise ValueError("另一个设备准备动作正在执行")
        try:
            if action == "initialize":
                return self.initialize()
            return self.switch_workstation(args.get("name"))
        finally:
            self.lock.release()

    def initialize(self):
        status = self.client.read("initialization_status")
        if as_bool(self.field(status, "status")) is True:
            return {"state": "confirmed", "initialization_status": status}
        device = self.client.read("device_status")
        # V16 p.217-218: 100=未复位, 200/Idle=空闲, 300=运行, 400=暂停, 500=错误, 600=复位, 700=阻塞
        if str(self.field(device, "status")).lower() not in ("100", "200", "idle"):
            raise ValueError("仪器当前状态不允许初始化")
        # V16 p.93 spells the query key literally as "Instrumentname".
        transport_issue = self.control("LhsInstrument/Initialize", Instrumentname="")
        return self.readback("initialization_status", "status", True, transport_issue=transport_issue)

    def switch_workstation(self, name):
        if not isinstance(name, str) or not name.strip():
            raise ValueError("请指定工作台名称")
        device = self.client.read("device_status")
        if str(self.field(device, "status")).lower() not in ("200", "idle"):
            raise ValueError("请在仪器空闲时切换工作台")
        names = self.field(self.client.read("list_workstations"), "names")
        if not isinstance(names, list) or name not in names:
            raise ValueError("所选工作台不在 ISW 当前列表中")
        current = self.client.read("current_workstation")
        current_name = self.field(current, "usedworkstationname")
        if not isinstance(current_name, str) or not current_name.strip():
            raise RuntimeError("ISW 未返回有效的当前工作台名称")
        if current_name == name:
            return {"state": "confirmed", "current_workstation": current}
        # V16 p.56: isSyncCalibrator="false" avoids overwriting calibration/position learning data.
        transport_issue = self.control("DeckApi/SwitchWorkstation", configName=name, isSyncCalibrator="false")
        return self.readback("current_workstation", "usedworkstationname", name, transport_issue=transport_issue)

    def control(self, endpoint, **params) -> str | None:
        # These ISW GET requests change device state. Never retry them on timeout or
        # post-send transport errors (reset/RemoteDisconnected); fall through to readback.
        try:
            reply = self.client.request(endpoint, timeout=self.client.control_timeout, **params)
        except ISWTimeoutError:
            return "timeout"
        except ISWTransportError:
            return "transport_error"
        if as_bool(self.field(reply, "issuccess")) is not True:
            raise RuntimeError("ISW 未明确确认控制请求，请查询设备状态后处理")
        return None

    def readback(self, action, key, expected, *, transport_issue: str | None = None):
        extra = {}
        if transport_issue == "timeout":
            extra["control_timeout"] = True
        elif transport_issue == "transport_error":
            extra["control_transport_error"] = True
        try:
            status = self.client.read(action)
        except RuntimeError as exc:
            return {"state": "accepted", **extra, "readback_error": str(exc)}
        value = self.field(status, key)
        confirmed = as_bool(value) is True if expected is True else value == expected
        return {"state": "confirmed" if confirmed else "accepted", **extra, action: status}

    @staticmethod
    def field(data, name):
        return next((value for key, value in data.items() if key.lower() == name), None)


class PrepALLSimulator:
    """Exercise canvas ordering without issuing any instrument commands."""

    layout = {"Demo-A": ("deck-a",), "Demo-B": ("deck-b",)}

    def __init__(self):
        self.lock = Lock()
        self.initialized = False
        self.workstation = "Demo-A"
        self.deck = None
        self.tip_loaded = False
        self.sequence = 0

    def is_busy(self) -> bool:
        return self.lock.locked()

    def dispatch(self, action: str, args: dict) -> dict:
        with self.lock:
            if action == "device_status":
                # Simulator-only placeholder values for canvas ordering; not an ISW schema spec.
                return {"Status": "Idle" if self.initialized else 100}
            if action == "initialization_status":
                return {"Status": self.initialized}
            if action == "module_modes":
                return {"modules": ["pipette", "gripper", "scanner", "heater", "shaker"]}
            if action == "list_workstations":
                return {"names": list(self.layout)}
            if action == "current_workstation":
                return {"workstation": self.workstation, "deck": self.deck}
            if action == "list_labware":
                return {"positions": ["demo-source", "demo-target"] if self.deck else []}

            if action == "initialize":
                self.initialized = True
            elif not self.initialized:
                raise ValueError("请先执行模拟初始化")
            elif action == "switch_workstation":
                if args.get("name") not in self.layout:
                    raise ValueError("请选择模拟工作台列表中的名称")
                self.workstation = args["name"]
                self.deck = None
                self.tip_loaded = False
            elif action == "load_deck":
                if args.get("name") not in self.layout[self.workstation]:
                    raise ValueError("请加载当前模拟工作台的台面")
                self.deck = args["name"]
                self.tip_loaded = False
            elif self.deck is None:
                raise ValueError("请先加载模拟台面")
            elif action == "load_tip":
                if self.tip_loaded:
                    raise ValueError("模拟吸头已装载")
                self.tip_loaded = True
            elif action in ("unload_tip", "aspirate", "dispense", "mix"):
                if not self.tip_loaded:
                    raise ValueError("请先装载模拟吸头")
                if action == "unload_tip":
                    self.tip_loaded = False

            self.sequence += 1
            return {
                "state": "completed",
                "sequence": self.sequence,
                "workstation": self.workstation,
                "deck": self.deck,
                "tip_loaded": self.tip_loaded,
            }


DEVICE = {
    "device_status": ([], "查询设备状态"),
    "initialization_status": ([], "查询初始化状态"),
    "module_modes": ([], "查询模块工作模式"),
}
WORKTABLE = {
    "list_workstations": ([], "列出工作台"),
    "current_workstation": ([], "读取当前工作台"),
    "list_labware": ([], "读取当前台面的耗材"),
}
SIMULATION = {
    "prepall_device": {"initialize": ([], "模拟初始化")},
    "prepall_worktable": {
        "switch_workstation": (["name"], "切换模拟工作台"),
        "load_deck": (["name"], "加载模拟台面"),
    },
    "prepall_pipette": {
        "load_tip": ([], "模拟扎吸头"),
        "unload_tip": ([], "模拟退吸头"),
        "aspirate": ([], "模拟吸液"),
        "dispense": ([], "模拟排液"),
        "mix": ([], "模拟混匀"),
    },
    "prepall_labware": {"move": ([], "模拟耗材搬运")},
    "prepall_modules": {
        "scan": ([], "模拟扫码"),
        "heat": ([], "模拟温控"),
        "shake": ([], "模拟振荡"),
    },
}
LIVE_CONTROLS = {
    "prepall_device": {"initialize": ([], "初始化仪器并读回状态（可能阻塞数十秒，超时请先查询状态，勿直接重试）")},
    "prepall_worktable": {"switch_workstation": (["name"], "切换至一个已保存的工作台（可能阻塞数十秒，超时请先查询状态，勿直接重试）")},
}
LABELS = {
    "prepall_device": "设备",
    "prepall_worktable": "工作台与台面",
    "prepall_pipette": "移液",
    "prepall_labware": "耗材搬运",
    "prepall_modules": "模块",
}


class PrepALLCard:
    PREFIX = ""

    def __init__(self, name, actions, backend, mode):
        self.PREFIX = name
        self.name = name
        self.actions = actions
        self.backend = backend
        self.mode = mode
        self._stopped = False

    def start(self) -> None:
        self._stopped = False

    def stop(self) -> None:
        self._stopped = True

    def get_tool(self):
        properties = {}
        if any("name" in params for params, _ in self.actions.values()):
            properties["name"] = {"type": "string", "description": "工作台或台面名称"}
        schema = action_schema(self.actions, properties)
        label = {"simulation": "模拟", "live_readonly": "ISW 只读", "live": "ISW 实机"}[self.mode]
        return tool(self.name, "actuator", f"PrepALL {LABELS[self.name]}（{label}）", schema)

    def dispatch(self, action, args):
        if action == "start":
            self._stopped = False
            return {"state": "ready", "mode": self.mode}
        if action == "stop":
            self._stopped = True
            busy_fn = getattr(self.backend, "is_busy", None)
            busy = bool(callable(busy_fn) and busy_fn())
            return {"state": "idle", "busy": busy, "mode": self.mode}
        if action == "info":
            return {"state": "idle" if self._stopped else "ready", "mode": self.mode}
        if self._stopped:
            raise ValueError(f"{self.name} 已停止，请先执行 start")
        if action not in self.actions:
            raise ValueError(f"{self.name} 不支持动作 {action}")
        result = self.backend.dispatch(action, args)
        return {"mode": self.mode, "action": action, "result": result}


def build_plugins(config):
    # Fail closed: require explicit PREPALL_MODE=simulation to expose in-memory simulator cards.
    mode = os.environ.get("PREPALL_MODE") or config.get("mode", "live_readonly")
    cards = {"prepall_device": DEVICE, "prepall_worktable": WORKTABLE}
    if mode == "simulation":
        backend = PrepALLSimulator()
        for name, actions in SIMULATION.items():
            cards[name] = {**cards.get(name, {}), **actions}
    elif mode in ("live", "live_readonly"):
        url = os.environ.get("PREPALL_ISW_URL") or config.get("isw_url", "")
        if not url:
            raise ValueError(f"mode={mode} 需要通过 PREPALL_ISW_URL 或配置文件 isw_url 指定 ISW 地址")
        timeout_s = float(config.get("timeout_s", 5))
        control_timeout_s = float(config.get("control_timeout_s", 30))
        client = ISWClient(url, timeout_s, control_timeout=control_timeout_s)
        backend = ISWDevice(client, readonly=mode == "live_readonly")
        if mode == "live":
            for name, actions in LIVE_CONTROLS.items():
                cards[name] = {**cards[name], **actions}
    else:
        raise ValueError("mode 必须为 simulation、live 或 live_readonly")
    return [PrepALLCard(name, actions, backend, mode) for name, actions in cards.items()]
