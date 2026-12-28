"""In-memory simulator backend for hardware-free MGI PrepALL P8 canvas validation."""

from __future__ import annotations

import threading

from schemas import (
    CARD_SPECS,
    _normalize_channels,
    _normalize_wells,
    _require_bool,
    _require_int,
    _require_number,
    _require_str,
)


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
        with self.lock:
            if spec["kind"] == "sensor":
                if action != tool_name:
                    raise ValueError(f"{tool_name} 传感器不支持动作 {action}")
                return self._read_sensor_snapshot(tool_name)
            if action not in spec["actions"]:
                raise ValueError(f"{tool_name} 不支持动作 {action}")
            if action in spec.get("readonly_actions", ()):
                return self._dispatch_sensor(action, args)
            return self._dispatch_actuator(tool_name, action, args)

    def _read_sensor_snapshot(self, tool_name: str) -> dict:
        if tool_name == "safety_interlock":
            return {
                "emergency_stop": self._dispatch_sensor("emergency_stop_status", {}),
                "sliding_door": self._dispatch_sensor("sliding_door_status", {}),
                "flip_door": self._dispatch_sensor("flip_door_status", {}),
            }
        if tool_name == "device_status":
            return {
                "device_status": self._dispatch_sensor("device_status", {}),
                "initialization_status": self._dispatch_sensor("initialization_status", {}),
                "module_modes": self._dispatch_sensor("module_modes", {}),
                "module_positions": self._dispatch_sensor("module_positions", {}),
                "sample_flux": self._dispatch_sensor("sample_flux", {}),
            }
        if tool_name == "worktable_state":
            return {
                "workstations": self._dispatch_sensor("list_workstations", {}),
                "current_workstation": self._dispatch_sensor("current_workstation", {}),
                "labware": self._dispatch_sensor("list_labware", {}),
            }
        if tool_name == "labware_catalog":
            return {
                "labware_definitions": self._dispatch_sensor("all_labware_definitions", {}),
                "tip_infos": self._dispatch_sensor("tip_infos", {}),
                "liquid_classes": self._dispatch_sensor("liquid_classes", {}),
            }
        if tool_name == "pipette_sensors":
            return {
                "tips_status": self._dispatch_sensor("tip_status", {"channel_no": 0}),
                "channel_temp": self._dispatch_sensor("channel_temp", {}),
            }
        if tool_name == "module_telemetry":
            return {
                "temp": {"TempControl1": self._dispatch_sensor("temp_query", {"temp_module": "TempControl1"})},
                "heater_shaker": {
                    "HeatShaker1": {
                        "temp": self._dispatch_sensor("heater_shaker_query", {"shaker_module": "HeatShaker1"}),
                        "running": self._dispatch_sensor("heater_shaker_running", {"shaker_module": "HeatShaker1"}),
                    },
                },
                "pcr": {"PCR1": self._dispatch_sensor("pcr_status", {"pcr_name": "PCR1"})},
            }
        raise ValueError(f"不支持的传感器卡片 {tool_name}")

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
            _require_int(args.get("user_selection"), "user_selection", minimum=1, maximum=5)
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
            channels = {int(c) for c in _normalize_channels(args.get("channel")).split(",")}
            _normalize_wells(args)
            if self.tip_loaded & channels:
                raise ValueError("所选通道模拟吸头已装载")
            self.tip_loaded |= channels
        elif action == "unload_tip":
            channels = {int(c) for c in _normalize_channels(args.get("channel")).split(",")}
            _normalize_wells(args)
            if not channels.issubset(self.tip_loaded):
                raise ValueError("请先装载模拟吸头")
            self.tip_loaded -= channels
        elif action in ("aspirate", "dispense", "mix"):
            channels = {int(c) for c in _normalize_channels(args.get("channel")).split(",")}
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
            _require_number(args.get("duration", 0), "duration", minimum=0.0)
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
                _require_number(args.get("temp_duration", 0), "temp_duration", minimum=0.0)
            if is_shaker:
                _require_int(args.get("direction", 1), "direction", minimum=1, maximum=6)
                _require_int(args.get("speed"), "speed", minimum=100, maximum=2000)
                _require_number(args.get("shaker_duration", 0), "shaker_duration", minimum=0.0)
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
