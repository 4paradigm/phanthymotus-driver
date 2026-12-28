"""In-memory simulator backend for hardware-free MGI PrepALL P8 canvas validation."""

from __future__ import annotations

import threading

from schemas import (
    CARD_SPECS,
    _format_labware_json,
    _normalize_channels,
    _require_bool,
    _require_int,
    _require_number,
    _require_str,
    build_sensor_snapshot,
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
        return build_sensor_snapshot(tool_name, lambda action, args=None: self._dispatch_sensor(action, args or {}))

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
            module = _require_str(args.get("temp_module"), "temp_module")
            return {"isSuccess": True, "resultValue": self.temps.get(module, 25.0)}
        if action == "heater_shaker_query":
            module = _require_str(args.get("shaker_module"), "shaker_module")
            return {"isSuccess": True, "resultValue": self.shaker_temp.get(module, 25.0)}
        if action == "heater_shaker_running":
            module = _require_str(args.get("shaker_module"), "shaker_module")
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
        elif action == "stop_scan":
            validate_scanner_name(args)
        elif action == "temp_stop":
            module = _require_str(args.get("temp_module"), "temp_module")
            self.temps[module] = 25.0
        elif action == "heater_shaker_stop":
            module = _require_str(args.get("shaker_module"), "shaker_module")
            self.shaker_running[module] = False
        elif action == "pcr_stop":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            entry = self.pcr_state.setdefault(pcr_name, {"State": "Idle", "DoorOpen": False, "CurrentMethod": "", "Temperature": 25.0})
            entry["State"] = "Idle"
            if args.get("open_door"):
                entry["DoorOpen"] = True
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
            validate_load_deck(args)
            self.deck = "inline-deck"
            self.tip_loaded.clear()
        elif action == "load_deck_by_path":
            _, deck_path, proj, _ = validate_load_deck_by_path(args)
            self.deck = deck_path or proj
            self.tip_loaded.clear()
        elif action == "reset_deck":
            self.deck = None
            self.tip_loaded.clear()
        elif self.deck is None and tool_name in ("pipette", "labware"):
            raise ValueError("请先加载模拟台面")
        elif action == "load_tip":
            params = validate_load_tip(args)
            channels = {int(c) for c in params["Channel"].split(",")}
            if self.tip_loaded & channels:
                raise ValueError("所选通道模拟吸头已装载")
            self.tip_loaded |= channels
        elif action == "unload_tip":
            params = validate_unload_tip(args)
            channels = {int(c) for c in params["Channel"].split(",")}
            if not channels.issubset(self.tip_loaded):
                raise ValueError("请先装载模拟吸头")
            self.tip_loaded -= channels
        elif action == "aspirate":
            params = validate_aspirate(args)
            channels = {int(c) for c in params["Channel"].split(",")}
            if not channels.issubset(self.tip_loaded):
                raise ValueError("请先装载模拟吸头")
        elif action == "dispense":
            params = validate_dispense(args)
            channels = {int(c) for c in params["Channel"].split(",")}
            if not channels.issubset(self.tip_loaded):
                raise ValueError("请先装载模拟吸头")
        elif action == "mix":
            params = validate_mix(args)
            channels = {int(c) for c in params["Channel"].split(",")}
            if not channels.issubset(self.tip_loaded):
                raise ValueError("请先装载模拟吸头")
        elif action == "goto":
            validate_goto(args)
        elif action == "transfer":
            validate_area_location(args, "source_")
            validate_area_location(args, "target_")
            _format_labware_json(args.get("labware"), "labware")
        elif action in ("pickup", "putdown"):
            validate_area_location(args)
            _format_labware_json(args.get("labware"), "labware")
        elif action == "scan":
            validate_area_location(args)
            _require_str(args.get("labware"), "labware")
        elif action == "temp_set":
            module = _require_str(args.get("temp_module"), "temp_module")
            self.temps[module] = _require_number(args.get("temp"), "temp", minimum=4.0, maximum=105.0)
            _require_number(args.get("duration", 0), "duration", minimum=0.0)
        elif action == "heater_shaker_set":
            params = validate_heater_shaker_set(args)
            module = params["Module"]
            if params["IsSetHeater"]:
                self.shaker_temp[module] = params["Temp"]
            if params["IsSetShaker"]:
                self.shaker_running[module] = True
        elif action == "pcr_door":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            open_door = _require_bool(args.get("open"), "open")
            self.pcr_state.setdefault(pcr_name, {"State": "Idle", "DoorOpen": False, "CurrentMethod": "", "Temperature": 25.0})["DoorOpen"] = open_door
        elif action == "pcr_run":
            pcr_name = _require_str(args.get("pcr_name"), "pcr_name")
            method_name = _require_str(args.get("method_name"), "method_name")
            self.pcr_state[pcr_name] = {"State": "Running", "DoorOpen": False, "CurrentMethod": method_name, "Temperature": 95.0}

        self.sequence += 1
        return {
            "state": "completed",
            "sequence": self.sequence,
            "workstation": self.workstation,
            "deck": self.deck,
            "tips_loaded": sorted(self.tip_loaded),
        }
