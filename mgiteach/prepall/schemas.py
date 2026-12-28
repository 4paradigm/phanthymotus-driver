"""Validation helpers, dropdown builders, and 11-card MCP schema definitions for MGI PrepALL P8."""

from __future__ import annotations

import json
import math

from common.vendor_runtime import action_schema


RESOURCE_DECK = "prepall_deck"
_ALLOWED_AREAS = ("Deck", "Stack")
_ALLOWED_SCANNER_NAMES = ("TubeScaner", "RobotScaner")
_ALLOWED_PROJECT_TYPES = ("", "LhsLibrary", "LhsWDDebug")
_ALLOWED_DISPENSE_MODES = ("volume", "empty")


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
    if isinstance(value, bool):
        raise ValueError(f"参数 {label} 必须为数值")
    if isinstance(value, str):
        text = value.strip()
        if not text:
            raise ValueError(f"参数 {label} 必须为数值")
        try:
            num = float(text)
        except ValueError as exc:
            raise ValueError(f"参数 {label} 必须为数值") from exc
    elif isinstance(value, (int, float)):
        num = float(value)
    else:
        raise ValueError(f"参数 {label} 必须为数值")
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


def validate_scanner_name(args: dict) -> str:
    scanner = _require_str(args.get("scanner_name", "RobotScaner"), "scanner_name")
    if scanner not in _ALLOWED_SCANNER_NAMES:
        raise ValueError("scanner_name 必须为 TubeScaner 或 RobotScaner")
    return scanner


def validate_load_deck(args: dict) -> str:
    raw_deck = args.get("deck_json")
    if isinstance(raw_deck, dict):
        return json.dumps(raw_deck, ensure_ascii=False)
    if isinstance(raw_deck, str) and raw_deck.strip():
        try:
            parsed = json.loads(raw_deck)
        except ValueError as exc:
            raise ValueError("参数 deck_json 必须是合法的 JSON 对象字符串") from exc
        if not isinstance(parsed, dict):
            raise ValueError("参数 deck_json 必须解析为 JSON 对象")
        return json.dumps(parsed, ensure_ascii=False)
    raise ValueError("参数 deck_json 必须为非空台面 JSON 对象或字符串")


def _validate_safe_filename(value: str, label: str) -> str:
    if any(tok in value for tok in ("/", "\\", "..")):
        raise ValueError(f"参数 {label} 不能包含路径分隔符或 '..'")
    return value


def validate_load_deck_by_path(args: dict) -> tuple[str, str, str, str]:
    user_name = _validate_safe_filename(str(args.get("user_name", "admin") or "admin").strip(), "user_name")
    deck_path = _validate_safe_filename(str(args.get("deck_json_path", "") or "").strip(), "deck_json_path")
    project_name = _validate_safe_filename(str(args.get("run_project_name", "") or "").strip(), "run_project_name")
    project_type = str(args.get("run_project_type", "") or "").strip()
    if not deck_path and not project_name:
        raise ValueError("参数 deck_json_path 与 run_project_name 至少需提供一个")
    if project_type not in _ALLOWED_PROJECT_TYPES:
        raise ValueError("参数 run_project_type 必须为 LhsLibrary、LhsWDDebug 或留空")
    return user_name, deck_path, project_name, project_type


def validate_area_location(args: dict, prefix: str = "") -> tuple[str, str, str, str]:
    area_key = f"{prefix}area"
    lane_key = f"{prefix}lane_or_stack"
    pos_key = f"{prefix}pos_or_level"
    stack_key = f"{prefix}stack_type"
    area = _require_str(args.get(area_key), area_key)
    if area not in _ALLOWED_AREAS:
        raise ValueError(f"{area_key} 必须为 Deck 或 Stack")
    lane_or_stack = _require_str(args.get(lane_key), lane_key)
    pos_or_level = _require_str(args.get(pos_key), pos_key)
    stack_type = str(args.get(stack_key, "") or "").strip()
    if area == "Stack" and not stack_type:
        raise ValueError(f"{area_key}=Stack 时必须提供 {stack_key}")
    return area, lane_or_stack, pos_or_level, stack_type


def validate_goto(args: dict) -> tuple[str, str, str, bool, bool]:
    target = _require_str(args.get("target"), "target")
    lane = str(args.get("lane", "") or "").strip()
    grid_or_pos = str(args.get("grid_or_pos", "") or "").strip()
    if target.lower() == "position" and (not lane or not grid_or_pos):
        raise ValueError("target=Position 时必须提供 lane 和 grid_or_pos")
    is_robot = False if args.get("is_robot") is None else _require_bool(args["is_robot"], "is_robot")
    is_goto_tool = False if args.get("is_goto_tool") is None else _require_bool(args["is_goto_tool"], "is_goto_tool")
    return target, lane, grid_or_pos, is_robot, is_goto_tool


def validate_heater_shaker_set(args: dict) -> dict:
    module = _require_str(args.get("shaker_module"), "shaker_module")
    raw_heater = args.get("is_set_heater")
    raw_shaker = args.get("is_set_shaker")
    # Fail closed when omitted or "": enable an axis only if its setpoint is supplied.
    is_heater = (args.get("temp") is not None) if raw_heater in (None, "") else _require_bool(raw_heater, "is_set_heater")
    is_shaker = (args.get("speed") is not None) if raw_shaker in (None, "") else _require_bool(raw_shaker, "is_set_shaker")
    if not is_heater and not is_shaker:
        raise ValueError("is_set_heater 与 is_set_shaker 至少需启用一项（或提供 temp / speed）")
    temp = _require_number(args.get("temp"), "temp", minimum=4.0, maximum=105.0) if is_heater else 0.0
    temp_duration = _require_number(args.get("temp_duration", 0), "temp_duration", minimum=0.0) if is_heater else 0.0
    direction = _require_int(args.get("direction", 1), "direction", minimum=1, maximum=6) if is_shaker else 0
    speed = _require_int(args.get("speed"), "speed", minimum=100, maximum=2000) if is_shaker else 0
    shaker_duration = _require_number(args.get("shaker_duration", 0), "shaker_duration", minimum=0.0) if is_shaker else 0.0
    return {
        "Module": module,
        "IsSetHeater": is_heater,
        "Temp": temp,
        "TempDuration": temp_duration,
        "IsSetShaker": is_shaker,
        "Direction": direction,
        "Speed": speed,
        "ShakerDuration": shaker_duration,
    }


def validate_load_tip(args: dict) -> dict:
    lane = _require_str(args.get("lane"), "lane")
    pos = _require_str(args.get("pos"), "pos")
    # V16 p.222: LHSSingleStep_LoadTips takes raw tip labwareId string.
    labware = _require_str(args.get("labware"), "labware")
    channel = _normalize_channels(args.get("channel"))
    start_well, wells = _normalize_wells(args)
    is_auto_step = True if args.get("is_auto_step") is None else _require_bool(args["is_auto_step"], "is_auto_step")
    return {
        "Lane": lane,
        "POS": pos,
        "Labware": labware,
        "StartWell": start_well,
        "Wells": wells,
        "IsAutoStep": is_auto_step,
        "Channel": channel,
    }


def validate_unload_tip(args: dict) -> dict:
    lane = _require_str(args.get("lane"), "lane")
    pos = _require_str(args.get("pos"), "pos")
    # V16 p.227: LHSSingleStep_UnloadTips takes raw tip labwareId string.
    labware = _require_str(args.get("labware"), "labware")
    channel = _normalize_channels(args.get("channel"))
    start_well, wells = _normalize_wells(args)
    is_return = False if args.get("is_return") is None else _require_bool(args["is_return"], "is_return")
    return {
        "isReturn": is_return,
        "Lane": lane,
        "POS": pos,
        "Labware": labware,
        "StartWell": start_well,
        "Wells": wells,
        "Channel": channel,
    }


def validate_aspirate(args: dict) -> dict:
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
    return {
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
    }


def validate_dispense(args: dict) -> dict:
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
    return {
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
    }


def validate_mix(args: dict) -> dict:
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
    return {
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
    }


def build_sensor_snapshot(tool_name: str, reader) -> dict:
    """Build an aggregated domain sensor snapshot using the provided per-endpoint reader."""
    if tool_name == "safety_interlock":
        return {
            "emergency_stop": reader("emergency_stop_status"),
            "sliding_door": reader("sliding_door_status"),
            "flip_door": reader("flip_door_status"),
        }
    if tool_name == "device_status":
        return {
            "device_status": reader("device_status"),
            "initialization_status": reader("initialization_status"),
            "module_modes": reader("module_modes"),
            "module_positions": reader("module_positions"),
            "sample_flux": reader("sample_flux"),
        }
    if tool_name == "worktable_state":
        return {
            "workstations": reader("list_workstations"),
            "current_workstation": reader("current_workstation"),
            "labware": reader("list_labware"),
        }
    if tool_name == "labware_catalog":
        return {
            "labware_definitions": reader("all_labware_definitions"),
            "tip_infos": reader("tip_infos"),
            "liquid_classes": reader("liquid_classes"),
        }
    if tool_name == "pipette_sensors":
        return {
            "tips_status": reader("tip_status", {"channel_no": 0}),
            "channel_temp": reader("channel_temp"),
        }
    if tool_name == "module_telemetry":
        return {
            "temp": {"TempControl1": reader("temp_query", {"temp_module": "TempControl1"})},
            "heater_shaker": {
                "HeatShaker1": {
                    "temp": reader("heater_shaker_query", {"shaker_module": "HeatShaker1"}),
                    "running": reader("heater_shaker_running", {"shaker_module": "HeatShaker1"}),
                },
            },
            "pcr": {"PCR1": reader("pcr_status", {"pcr_name": "PCR1"})},
        }
    raise ValueError(f"不支持的传感器卡片 {tool_name}")


# ── JSON Schema dropdown helpers ─────────────────────────────────────────────

def _str_select(options: list[str | tuple[str, str]], description: str, *, default: str | None = None) -> dict:
    """Build a JSON Schema string dropdown (enum, plus oneOf when labels differ from values)."""
    pairs = [(o, o) if isinstance(o, str) else o for o in options]
    prop: dict = {
        "type": "string",
        "enum": [value for value, _ in pairs],
        "description": description,
    }
    if any(value != title for value, title in pairs):
        prop["oneOf"] = [{"const": value, "title": title} for value, title in pairs]
    if default is not None:
        prop["default"] = default
    return prop


def _bool_select(
    default: bool,
    description: str,
    *,
    true_title: str = "true",
    false_title: str = "false",
) -> dict:
    """Build a JSON Schema boolean dropdown whose first option matches the safe default."""
    ordered = [(True, true_title), (False, false_title)] if default else [(False, false_title), (True, true_title)]
    prop: dict = {
        "type": "boolean",
        "enum": [value for value, _ in ordered],
        "default": default,
        "description": description,
    }
    if true_title != "true" or false_title != "false":
        prop["oneOf"] = [{"const": value, "title": title} for value, title in ordered]
    return prop


_LANE_OPTIONS = ["Lane1", "Lane2", "Lane3", "Lane4"]
_POS_OPTIONS = ["POS1", "POS2", "POS3", "POS4"]
_AREA_OPTIONS = ["Deck", "Stack"]
_LANE_OR_STACK_OPTIONS = [
    *_LANE_OPTIONS,
    "Stack1",
    "Stack2",
    "Stack3",
    "Stack4",
    "Stack5",
]
_POS_OR_LEVEL_OPTIONS = [
    *_POS_OPTIONS,
    "L1",
    "L2",
    "L3",
    "L4",
    "L5",
]
_STACK_TYPE_OPTIONS: list[str | tuple[str, str]] = [
    ("", "None (Deck)"),
    "stack type d",
    "stack type e",
    "stack type f",
]
_TEMP_MODULE_OPTIONS = ["TempControl1", "TempControl2", "TempControl3", "TempControl4"]
_SHAKER_MODULE_OPTIONS = ["HeatShaker1", "HeatShaker2"]
_DIALOG_SELECTION_OPTIONS: list[str | tuple[str, str]] = [
    ("5", "5 - Ok (confirm)"),
    ("1", "1 - Ignore"),
    ("2", "2 - Retry"),
    ("4", "4 - TimeOut"),
    ("3", "3 - Stop (abort running protocol)"),
]
_CHANNEL_NO_OPTIONS: list[str | tuple[str, str]] = [
    ("0", "0 - All / Default"),
    *[(str(i), f"{i} - Channel {i}") for i in range(1, 9)],
]
_SHAKER_DIRECTION_OPTIONS: list[str | tuple[str, str]] = [
    ("1", "1 - Counterclockwise"),
    ("2", "2 - Clockwise"),
    ("3", "3 - RightUp"),
    ("4", "4 - RightDown"),
    ("5", "5 - UpDown"),
    ("6", "6 - LeftRight"),
]


_OPT_AUTO_BOOL_OPTIONS: list[str | tuple[str, str]] = [
    ("", "Auto (enable when setpoint provided)"),
    ("true", "true"),
    ("false", "false"),
]

_SYSTEM_LIFECYCLE_ACTIONS: dict[str, tuple[list[str], list[str], str]] = {
    "info": ([], [], "Return card status and mode summary"),
    "start": ([], [], "Enable this card"),
    "stop": ([], [], "Disable this card"),
}


def build_shared_config_schema() -> dict:
    """Shared connection and mode configSchema exposed exclusively on the device card for all 11 cards."""
    return {
        "type": "object",
        "properties": {
            "isw_url": {
                "type": "string",
                "title": "ISW Server URL",
                "scope": "shared",
                "description": (
                    "PrepALL P8 IController ISW HTTP address (e.g. http://192.168.1.10:10090). "
                    "Shared across all 11 PrepALL cards; leave empty if injected via PREPALL_ISW_URL."
                ),
            },
            "mode": {
                "type": "string",
                "title": "Operating Mode",
                "scope": "shared",
                "enum": ["live_readonly", "live"],
                "oneOf": [
                    {"const": "live_readonly", "title": "Read-only (live_readonly)"},
                    {"const": "live", "title": "Live write control (live)"},
                ],
                "default": "live_readonly",
                "description": (
                    "Default live_readonly blocks all writes. Switch to live only after P8 on-site verification; "
                    "leave unset to keep PREPALL_MODE."
                ),
            },
        },
    }


def _build_action_schema(
    actions: dict,
    properties: dict,
    *,
    readonly_actions: set[str] | tuple[str, ...] = (),
) -> dict:
    """Wrap common.vendor_runtime.action_schema with lifecycle actions, per-action required, and readOnly flags."""
    all_actions = {**_SYSTEM_LIFECYCLE_ACTIONS, **actions}
    base_actions = {name: (spec[0], spec[2]) for name, spec in all_actions.items()}
    schema = action_schema(base_actions, properties)
    readonly_set = set(readonly_actions) | {"info"}
    for name, (_, req, _) in all_actions.items():
        entry = schema["x-action-params"][name]
        entry["required"] = list(req)
        if name in readonly_set:
            entry["readOnly"] = True
    return schema


CARD_SPECS: dict[str, dict] = {
    "safety_interlock": {
        "kind": "sensor",
        "label": "Safety interlock sensor (emergency stop, sliding door, flip door)",
        "actions": {},
        "properties": {},
        "async_actions": [],
    },
    "device_status": {
        "kind": "sensor",
        "label": "Instrument runtime status sensor (status code, initialization, module modes/positions, sample flux)",
        "actions": {},
        "properties": {},
        "async_actions": [],
    },
    "worktable_state": {
        "kind": "sensor",
        "label": "Worktable live state sensor (workstations, current workstation, loaded labware)",
        "actions": {},
        "properties": {},
        "async_actions": [],
    },
    "labware_catalog": {
        "kind": "sensor",
        "label": "Labware and liquid-class catalog sensor (labware definitions, tip infos, liquid classes)",
        "actions": {},
        "properties": {},
        "async_actions": [],
    },
    "pipette_sensors": {
        "kind": "sensor",
        "label": "Pipette hardware sensor (all-channel tip presence and channel temperatures)",
        "actions": {},
        "properties": {},
        "async_actions": [],
    },
    "module_telemetry": {
        "kind": "sensor",
        "label": "Optional module telemetry sensor (TempControl1, HeatShaker1, PCR1)",
        "actions": {},
        "properties": {},
        "async_actions": [],
    },
    "device": {
        "kind": "actuator",
        "label": "Instrument lifecycle and safety control",
        "actions": {
            "initialize": ([], [], "Initialize instrument and read back status (ACP async; short-circuits if already initialized)"),
            "home_all": ([], [], "Home all motor axes (ACP async)"),
            "move_robot_to_safe": ([], [], "Move pipette robotic arm to safe position (ACP async)"),
            "move_claw_to_safe": ([], [], "Move gripper claw to safe position (ACP async)"),
            "initialize_data": ([], [], "Clear residual deck, sample, and tip state from previous runs (ACP async)"),
            "stop_all_device": ([], [], "Emergency stop all hardware (bypasses ACP barrier via on_interrupt_motion; not fired on chat barge-in)"),
            "resolve_dialog": (["dialog_id", "user_selection", "user_content"], ["user_selection"], "Respond to a blocking dialog (status 700); note 3 - Stop aborts the active protocol"),
        },
        "properties": {
            "dialog_id": {"type": "string", "description": "Blocking dialog ID; leave empty to match all pending commands"},
            "user_selection": _str_select(_DIALOG_SELECTION_OPTIONS, "Dialog response action (defaults to 5 - Ok; selecting 3 - Stop aborts the active protocol)", default="5"),
            "user_content": {"type": "string", "description": "Optional callback payload text"},
        },
        "async_actions": ["initialize", "home_all", "move_robot_to_safe", "move_claw_to_safe", "initialize_data"],
        "hooks": {
            "on_interrupt_motion": {"action": "stop_all_device", "params": {}},
        },
    },
    "worktable": {
        "kind": "actuator",
        "label": "Workstation and deck management",
        "readonly_actions": ["compatible_locations"],
        "actions": {
            "compatible_locations": (["alias"], ["alias"], "Query all compatible deck/stack locations for a labware alias (read-only)"),
            "switch_workstation": (["name", "sync_calibrator"], ["name"], "Switch to a saved workstation configuration and read back confirmation (ACP async; sync_calibrator defaults to false)"),
            "load_deck": (["deck_json"], ["deck_json"], "Load deck layout from JSON content (POST /v1/DeckApi/LoadDeck, ACP async)"),
            # JSON Schema cannot express either-or required; runtime requires deck_json_path or run_project_name.
            "load_deck_by_path": (["user_name", "deck_json_path", "run_project_name", "run_project_type"], [], "Load deck file from instrument path or project name (ACP async; requires at least one of deck_json_path or run_project_name)"),
            "reset_deck": ([], [], "Unload current deck and restore initial instrument layout (ACP async)"),
        },
        "properties": {
            "alias": {"type": "string", "description": "Labware alias from Deck.json (inspect worktable_state sensor first)"},
            "name": {"type": "string", "description": "Saved workstation configuration name (e.g. Config1; inspect worktable_state sensor first)"},
            "sync_calibrator": _bool_select(False, "Whether to synchronize calibration/position-learning data when switching workstation (default false; confirm direction on site)"),
            "deck_json": {"type": "string", "description": "Full Deck.json JSON string containing Labwares"},
            "user_name": {"type": "string", "default": "admin", "description": "Instrument-side user name (default admin)"},
            "deck_json_path": {"type": "string", "description": "Deck JSON filename under Custom/Deck (including .json); optional when run_project_name is set"},
            "run_project_name": {"type": "string", "description": "Project folder name; when non-empty, loads that project's Deck.json"},
            "run_project_type": _str_select(
                [("", "None (use deck_json_path)"), ("LhsLibrary", "LhsLibrary (Standard)"), ("LhsWDDebug", "LhsWDDebug (Debug)")],
                "Project library type when loading by run_project_name",
                default="",
            ),
        },
        "async_actions": ["switch_workstation", "load_deck", "load_deck_by_path", "reset_deck"],
    },
    "pipette": {
        "kind": "actuator",
        "label": "8-channel single-step pipetting",
        "readonly_actions": ["tip_status", "channel_temp"],
        "actions": {
            "tip_status": (["channel_no"], ["channel_no"], "Query tip presence for channel 0-8 (0 = all/default; read-only)"),
            "channel_temp": (["channels"], [], "Query pipette channel temperatures (comma-separated 1-8; empty = all 8; read-only)"),
            "load_tip": (["lane", "pos", "labware", "start_well", "wells", "is_auto_step", "channel"], ["lane", "pos", "labware", "start_well", "channel"], "Load tips on selected channels (ACP async)"),
            "unload_tip": (["is_return", "lane", "pos", "labware", "start_well", "wells", "channel"], ["lane", "pos", "labware", "start_well", "channel"], "Unload tips from selected channels (ACP async)"),
            "aspirate": (
                [
                    "lane", "pos", "labware", "start_well", "wells", "is_auto_step", "channel",
                    "volume", "liquid_class", "tip_type", "pre_air_volume", "height", "rate",
                    "delay", "post_air_volume", "offset_x", "offset_y", "tip_touch_times",
                    "tip_touch_height", "tip_touch_offset", "is_in_run", "pos_well",
                ],
                ["lane", "pos", "labware", "start_well", "channel", "volume", "liquid_class", "tip_type"],
                "Single-step aspirate on selected channels (ACP async)",
            ),
            "dispense": (
                [
                    "lane", "pos", "labware", "start_well", "wells", "is_auto_step", "channel",
                    "dispense_mode", "volume", "liquid_class", "tip_type", "height", "rate",
                    "delay", "offset_x", "offset_y", "tip_touch_times", "tip_touch_height",
                    "tip_touch_offset", "is_in_run", "pos_well",
                ],
                ["lane", "pos", "labware", "start_well", "channel", "dispense_mode", "volume", "liquid_class", "tip_type"],
                "Single-step dispense on selected channels (ACP async; pass volume > 0 for volume mode or volume=0 for empty mode)",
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
                "Single-step mix on selected channels (ACP async)",
            ),
            "goto": (["target", "lane", "grid_or_pos", "is_robot", "is_goto_tool"], ["target"], "Move pipette or robotic arm to Home or a deck position (ACP async)"),
        },
        "properties": {
            "channel_no": _str_select(_CHANNEL_NO_OPTIONS, "Pipette channel number for tip presence query (0-8; 0 = all/default)", default="0"),
            "channels": {"type": "string", "default": "1,2,3,4,5,6,7,8", "description": "Comma-separated channel numbers (1-8) for temperature query; empty queries all 8"},
            "lane": _str_select(_LANE_OPTIONS, "Deck lane (Lane1-Lane4)", default="Lane1"),
            "pos": _str_select(_POS_OPTIONS, "Deck position (POS1-POS4)", default="POS1"),
            "labware": {"type": "string", "description": "Labware UUID (LabwareId) or alias from worktable_state sensor"},
            "start_well": {"type": "string", "description": "Starting well (e.g. A1 or 1); overridden when wells is non-empty"},
            "wells": {"type": "string", "description": "Comma-separated well list (e.g. 1,2,3,4), matching channel count; takes precedence over start_well"},
            "is_auto_step": _bool_select(True, "Auto-step across wells per channel when only start_well is provided (default true)"),
            "channel": {"type": "string", "default": "1", "description": "Comma-separated active pipette channels (1-8, e.g. 1 or 1,2,3,4,5,6,7,8)"},
            "is_return": _bool_select(False, "Return tips to original tip rack on unload (default false = eject to waste)"),
            "volume": {"type": "number", "minimum": 0, "description": "Liquid volume in uL (>0 for aspirate, mix, and volume dispense; 0 allowed for empty dispense)"},
            "dispense_mode": _str_select(["volume", "empty"], "Dispense mode (volume or empty)", default="volume"),
            "liquid_class": {"type": "string", "description": "Liquid class UUID from labware_catalog sensor"},
            "tip_type": {"type": "string", "description": "Tip type UUID or alias from labware_catalog sensor"},
            "pre_air_volume": {"type": "number", "minimum": 0, "description": "Pre-aspirate air volume in uL (>= 0, default 0)"},
            "post_air_volume": {"type": "number", "minimum": 0, "maximum": 1032, "description": "Post-aspirate air volume in uL (0-1032, default 0)"},
            "height": {"type": "number", "description": "Z-axis aspirate/dispense height in mm (default 0)"},
            "rate": {"type": "integer", "minimum": 1, "description": "Aspirate/dispense rate (positive integer, default 100)"},
            "delay": {"type": "number", "minimum": 0, "description": "Post-aspirate/dispense delay in seconds (>= 0, default 0)"},
            "offset_x": {"type": "number", "description": "Well X-axis offset in mm (default 0)"},
            "offset_y": {"type": "number", "description": "Well Y-axis offset in mm (default 0)"},
            "tip_touch_times": {"type": "integer", "minimum": 0, "description": "Tip touch-off count (>= 0, default 0)"},
            "tip_touch_height": {"type": "number", "description": "Tip touch-off height in mm (default 0)"},
            "tip_touch_offset": {"type": "number", "description": "Tip touch-off lateral offset in mm (default 0)"},
            "is_in_run": _bool_select(True, "Execute in run-state context (default true)"),
            "pos_well": {"type": "string", "description": "Optional positional well identifier"},
            "mix_times": {"type": "integer", "minimum": 1, "description": "Number of mix cycles (integer >= 1)"},
            "aspirate_height": {"type": "number", "description": "Mix aspirate height in mm (default 0)"},
            "dispense_height": {"type": "number", "description": "Mix dispense height in mm (default 0)"},
            "empty_height": {"type": "number", "description": "Mix empty height in mm (default 0)"},
            "aspirate_rate": {"type": "integer", "minimum": 1, "description": "Mix aspirate speed in uL/s (default 100)"},
            "dispense_rate": {"type": "number", "exclusiveMinimum": 0, "description": "Mix dispense speed in uL/s (default 100)"},
            "empty_rate": {"type": "number", "exclusiveMinimum": 0, "description": "Mix empty speed in uL/s (default 100)"},
            "delay_after_aspirate": {"type": "number", "minimum": 0, "description": "Delay after mix aspirate in seconds (>= 0, default 0)"},
            "delay_after_dispense": {"type": "number", "minimum": 0, "description": "Delay after mix dispense in seconds (>= 0, default 0)"},
            "delay_after_empty": {"type": "number", "minimum": 0, "description": "Delay after mix empty in seconds (>= 0, default 0)"},
            "delay_after_loop": {"type": "number", "minimum": 0, "description": "Delay after each mix loop in seconds (>= 0, default 0)"},
            "target": _str_select(["Home", "Position"], "Target type (Position requires lane and grid_or_pos)", default="Home"),
            "grid_or_pos": _str_select(
                [("", "None (Home)"), *_POS_OPTIONS, ("1", "1 (Deck A Grid 1)"), ("2", "2 (Deck A Grid 2)"), ("3", "3 (Deck A Grid 3)"), ("4", "4 (Deck A Grid 4)"), ("5", "5 (Deck A Grid 5)")],
                "Target grid or deck position (required when target=Position; POS1-POS4 for BCD deck, 1-5 for A deck)",
                default="",
            ),
            "is_robot": _bool_select(False, "Move gripper robotic arm instead of pipette head (default false)"),
            "is_goto_tool": _bool_select(False, "Move to tool position (default false)"),
        },
        "async_actions": ["load_tip", "unload_tip", "aspirate", "dispense", "mix", "goto"],
    },
    "labware": {
        "kind": "actuator",
        "label": "Gripper labware transfer",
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
                "Transfer labware from source location to target location (ACP async)",
            ),
            "pickup": (["area", "lane_or_stack", "pos_or_level", "stack_type", "labware"], ["area", "lane_or_stack", "pos_or_level", "labware"], "Pick up labware from a deck or stack position (ACP async)"),
            "putdown": (["area", "lane_or_stack", "pos_or_level", "stack_type", "labware"], ["area", "lane_or_stack", "pos_or_level", "labware"], "Put down held labware at a deck or stack position (ACP async)"),
        },
        "properties": {
            "source_area": _str_select(_AREA_OPTIONS, "Source area (Deck or Stack)", default="Deck"),
            "source_lane_or_stack": _str_select(_LANE_OR_STACK_OPTIONS, "Source lane (Lane1-4) or stack (Stack1-5)", default="Lane1"),
            "source_pos_or_level": _str_select(_POS_OR_LEVEL_OPTIONS, "Source deck position (POS1-4) or stack level (L1-L5)", default="POS1"),
            "source_stack_type": _str_select(_STACK_TYPE_OPTIONS, "Source stack carrier type (required when source_area=Stack; empty for Deck)", default=""),
            "target_area": _str_select(_AREA_OPTIONS, "Target area (Deck or Stack)", default="Deck"),
            "target_lane_or_stack": _str_select(_LANE_OR_STACK_OPTIONS, "Target lane (Lane1-4) or stack (Stack1-5)", default="Lane2"),
            "target_pos_or_level": _str_select(_POS_OR_LEVEL_OPTIONS, "Target deck position (POS1-4) or stack level (L1-L5)", default="POS1"),
            "target_stack_type": _str_select(_STACK_TYPE_OPTIONS, "Target stack carrier type (required when target_area=Stack; empty for Deck)", default=""),
            "labware": {"type": "string", "description": "Source labware UUID (LabwareId from worktable_state sensor)"},
            "target_labware": {"type": "string", "description": "Target labware UUID (defaults to labware when empty)"},
            "area": _str_select(_AREA_OPTIONS, "Operation area (Deck or Stack)", default="Deck"),
            "lane_or_stack": _str_select(_LANE_OR_STACK_OPTIONS, "Lane (Lane1-4) or stack (Stack1-5)", default="Lane1"),
            "pos_or_level": _str_select(_POS_OR_LEVEL_OPTIONS, "Deck position (POS1-4) or stack level (L1-L5)", default="POS1"),
            "stack_type": _str_select(_STACK_TYPE_OPTIONS, "Stack carrier type (required when area=Stack; empty for Deck)", default=""),
        },
        "async_actions": ["transfer", "pickup", "putdown"],
    },
    "modules": {
        "kind": "actuator",
        "label": "Barcode scanner, temperature, heater-shaker, and PCR modules",
        "readonly_actions": ["temp_query", "heater_shaker_query", "heater_shaker_running", "pcr_methods", "pcr_status"],
        "actions": {
            "temp_query": (["temp_module"], ["temp_module"], "Query current temperature of a temperature control module (read-only)"),
            "heater_shaker_query": (["shaker_module"], ["shaker_module"], "Query current temperature of a heater-shaker module (read-only)"),
            "heater_shaker_running": (["shaker_module"], ["shaker_module"], "Query whether a heater-shaker module is running (read-only)"),
            "pcr_methods": (["pcr_name"], ["pcr_name"], "List available PCR methods for a PCR module (read-only)"),
            "pcr_status": (["pcr_name"], ["pcr_name"], "Query PCR module status, temperature, and elapsed time (read-only)"),
            "scan": (["area", "lane_or_stack", "pos_or_level", "stack_type", "labware", "is_verify", "verify_params"], ["area", "lane_or_stack", "pos_or_level", "labware"], "Scan labware barcode with robotic arm scanner (ACP async; returns Bacode)"),
            "stop_scan": (["scanner_name"], [], "Stop barcode scanner (RobotScaner or TubeScaner)"),
            "temp_set": (["temp_module", "temp", "duration"], ["temp_module", "temp"], "Set temperature module target (4-105 C) and duration (ACP async)"),
            "temp_stop": (["temp_module"], ["temp_module"], "Stop specified temperature module"),
            "heater_shaker_set": (
                ["shaker_module", "is_set_heater", "temp", "temp_duration", "is_set_shaker", "direction", "speed", "shaker_duration"],
                ["shaker_module"],
                "Configure heater-shaker temperature and/or shaking (ACP async; omitted toggles default to true only when temp/speed is supplied, at least one axis required)",
            ),
            "heater_shaker_stop": (["shaker_module", "is_stop_temp", "is_stop_shaker"], ["shaker_module"], "Stop heating and/or shaking on a heater-shaker module"),
            "pcr_door": (["pcr_name", "open"], ["pcr_name", "open"], "Open or close PCR module door (ACP async)"),
            "pcr_run": (["pcr_name", "method_name"], ["pcr_name", "method_name"], "Start specified PCR program method (ACP async)"),
            "pcr_stop": (["pcr_name", "method_name"], ["pcr_name"], "Stop PCR program (provide method_name for Pcr/StopMethod without opening door; omit method_name for Pcr/Stop to stop and open door)"),
        },
        "properties": {
            "area": _str_select(_AREA_OPTIONS, "Scan area (Deck or Stack)", default="Deck"),
            "lane_or_stack": _str_select(_LANE_OR_STACK_OPTIONS, "Scan lane (Lane1-4) or stack (Stack1-5)", default="Lane4"),
            "pos_or_level": _str_select(_POS_OR_LEVEL_OPTIONS, "Scan deck position (POS1-4) or stack level (L1-L5)", default="POS1"),
            "stack_type": _str_select(_STACK_TYPE_OPTIONS, "Stack carrier type (required when area=Stack; empty for Deck)", default=""),
            "labware": {"type": "string", "description": "Labware UUID (LabwareId) to scan"},
            "is_verify": _bool_select(False, "Enable barcode verification (default false)"),
            "verify_params": {"type": "string", "description": "Barcode verification rule parameters (used when is_verify=true)"},
            "scanner_name": _str_select(["RobotScaner", "TubeScaner"], "Scanner device to stop", default="RobotScaner"),
            "temp_module": _str_select(_TEMP_MODULE_OPTIONS, "Temperature control module name (TempControl1-4)", default="TempControl1"),
            "shaker_module": _str_select(_SHAKER_MODULE_OPTIONS, "Heater-shaker module name (HeatShaker1-2)", default="HeatShaker1"),
            "temp": {"type": "number", "minimum": 4, "maximum": 105, "description": "Target temperature in degrees Celsius (4-105; required when is_set_heater=true)"},
            "duration": {"type": "number", "minimum": 0, "default": 0, "description": "Temperature hold duration in seconds (>= 0; 0 = continuous)"},
            "is_set_heater": _str_select(_OPT_AUTO_BOOL_OPTIONS, "Enable heating (Auto enables when temp is provided; at least one axis required)", default=""),
            "temp_duration": {"type": "number", "minimum": 0, "default": 0, "description": "Heating duration in seconds (>= 0)"},
            "is_set_shaker": _str_select(_OPT_AUTO_BOOL_OPTIONS, "Enable shaking (Auto enables when speed is provided; at least one axis required)", default=""),
            "direction": _str_select(_SHAKER_DIRECTION_OPTIONS, "Shaking motion direction (1-6)", default="1"),
            "speed": {"type": "integer", "minimum": 100, "maximum": 2000, "description": "Shaking speed in rpm (100-2000, e.g. 1200; required when is_set_shaker=true)"},
            "shaker_duration": {"type": "number", "minimum": 0, "default": 0, "description": "Shaking duration in seconds (>= 0)"},
            "is_stop_temp": _bool_select(True, "Stop heating (default true)"),
            "is_stop_shaker": _bool_select(True, "Stop shaking (default true)"),
            "pcr_name": {"type": "string", "default": "PCR1", "description": "PCR module name from PcrConfig.json (default PCR1)"},
            "open": _bool_select(True, "PCR door target state", true_title="Open (true)", false_title="Close (false)"),
            "method_name": {"type": "string", "description": "PCR method name (query via modules.pcr_methods; for pcr_stop, omit to stop and open door)"},
        },
        "async_actions": ["scan", "temp_set", "heater_shaker_set", "pcr_door", "pcr_run"],
    },
}
