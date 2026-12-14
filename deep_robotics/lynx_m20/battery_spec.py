"""山猫 M20 电池卡纯函数层。

数据来源：basic_server ``Type=1002 Cmd=5``（native_device_status）的双电池字段。
参考上游 as2w PR #574 的功率/续航思路；本模块不 import rclpy、不发命令，
可在开发机直接单测。

字段与单位的确定性说明（重要，真机需确认）：
- 现有 Driver 只写了"双电池"，没记录 1002/5 的 Items 键名；供应商《山猫 M20
  开发指南》无本地副本。本模块用**候选键名表**解析，并在 payload 里输出
  ``unmapped_fields``，真机联调时按实际返回补候选键即可，不改插件层。
- 单位换算依据仓库固定的官方 deep-robotics-msg ``BatteryDataValue.msg``：
  voltage = 10 mV、current = 10 mA、capacity = 10 mAh；温度按摄氏度读取。
  电流符号按 as2w 惯例（放电为负）计算放电功率；若真机符号相反，改
  ``DISCHARGE_CURRENT_SIGN`` 即可。
- M20 的额定电池能量（Wh）供应商文档未给出，**不编造**：只有 config.yaml
  显式配置 ``capacity_wh`` 后才输出剩余续航估算，否则该字段为 None。
"""

from __future__ import annotations

from collections import deque


DISCHARGE_CURRENT_SIGN = -1.0  # 放电时电流为负，与 as2w BMS 一致

# 电池条目容器的候选键（命中即取，最多两块电池）
BATTERY_CONTAINER_KEYS = (
    "Battery", "battery", "Batteries", "batteries",
    "BatteryData", "battery_data", "BatteryInfo", "battery_info",
    "Battery1", "Battery2", "battery1", "battery2", "bat1", "bat2",
)

FIELD_CANDIDATES = {
    "soc": ("SOC", "soc", "Soc", "battery_level", "BatteryLevel", "remaining_percent"),
    "voltage_raw": ("voltage", "Voltage", "bmsvoltage", "BmsVoltage", "pack_voltage", "PackVoltage"),
    "current_raw": ("current", "Current", "bmscurrent", "BmsCurrent"),
    "temperature": ("battery_temperature", "BatteryTemperature", "temperature", "Temperature", "temp", "Temp"),
    "soh": ("SOH", "soh", "Soh", "health"),
    "cycles": ("cycles", "Cycles", "cycle", "Cycle"),
    "remaining_capacity": ("remaining_capacity", "RemainingCapacity"),
    "nominal_capacity": ("nominal_capacity", "NominalCapacity"),
    "cell_voltages": ("cell_vol", "CellVolt", "cell_volages", "CellVoltages", "cells"),
}

VOLTAGE_RAW_TO_V = 0.01   # 10 mV
CURRENT_RAW_TO_A = 0.01   # 10 mA
CAPACITY_RAW_TO_AH = 0.01  # 10 mAh


def finite_number(value):
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if number != number or number in (float("inf"), float("-inf")):
        return None
    return number


def extract_items(payload):
    """从 native 响应（或裸 Items dict）里取出 Items。"""
    if not isinstance(payload, dict):
        return {}
    body = payload.get("PatrolDevice")
    if isinstance(body, dict):
        items = body.get("Items")
        if isinstance(items, dict):
            return items
    items = payload.get("Items")
    return dict(items) if isinstance(items, dict) else dict(payload)


def find_battery_records(items):
    """从 Items 里找出最多两块电池；找不到返回空列表。"""
    if not isinstance(items, dict):
        return []
    for key in ("Battery", "battery", "Batteries", "batteries", "BatteryData", "battery_data"):
        value = items.get(key)
        if isinstance(value, (list, tuple)):
            records = [item for item in value[:2] if isinstance(item, dict)]
            if records:
                return records
        if isinstance(value, dict):
            nested = value.get("data")
            if isinstance(nested, (list, tuple)):
                return [item for item in nested[:2] if isinstance(item, dict)]
            return [value]
    records = []
    for key in ("Battery1", "battery1", "bat1", "Battery2", "battery2", "bat2"):
        value = items.get(key)
        if isinstance(value, dict):
            records.append(value)
            if len(records) == 2:
                break
    return records


def _pick(record, field):
    for key in FIELD_CANDIDATES[field]:
        if key in record:
            return record[key]
    return None


def _first_numbers(value, limit=12):
    if not isinstance(value, (list, tuple)):
        return []
    result = []
    for item in value[:limit]:
        number = finite_number(item)
        if number is not None:
            result.append(number)
    return result


def parse_battery(record):
    """把单块电池原始记录解析成单位统一的字段 + 未映射字段计数。"""
    if not isinstance(record, dict):
        return {}
    voltage_raw = finite_number(_pick(record, "voltage_raw"))
    current_raw = finite_number(_pick(record, "current_raw"))
    temperature = finite_number(_pick(record, "temperature"))
    soc = finite_number(_pick(record, "soc"))
    soh = finite_number(_pick(record, "soh"))
    cycles = finite_number(_pick(record, "cycles"))
    remaining_raw = finite_number(_pick(record, "remaining_capacity"))
    nominal_raw = finite_number(_pick(record, "nominal_capacity"))

    if soc is not None and not 0 <= soc <= 100:
        soc = None
    if soh is not None and not 0 < soh <= 100:
        soh = None
    # remaining_capacity / nominal_capacity 是「当前电量 / 标称容量」，这个比例
    # 反映的是 SOC（还剩百分之几），不是 SOH（电池衰减到标称的百分之几）。
    # 拿它兜底 SOH，等于把「电量剩八成」标成「健康度八成」，是把一个正常放电的
    # 电池报成报废。SOH 只能来自消息里显式给的字段，否则如实为 null。
    if soc is None and remaining_raw is not None and nominal_raw and nominal_raw > 0:
        ratio = remaining_raw / nominal_raw * 100
        soc = ratio if 0 <= ratio <= 100 else None

    cell_voltages = _first_numbers(_pick(record, "cell_voltages"))
    # 有些实现把电池温度放成列表；取第一个有效值作为主温度。
    if temperature is None and isinstance(_pick(record, "temperature"), (list, tuple)):
        temperatures = _first_numbers(_pick(record, "temperature"), limit=1)
        temperature = temperatures[0] if temperatures else None

    voltage_v = voltage_raw * VOLTAGE_RAW_TO_V if voltage_raw is not None else None
    current_a = current_raw * CURRENT_RAW_TO_A if current_raw is not None else None

    mapped = sum(value is not None for value in (
        soc, voltage_raw, current_raw, temperature, soh, cycles,
    ))
    return {
        "soc": soc,
        "voltage_v": voltage_v,
        "current_a": current_a,
        "temperature_c": temperature,
        "soh": soh,
        "cycles": cycles,
        "cell_voltages": cell_voltages,
        "unmapped_fields": 6 - mapped,
    }


def validate_pack_voltage(voltage_v, cell_voltages, *, min_v=None, max_v=None, tolerance_mv=500.0):
    """包电压校验：区间 + 与电芯电压之和交叉比对（PR #574 思路）。"""
    voltage = finite_number(voltage_v)
    if voltage is None or voltage <= 0:
        return None
    if min_v is not None and voltage < min_v:
        return None
    if max_v is not None and voltage > max_v:
        return None
    if len(cell_voltages) >= 2:
        cell_sum = sum(cell_voltages)
        if cell_sum <= 0 or abs(cell_sum - voltage * 1000) > tolerance_mv:
            return None
    return voltage


class BatteryPower:
    """放电功率、累计能量、固定窗口平均功率与剩余续航（PR #574 思路）。"""

    WINDOW_S = 180.0
    # 默认积分步长上限。轮询周期是可配的（0.2–5 s），必须由调用方按实际周期覆盖：
    # 用固定 0.25 s 去卡 1 Hz 的采样，等于每次轮询都判成「断流」而把能量清零。
    MAX_GAP_S = 0.25
    STEP_S = 0.1
    STALE_S = 1.0

    def __init__(self, *, capacity_wh=None, max_gap_s=None):
        self.capacity_wh = finite_number(capacity_wh)
        if self.capacity_wh is not None and self.capacity_wh <= 0:
            raise ValueError("capacity_wh must be positive")
        self.max_gap_s = self.MAX_GAP_S
        if max_gap_s is not None:
            self.max_gap_s = finite_number(max_gap_s)
            if self.max_gap_s is None or self.max_gap_s <= 0:
                raise ValueError("max_gap_s must be positive")
        self.energy_wh = 0.0
        self._last = None  # (monotonic s, power W or None)
        self._window = deque()

    def update(self, voltage_v, current_a, soc, now):
        voltage = finite_number(voltage_v)
        current = finite_number(current_a)
        power = (
            voltage * max(0.0, DISCHARGE_CURRENT_SIGN * current)
            if voltage is not None and current is not None else None
        )
        last, self._last = self._last, (now, power)
        # 只有连续两次都是放电才积分；充电/空闲/无效样本不能混入放电能量。
        joined = (
            last is not None and power is not None and last[1] is not None
            and power > 0 and last[1] > 0 and 0 < now - last[0] <= self.max_gap_s
        )
        if joined:
            self.energy_wh += (last[1] + power) * (now - last[0]) / 7200
        if not (joined and power and last[1]):
            self._window.clear()
        if power and (not self._window or now - self._window[-1][0] >= self.STEP_S):
            self._window.append((now, self.energy_wh))
        while len(self._window) > 1 and self._window[1][0] <= now - self.WINDOW_S:
            self._window.popleft()
        duration = now - self._window[0][0] if self._window else 0.0
        average = (self.energy_wh - self._window[0][1]) * 3600 / duration if duration else None
        runtime = None
        if (duration >= self.WINDOW_S and average is not None and average >= 1.0
                and soc is not None and 0 <= soc <= 100 and self.capacity_wh):
            runtime = self.capacity_wh * soc / 100 / average * 60
        return {
            "voltage_v": voltage,
            "power_w": power,
            "fresh": power is not None,
            "average_power_duration_s": round(min(duration, self.WINDOW_S), 2),
            "average_power_w_180s": average,
            "discharged_energy_wh": self.energy_wh,
            "remaining_runtime_minutes": runtime,
        }

    def stale(self):
        """超时未收到数据：清掉派生值，保留累计能量。"""
        self._last = None
        self._window.clear()
        return {
            "voltage_v": None,
            "power_w": None,
            "fresh": False,
            "average_power_duration_s": 0.0,
            "average_power_w_180s": None,
            "discharged_energy_wh": self.energy_wh,
            "remaining_runtime_minutes": None,
        }


def aggregate_inputs(records):
    """双电池聚合：电压/电流求和，SOC 取最小值（保守），供功率与续航计算。"""
    parsed = [parse_battery(record) for record in records]
    voltages = [item.get("voltage_v") for item in parsed]
    currents = [item.get("current_a") for item in parsed]
    socs = [item.get("soc") for item in parsed]
    voltage = sum(voltages) if voltages and None not in voltages else None
    current = sum(currents) if currents and None not in currents else None
    soc = min(socs) if socs and None not in socs else None
    return voltage, current, soc


def build_battery_payload(records, derived, *, min_v=None, max_v=None):
    """把双电池字段与功率派生结果拼成全标量 payload。"""
    payload = {
        "battery_count": len(records),
        "ready": False,
    }
    for index in range(2):
        battery = parse_battery(records[index]) if index < len(records) else {}
        prefix = f"battery_{index + 1}"
        payload[f"{prefix}_soc"] = battery.get("soc")
        payload[f"{prefix}_voltage_v"] = battery.get("voltage_v")
        payload[f"{prefix}_current_a"] = battery.get("current_a")
        payload[f"{prefix}_temperature_c"] = battery.get("temperature_c")
        payload[f"{prefix}_soh"] = battery.get("soh")
        payload[f"{prefix}_cycles"] = battery.get("cycles")
        payload[f"{prefix}_unmapped_fields"] = battery.get("unmapped_fields", 0)

    voltages = [parse_battery(record).get("voltage_v") for record in records]
    cells = [cell for record in records for cell in parse_battery(record).get("cell_voltages", [])]
    pack_voltage = sum(voltages) if voltages and None not in voltages else None
    payload["pack_voltage_v"] = validate_pack_voltage(pack_voltage, cells, min_v=min_v, max_v=max_v)
    sohs = [payload[f"battery_{index + 1}_soh"] for index in range(len(records))]
    payload["soh_percent"] = sohs[0] if sohs and sohs[0] is not None else None
    payload.update(derived)
    payload["ready"] = all(
        payload[f"battery_{index + 1}_soc"] is not None
        and payload[f"battery_{index + 1}_voltage_v"] is not None
        for index in range(len(records))
    ) and payload["pack_voltage_v"] is not None
    return payload


def validate_poll_interval(value):
    if isinstance(value, bool):
        raise ValueError("poll_interval_s must be a number")
    try:
        interval = float(value)
    except (TypeError, ValueError):
        raise ValueError("poll_interval_s must be a number") from None
    if interval != interval or not 0.2 <= interval <= 5.0:
        raise ValueError("poll_interval_s must be in [0.2, 5.0]")
    return interval
