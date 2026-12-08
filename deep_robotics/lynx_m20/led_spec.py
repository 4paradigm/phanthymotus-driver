#!/usr/bin/env python3
"""山猫 M20 灯光卡纯函数层。

只做状态映射与区间校验，不 import rclpy、不碰硬件。
原生命令 basic_server Type=1101 Cmd=2 只支持前后灯开关，不支持 RGB；
供应商开发指南 V1.1.8 未给出灯光颜色接口，因此本卡只暴露 on/off。
"""

from __future__ import annotations

LIGHT_COMMAND = (1101, 2)
CHANNELS = ("front", "rear")


def validate_switch(value, *, channel: str = "light") -> int:
    """把开关参数收敛成原生协议需要的 0/1；越界抛 ValueError，不 clamp。"""
    if isinstance(value, bool):
        return int(value)
    if isinstance(value, int) and not isinstance(value, bool):
        if value in (0, 1):
            return value
        raise ValueError(f"{channel} 必须是 0 或 1，收到 {value}")
    raise ValueError(f"{channel} 必须是 bool 或 0/1，收到 {value!r}")


def build_light_items(front, rear) -> dict:
    """构造 1101/2 的 Items；先校验两个通道再返回，避免半开半关的非法帧。"""
    front_value = validate_switch(front, channel="front")
    rear_value = validate_switch(rear, channel="rear")
    return {"Front": front_value, "Back": rear_value}


def build_led_payload(items: dict, response=None) -> dict:
    """把原生响应收敛成扁平标量；失败时保留下发值，不假装成功。"""
    payload = {
        "state": "ready",
        "front": items["Front"],
        "rear": items["Back"],
    }
    if isinstance(response, dict):
        payload["native_response"] = response
        error = response.get("ErrorCode", response.get("error"))
        payload["ok"] = error in (None, 0, "0", "ok")
        if not payload["ok"]:
            payload["error"] = str(error)[:180]
    else:
        payload["ok"] = None
    return payload


def input_schema() -> dict:
    """led 卡的 inputSchema：action + 两个必需布尔通道。"""
    return {
        "type": "object",
        "properties": {
            "action": {"type": "string", "enum": ["start", "stop", "set", "info"]},
            "front": {"type": "boolean", "description": "前照明灯开关"},
            "rear": {"type": "boolean", "description": "后照明灯开关"},
        },
        "required": ["action"],
        "x-resource": "lights",
        "x-action-params": {
            "start": {"params": [], "description": "灯光卡就绪"},
            "stop": {"params": [], "description": "关闭前后灯并回到 idle"},
            "set": {"params": ["front", "rear"], "description": "独立设置前后照明灯"},
            "info": {"params": [], "description": "查询当前下发状态"},
        },
    }
