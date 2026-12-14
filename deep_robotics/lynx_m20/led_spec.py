#!/usr/bin/env python3
"""山猫 M20 灯光卡纯函数层。

只做状态映射与区间校验，不 import rclpy、不碰硬件。
原生命令 basic_server Type=1101 Cmd=2 只支持前后灯开关，不支持 RGB；
供应商开发指南 V1.1.8 未给出灯光颜色接口，因此本卡只暴露 on/off。
"""

from __future__ import annotations

LIGHT_COMMAND = (1101, 2)
CHANNELS = ("front", "rear")
# 原生回执里可能出现的错误字段名。设备没有统一的错误 schema，逐层按名字找。
ERROR_KEYS = ("ErrorCode", "ErrCode", "Error", "Code", "Result", "Ret")
OK_VALUES = (None, 0, "0", "ok", "OK")


def native_body(response):
    """剥掉 basic_server 的信封，拿到真正承载结果的载荷。

    ``BasicServerClient.request()`` 返回的是整包 ``{"PatrolDevice": {..., "Items": {...}}}``，
    错误码藏在 ``PatrolDevice.Items`` 里——只看顶层永远读不到。
    """
    if not isinstance(response, dict):
        return None
    body = response.get("PatrolDevice")
    return body if isinstance(body, dict) else response


def native_error(response):
    """按 Items → 载荷 → 整包 的顺序找错误码，取第一个出现的。"""
    body = native_body(response)
    if body is None:
        return None
    scopes = []
    items = body.get("Items")
    if isinstance(items, dict):
        scopes.append(items)
    scopes.append(body)
    if isinstance(response, dict) and response is not body:
        scopes.append(response)
    for scope in scopes:
        for key in ERROR_KEYS:
            if key in scope:
                return scope[key]
    return None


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
    """把原生响应收敛成扁平标量；失败时保留下发值，不假装成功。

    只输出错误码这一个标量，不把整包回执塞进 payload：这张卡的 ``topic_out`` 是
    ``data/json``，嵌套对象过不了渲染器的标量契约。
    """
    payload = {
        "state": "ready",
        "front": items["Front"],
        "rear": items["Back"],
    }
    if isinstance(response, dict):
        error = native_error(response)
        payload["ok"] = error in OK_VALUES
        payload["native_error_code"] = None if error is None else str(error)[:60]
        if not payload["ok"]:
            payload["error"] = str(error)[:180]
    else:
        payload["ok"] = None
        payload["native_error_code"] = None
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
            "stop": {"params": [], "description": "停卡回到 idle；不改灯的状态，关灯请 set front=false rear=false"},
            "set": {"params": ["front", "rear"], "description": "独立设置前后照明灯"},
            "info": {"params": [], "description": "查询当前下发状态"},
        },
    }
