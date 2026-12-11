"""Q1 LED card. Lifecycle operations never change the physical lights."""
import threading
import time

from common.vendor_runtime import action_schema, tool

SERVICE = "/aimdk_5Fmsgs/srv/LedStripCommand"
EFFECTS = {
    "green_flow": (1, "绿色流水"), "rainbow": (2, "彩虹"),
    "dancing": (3, "律动"), "twinkle": (4, "星光闪烁"),
    "tail_increase": (5, "尾部渐亮"), "tail_decrease": (6, "尾部渐暗"),
    "white_flow": (16, "白色填充"), "white_on": (17, "白色常亮"),
    "white_breath": (20, "白色呼吸"),
}
# One source of truth for the action set: the schema, the write gate and the
# dispatch guard are all derived from these two tables.
WRITE_ACTIONS = {
    "steady": (["r", "g", "b"], "自定义 RGB 常亮，单次下发。"),
    "breathe": (["r", "g", "b", "period_ms"], "自定义呼吸灯；周期参数为最亮到熄灭的时间，单位毫秒。"),
    "blink": (["r", "g", "b", "period_ms"],
              "自定义闪烁；周期参数为亮或灭各自保持的时间，完整循环为两倍，单位毫秒。"),
    "effect": (["effect"], "选择官方内置灯效，颜色和周期由固件决定。"),
    "off": ([], "单次请求关闭灯带；系统之后仍可能更改灯效。"),
}
CARD_ACTIONS = {
    "info": ([], "查询连接、告警互锁和最后一次请求；不是灯光实测状态，不改变灯效。"),
    "start": ([], "准备灯光服务，不下发灯效。"),
    "stop": ([], "停止灯光卡；不关灯、不恢复旧灯效。"),
}
ACTIONS = {**WRITE_ACTIONS, **CARD_ACTIONS}
# These are request/acknowledgement budgets, not lighting-effect durations.
REQUEST_TIMEOUT_S = 2.0
WORKER_TIMEOUT_S = 1.5

# BMS status bits (aimdk_msgs/hal/msg/Bms.msg) for the conditions the firmware
# shows on this same strip: LED_DISPLAY_FAULT, LED_DISPLAY_POWER_OFF and the two
# low-battery modes. Writing over one of those hides the warning from whoever is
# standing next to the robot, so a write is refused while one is active —
# including `off`. Charging, discharging, "full", the battery-key and the
# firmware-version bits are state rather than warnings and are deliberately
# absent. The samples come from the shared vendor link, not from another card.
FAULT_BITS = {
    1: "充电过流", 3: "放电过流", 4: "电池短路", 5: "电芯过压", 6: "电芯欠压",
    7: "总电压过压", 8: "总电压欠压", 10: "温感开路", 11: "放电温度过高",
    12: "充电温度过高", 13: "放电温度过低", 14: "充电温度过低", 15: "电芯压差超限",
    16: "MOSFET 禁止充电", 17: "MOSFET 禁止放电", 18: "MOSFET 过温",
    19: "均衡线电阻超限", 23: "电池包异常", 27: "正在关机", 28: "长按关机",
}
# The firmware's own low-battery indications switch on at 25% and again at 15%.
LOW_BATTERY_PERCENT = 25
BATTERY_MAX_AGE_S = 5.0


def integer(args, name, low, high):
    value = args.get(name)
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"{name} 必须是 {low}–{high} 的整数")
    return value


def command_for(action, args):
    """Validate before creating any connection; never accept arbitrary mode IDs."""
    if not isinstance(args, dict):
        raise ValueError("参数必须是对象")
    command = {"led_strip_mode": 0, "r": 0, "g": 0, "b": 0, "period": 0}
    if action in ("steady", "breathe", "blink"):
        command.update({c: integer(args, c, 0, 255) for c in "rgb"})
        command["led_strip_mode"] = 254 if action == "breathe" else 255
        if action != "steady":
            command["period"] = integer(args, "period_ms", 1, 65535)
    elif action == "effect":
        effect = args.get("effect")
        if not isinstance(effect, str) or effect not in EFFECTS:
            raise ValueError("effect 必须是卡片列出的灯效名称")
        command["led_strip_mode"] = EFFECTS[effect][0]
    elif action != "off":
        raise ValueError("未知灯光操作")
    return command


def warnings_for(sample, now, low_battery_percent=LOW_BATTERY_PERCENT):
    """Why the firmware may be driving the strip itself, from the shared BMS feed.

    Returns `(reasons, known)`. `known` is False when no fresh sample has
    arrived; that is reported as unknown rather than read as "no warning".
    """
    if sample is None:
        return [], False
    stamp, values = sample
    if now - stamp > BATTERY_MAX_AGE_S:
        return [], False
    bits = values.get("status_bits") or 0
    reasons = [label for bit, label in FAULT_BITS.items() if bits >> bit & 1]
    percent = values.get("percentage")
    if type(percent) is int and percent <= low_battery_percent:
        reasons.append(f"低电量 {percent}%")
    return reasons, True


def result(state, message, *, accepted=False, command_sent=False, **extra):
    return {"state": state, "accepted": accepted, "command_sent": command_sent,
            "execution_confirmed": False, "message": message, **extra}


class LedCard:
    PREFIX = "light"

    def __init__(self, link, config=None):
        self.link = link
        self._low_battery = int((config or {}).get("low_battery_percent", LOW_BATTERY_PERCENT))
        self._lock = threading.Lock()
        self._enabled = False
        self._last = None

    def get_tool(self):
        schema = action_schema(ACTIONS, {
            **{c: {"type": "integer", "minimum": 0, "maximum": 255, "default": 128,
                   "description": f"{label}色分量（0–255）"} for c, label in zip("rgb", ("红", "绿", "蓝"))},
            "period_ms": {"type": "integer", "minimum": 1, "maximum": 65535, "default": 1000,
                          "description": "呼吸的最亮到熄灭时间，或闪烁亮/灭各自保持时间；单位 ms。"},
            "effect": {"type": "string", "enum": list(EFFECTS), "default": "rainbow",
                       "description": "；".join(f"{k}={v[1]}" for k, v in EFFECTS.items())},
        })
        schema["properties"]["action"]["description"] = (
            "steady=常亮；breathe=呼吸；blink=闪烁；effect=内置灯效；off=关灯；"
            "info=查询；start=准备服务；stop=停止服务（不关灯）")
        schema["allOf"] = [
            {"if": {"properties": {"action": {"const": name}}, "required": ["action"]},
             "then": {"required": params}} for name, (params, _) in ACTIONS.items() if params
        ]
        return tool(self.PREFIX, "actuator",
                    "启元 Q1 胸前灯带：RGB 常亮、呼吸、闪烁及内置灯效。启动画布不会改变灯光。"
                    f"机身用同一条灯带显示告警：BMS 报故障、正在关机或电量不高于 {self._low_battery}% 时，"
                    "所有写灯请求（含关灯）都会被拒绝，以免盖掉告警指示。急停状态厂家接口未提供，仍需人工注意。"
                    "回执仅表示请求接受，不提供实际颜色回读或灯效完成通知。", schema)

    def start(self):
        with self._lock:
            self._enabled = True

    def stop(self):
        with self._lock:
            self._enabled = False

    def _interlock(self):
        reasons, known = warnings_for(self.link.battery(), time.monotonic(), self._low_battery)
        return {"warnings": reasons, "battery_sample_known": known,
                "low_battery_percent": self._low_battery, "writes_blocked": bool(reasons)}

    def _info(self, *, connection_state=None, service_ready=None, error=None):
        if connection_state is None:
            connection_state = self.link.state() if self._enabled else "idle"
        return {"state": "running" if self._enabled else "stopped",
                "connection_state": connection_state, "connection_error": error,
                "service": SERVICE, "service_ready": service_ready,
                "interlock": self._interlock(),
                "hardware_state": {"state": "unknown", "source": "unavailable",
                                   "reason": "官方接口不提供灯效回读，last_request 不是当前物理灯效"},
                "last_request": self._last}

    def dispatch(self, action, args):
        command = None
        if action in WRITE_ACTIONS:
            try:
                command = command_for(action, args)
            except ValueError as exc:
                return result("rejected", str(exc), code="INVALID_ARGUMENT")
        elif action not in CARD_ACTIONS and action != self.PREFIX:
            return result("rejected", "未知灯光操作", code="UNKNOWN_ACTION")

        # A concurrent light request must never be queued or replayed.
        if not self._lock.acquire(blocking=False):
            return result("busy", "上一个灯光请求正在处理，本次未排队")
        try:
            if action == "start":
                self._enabled = True
                return {**self._info(), "state": "ready"}
            if action == "stop":
                self._enabled = False
                return {**self._info(), "state": "idle", "message": "已停止卡片；未关灯或恢复旧灯效"}
            if command is None:
                connection = self.link.state() if self._enabled else "idle"
                # A query answers locally when the link cannot serve it: the child
                # handles one request at a time, so asking during a motion RPC
                # would time out and surface as a link fault that is not one.
                if connection != "ready" or self.link.busy():
                    return self._info(connection_state=connection)
            else:
                if not self._enabled:
                    return result("rejected", "请先启动卡片", code="STOPPED")
                interlock = self._interlock()
                if interlock["writes_blocked"]:
                    return result("rejected",
                                  "机身正在用灯带显示告警（" + "、".join(interlock["warnings"])
                                  + "），本次未写灯；关灯同样被拒绝",
                                  code="WARNING_ACTIVE", interlock=interlock)

            try:
                reply = self.link.request("light", command, timeout=REQUEST_TIMEOUT_S)
            except (EOFError, OSError, RuntimeError) as exc:
                reply = {"state": "unknown" if command is not None else "unavailable",
                         "message": f"灯光服务连接异常：{type(exc).__name__}；不自动重试"}
            if command is None:
                return self._info(connection_state=connection, service_ready=reply.get("service_ready"),
                                  error=reply.get("message") if "service_ready" not in reply else None)
            if "command_sent" not in reply:
                # A link failure after handoff may have lost the acknowledgement.
                unknown = reply["state"] == "unknown"
                reply = result(reply["state"], reply["message"],
                               accepted=None if unknown else False,
                               command_sent=None if unknown else False)
            if reply["state"] in ("busy", "initializing"):
                return reply
            self._last = {"action": action, "command": command,
                          "timestamp_ms": int(time.time() * 1000), **reply}
            return self._last.copy()
        finally:
            self._lock.release()
