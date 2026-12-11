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
WRITE_ACTIONS = ("steady", "breathe", "blink", "effect", "off")
# These are request/acknowledgement budgets, not lighting-effect durations.
REQUEST_TIMEOUT_S = 2.0
WORKER_TIMEOUT_S = 1.5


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


def result(state, message, *, accepted=False, command_sent=False, **extra):
    return {"state": state, "accepted": accepted, "command_sent": command_sent,
            "execution_confirmed": False, "message": message, **extra}


class LedCard:
    PREFIX = "light"

    def __init__(self, link):
        self.link = link
        self._lock = threading.Lock()
        self._enabled = False
        self._last = None

    def get_tool(self):
        actions = {
            "steady": (["r", "g", "b"], "自定义 RGB 常亮，单次下发。"),
            "breathe": (["r", "g", "b", "period_ms"], "自定义呼吸灯；周期参数为最亮到熄灭的时间，单位毫秒。"),
            "blink": (["r", "g", "b", "period_ms"], "自定义闪烁；周期参数为亮或灭各自保持的时间，完整循环为两倍，单位毫秒。"),
            "effect": (["effect"], "选择官方内置灯效，颜色和周期由固件决定。"),
            "off": ([], "单次请求关闭灯带；系统之后仍可能更改灯效。"),
            "info": ([], "查询连接及最后一次请求；不是灯光实测状态，不改变灯效。"),
            "start": ([], "准备灯光服务，不下发灯效。"),
            "stop": ([], "停止灯光卡；不关灯、不恢复旧灯效。"),
        }
        schema = action_schema(actions, {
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
             "then": {"required": params}} for name, (params, _) in actions.items() if params
        ]
        return tool(self.PREFIX, "actuator",
                    "启元 Q1 胸前灯带：RGB 常亮、呼吸、闪烁及内置灯效。启动画布不会改变灯光。"
                    "灯效请求可能覆盖系统指示，急停、故障或电源告警期间勿执行。"
                    "回执仅表示请求接受，不提供实际颜色回读或灯效完成通知。", schema)

    def start(self):
        with self._lock:
            self._enabled = True

    def stop(self):
        with self._lock:
            self._enabled = False

    def _info(self, *, connection_state=None, service_ready=None, error=None):
        if connection_state is None:
            connection_state = self.link.state() if self._enabled else "idle"
        return {"state": "running" if self._enabled else "stopped",
                "connection_state": connection_state, "connection_error": error,
                "service": SERVICE, "service_ready": service_ready,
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
        elif action not in ("info", "start", "stop", self.PREFIX):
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
                if connection != "ready":
                    return self._info(connection_state=connection)
            elif not self._enabled:
                return result("rejected", "请先启动卡片", code="STOPPED")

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
