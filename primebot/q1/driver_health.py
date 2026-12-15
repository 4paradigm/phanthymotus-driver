"""One-shot diagnostics from the Q1 bundle's existing, passive info paths."""

from common.vendor_runtime import action_schema, tool


STAMP_HINTS = {
    "invalid source stamp": "检查关节消息的源时间戳是否有效",
    "stale source stamp": "关节消息到达及时但源时间偏旧，检查时钟同步和传输积压",
    "source stamp is in the future": "关节源时间超前，检查机器人与驱动主机的时钟同步",
}
SOURCES = {
    "link": "厂家连接进程", "battery": "电池 BMS", "joints": "关节数据",
    "imu": "骨架姿态 IMU", "odom": "里程计", "motion": "运动状态", "mic": "麦克风采集",
}
IMU_UNKNOWN_HINT = "关节数据不可用，暂时无法判断骨架姿态"
STREAM_STATES = ("live", "waiting", "stale", "paused", "error")
SPECIAL_STATES = {
    "link": ("ready", "idle", "initializing"),
    "mic": ("idle", "starting", "running", "error"),
}


def _check(name, state, **details):
    if state not in SPECIAL_STATES.get(name, STREAM_STATES):
        state = "error"
    result = {"state": state, **details}
    source = SOURCES[name]
    if name == "link" and state == "idle":
        result["hint"] = "厂家连接进程未启动或正在重连，检查驱动启动日志"
    elif name == "mic" and state == "error":
        result["hint"] = "检查麦克风配置及驱动日志；可对 mic 执行 stop 清除旧启动错误"
    elif state in ("waiting", "starting", "initializing"):
        result["hint"] = f"等待{source}就绪，若持续等待请检查数据源"
    elif state == "paused":
        result["hint"] = "对应传感器卡已暂停发布，按需恢复"
    elif state in ("stale", "error"):
        result["hint"] = f"检查{source}及驱动日志"
    return result


class DriverHealthCard:
    PREFIX = "driver_health"

    def __init__(self, link, battery, joints, loco_state, mic):
        self.link = link
        self.battery = battery
        self.joints = joints
        self.loco_state = loco_state
        self.mic = mic

    def get_tool(self):
        schema = action_schema({"status": ([], "只读查询驱动和数据流状态，不启动采集或运动。")}, {})
        return {**tool(self.PREFIX, "actuator", "启元 Q1 驱动健康检查，返回各数据源状态及排查建议。", schema),
                "readOnly": True}

    def start(self):
        pass  # The original cards own all resources and lifecycle operations.

    def stop(self):
        pass

    def _link(self):
        return {"link": _check("link", self.link.state())}

    def _battery(self):
        info = self.battery.dispatch("info", {})
        if info["state"] == "idle":
            return {"battery": _check("battery", "paused")}
        data = info["data"]["battery"]
        return {"battery": _check("battery", data["state"], age_s=data.get("age_s"))}

    def _joints(self):
        info = self.joints.dispatch("info", {})
        data = info["data"]
        if info["state"] == "idle" and data["state"] != "error":
            return {key: _check(key, "paused") for key in ("joints", "imu")}
        joints = _check("joints", data["state"], age_s=data.get("age_s"),
                        source_age_s=data.get("source_age_s"))
        if data["state"] == "live":
            imu = _check("imu", data["imu_state"], age_s=data.get("imu_age_s"))
        else:
            # The skeleton card hides the attitude when joints aren't live.
            imu = {"state": "unknown", "hint": IMU_UNKNOWN_HINT}
            if data.get("error") in STAMP_HINTS:
                joints["hint"] = STAMP_HINTS[data["error"]]
        return {"joints": joints, "imu": imu}

    def _locomotion(self):
        info = self.loco_state.dispatch("info", {})
        if info["state"] == "idle":
            return {key: _check(key, "paused") for key in ("odom", "motion")}
        return {"odom": _check("odom", info["source_state"]),
                "motion": _check("motion", info["motion_source_state"])}

    def _mic(self):
        info = self.mic.dispatch("info", {})
        return {"mic": _check("mic", info["state"], chunks_published=info["chunks_published"])}

    def dispatch(self, action, args):
        if action in ("start", "info"):
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        if action not in ("status", self.PREFIX):
            return None
        checks = {}
        for names, read in (
            (("link",), self._link),
            (("battery",), self._battery),
            (("joints", "imu"), self._joints),
            (("odom", "motion"), self._locomotion),
            (("mic",), self._mic),
        ):
            try:
                checks.update(read())
            except Exception:
                # A broken info path must not hide other results or leak raw exceptions.
                for key in names:
                    checks[key] = ({"state": "unknown", "hint": IMU_UNKNOWN_HINT}
                                   if key == "imu" else _check(key, "error"))

        states = {check["state"] for check in checks.values()}
        if checks["link"]["state"] == "idle" or states & {"stale", "error"}:
            state = "degraded"
        elif states & {"waiting", "initializing", "starting"}:
            state = "waiting"
        elif "paused" in states:
            state = "partial"
        else:
            state = "ok"
        return {"state": state, "checks": checks}
