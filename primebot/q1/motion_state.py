"""Read-only Q1 motion telemetry, sharing the preset card's vendor DDS worker."""
import json
import threading
import time

from common.vendor_runtime import tool
from preset_postures import BASIC_POSTURES, MOTIONS, PRESETS, PresetController

MC_STATE = "/aima/mc/common/state"
FRESH_SECONDS = .5
FSM_NAMES = {0: "UNKNOWN", 1: "STARTING", 2: "STABLE", 3: "MOVING",
             4: "SAFE", 5: "SPECIAL", 6: "TEST"}
MODE_LABELS = {1: "被动模式", 2: "阻尼保护", 201: "站立控制",
               1001: "折叠收储", 1002: "走跑模式", 1003: "全身模仿",
               1005: "全身控制", 1007: "自主站起", 1009: "趴下／俯卧",
               1010: "仰面躺下", 1012: "越障模式", 1018: "全身模仿 V2"}
ACTION_LABELS = {name: label for name, (_, label) in {**BASIC_POSTURES, **PRESETS, **MOTIONS}.items()}
ACTION_LABELS["reset"] = "动作复位"


def motion_state_payload(snapshot, now=None):
    """Age samples at delivery, including when a worker stops producing data."""
    now = time.monotonic() if now is None else now
    snapshot = snapshot or {}
    sample = snapshot.get("sample") or {}
    common = sample.get("common")
    elapsed = now - sample.get("observed_at", now)
    age = now - common[0] if common is not None else None
    native_fresh = age is not None and 0 <= age <= FRESH_SECONDS and elapsed >= 0
    native = common[1] if native_fresh else {}
    info = {**native.get("action", {}), "native_fresh": native_fresh,
            "state_consistent": None, "telemetry_age_s": age,
            **{key: native.get(key) for key in ("is_fallen", "is_lifted", "is_moving")}}
    posture = dict(sample.get("posture") or {})
    posture_age = posture.get("age_s")
    if posture_age is not None:
        posture_age += elapsed
    pose_fresh = (posture.get("upright") is not None and posture_age is not None
                  and elapsed >= 0 and 0 <= posture_age <= FRESH_SECONDS)
    if pose_fresh:
        posture.update(age_s=posture_age, fresh=True)
    else:
        posture = {"classification": "unknown", "label": "姿态数据未知或已过期", "upright": None,
                   "source": posture.get("source"), "age_s": posture_age, "fresh": False,
                   "ground_contact_confirmed": None}
    observation_fresh = 0 <= elapsed <= FRESH_SECONDS and bool(sample)
    services = sample.get("services", {}) if observation_fresh else {}
    readiness = PresetController.action_readiness(info, posture, require_rpc=False)
    for name, entry in readiness.items():
        required = ["GetMcAction", "SetMcAction"]
        if name in PRESETS or (name == "reset" and info.get("value") == 1005):
            required.append("SetMcPresetMotion")
        elif name in MOTIONS:
            required.append("SetMcMotion")
        reason = None
        if snapshot.get("connection_state") != "ready":
            reason = "机身连接尚未就绪"
        elif snapshot.get("actuator_enabled") is not True:
            reason = "动作卡已停止"
        elif snapshot.get("request_in_progress"):
            reason = "动作卡有请求正在处理，本次不排队"
        elif any(services.get(service) is not True for service in required):
            reason = "所需运控服务不可用或发现状态已过期"
        if reason:
            entry.update(can_request=False, message=reason)
        entry["label"] = ACTION_LABELS[name]
    fresh = native_fresh and pose_fresh
    state = "live" if fresh else "waiting" if not sample else "stale"
    code = info.get("value")
    mode_name = info.get("description") or "UNKNOWN"
    return {
        "state": state, "fresh": fresh, "timestamp_ms": int(time.time() * 1000),
        "source": "Q1 native motion state and torso/IMU orientation",
        "connection_state": snapshot.get("connection_state", "initializing"),
        "posture": posture,
        "workmode": {"code": code, "name": mode_name,
                     "label": MODE_LABELS.get(code, "地面姿态调整" if mode_name == "BIPED_GROUND_POSE" else mode_name),
                     "status": info.get("status"), "switch_ready": info.get("switch_ready"),
                     "status_name": {100: "运行中", 200: "切换中"}.get(info.get("status"), "未知"),
                     "protection": code == 2 if native_fresh else None,
                     "fresh": native_fresh, "age_s": age, "source": MC_STATE},
        "motion": {"fsm_state": native.get("fsm_state"),
                   "fsm_name": FSM_NAMES.get(native.get("fsm_state"), "UNKNOWN"),
                   "form_state": native.get("form_state"),
                   "reported_roll_pitch_yaw_rad": native.get("reported_roll_pitch_yaw_rad"),
                   "task_id": native.get("task_id"), "motion_name": native.get("motion_name"),
                   "player_state": native.get("player_state"),
                   "player_state_name": {0: "IDLE", 1: "PRE_PLAYING", 2: "PLAYING", 3: "INTERRUPTING",
                                         4: "ERROR"}.get(native.get("player_state"), "UNKNOWN"),
                   "current_steps": native.get("current_steps"),
                   **{key: native.get(key) for key in ("is_fallen", "is_lifted", "is_moving")}},
        "action_readiness": readiness,
        "available_actions": [name for name, entry in readiness.items() if entry["can_request"]],
        "services": services,
        "assessment": {"source": "live_native_telemetry", "rpc_verified": False,
                       "requires_execution_recheck": True, "execution_confirmed": False},
        "message": snapshot.get("error") or (
            "只读状态；姿态朝向与运控模式分别展示。动作条件为本地预检查，执行前重新查询并由官方运控决定。"
            if fresh else "正在等待新鲜的运控与姿态数据；未知或过期数据不能授权运动。"),
    }


class MotionStateCard:
    PREFIX = "motion_state"

    def __init__(self, namespace, ros, presets):
        from rclpy.node import Node
        from std_msgs.msg import String

        self.topic = f"/{namespace}/motion/state"
        self.output = [{"topic": self.topic, "format": "data/json"}]
        self.node = Node("primebot_q1_motion_state", context=ros.ctx_core)
        self.publisher = self.node.create_publisher(String, self.topic, 5)
        ros.executor_core.add_node(self.node)
        self.message_type = String
        self.presets = presets
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.latest = None
        self.reader = None
        self.timer = None

    def get_tool(self):
        return tool(self.PREFIX, "sensor",
                    "启元 Q1 机身状态：持续显示姿态朝向、当前运控模式、切换就绪、倒地／提起／移动状态，"
                    "以及各动作的本地提交条件和原因。只读，不控制机器人；模式和姿态不等同于动作完成。",
                    {"type": "object", "properties": {}}, topic_out=self.output)

    def start(self):
        if self.reader is not None:
            return
        self.reader = threading.Thread(target=self._read, name="q1_motion_state", daemon=True)
        self.reader.start()
        self.timer = self.node.create_timer(.5, self._publish)

    def _read(self):
        while not self.stopping.is_set():
            try:
                snapshot = self.presets.motion_snapshot()
            except Exception as exc:
                snapshot = {"connection_state": "unavailable", "error": str(exc)}
            with self.lock:
                self.latest = snapshot
            self.stopping.wait(.1)

    def _publish(self):
        with self.lock:
            if self.stopping.is_set():
                return
            data = motion_state_payload(self.latest)
            self.publisher.publish(self.message_type(data=json.dumps(data, ensure_ascii=False, allow_nan=False)))

    def stop(self):
        if self.stopping.is_set():
            return
        self.stopping.set()
        if self.timer:
            self.timer.cancel()
        if self.reader:
            self.reader.join(timeout=4)
        with self.lock:
            self.node.destroy_node()

    def dispatch(self, action, args):
        if action not in ("start", "stop", "info", "status", self.PREFIX):
            return None
        # Like Bumi, canvas lifecycle calls only report status. The driver owns
        # the read-only stream; an info poll never creates a process or queries RPC.
        with self.lock:
            return {"state": "idle" if action == "stop" or self.stopping.is_set() else "running",
                    "topic_out": self.output, "data": motion_state_payload(self.latest)}
