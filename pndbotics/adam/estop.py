"""PNDbotics Adam physical emergency-stop sensor (read-only)."""

from __future__ import annotations

import json
import math
import threading
import time
import urllib.error
import urllib.request
from collections import deque

try:
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    HAS_ROS2 = True
    QOS = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
except Exception:
    HAS_ROS2 = False


CARD = "estop"
TOPIC = "/{namespace}/state/estop"
FORMAT = "data/json"
# PNDbotics "FSM 状态说明" lists these non-STOP states, including zeroing:
# https://wiki.pndbotics.com/robot/grpc_interface_rl/
# The bundled proto/robot_control_pb2_grpc.py stub omits JOG and VISION_TERRAIN.
RL_OWNED_STATES = ("ZERO", "STAND_WALK", "MULTI_AGENT", "MOTION_TRACK", "JOG", "VISION_TERRAIN")


def build(state: dict | None, received_at_ms: int | None, *, stale_after_ms: int = 5000) -> dict:
    """Build a fail-safe payload from PAC physical power-state responses."""
    now_ms = int(time.time() * 1000)
    age_ms = None if received_at_ms is None else max(0, now_ms - received_at_ms)
    fresh = age_ms is not None and age_ms <= stale_after_ms
    state = state or {}
    actuator = state.get("actuator_status")
    rcu_power = state.get("rcu_power_enabled")
    complete_sample = isinstance(actuator, bool) and isinstance(rcu_power, bool)
    detection_supported = complete_sample
    available = complete_sample
    # Never infer "released" from only one physical input. A partial sample is
    # reported as unknown below, while a complete disagreement remains active.
    detected = complete_sample and (not actuator or not rcu_power)
    disagreement = (
        isinstance(actuator, bool)
        and isinstance(rcu_power, bool)
        and actuator != rcu_power
    )

    fresh = complete_sample and fresh

    if not available:
        message = state.get("error") or "实体急停信号不完整，状态未知"
    elif not fresh:
        message = "执行器供电状态已过期，急停状态未知"
    elif disagreement:
        message = "执行器与 RCU 电源状态不一致，按急停处理"
    elif detected:
        message = "执行器电源已断开，实体急停已触发"
    else:
        message = None

    return {
        "timestamp_ms": now_ms,
        "received_at_ms": received_at_ms,
        "age_ms": age_ms,
        "fresh": fresh,
        "available": available,
        "detection_supported": detection_supported,
        "emergency_stop": detected if detection_supported and fresh else None,
        "actuator_status": actuator,
        "rcu_power_enabled": rcu_power,
        "fsm_state": state.get("fsm_state"),
        "message": message,
    }


def _monitor_setting(config, key, default, warnings, *, scale=1):
    """Keep the read-only sensor alive. Any fallback vetoes servo startup."""
    raw = config.get(key, default)
    try:
        value = float(raw) * scale
    except (TypeError, ValueError, OverflowError):
        value = None
    if isinstance(raw, bool) or value is None or not math.isfinite(value) or value <= 0:
        reason = "必须是有限正数"
    elif key == "state_timeout_sec" and value < 1:
        reason = "低于最小可表示时间 1 ms"
    elif key == "poll_rate_hz" and value > 1e9:
        reason = "定时器周期小于 1 ns"
    elif key == "http_timeout_sec" and value > threading.TIMEOUT_MAX:
        reason = "超出系统超时范围"
    else:
        return value
    warnings.append(f"estop.{key}={raw!r} {reason}，只读监测回退到 {default:g}")
    return default * scale


class EStopPlugin:
    """Publishes the physical emergency-stop state without issuing commands."""

    def __init__(
        self,
        plugin_config: dict,
        namespace: str,
        executor,
        grpc_client,
        *,
        status_reader=None,
        **kwargs,
    ):
        self._grpc = grpc_client
        self._executor = executor
        self._topic = TOPIC.format(namespace=namespace)
        self._pac_url = str(plugin_config.get("pac_url", "http://10.10.20.127:8626")).rstrip("/")
        self._status_reader = status_reader or self._read_pac_status
        self._state = None
        self._received_at_ms = None
        self._poll_started = None
        self._rl_started = None
        self._rl_conflict = ""
        self._servo_since = None
        self._poll_durations = deque(maxlen=256)
        self._poll_count = self._incomplete = 0
        self._max_duration_ms = self._max_refresh_age_ms = None
        self._active = False
        self._lock = threading.Lock()
        self._node = None
        self._pub = None

        warnings = []
        self.poll_rate_hz = _monitor_setting(plugin_config, "poll_rate_hz", 2.0, warnings)
        self.stale_after_ms = int(_monitor_setting(
            plugin_config, "state_timeout_sec", 5.0, warnings, scale=1000))
        self._http_timeout = max(0.1, _monitor_setting(plugin_config, "http_timeout_sec", 2.0, warnings))
        self.config_warning = ""
        if warnings:
            self.config_warning = "。".join(warnings) + "。头部跟随不可用，请修正配置后重启驱动"
            print(f"[estop] WARNING: {self.config_warning}", flush=True)

        self.startup_error = ""
        if HAS_ROS2 and executor is not None:
            try:
                self._node = Node("adam_estop")
                self._pub = self._node.create_publisher(String, self._topic, QOS)
                rate = max(0.1, self.poll_rate_hz)
                self._node.create_timer(1.0 / rate, self._tick)
                if executor.add_node(self._node) is False:
                    raise RuntimeError("executor rejected adam_estop")
            except Exception as exc:
                self.startup_error = f"estop ROS 2 初始化失败，{exc}"
                if self._node is not None:
                    try:
                        self._node.destroy_node()
                    except Exception as cleanup:
                        self.startup_error += f"，节点清理失败，{cleanup}"
                self._node = self._pub = None
        if self.startup_error:
            print(f"[estop] {self.startup_error}", flush=True)

    @property
    def servo_active(self):
        return self._servo_since is not None

    @servo_active.setter
    def servo_active(self, active):
        with self._lock:
            if active and self._servo_since is None:
                self._servo_since = time.monotonic()
                self._poll_durations.clear()
                self._poll_count = self._incomplete = 0
                self._max_duration_ms = self._max_refresh_age_ms = None
            elif not active:
                self._servo_since = None  # Retain the last session's statistics.

    def _get_json(self, path: str) -> dict:
        request = urllib.request.Request(
            f"{self._pac_url}{path}", headers={"Accept": "application/json"}
        )
        with urllib.request.urlopen(request, timeout=self._http_timeout) as response:
            return json.loads(response.read().decode("utf-8"))

    def read_rl_status(self):
        """Return the unmodified RPC reply, reported mode and last definite conflict."""
        started = time.monotonic_ns()
        state = self._grpc.get_robot_state()
        if state.get("success") is False:
            with self._lock:
                return state, None, self._rl_conflict

        # An explicit owner in either field takes precedence over a
        # contradictory STOP from a legacy adapter.
        modes = [m.strip() for m in (state.get("fsm_state"), state.get("mode"))
                 if isinstance(m, str) and m.strip()]
        owner = next((m for m in modes if m in RL_OWNED_STATES), None)
        mode = owner or (modes[0] if modes else None)
        conflict = ""
        if owner:
            conflict = f"RL last reported {owner}"
        elif state.get("motion_playing") or state.get("tracking_playing"):
            conflict = "RL last reported motion playing"
        # Legacy replies without a success flag can block but cannot clear.
        stopped = state.get("success") is True and set(modes) == {"STOP"}

        with self._lock:
            # Order definite observations by request start. Missing fields
            # and unknown modes cannot revoke a previously seen owner.
            if conflict or stopped:
                if self._rl_started is None or started >= self._rl_started:
                    self._rl_started = started
                    self._rl_conflict = conflict
            return state, mode, self._rl_conflict

    def read_robot_state(self):
        """Include existing loco/motion queries without changing their contract."""
        state, _, _ = self.read_rl_status()
        return state

    def _read_pac_status(self) -> dict:
        state = {}
        errors = []
        try:
            payload = self._get_json("/robot_command/actuator_status/")
            value = (payload.get("data") or {}).get("actuator_status")
            if isinstance(value, bool):
                state["actuator_status"] = value
            else:
                errors.append("PAC 未返回 actuator_status")
        except (OSError, ValueError, urllib.error.URLError) as exc:
            errors.append(f"actuator_status: {exc}")

        try:
            payload = self._get_json("/rcu_settings/rcu16/status")
            value = ((payload.get("data") or {}).get("enable_states") or {}).get("power")
            if isinstance(value, bool):
                state["rcu_power_enabled"] = value
            else:
                errors.append("RCU 未返回 enable_states.power")
        except (OSError, ValueError, urllib.error.URLError) as exc:
            errors.append(f"rcu_power: {exc}")

        try:
            reply, mode, _ = self.read_rl_status()
            state["fsm_state"] = mode
            if "standing_ready" in reply:
                state["standing_ready"] = reply["standing_ready"]
                state["standing_reason"] = reply["standing_reason"]
            known = mode == "STOP" or mode in RL_OWNED_STATES or reply.get("standing_ready")
            state["fsm_status"] = "ok" if known else reply.get("code") or "unknown"
        except Exception as exc:
            state["fsm_status"] = type(exc).__name__

        if errors:
            state["error"] = "; ".join(errors)
        return state

    def _refresh(self):
        started = time.monotonic()
        try:
            state = self._status_reader()
        except Exception as exc:
            state = {"error": str(exc)}
        complete_sample = (
            isinstance(state.get("actuator_status"), bool)
            and isinstance(state.get("rcu_power_enabled"), bool)
        )
        with self._lock:
            # A concurrent info query may have completed a newer poll.
            if self._poll_started is not None and started < self._poll_started:
                return
            if self._servo_since is not None and started >= self._servo_since:
                now = time.monotonic()
                duration = round((now - started) * 1000, 3)
                # A fast read can still arrive late if the timer was delayed.
                if self._poll_count and self._received_at_ms is not None:
                    age = round((now - self._poll_started) * 1000, 3)
                    self._max_refresh_age_ms = max(self._max_refresh_age_ms or 0, age)
                self._poll_count += 1
                self._incomplete += int(not complete_sample)
                self._poll_durations.append(duration)
                self._max_duration_ms = max(self._max_duration_ms or 0, duration)
            self._poll_started = started
            self._state = state
            # Freshness denotes a complete physical sample, not merely that a
            # polling attempt finished. Drop the timestamp immediately when
            # either PAC input is unavailable.
            self._received_at_ms = (
                int(time.time() * 1000) if complete_sample else None
            )

    def _data(self, *, refresh: bool = False):
        if refresh:
            self._refresh()
        return self.cached_status()

    def cached_status(self, *, include_stats=False):
        """For the writer, include blocking PAC and FSM reads in sample age."""
        with self._lock:
            state, received, started = self._state, self._received_at_ms, self._poll_started
            rl_conflict = self._rl_conflict
            pending = self._servo_since is not None and self._poll_count == 0
            if include_stats:
                durations = tuple(self._poll_durations)
                stats = {"count": self._poll_count, "incomplete": self._incomplete,
                         "window": len(durations), "max_ms": self._max_duration_ms,
                         "max_refresh_age_ms": self._max_refresh_age_ms}
        data = build(state, received, stale_after_ms=self.stale_after_ms)
        if self.config_warning:
            data["config_warning"] = self.config_warning
        data["fsm_status"] = (state or {}).get("fsm_status", "unknown")
        if state and "standing_ready" in state:
            data["standing_ready"] = state["standing_ready"]
            data["standing_reason"] = state["standing_reason"]
        data["rl_conflict"] = rl_conflict
        data["first_poll_pending"] = pending
        data["poll_age_ms"] = (None if started is None or received is None
                               else int((time.monotonic() - started) * 1000))
        if include_stats:
            # Snapshot the same poll as the power fields. The head card may
            # still hold the writer lock here, so defer sorting to dispatch.
            stats["durations_ms"] = durations
            data["poll_stats"] = stats
        return data

    def _tick(self):
        if self._pub is None or not (self._active or self.servo_active):
            return
        self._refresh()
        if not self._active:
            return  # still monitoring power for the LowCmd writer
        msg = String()
        msg.data = json.dumps(self._data(), ensure_ascii=False)
        self._pub.publish(msg)

    def get_tool(self):
        return {
            "name": CARD,
            "type": "sensor",
            "description": "Adam 实体急停监测：只读，根据执行器与 RCU 电源状态判断",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {"type": "string", "enum": ["info", "start", "stop"]},
                },
                "required": ["action"],
                "additionalProperties": False,
            },
            "topic_out": [{"topic": self._topic, "format": FORMAT}],
        }

    def start(self):
        if self.startup_error:
            return {"state": "error", "error": self.startup_error}
        self._active = True
        reply = {"state": "running" if self._pub else "unavailable"}
        if self.config_warning:
            reply["config_warning"] = self.config_warning
        return reply

    def stop(self):
        self._active = False
        return {"state": "idle"}

    def close(self):
        self.stop()
        if self._node is not None:
            try:
                self._executor.remove_node(self._node)
            except Exception:
                pass
            self._node.destroy_node()
            self._node = None
            self._pub = None

    def dispatch(self, action: str, args: dict):
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action in ("info", "read", "get", CARD):
            if self.startup_error:
                return {"state": "error", "error": self.startup_error,
                        "data": build({"error": self.startup_error}, None),
                        "topic_out": [{"topic": self._topic, "format": FORMAT}]}
            return {
                "state": "running" if self._active and self._pub else "unavailable",
                "data": self._data(refresh=True),
                "topic_out": [{"topic": self._topic, "format": FORMAT}],
            }
        return None


# Preserve the original public name for existing integrations and tests while
# the driver bundle uses the explicit EStopPlugin name.
Plugin = EStopPlugin
