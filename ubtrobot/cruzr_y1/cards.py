"""Cross-driver card contracts and documented ROSA behavior adapters."""
import os
from pathlib import Path
import math
import threading
import time
import xml.etree.ElementTree as ET
from uuid import uuid4

from common.odom import build_interface, build_sample
from telemetry import source_timing
from common.vendor_runtime import action_schema, tool
from device import (_JsonSensorPlugin, LocoPlugin, WorkerError, _finite_number,
                    _require_confirmation, _acp_notify)


class ModelPlugin:
    PREFIX = "model"

    def __init__(self, config, worker=None):
        self.worker = worker
        self._next_model_retry = 0.0
        self.model_metadata = {}
        self.path = (os.environ.get("CRUZR_Y1_URDF_PATH") or config.get("urdf_path", ""))
        self.urdf = None
        self.joint_names = set()
        self.error = "official_urdf_not_supplied; configure plugins.model.urdf_path"
        if self.path:
            try:
                source = Path(self.path).read_text(encoding="utf-8")
                robot = ET.fromstring(source)
                if robot.tag != "robot":
                    raise ValueError("URDF root must be robot")
                self.joint_names = {j.attrib["name"] for j in robot.findall("joint")}
                if not self.joint_names:
                    raise ValueError("URDF has no joints")
                self.urdf, self.error = source, ""
            except (OSError, ValueError, ET.ParseError) as exc:
                self.error = str(exc)

    def ensure(self):
        if self.urdf is not None or self.worker is None or time.monotonic() < self._next_model_retry:
            return
        self._next_model_retry = time.monotonic()+10
        try:
            raw = self.worker.call('model.latest')
            robot = ET.fromstring(raw['urdf'])
            names = {joint.attrib['name'] for joint in robot.findall('joint')}
            if robot.tag != 'robot' or not names:
                raise ValueError('factory_urdf_invalid')
            self.urdf, self.joint_names, self.error = raw['urdf'], names, ''
            self.model_metadata = {k:v for k,v in raw.items() if k != 'urdf'}
        except Exception as exc:
            self.error = str(exc)

    def get_tool(self):
        return tool("model", "resource", "Cruzr Y1 实际 URDF 模型；由部署配置提供，不使用其他机器人的模型。")

    def start(self):
        pass

    def stop(self):
        pass

    def dispatch(self, action, args):
        if action == "start":
            self.ensure()
            return {"state": "ready"}
        if action == "stop":
            return {"state": "idle"}
        self.ensure()
        if self.urdf is None:
            return {"state": "unavailable", "available": False, "error": self.error}
        return {"urdf": self.urdf, **self.model_metadata}


class LocoStatePlugin(_JsonSensorPlugin):
    PREFIX = "loco_state"
    DESCRIPTION = "Cruzr Y1 当前位姿展示 + Navi motus.odom/1 里程计；明确区分 map 定位与 odom。"
    FORMAT = "state/odom"

    def __init__(self, config, namespace, worker, ros2):
        super().__init__(config, namespace, worker, ros2)
        self._topic = f"/{namespace}/state/odom"
        self._display_topic = f"/{namespace}/loco/state"
        self._display_publisher = None
        self._source_stamp = object()

    def _topics(self):
        return [{"topic": self._display_topic, "format": "data/json",
                 "desc": "当前位姿、朝向和速度；标明定位来源与坐标系"},
                {"topic": self._topic, "format": "state/odom",
                 "desc": "Navi 速度反馈，motus.odom/1，body SI 单位"}]

    def get_tool(self):
        out = super().get_tool()
        out["topic_out"] = self._topics()
        return out

    def _ensure_ros(self):
        super()._ensure_ros()
        if self._display_publisher is None:
            from std_msgs.msg import String
            self._display_publisher = self._node.create_publisher(String, self._display_topic, 1)

    def _read(self):
        raw = self._worker.call("chassis.odometry")
        stamp = raw.get("timestamp")
        if stamp is not None and stamp == self._source_stamp:
            return None
        if stamp is not None:
            self._source_stamp = stamp
        twist = (raw.get("twist") or {}).get("twist") or {}
        linear, angular = twist.get("linear") or {}, twist.get("angular") or {}
        def finite(value):
            return value if isinstance(value, (int, float)) and math.isfinite(value) else None
        values = [finite(linear.get("x")), finite(linear.get("y")), None,
                  None, None, finite(angular.get("z"))]
        timing = source_timing(raw)
        sample = build_sample(stamp_ms=timing['stamp_ns'] // 1_000_000, twist=values,
                              pose=raw.get("pose"), vendor={**raw, 'timing': timing})
        # A separately received map pose may be absent/stale. Never relabel wheel
        # odometry as localization or inject map-frame position into body twist.
        localization = raw.get("localization") or {}
        localized = localization.get("source_state") == "running"
        pose = localization.get("pose") if localized else (raw.get("pose") or {}).get("pose")
        header = localization.get("header", {}) if localized else raw.get("header", {})
        frame = header.get("frame_id") or raw.get("frame_id") or "odom"
        position = (pose or {}).get("position")
        orientation = (pose or {}).get("orientation")
        yaw = None
        if orientation and all(finite(orientation.get(k)) is not None for k in ("x", "y", "z", "w")):
            x, y, z, w = [orientation[k] for k in ("x", "y", "z", "w")]
            if x*x+y*y+z*z+w*w > 0:
                yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        pose_timing = source_timing(localization) if localized else timing
        self._display = {"timestamp_ms": pose_timing['stamp_ns'] // 1_000_000,
                         "timing": pose_timing, "odom_timing": timing, "frame_id": frame,
                         "pose_source": "slam" if localized else "odometry",
                         "localization_state": localization.get("source_state", "unavailable"),
                         "position": position, "orientation": orientation,
                         "yaw_rad": yaw, "velocity_body_mps": {"x": values[0], "y": values[1]},
                         "yaw_rate_rad_s": values[5]}
        return sample

    def _make_message(self, payload):
        message = super()._make_message(payload)
        if self._display_publisher is not None:
            self._display_publisher.publish(super()._make_message(self._display))
        return message

    def _state(self):
        out = super()._state()
        out["topic_out"] = self._topics()
        out["display"] = getattr(self, "_display", {})
        out["odom_interface"] = build_interface(
            provides=["vx", "vy", "wz"], rate_hz=self._hz,
            pose_drift="unbounded", timing={"stamp_source": "robot" if
                ((self._last.get('vendor') or {}).get('timing') or {}).get('source_stamp_ns') else "received"})
        out['source_timing'] = ((self._last.get('vendor') or {}).get('timing') or {})
        out["odom_interface"]["topic"] = self._topic
        return out


class ChassisStatePlugin(_JsonSensorPlugin):
    PREFIX = "chassis_state"
    DESCRIPTION = "Cruzr Y1 底盘模式、moving、estop、fault 原始反馈。"

    def __init__(self, config, namespace, worker, ros2):
        super().__init__(config, namespace, worker, ros2)
        self._topic = f"/{namespace}/state/chassis"

    def _read(self):
        return self._worker.call("chassis.status")


class MotionGate:
    """Ownership is retained after uncertain physical outcomes until explicit stop."""
    def __init__(self):
        self.lock = threading.RLock()
        self.owner = None

    def claim(self, owner):
        with self.lock:
            if self.owner is not None:
                raise ValueError("base_busy:" + self.owner)
            self.owner = owner

    def release(self, owner):
        with self.lock:
            if self.owner == owner:
                self.owner = None


class TimedLocoPlugin(LocoPlugin):
    def __init__(self, config, worker, gate, notify=None):
        super().__init__(config, worker)
        self.gate = gate
        self.notify = notify or _acp_notify
        self._active = None
        self._lock = threading.RLock()

    def get_tool(self):
        out = super().get_tool()
        schema = out["inputSchema"]
        schema["properties"].update(vyaw={"type": "number"}, duration={"type": "number", "exclusiveMinimum": 0, "maximum": 60})
        schema["properties"]["action"]["enum"] += ["move", "stop_move"]
        schema["x-action-params"].update(
            move={"params": ["vx", "vy", "vyaw", "duration", "confirm_motion"],
                  "description": "按 body 速度执行限时移动，0<duration<=60 秒；反馈静止后 ACP 完成。"},
            stop_move={"params": [], "description": "停止本卡移动；不代表停止导航技能。"})
        schema["x-completion"] = {"actions": ["move"], "timeout": 75}
        return out

    def dispatch(self, action, args):
        with self._lock:
            try:
                if action in ("stop", "brake", "stop_move"):
                    with self.gate.lock:
                        owner = self.gate.owner
                        owns_move = bool(owner and owner.startswith("cruzr_move_") and
                                         (self._active is None or self._active[0] == owner))
                        if action in ("stop", "stop_move") and not owns_move:
                            # Card-local cancellation must not brake another card.
                            # Explicit brake remains a chassis-wide command.
                            return {"state": "idle"}
                        ident = self._active[0] if self._active else owner
                        if self._active:
                            self._active[1].set()
                        result = super().dispatch("brake", args)
                        if result.get("state") == "error":
                            return {**result, "action_id": ident, "physical_state": "unknown",
                                    "terminal_confirmed": False}
                        stationary = self._worker.call("chassis.status").get("moving") is False
                        if stationary and not self._active and owner and owner.startswith("cruzr_move_"):
                            # An active thread still owes its final stop and ACP;
                            # do not let another move start before those finish.
                            self.gate.release(owner)
                        if action == "stop":
                            return {"state": "idle", "action_id": ident,
                                    "physical_state": "stopped" if stationary else "stopping",
                                    "terminal_confirmed": stationary}
                        return result
                if action == "move":
                    _require_confirmation(args)
                    duration = _finite_number(args.get("duration"), "duration")
                    if not 0 < duration <= 60:
                        raise ValueError("duration must be in (0,60] seconds")
                    velocity = {k: _finite_number(args.get(k), k) for k in ("vx", "vy")}
                    velocity["wz"] = _finite_number(args.get("vyaw"), "vyaw")
                    if abs(velocity["vx"]) > self._max_linear or abs(velocity["vy"]) > self._max_linear or abs(velocity["wz"]) > self._max_angular:
                        raise ValueError("velocity exceeds configured driver cap")
                    ident, cancelled = "cruzr_move_" + uuid4().hex, threading.Event()
                    self.gate.claim(ident)
                    self._active = (ident, cancelled)
                    threading.Thread(target=self._move, args=(ident, cancelled, duration, velocity), daemon=True).start()
                    return {"state": "moving", "action_id": ident}
                if action in ("drive", "park", "enter_free_drive"):
                    with self.gate.lock:
                        if self.gate.owner:
                            raise ValueError("base_busy:" + self.gate.owner)
                        return super().dispatch(action, args)
                return super().dispatch(action, args)
            except (ValueError, WorkerError) as exc:
                return {"state": "error", "error": str(exc)}

    def _move(self, ident, cancelled, duration, velocity):
        status, result = "completed", {}
        try:
            deadline = time.monotonic() + duration
            while not cancelled.is_set() and time.monotonic() < deadline:
                with self._lock:
                    if cancelled.is_set():
                        break
                    self._worker.call("chassis.drive", **velocity, watchdog_ms=self._watchdog_ms)
                cancelled.wait(min(self._watchdog_ms / 3000.0, max(0, deadline-time.monotonic())))
            self._worker.call("chassis.stop")
            stationary_deadline = time.monotonic() + 5
            while self._worker.call("chassis.status").get("moving") is not False:
                if time.monotonic() >= stationary_deadline:
                    raise WorkerError("stop_not_confirmed")
                time.sleep(0.05)
            status = "cancelled" if cancelled.is_set() else "completed"
            self.gate.release(ident)
        except Exception as exc:
            status, result = "error", {"error": str(exc), "physical_outcome": "unknown"}
            try:
                self._worker.call("chassis.stop")
            except Exception:
                pass
        finally:
            with self._lock:
                self._active = None
            self.notify(ident, status, result, "loco")

    def stop(self):
        return self.dispatch("stop", {})


class BuiltinSkillPlugin:
    """Navigation, localization and lift share one documented workflow adapter."""
    def __init__(self, config, worker, name, skill, resource, gate=None, notify=None):
        self.config, self.worker = config, worker
        self.name, self.skill, self.resource = name, skill, resource
        self.gate, self.notify = gate, notify or _acp_notify
        self.lock = threading.RLock()
        self.active, self.latest = None, None
        self.cancel_requested = threading.Event()
        self.started = False

    def _action_name(self):
        return "move" if self.skill == "Lift" else "move_to" if self.skill == "Navigation" else "localize"

    def get_tool(self):
        action = self._action_name()
        actions = {action: (["confirm_motion"], "调用机器人已注册的内置技能，终态通过 ACP 上报。"),
                   "info": ([], "查看当前 action_id 和执行状态。"),
                   "list": ([], "查询真实技能目录和指令 schema。"),
                   "cancel": ([], "请求停止本卡创建的工作流，等待终态。"),
                   "action_status": ([], "读取本卡工作流状态，恢复通信后确认终态。")}
        props = {"confirm_motion": {"type": "boolean"}, "x": {"type": "number"},
                 "y": {"type": "number"}, "yaw": {"type": "number", "description": "弧度"},
                 "map_uuid": {"type": "string"}, "speed": {"type": "number"},
                 "target_height": {"type": "number", "description": "高度（米）；需配置并确认技能原生单位换算。"}}
        params = ["target_height", "confirm_motion"] if self.skill == "Lift" else ["x", "y", "yaw", "map_uuid", "speed", "confirm_motion"] if self.skill == "Navigation" else ["confirm_motion"]
        actions[action] = (params, actions[action][1])
        schema = action_schema(actions, props)
        schema.update({"x-resource": self.resource, "x-completion": {"actions": [action], "timeout": 310}})
        return tool(self.name, "actuator", f"Cruzr Y1 内置 {self.skill}；通过目录发现版本，使用官方工作流执行并观察终态。", schema)

    def start(self):
        return self.dispatch("start", {})

    def stop(self):
        return self.dispatch("stop", {})

    def _instruction(self, args):
        if self.skill == "Lift":
            height = _finite_number(args.get("target_height"), "target_height")
            scale = self.config.get("native_units_per_m")
            if scale is None:
                raise ValueError("configure lift.native_units_per_m after verifying targetHeight units")
            scale = _finite_number(scale, "native_units_per_m")
            if scale <= 0:
                raise ValueError("native_units_per_m must be positive")
            low, high = self.config.get("min_height_m"), self.config.get("max_height_m")
            if low is None or high is None or not float(low) <= height <= float(high):
                raise ValueError("target height outside verified configured limits")
            return {"targetHeight": height * scale}
        if self.skill == "Localization":
            return {}
        x, y, yaw = [_finite_number(args.get(k), k) for k in ("x", "y", "yaw")]
        speed = _finite_number(args.get("speed", 0.1), "speed")
        if not 0 < speed <= float(self.config.get("max_speed_mps", 0.1)):
            raise ValueError("navigation speed exceeds driver cap")
        instruction = {"operation": "navigateTo", "destination": {"position": {"x": x, "y": y}, "rotation": yaw},
                       "linearSpeed": speed, "ignoreCollision": False}
        if args.get("map_uuid"):
            instruction["mapUuid"] = args["map_uuid"]
        return instruction

    def dispatch(self, action, args):
        with self.lock:
            try:
                if action == "start":
                    return {"state": "ready"}
                if action == "stop":
                    self.cancel_requested.set()
                    if not self.active:
                        return {"state": "idle"}
                    if self.started:
                        try:
                            self.worker.call("skills.stop", action_id=self.active)
                        except WorkerError as exc:
                            return {"state": "error", "error": str(exc),
                                    "action_id": self.active, "physical_state": "unknown",
                                    "terminal_confirmed": False}
                    return {"state": "idle", "action_id": self.active,
                            "physical_state": "cancelling", "terminal_confirmed": False}
                if action == "info":
                    return {"state": "running" if self.active else "idle", "active": self.active, "latest": self.latest}
                if action == "list":
                    return self.worker.call("skills.list")
                if action == "cancel":
                    self.cancel_requested.set()
                    return self.worker.call("skills.stop", action_id=self.active) if self.active and self.started else {"state": "cancelling" if self.active else "idle"}
                if action == "action_status":
                    if not self.active:
                        return self.latest or {"state": "idle"}
                    out = self.worker.call("skills.status", action_id=self.active)
                    if out.get("state") in ("succeeded", "failed", "stopped"):
                        if self.gate:
                            self.gate.release(self.active)
                        self.active = None
                    self.latest = out
                    return out
                expected = self._action_name()
                if action != expected:
                    return {"state": "error", "error": "unknown action:" + action}
                _require_confirmation(args)
                instruction = self._instruction(args)
                if self.active:
                    raise ValueError("skill_action_active")
                ident = f"cruzr_{self.name}_{uuid4().hex}"
                if self.gate:
                    self.gate.claim(ident)
                self.cancel_requested = threading.Event()
                self.started = False
                self.active = ident
                threading.Thread(target=self._run, args=(ident, instruction), daemon=True).start()
                return {"state": "running", "action_id": ident}
            except (ValueError, WorkerError) as exc:
                return {"state": "error", "error": str(exc)}

    def _run(self, ident, instruction):
        status, result = "error", {}
        confirmed_terminal = False
        try:
            with self.lock:
                if self.cancel_requested.is_set():
                    status, confirmed_terminal = "cancelled", True
                    return
                self.worker.call("skills.start", action_id=ident, skill=self.skill, instruction=instruction)
                self.started = True
            deadline = time.monotonic() + 290
            while True:
                result = self.worker.call("skills.status", action_id=ident)
                self.latest = result
                state = result.get("state")
                if state in ("succeeded", "failed", "stopped"):
                    status = {"succeeded": "completed", "failed": "error", "stopped": "cancelled"}[state]
                    confirmed_terminal = True
                    break
                if time.monotonic() >= deadline:
                    self.worker.call("skills.stop", action_id=ident)
                    raise WorkerError("skill_timeout; stop requested; terminal state unconfirmed")
                time.sleep(0.1)
        except Exception as exc:
            result = {"error": str(exc), "physical_outcome": "unknown", "action_id": ident}
            try:
                self.worker.call("skills.stop", action_id=ident)
            except Exception:
                pass
        finally:
            if confirmed_terminal:
                if self.gate:
                    self.gate.release(ident)
                with self.lock:
                    self.active = None
            self.latest = result
            self.notify(ident, status, result, self.name)


class FactoryMotionPlugin(BuiltinSkillPlugin):
    """Use the registered Motion skill, not an invented joint passthrough mode."""
    def __init__(self, config, worker, gate):
        super().__init__(config, worker, 'arm', 'Motion', 'body', gate=gate)

    def get_tool(self):
        actions = {'execute': (['vendor_action_id', 'vendor_args', 'confirm_motion'],
                               '通过原厂 Motion 技能执行已知动作 ID；保留原厂规划/反馈，不改控制器模式。'),
                   'cancel': ([], '取消本卡创建的工作流，等待实际终态。'),
                   'action_status': ([], '查询当前动作反馈。'),
                   'list': ([], '读取 Motion 技能 schema。'), 'info': ([], '读取本卡当前动作。')}
        schema = action_schema(actions, {'vendor_action_id': {'type': 'string', 'minLength': 1},
                              'vendor_args': {'type': 'object'}, 'confirm_motion': {'type': 'boolean'}})
        schema.update({'x-resource': ['base', 'torso', 'arm_l', 'arm_r'], 'x-is-dangerous': True,
                       'x-completion': {'actions': ['execute'], 'timeout': 310}})
        return tool('arm', 'actuator', 'Y1 原厂 Motion 工作流；任意关节位置 API 尚不能等同原厂动作规划接口。', schema)

    def _instruction(self, args):
        ident, payload = args.get('vendor_action_id'), args.get('vendor_args', {})
        if not isinstance(ident, str) or not ident.strip() or len(ident) > 256 or not isinstance(payload, dict):
            raise ValueError('valid_vendor_action_id_and_args_required')
        return {'actionId': ident, 'args': payload, 'completionTimeoutMs': 30000}

    def _action_name(self):
        return 'execute'
