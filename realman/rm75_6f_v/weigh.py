"""One RM75 visual weigh action: pick, weigh in place, return and release."""

import copy
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from pick_place.completion import Completion
from pick_place.geometry import positions
from pick_place.inputs import MAX_FRAME_AGE, ObservationInputs
from pick_place.motion import ObservationMotion
from pick_place.transfer import Transfer

from .wrist_scale import MAX_SPAN_N, SAMPLE_INTERVAL_S, SIDE, WINDOW, MeasurementError, WristScale, _error, _finite

ACTION = "weigh"
MAX_WAIT_S = 30
SETTLE_S = {"tare": 0.5, "loaded": 0.5, "release": 1.0}
FIRST_TARE_INTERVAL_S = 0.05


def build_weigh(client, config, ros2, *, pick_place):
    return WeighPlugin(client, config.get("weigh", {}), ros2, config.get("safety", {}),
                       pick_place=pick_place)


def _speed(config, safety):
    limit = safety.get("weigh_max_speed_percent", safety.get("max_speed_percent", 10))
    if not _finite(limit) or not 1 <= limit <= 100:
        raise ValueError("Invalid weigh speed limit")
    return min(config["speed_percent"], int(limit))


def _grip_confirmed(before, after):
    # The ZX travel endpoints are 0 and 1000. Use the pick card's endpoint tolerance.
    return all(5 < state["pos"][0] < 995 and abs(state["speed"][0]) <= 1
               for state in (before, after))


def _profile(vision, target, safety, pick_place):
    """Resolve the target and take one snapshot of the pick card settings."""
    if vision.get("enabled") is not True:
        raise MeasurementError("vision_disabled", "工位尚未启用视觉称重")
    targets = vision.get("targets", {})
    if not isinstance(targets, dict):
        raise ValueError("weigh.vision.targets must be a mapping")
    item = {}
    if target is not None:
        item = targets.get(target) if targets else {"label": target}
        if not isinstance(item, dict):
            raise MeasurementError("unknown_target", "请使用 vision.targets 中的物品键")
        if not isinstance(item.get("label"), str) or not item["label"].strip():
            raise ValueError("Missing VOP label")
    for key in ("camera_serial", "endpoint"):
        value = vision.get(key)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"Missing weigh.vision.{key}")
    config = pick_place.motion_config()
    config["speed_percent"] = _speed(config, safety)
    if not _finite(safety["max_motion_seconds"]) or safety["max_motion_seconds"] <= 0:
        raise ValueError("Missing action time limit")
    return config, item


def _select(objects, label):
    matches = [obj for obj in objects if obj["name"].strip().casefold() == label.strip().casefold()]
    if not matches:
        raise MeasurementError("target_missing", "未识别到目标")
    if len(matches) != 1:
        raise MeasurementError("target_ambiguous", "有多个同名目标，请只保留一个")
    obj = matches[0]
    x, y = obj["position"]
    point, = positions({"x": x, "y": y}, ("x", "y"))
    conflicts = sorted({other["name"] for other in objects if other is not obj
                        and list(other["position"]) == point})
    if conflicts:
        raise MeasurementError("label_conflict", "目标中心同时存在其他类别，请核对实物",
                               conflicting_labels=conflicts)
    return point, obj["confidence"]


class _Motion(ObservationMotion):
    def __init__(self, arm, cancel, duration):
        super().__init__(arm, cancel)
        self.deadline = time.monotonic() + duration

    def check_cancel(self):
        super().check_cancel()
        if time.monotonic() >= self.deadline:
            raise MeasurementError("deadline", "动作等待超时")


class _Cycle:
    """One private observation, one exclusive arm lease and one disposable tare."""

    def __init__(self, card, target, config, item, station, wait_s=0):
        self.card, self.target, self.config, self.item = card, target, config, item
        self.wait_s = wait_s
        self.arm, self.inputs, self.station = card.arm, card.inputs, station
        self.cancel = threading.Event()
        self.done = threading.Event()
        self.action_id = "weigh_" + uuid4().hex
        self.completion = Completion("weigh")
        self.stage = "checking"
        self.sent = self.stop_requested = False
        self.stop_error = None
        self.transfer = None
        self.result = {"object": target, "valid": False, "returned": False,
                       "speed_percent": config["speed_percent"], "return_to_pick": True,
                       "side": "right", "experimental": True}
        self.scale = WristScale(card.client, card.settings, clock=card._clock)

    def set_stage(self, stage):
        self.stage = stage

    def send(self, method, *args):
        with self.card._lock:
            self.motion.check_cancel()
            if (not self.arm.connected or not self.arm.motion_enabled
                    or self.arm.status().get("endpoint") != self.station["endpoint"]):
                raise MeasurementError("connection_changed", "设备连接或运动权限已改变")
            if self.stage in ("move_to_observation", "move_to_pick"):
                self._check_inputs()
                if self.stage == "move_to_pick" and time.monotonic() - self.snapshot_time > MAX_FRAME_AGE:
                    raise MeasurementError("stale_scene", "视觉快照已过期")
            self.sent = True
            self.arm.command(method, *args)

    def request_stop(self):
        if self.sent and not self.stop_requested:
            self.stop_requested = True
            try:
                self.arm.command("rm_set_arm_slow_stop")
            except Exception as exc:
                self.stop_error = str(exc)[:200]

    def _check_inputs(self):
        if not self.inputs.info()["fresh"] or self.inputs.identity() != self.source:
            raise MeasurementError("inputs_unavailable", "视觉输入未就绪或相机发生变化")

    def _observe(self):
        self.set_stage("move_to_observation")
        motion = self.motion
        self.source = self.inputs.identity()
        if self.source.get("serial_number") != self.station["camera_serial"]:
            raise MeasurementError("wrong_camera", "相机与工位配置不一致")
        target, frames, initial = motion.move_to_observation(self.config, self.send, self.inputs)
        # The shared observation move has settled. No motion is pending while selecting.
        self.sent = False
        self.set_stage("observe")
        deadline = time.monotonic() + self.wait_s if self.wait_s else None

        def check_scene():
            motion.check_cancel()
            if deadline is not None and time.monotonic() >= deadline:
                raise MeasurementError("target_timeout", "观察位等待目标超时，未抓取")
            self._check_inputs()
            return True

        while True:
            photo, initial = motion.capture_at_observation(self.inputs, target, frames, initial, check_scene)
            self.snapshot_time = time.monotonic()
            if (photo.get("input_identity") != self.source or
                    time.time() - photo["captured_at"] > MAX_FRAME_AGE):
                raise MeasurementError("stale_scene", "视觉快照来源已改变或过期")
            try:
                point, confidence = _select(photo["objects"], self.item["label"])
                break
            except MeasurementError as exc:
                if deadline is None or exc.code != "target_missing":
                    raise
                self.set_stage("wait_target")
        self.result.update(label=self.item["label"], confidence=confidence, position=point,
                           observation_id=self.action_id + "_observation")
        # Construct the same aligned snapshot contract as vision_pick_and_drop.
        metadata = {name: photo[name] for name in ("width", "height", "intrinsics", "depth_scale_m")}
        metadata.update(arm_endpoint=self.arm.status()["endpoint"], pose=initial["pose"], frames=frames,
                        observation_id=self.result["observation_id"], config=self.config,
                        depth_encoding="zlib/uint16-le", depth_aligned_to="color")
        observation = {"metadata": metadata, "result": self.result, "depth_zlib": photo["depth_zlib"]}
        self.transfer = Transfer(self.arm, motion, observation, self.config, [point],
                                 self.send, self.set_stage, return_to_pick=True)
        self.transfer.gripper.verify()

    def _sample(self, key, *, settled_since=None):
        self.transfer.check()
        delay = SETTLE_S[key]
        if settled_since is not None:
            delay = max(0.0, delay - (time.monotonic() - settled_since))
        self.cancel.wait(delay)
        feedback = self.transfer.check()
        for attempt in range(2):
            interval = FIRST_TARE_INTERVAL_S if key == "tare" and attempt == 0 else SAMPLE_INTERVAL_S
            reading = self.scale.sample(self.cancel, interval_s=interval)
            stats = self.scale.stats(reading)
            stats["pose"] = list(feedback["pose"])
            self.result[key] = stats
            feedback = self.transfer.check()
            if not reading.noisy(empty=key == "tare"):
                return reading
            stats["code"] = "unstable_" + key
            if attempt == 0:
                self.result.setdefault("resampled", {})[key] = stats
        if key == "tare":
            raise MeasurementError(stats["code"], "去皮采样波动过大")
        return reading

    def _tare(self, matched_at):
        self.set_stage("tare")
        self.scale.tare(self._sample("tare", settled_since=matched_at))
        self.result["tare"]["state"] = "tared"

    def _weigh(self):
        self.set_stage("weigh")
        before = self.transfer.gripper.state()
        reading = self._sample("loaded")
        after = self.transfer.gripper.state()
        self.result["grip_positions"] = [s["pos"][0] for s in (before, after)]
        self.result["grip_confirmed"] = _grip_confirmed(before, after)
        return reading

    def _close_empty(self):
        t = self.transfer
        t.set_stage("close_empty")
        t.holding_object_possible = True
        t.gripper.move(0)
        # Only retry feedback, never the close command. Match the pick card's settling window.
        stable = 0
        previous = None
        for attempt in range(12):
            if attempt:
                self.cancel.wait(0.15)
            state = t.gripper.state()
            pos, speed, status = (state[key][0] for key in ("pos", "speed", "dof_state"))
            self.result.update(closed_position=pos, closed_speed=speed, closed_dof_state=status)
            at_target = abs(pos) <= 5 and abs(speed) <= 1 and status == 2
            stable = stable + 1 if at_target and (previous is None or abs(pos - previous) <= 2) else 0
            previous = pos
            self.result["close_checks"] = attempt + 1
            self.result["close_best_run"] = max(stable, self.result.get("close_best_run", 0))
            if stable >= 4:
                t.holding_object_possible = False
                self.result["gripper_closed"] = True
                return
        raise MeasurementError("close_unconfirmed", "回位后未连续确认夹爪完全闭合")

    def run(self):
        self.motion = _Motion(self.arm, self.cancel, self.card.safety["max_motion_seconds"])
        self.scale.check_sensor()
        self._observe()
        t = self.transfer
        anchor = t.base(t.reference)
        t.hold(t.reference)
        t.set_stage("move_to_pick")
        top = t.horizontal(t.targets[0])
        top = t.cycle("pick", top, on_pick_ready=self._tare, close_wait_s=0.5)
        self.result["pick_z_mm"] = round(float(t.base(t.pick_pose)[2]) * 1000, 2)
        loaded = self._weigh()
        t.cycle("place", top, leave_open=True)
        self.result["release_z_mm"] = round(float(t.base(t.release_pose)[2]) * 1000, 2)
        self.set_stage("sample_after")
        # Match the tare setting while the gripper is open, then reuse it for the final close.
        matched_at = t.gripper.force(self.config["pick_grip_force"])
        released = self._sample("release", settled_since=matched_at)
        if not self.result["grip_confirmed"]:
            measured = _error("grip_unconfirmed", "夹爪处于行程端点或仍在移动，不能确认夹住物品")
        elif code := self.result["loaded"].get("code") or self.result["release"].get("code"):
            measured = _error(code, "复采后竖直力仍不稳定，未报告重量")
        else:
            measured = self.scale.measure(loaded, released)
        t.set_stage("return")
        t.horizontal(anchor[:2])
        t.hold(t.reference)
        t.check()
        self.result["returned"] = True
        if measured.get("valid"):
            # Preserve the verified reading separately if the final close fails.
            self.result["measurement"] = dict(measured, object=self.target, action_id=self.action_id)
            self._close_empty()
        self.motion.check_cancel()
        t.set_stage("finished")
        self.result.update(t.progress(), recovery_required=False, object_position_verified=False)
        self.result.update(measured)
        self.result.pop("measurement", None)
        self.result["ok"] = self.result["valid"]
        return "completed" if self.result["ok"] else "error"

    def fail(self, exc):
        with self.card._lock:
            self.request_stop()
        if self.sent and not self.stop_error:
            try:
                _Motion(self.arm, threading.Event(), 5).settled()
            except Exception as stop_exc:
                self.stop_error = str(stop_exc)[:200]
        progress = self.transfer.progress() if self.transfer else {}
        for key in ("mass_g", "mass_kg", "raw_kg"):
            self.result.pop(key, None)
        self.result.update(progress)
        cancelled = self.cancel.is_set()
        code = "cancelled" if cancelled else getattr(exc, "code", "hardware_error")
        self.result.update(ok=False, valid=False, state="error", code=code, error=str(exc)[:300],
                           stage=self.stage, recovery_required=bool(self.stop_error or
                           progress.get("holding_object_possible") or
                           (progress.get("release_completed") and not self.result["returned"])))
        if isinstance(exc, MeasurementError) and exc.code == "label_conflict":
            self.result.update(exc.details)
        if self.stop_error:
            self.result["stop_error"] = self.stop_error
        return "cancelled" if cancelled else "error"


class WeighPlugin:
    """Expose one asynchronous weigh action and non-motion status/maintenance actions."""

    def __init__(self, client, settings, ros2, safety, *, pick_place, inputs=None, clock=time.monotonic):
        self.client, self._clock = client, clock
        self._running = True
        self.settings = copy.deepcopy(settings)
        self.pick_place = pick_place
        self.vision = self.settings.get("vision", {})
        self.safety = dict(safety)
        self.arm = client.exclusive_client()
        self.inputs = inputs if inputs is not None else ObservationInputs(ros2)
        self._lock = threading.RLock()
        self._active = self._last_job = None
        self._recovery = self._stopping = False
        self._starting = None

    def get_tool(self):
        schema = action_schema({
            "read": (["action_id"], "传本次 action_id 核对终态。成功时将返回的 summary 原样传给 task_done。省略编号查看设备状态和历史记录。不会运动。"),
            "prepare": (["confirm"], "可选。检查配置、视觉和六维力状态，不运动。"),
            ACTION: (["wait_s", "target", "confirm_motion"],
                     "先移动到观察位拍照，再识别、去皮、抓取、称重，回到抓取位姿松爪。称重有效且回程后合爪。即使目标不存在也会先移动。"),
            "reset": (["confirm", "palm_empty"], "清除称重结果，不松爪、不解除故障锁定。"),
        }, {
            "target": {"type": "string", "minLength": 1,
                       "description": "read 返回 vision.target_mode=vop_label 时填 VOP 标签，如 orange。configured 时从 vision.targets 选取。"},
            "confirm": {"type": "boolean", "description": "确认准备称重或清除记录"},
            "wait_s": {"type": "number", "minimum": 0, "maximum": MAX_WAIT_S, "default": 0,
                       "description": "等待视觉目标的秒数，0 表示只检查一组新帧"},
            "palm_empty": {"type": "boolean", "description": "兼容天轶的空手声明。RM75 重置不松爪，不能解除异常锁定"},
            "confirm_motion": {"type": "boolean", "const": True,
                               "description": "现场人员明确授权本次自动到观察位、抓取、称重和放回"},
            "action_id": {"type": "string", "description": "weigh 返回的完整动作编号，供 read 核对"},
        })
        required = {"prepare": ["confirm"], ACTION: ["target", "confirm_motion"],
                    "reset": ["confirm"]}
        for key, fields in required.items():
            schema["x-action-params"][key]["required"] = fields
        schema["allOf"] = [
            {"if": {"properties": {"action": {"const": key}}}, "then": {"required": fields}}
            for key, fields in required.items()
        ]
        schema["x-completion"] = {"actions": [ACTION],
                                  "timeout": int(self.safety.get("max_motion_seconds", 300)) + 30}
        # Motus skips on_notify narration on a channel held by a pending ACP action.
        schema["x-resource"] = ["arm", "mouth"]
        schema["x-is-dangerous"] = True
        return tool(
            "weigh", "actuator",
            "RM75 视觉称重。read 读取状态，prepare 可选，仅检查准备状态。"
            "weigh 会运动，每次须获本次运动授权并显式传 confirm_motion=true。"
            "自动观察拍照、去皮、夹取、称量，回到抓取位姿松爪，采样补偿后回程，称重成功后合爪。无需另调 observe。"
            "失败后报告原因，不自动调用 observe 或重试。若 recovery_required=true，停止派发动作并提示现场处理。"
            "收到 running 后下一步调用本卡 read 并原样传入 action_id，禁止重复抓取。"
            "仅在 read 返回相同 action_id、status=completed、valid=true 和顶层 mass_g 后播报一次。"
            "运行中、取消、出错或无读数均不报克数。系统通知不能当作工具名或称重结果。"
            "task_done 的 summary 必须原样使用本次 read 返回的 summary，不改写、不追加说明。"
            "returned 仅表示机械臂已回程，物品最终位置未经视觉核实。",
            schema, topic_in=self.inputs.topics())

    def _prepare(self, config):
        if not self.arm.motion_lock.acquire(blocking=False):
            return _error("arm_busy", "机械臂正由其他任务占用")
        try:
            cancel = threading.Event()
            scale = WristScale(self.client, self.settings, clock=self._clock)
            zero = scale.sample(cancel)
            scale.tare(zero)
            check = scale.sample(cancel)
            noisy = zero.noisy(empty=True) or check.noisy(empty=True)
            diagnostic = {"source": "force_data", "axis": "sensor_z",
                          "first": scale.stats(zero), "second": scale.stats(check),
                          "code": "unstable" if noisy else scale.measure(check).get("code", "force_change")}
            if config is None:
                return _error("inputs_unavailable", "视觉未启动，已读取静态力数据",
                              moved=False, force_check=diagnostic)
            if noisy:
                return _error("unstable_tare", "静态力读数波动较大", moved=False, force_check=diagnostic)
            return {"state": "ready", "side": SIDE, "experimental": True, "moved": False,
                    "speed_percent": config["speed_percent"], "force_check": diagnostic}
        finally:
            self.arm.motion_lock.release()

    def _begin(self, action, args):
        target = None
        if action == "prepare":
            if args.get("confirm") is not True:
                return _error("confirm_required", "请确认准备称重")
        else:
            if args.get("confirm_motion") is not True:
                return _error("confirmation_required", "每次运动须显式传 confirm_motion=true")
            # Agent Core adds _trace_id after the model's arguments are logged.
            extra = args.keys() - {"target", "side", "wait_s", "confirm_motion",
                                   "instance_id", "_tool_name", "_trace_id"}
            if extra:
                return _error("bad_arguments", "称重动作不支持这些参数：" + ", ".join(sorted(extra)))
            target = args.get("target")
            if not isinstance(target, str) or not target.strip():
                return _error("bad_arguments", "请指定目标物品")
            target = target.strip()
            wait_s = args.get("wait_s", 0)
            if not _finite(wait_s) or not 0 <= wait_s <= MAX_WAIT_S:
                return _error("bad_arguments", f"wait_s 须在 0 到 {MAX_WAIT_S} 秒之间")
        if self._recovery:
            return _error("recovery_required", "请先现场确认并安全处理持物或停止状态")
        if not self._running or self._stopping:
            return _error("stopped", "称重卡未运行")
        if self._active is not None or self._starting:
            return _error("busy", "当前卡片正忙")
        if not self.arm.connected:
            return _error("motion_disabled", "机械臂控制器未连接", endpoint=self.arm.status().get("endpoint"))
        if not self.arm.motion_enabled:
            return _error("motion_disabled", "机械臂驱动为只读模式")
        try:
            if not self.inputs.info()["fresh"]:
                if action == "prepare":
                    return self._prepare(None)
                return _error("inputs_unavailable", "请检查同源彩色图、深度、VOP 与标定数据")
            # Pin the live bindings for this job. Explicit station settings take precedence.
            endpoint = self.arm.status()["endpoint"]
            serial = self.inputs.identity().get("serial_number")
            station = {"endpoint": endpoint, "camera_serial": serial, **self.vision}
            config, item = _profile(station, target, self.safety, self.pick_place)
            if endpoint != station["endpoint"]:
                return _error("wrong_controller", "控制器与已验证工位不匹配")
            if serial != station["camera_serial"]:
                return _error("wrong_camera", "相机与工位配置不一致")
            if action == "prepare":
                return self._prepare(config)
            cycle = _Cycle(self, target, config, item, station, wait_s)
        except MeasurementError as exc:
            return _error(exc.code, str(exc))
        except (TypeError, KeyError, ValueError, OverflowError, AttributeError, RuntimeError, OSError) as exc:
            return _error("preflight_failed", str(exc)[:300])
        if not self.arm.motion_lock.acquire(blocking=False):
            return _error("arm_busy", "机械臂正由其他任务占用")
        self._active = cycle
        self._last_job = None
        try:
            threading.Thread(target=self._worker, args=(cycle,), name=cycle.action_id, daemon=True).start()
        except Exception:
            self._active = None
            self.arm.motion_lock.release()
            raise
        return {"state": "running", "action_id": cycle.action_id,
                "next_call": {"action": "read", "action_id": cycle.action_id},
                "message": "称重中，暂不播报。直接调用本卡 read 核对 action_id，仅在 completed 且 valid=true 时播报返回的 mass_g。"}

    def _worker(self, cycle):
        try:
            status = cycle.run()
            with self._lock:
                cycle.motion.check_cancel()
                self._finish(cycle, status)
        except Exception as exc:
            status = cycle.fail(exc)
            with self._lock:
                self._finish(cycle, status)
        try:
            # ACP releases the resource barrier. Only the matching read supplies a reportable mass.
            notice = {key: cycle.result[key] for key in ("ok", "code", "error", "recovery_required")
                      if key in cycle.result}
            notice["next_call"] = {"action": "read", "action_id": cycle.action_id}
            callback, error = cycle.completion.send(cycle.action_id, status, notice)
        except Exception as exc:
            callback, error = "failed", str(exc)[:300]
        with self._lock:
            if self._last_job and self._last_job["action_id"] == cycle.action_id:
                self._last_job["callback"] = callback
                if error:
                    self._last_job["callback_error"] = error

    def _finish(self, cycle, status):
        if status == "cancelled":
            cycle.result.pop("measurement", None)
        self._last_job = {"action_id": cycle.action_id, "status": status,
                          "result": cycle.result, "callback": "pending"}
        self._recovery = cycle.result["recovery_required"]
        self._active = None
        if not self._recovery:
            self.arm.motion_lock.release()
        cycle.done.set()

    def _cancel(self, cycle):
        cycle.cancel.set()
        cycle.request_stop()
        return {"state": "stopping", "action_id": cycle.action_id}

    def start(self):
        with self._lock:
            self._running = True

    def stop(self):
        with self._lock:
            self._stopping = True
            if self._starting is not None:
                self._starting.set()
            cycle = self._active
            if cycle:
                self._cancel(cycle)
        try:
            if cycle:
                cycle.done.wait()
            self.inputs.stop()
            with self._lock:
                self._running = False
        finally:
            with self._lock:
                self._stopping = False

    def _read_action(self, action_id):
        if self._active and self._active.action_id == action_id:
            return {"state": "running", "action_id": action_id, "stage": self._active.stage,
                    "busy": True, "valid": False}
        job = self._last_job
        if not job or job["action_id"] != action_id:
            return _error("unknown_action", "未找到本次称重记录，不能引用其他任务的重量")
        result = job["result"]
        if (job["status"] != "completed" or self._recovery
                or not all(result.get(k) is True for k in ("ok", "valid", "returned"))
                or not _finite(result.get("mass_g"))):
            return _error(result.get("code", "invalid_result"), result.get("error", "无有效称重结果"),
                          action_id=action_id, status=job["status"], recovery_required=self._recovery,
                          returned=result.get("returned", False), gripper_closed=result.get("gripper_closed", False))
        target = result["object"]
        name = {"orange": "橘子", "baseball": "棒球"}.get(target.casefold(), target)
        closed = result.get("gripper_closed") is True
        summary = f"{name}称重结果为 {result['mass_g']:.1f} 克。机械臂已回程" + ("，夹爪已合上。" if closed else "。")
        return {"state": "weighed", "action_id": action_id, "status": "completed",
                "mass_g": result["mass_g"], "object": target, "summary": summary,
                "ok": True, "valid": True, "returned": True,
                "gripper_closed": closed,
                "object_position_verified": result.get("object_position_verified", False)}

    def dispatch(self, action, args):
        args = args or {}
        if args.get("side", SIDE) != SIDE:
            return _error("bad_side", "RM75 单臂仅支持 right")
        if action == "stop":
            self.stop()
            return {"state": "idle", "recovery_required": self._recovery}
        if action == "start":
            with self._lock:
                if self._active or self._starting or self._stopping:
                    return _error("busy", "当前卡片正忙")
                token = self._starting = threading.Event()
            try:
                self.inputs.start(args, cancel=token)
                with self._lock:
                    if token.is_set():
                        return {"state": "idle"}
                    self._running = True
            except Exception as exc:
                return _error("inputs_unavailable", str(exc)[:300])
            finally:
                with self._lock:
                    self._starting = None
            return self.dispatch("info", {})
        if action in ("info", "read"):
            with self._lock:
                if action == "read" and "action_id" in args:
                    return self._read_action(args["action_id"])
                active = self._active
                last = self._last_job["result"] if self._last_job else {}
                speed = (active.config["speed_percent"] if active
                         else _speed(self.pick_place.motion_config(), self.safety))
                data = {
                    "state": "read" if action == "read" else ("ready" if self._running else "idle"),
                    "side": SIDE, "experimental": True, "busy": active is not None,
                    "speed_percent": speed, "return_to_pick": True,
                    "force_axis": "sensor_z", "close_after_return": True,
                    "samples_per_window": WINDOW, "settle_s": dict(SETTLE_S),
                    "max_span_n": MAX_SPAN_N,
                    "recovery_required": self._recovery,
                    "last_error": last.get("code"), "last_holding_object_possible": last.get("holding_object_possible"),
                    "last_measurement": None, "calibrated": self.settings.get("scale") is not None,
                }
                targets = self.vision.get("targets", {})
                mode = "configured" if targets else "vop_label"
                data["vision"] = {
                    "inputs": self.inputs.info(), "recovery_required": self._recovery,
                    "action_id": active.action_id if active else None,
                    "stage": active.stage if active else None,
                    "last": copy.deepcopy(self._last_job),
                    "config_source": "vision_pick_and_drop",
                    "enabled": self.vision.get("enabled") is True,
                    "target_mode": mode if isinstance(targets, dict) else "invalid",
                    "targets": list(targets) if isinstance(targets, dict) else []}
                if self._last_job:
                    if self._last_job["status"] == "completed":
                        data["last_measurement"] = copy.deepcopy(last)
                    elif self._last_job["status"] == "error":
                        data["last_measurement"] = copy.deepcopy(last.get("measurement"))
            return data
        with self._lock:
            if action in ("prepare", ACTION):
                return self._begin(action, args)
            if action == "cancel":
                # Keep direct calls from older clients working without advertising this action.
                if not self._active or args.get("action_id") != self._active.action_id:
                    return _error("unknown_action", "需指定当前运行的视觉称重任务")
                return self._cancel(self._active)
            if self._active or self._stopping:
                return _error("busy", "请等待本次任务结束")
            if action == "reset":
                if args.get("confirm") is not True:
                    return _error("confirm_required", "请确认清除称量记录")
                if "palm_empty" in args and not isinstance(args["palm_empty"], bool):
                    return _error("bad_arguments", "palm_empty 须为布尔值")
                if self._recovery:
                    return _error("recovery_required", "现场处理异常后再重置")
                self._last_job = None
                return {"state": "reset", "side": SIDE, "moved": False}
            if action == "calibrate":
                scale = args.get("scale")
                if not _finite(scale) or scale <= 0:
                    return _error("scale_out_of_range", "scale 必须为有限正数")
                self.settings["scale"] = scale
                return {"state": "calibrated", "scale": scale}
            if action == "config":
                return _error("bad_arguments", "请在 vision_pick_and_drop 卡上设置抓取参数")
            return _error("unsupported_action", "不支持该动作，请刷新称重卡")
