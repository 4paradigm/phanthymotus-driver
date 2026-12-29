"""One RM75 visual weigh action: pick, weigh in place, return and release."""

import copy
import threading
import time
from uuid import uuid4

from common.vendor_runtime import action_schema, tool
from hardware import motion_speed_limit
from numeric import is_finite_number
from pick_place.completion import Completion
from pick_place.geometry import positions
from pick_place.gripper import POSITION_TOLERANCE, Gripper
from pick_place.inputs import MAX_FRAME_AGE, ObservationInputs
from pick_place.motion import ObservationMotion, pose_close
from pick_place.observation import make_observation
from pick_place.transfer import Transfer
from wrist_scale import MAX_SPAN_N, SAMPLE_INTERVAL_S, WINDOW, MeasurementError, WristScale, error_result

ACTION = "weigh"
ACTION_PARAMS = {
    "read": ["action_id"],
    "prepare": ["confirm"],
    ACTION: ["wait_s", "target", "confirm_motion"],
    "reset": ["confirm", "palm_empty"],
}
DEFAULT_MOTION_SECONDS = 300
MAX_WAIT_S = 30
STOP_SETTLE_S = 5
SETTLE_S = {"tare": 0.5, "loaded": 0.5, "release": 1.0}
FIRST_TARE_INTERVAL_S = 0.05


def build_weigh(client, config, ros2, *, motion_config):
    return WeighPlugin(client, config.get("weigh", {}), ros2, config.get("safety", {}),
                       motion_config=motion_config)


def _speed(config, safety):
    if "max_speed_percent" in safety:
        limit = safety["max_speed_percent"]
        if not is_finite_number(limit) or not 1 <= limit <= 100:
            raise ValueError("Invalid safety.max_speed_percent")
    return min(config["speed_percent"], motion_speed_limit(safety))


def _motion_seconds(safety):
    seconds = safety.get("max_motion_seconds", DEFAULT_MOTION_SECONDS)
    if not is_finite_number(seconds) or seconds <= 0:
        raise ValueError("Invalid safety.max_motion_seconds")
    return seconds


def _grip_confirmed(before, after):
    return all(POSITION_TOLERANCE < state["pos"][0] < 1000 - POSITION_TOLERANCE
               and abs(state["speed"][0]) <= 1 for state in (before, after))


def _profile(vision, target, safety, motion_config):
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
    config = motion_config()
    config["speed_percent"] = _speed(config, safety)
    return config, item


def _select(objects, label):
    matches = [obj for obj in objects if obj["name"].strip().casefold() == label.strip().casefold()]
    if not matches:
        raise MeasurementError("target_missing", "未识别到目标")
    if len(matches) != 1:
        raise MeasurementError("target_ambiguous", "有多个同名目标，请只保留一个")
    obj = matches[0]
    try:
        x, y = obj["position"]
        point, = positions({"x": x, "y": y}, ("x", "y"))
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise MeasurementError("invalid_target_position", "视觉目标坐标须为 [-1, 1] 范围内的两个数值") from exc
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
        self.motion_seconds = _motion_seconds(card.safety)
        self.arm, self.inputs, self.station = card.arm, card.inputs, station
        self.cancel = threading.Event()
        self.done = threading.Event()
        self.action_id = f"{card.PREFIX}_{uuid4().hex}"
        self.completion = Completion(card.PREFIX)
        self.stage = "checking"
        self.sent = self.stop_requested = False
        self.stop_error = None
        self.transfer = None
        self.result = {"object": target, "valid": False, "returned": False,
                       "speed_percent": config["speed_percent"], "return_to_pick": True,
                       "experimental": True}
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

        def check_observation_pose():
            current = motion.read()
            if (not current["idle"] or motion.frames() != frames
                    or not pose_close(current["pose"], initial["pose"], distance=0.001, angle=1)):
                raise MeasurementError("observation_changed", "夹爪检查期间观察位或坐标系发生变化")

        Gripper(self.arm, motion, self.send, check_observation_pose).verify()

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
        self.result.update(label=self.item["label"], confidence=confidence, position=point, position_normalized=True,
                           observation_id=self.action_id + "_observation")
        observation = make_observation(photo, self.result["observation_id"], self.config, initial, frames,
                                       endpoint=self.station["endpoint"])
        self.transfer = Transfer(self.arm, motion, observation, self.config, [point],
                                 self.send, self.set_stage, return_to_pick=True)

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
        if not t.gripper.wait_for_position(0, diagnostics=self.result):
            raise MeasurementError("close_unconfirmed", "回位后未连续确认夹爪完全闭合")
        t.holding_object_possible = False
        self.result["gripper_closed"] = True

    def run(self):
        self.motion = _Motion(self.arm, self.cancel, self.motion_seconds)
        self.scale.check_sensor()
        self._observe()
        t = self.transfer
        anchor = t.base(t.reference)
        t.hold(t.reference)
        t.set_stage("move_to_pick")
        top = t.horizontal(t.targets[0])
        top = t.cycle("pick", top, on_pick_ready=self._tare)
        self.result["pick_z_mm"] = round(float(t.base(t.pick_pose)[2]) * 1000, 2)
        loaded = self._weigh()
        t.cycle("place", top, leave_open=True)
        self.result["release_z_mm"] = round(float(t.base(t.release_pose)[2]) * 1000, 2)
        self.set_stage("sample_after")
        # Match the tare setting while the gripper is open, then reuse it for the final close.
        matched_at = t.gripper.force(self.config["pick_grip_force"])
        released = self._sample("release", settled_since=matched_at)
        if not self.result["grip_confirmed"]:
            measured = error_result("grip_unconfirmed", "夹爪处于行程端点或仍在移动，不能确认夹住物品")
        elif code := self.result["loaded"].get("code") or self.result["release"].get("code"):
            measured = error_result(code, "复采后竖直力仍不稳定，未报告重量")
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
                _Motion(self.arm, threading.Event(), STOP_SETTLE_S).settled()
            except Exception as stop_exc:
                self.stop_error = str(stop_exc)[:200]
        progress = self.transfer.progress() if self.transfer else {}
        for key in ("mass_g", "mass_kg", "raw_kg", "raw_sensor_mass_g"):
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

    PREFIX = ACTION

    def __init__(self, client, settings, ros2, safety, *, motion_config, inputs=None, clock=time.monotonic):
        self.client, self._clock = client, clock
        self._running = True
        self.settings = copy.deepcopy(settings)
        self.motion_config = motion_config
        self.vision = self.settings.get("vision", {})
        self.safety = dict(safety)
        self.arm = client.exclusive_client()
        self.inputs = inputs if inputs is not None else ObservationInputs(ros2)
        self._lock = threading.RLock()
        self._active = self._last_job = None
        self._recovery = self._stopping = False
        self._starting = None
        self._preparing = None

    def get_tool(self):
        schema = action_schema({
            "read": (ACTION_PARAMS["read"], "传本次 action_id 核对终态。成功时将返回的 summary 原样传给 task_done。省略编号查看设备状态和历史记录。不会运动。"),
            "prepare": (ACTION_PARAMS["prepare"], "可选。检查配置、视觉和六维力状态，不运动。"),
            ACTION: (ACTION_PARAMS[ACTION],
                     "先移动到观察位拍照，再识别、去皮、抓取、称重，回到抓取位姿松爪。称重有效且回程后合爪。即使目标不存在也会先移动。"),
            "reset": (ACTION_PARAMS["reset"], "清除记录。持物异常经现场人员处理并确认空爪后，核验静止并解除称重锁。"),
        }, {
            "target": {"type": "string", "minLength": 1,
                       "description": "read 返回 vision.target_mode=vop_label 时填 VOP 标签，如 orange。configured 时从 vision.targets 选取。"},
            "confirm": {"type": "boolean", "description": "确认准备称重或清除记录"},
            "wait_s": {"type": "number", "minimum": 0, "maximum": MAX_WAIT_S, "default": 0,
                       "description": "等待视觉目标的秒数，0 表示只检查一组新帧"},
            "palm_empty": {"type": "boolean", "description": "仅在现场人员明确确认恢复完成且空爪后传 true，不得自行推断"},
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
        try:
            duration = _motion_seconds(self.safety)
        except ValueError:
            duration = DEFAULT_MOTION_SECONDS
        schema["x-completion"] = {"actions": [ACTION], "timeout": int(duration) + 30}
        schema["x-resource"] = "arm"
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "stopmotion"},
                             "on_interrupt_all": {"action": "stopmotion"}}
        schema["x-is-dangerous"] = True
        return tool(
            self.PREFIX, "actuator",
            "RM75 视觉称重。read 读取状态，prepare 可选，仅检查准备状态。"
            "weigh 会运动，每次须获本次运动授权并显式传 confirm_motion=true。"
            "自动观察拍照、去皮、夹取、称量，回到抓取位姿松爪，采样补偿后回程，称重成功后合爪。无需另调 observe。"
            "失败后报告原因，不自动调用 observe 或重试。若 recovery_required=true，停止派发动作并提示现场处理。"
            "收到 running 后下一步调用本卡 read 并原样传入 action_id，禁止重复抓取。"
            "仅在 read 返回相同 action_id、status=completed、valid=true 和顶层 mass_g 后播报一次。"
            "运行中、取消、出错或无读数均不报克数。系统通知不能当作工具名或称重结果。"
            "task_done 的 summary 必须原样使用本次 read 返回的 summary，不改写、不追加说明。",
            schema, topic_in=self.inputs.topics())

    def _prepare(self, config, cancel):
        scale = WristScale(self.client, self.settings, clock=self._clock)
        zero = scale.sample(cancel)
        scale.tare(zero)
        check = scale.sample(cancel)
        noisy = zero.noisy(empty=True) or check.noisy(empty=True)
        diagnostic = {"source": "force_data", "axis": "sensor_z",
                      "first": scale.stats(zero), "second": scale.stats(check),
                      "code": "unstable" if noisy else scale.measure(check).get("code", "force_change")}
        if config is None:
            return error_result("inputs_unavailable", "视觉称重未就绪，已读取静态力数据",
                                moved=False, force_check=diagnostic)
        if noisy:
            return error_result("unstable_tare", "静态力读数波动较大", moved=False, force_check=diagnostic)
        return {"state": "ready", "experimental": True, "moved": False,
                "speed_percent": config["speed_percent"], "force_check": diagnostic}

    def _station_profile(self, target):
        endpoint = self.arm.status()["endpoint"]
        serial = self.inputs.identity().get("serial_number")
        station = dict(self.vision)
        for key, current in (("endpoint", endpoint), ("camera_serial", serial)):
            value = station.get(key)
            if value is None or (isinstance(value, str) and not value.strip()):
                station[key] = current
        config, item = _profile(station, target, self.safety, self.motion_config)
        if endpoint != station["endpoint"]:
            raise MeasurementError("wrong_controller", "控制器与已验证工位不匹配")
        if serial != station["camera_serial"]:
            raise MeasurementError("wrong_camera", "相机与工位配置不一致")
        return config, item, station

    def _begin(self, action, args):
        target = None
        if action == "prepare":
            if args.get("confirm") is not True:
                return error_result("confirm_required", "请确认准备称重")
        else:
            if args.get("confirm_motion") is not True:
                return error_result("confirmation_required", "每次运动须显式传 confirm_motion=true")
            target = args.get("target")
            if not isinstance(target, str) or not target.strip():
                return error_result("bad_arguments", "请指定目标物品")
            target = target.strip()
            wait_s = args.get("wait_s", 0)
            if not is_finite_number(wait_s) or not 0 <= wait_s <= MAX_WAIT_S:
                return error_result("bad_arguments", f"wait_s 须在 0 到 {MAX_WAIT_S} 秒之间")
        with self._lock:
            if self._recovery:
                return error_result("recovery_required", "请先现场确认并安全处理持物或停止状态")
            if not self._running or self._stopping:
                return error_result("stopped", "称重卡未运行")
            if self._active or self._starting or self._preparing:
                return error_result("busy", "当前卡片正忙")
            if not self.arm.connected:
                return error_result("motion_disabled", "机械臂控制器未连接", endpoint=self.arm.status().get("endpoint"))
            if not self.arm.motion_enabled:
                return error_result("motion_disabled", "机械臂驱动为只读模式")
            cycle = config = None
            if action == "prepare":
                _motion_seconds(self.safety)
            if self.inputs.info()["fresh"] and (action == ACTION or self.vision.get("enabled") is True):
                config, item, station = self._station_profile(target)
                if action == ACTION:
                    cycle = _Cycle(self, target, config, item, station, wait_s)
            elif action == ACTION:
                return error_result("inputs_unavailable", "请检查同源彩色图、深度、VOP 与标定数据")
            if not self.arm.motion_lock.acquire(blocking=False):
                return error_result("arm_busy", "机械臂正由其他任务占用")
            if cycle is not None:
                return self._start_cycle(cycle)
            cancel = self._preparing = threading.Event()
        try:
            result = self._prepare(config, cancel)
        finally:
            with self._lock:
                self._preparing = None
                self.arm.motion_lock.release()
        if cancel.is_set():
            return error_result("cancelled", "已取消采样")
        return result

    def _start_cycle(self, cycle):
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

    def start(self):
        with self._lock:
            self._running = True

    def _interrupt_locked(self):
        if self._preparing is not None:
            self._preparing.set()
        cycle = self._active
        if cycle:
            cycle.cancel.set()
            cycle.request_stop()
        return cycle

    def stop(self):
        with self._lock:
            self._stopping = True
            if self._starting is not None:
                self._starting.set()
            cycle = self._interrupt_locked()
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
            return error_result("unknown_action", "未找到本次称重记录，不能引用其他任务的重量")
        result = job["result"]
        if (job["status"] != "completed" or self._recovery
                or not all(result.get(k) is True for k in ("ok", "valid", "returned", "gripper_closed"))
                or not is_finite_number(result.get("mass_g"))):
            return error_result(result.get("code", "invalid_result"), result.get("error", "无有效称重结果"),
                          action_id=action_id, status=job["status"], recovery_required=self._recovery,
                          returned=result.get("returned", False), gripper_closed=result.get("gripper_closed", False))
        target = result["object"]
        calibrated = result.get("calibrated") is True
        mass = result["mass_g"]
        display = f"{mass:.1f}" if calibrated else f"约 {mass:.0f}"
        summary = f"{target}称重结果为 {display} 克。机械臂已回程，夹爪已合上。"
        return {"state": "completed", "action_id": action_id, "status": "completed",
                "mass_g": result["mass_g"], "object": target, "summary": summary,
                "calibrated": calibrated, "scale_source": result.get("scale_source", "default"),
                "warnings": list(result.get("warnings", [])),
                "ok": True, "valid": True, "returned": result["returned"],
                "gripper_closed": result["gripper_closed"],
                "object_position_verified": result.get("object_position_verified", False)}

    def dispatch(self, action, args):
        args = args or {}
        if action in ACTION_PARAMS:
            extra = {key for key in args if not key.startswith("_") and key != "instance_id"} - set(ACTION_PARAMS[action])
            if extra:
                return error_result("bad_arguments", "称重动作不支持这些参数：" + ", ".join(sorted(extra)))
        if action == "stopmotion":
            with self._lock:
                cycle = self._interrupt_locked()
            if cycle:
                cycle.done.wait()
            with self._lock:
                return {"state": "ready" if self._running else "idle", "recovery_required": self._recovery}
        if action == "stop":
            self.stop()
            return {"state": "idle", "recovery_required": self._recovery}
        if action == "start":
            with self._lock:
                if self._active or self._starting or self._preparing or self._stopping:
                    return error_result("busy", "当前卡片正忙")
                token = self._starting = threading.Event()
            try:
                self.inputs.start(args, cancel=token)
                with self._lock:
                    if token.is_set():
                        return {"state": "idle"}
                    self._running = True
            except Exception as exc:
                return error_result("inputs_unavailable", str(exc)[:300])
            finally:
                with self._lock:
                    self._starting = None
            return self.dispatch("info", {})
        if action in ("info", "read"):
            with self._lock:
                if action == "read" and "action_id" in args:
                    return self._read_action(args["action_id"])
                active = self._active
                busy = active is not None or self._preparing is not None
                last = self._last_job["result"] if self._last_job else {}
                try:
                    speed = (active.config["speed_percent"] if active
                             else _speed(self.motion_config(), self.safety))
                except (KeyError, TypeError, ValueError) as exc:
                    return error_result("preflight_failed", str(exc)[:300],
                                  busy=busy, recovery_required=self._recovery)
                data = {
                    "state": "read" if action == "read" else ("ready" if self._running else "idle"),
                    "experimental": True, "busy": busy,
                    "speed_percent": speed, "return_to_pick": True,
                    "force_axis": "sensor_z", "close_after_return": True,
                    "samples_per_window": WINDOW, "settle_s": dict(SETTLE_S),
                    "max_span_n": MAX_SPAN_N,
                    "recovery_required": self._recovery,
                    "last_error": last.get("code"), "last_holding_object_possible": last.get("holding_object_possible"),
                    "last_measurement": None, "calibrated": WristScale.valid_scale(self.settings.get("scale")),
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
        if action in ("prepare", ACTION):
            try:
                return self._begin(action, args)
            except MeasurementError as exc:
                return error_result(exc.code, str(exc))
            except (TypeError, KeyError, ValueError, OverflowError, AttributeError, RuntimeError, OSError) as exc:
                return error_result("preflight_failed", str(exc)[:300])
        with self._lock:
            if self._active or self._preparing or self._stopping:
                return error_result("busy", "请等待本次任务结束")
            if action == "reset":
                if args.get("confirm") is not True:
                    return error_result("confirm_required", "请确认清除称量记录")
                if "palm_empty" in args and not isinstance(args["palm_empty"], bool):
                    return error_result("bad_arguments", "palm_empty 须为布尔值")
                if self._recovery:
                    if args.get("palm_empty") is not True or self._last_job["result"].get("stop_error"):
                        return error_result("recovery_required", "请现场处理停止故障或确认已恢复且空爪")
                    try:
                        self.client.ensure_trajectory_ready()
                        _Motion(self.arm, threading.Event(), STOP_SETTLE_S).settled()
                        self.arm.motion_lock.release()
                    except Exception as exc:
                        return error_result("recovery_required", str(exc)[:200])
                    self._recovery = False
                self._last_job = None
                return {"state": "reset", "moved": False}
            return error_result("unsupported_action", "不支持该动作，请刷新称重卡")
