"""山猫 M20 Pro 原厂单点导航的机体相对位姿入口。"""

from __future__ import annotations

import logging
import math
import threading
import time
from contextlib import contextmanager
from uuid import uuid4

from common.snapshot_archive import CompletionGate, acp_notify
from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.relative_motion import (
    EmergencyStop, FeedbackError, read_motion, require_motion_source,
)
from deep_robotics.lynx_m20.relative_pose import (
    goal_items, parse_offset, parse_pose, pose_error, require_localized, target_pose,
)
from deep_robotics.lynx_m20.relative_ros import RosRelative


class _Admission(str):
    __slots__ = ()
    require_response_write = True
    response_mark = "relativeloco_admitted"


def _items(reply, kind, command):
    body = reply.get("PatrolDevice") if isinstance(reply, dict) else None
    if not isinstance(body, dict) or any(
        type(body.get(key)) is not int or body[key] != expected
        for key, expected in (("Type", kind), ("Command", command))
    ) or not isinstance(body.get("Items"), dict):
        raise ValueError(f"无法识别 {kind}/{command} 回执")
    return body["Items"]


def _task(items):
    code = items.get("ErrorCode")
    if type(code) is int and code not in (0, 0x2300, 0x2302):
        if code == 0xA341:
            raise ValueError("原厂导航已有其他任务 0xA341")
        raise ValueError(f"原厂导航异常 0x{code:04X}")
    if any(type(items.get(k)) is not int for k in ("Status", "ErrorCode", "Value")):
        raise ValueError("导航回执缺少有效的状态、错误码或目标编号")
    status, code = items["Status"], items["ErrorCode"]
    if code == 0x2302 and status in (0, 4):
        return "cancelled"
    if code == 0x2300 and status in (0, 4):
        return "completed"
    if code:
        raise ValueError(f"原厂导航异常 0x{code:04X}")
    if status in (0, 4):
        return "idle" if status == 0 else "completed"
    if status in (2, 3):
        return "running"
    raise ValueError(f"导航状态 {status}，禁止继续")


_STAGES = {
    "ros_check": "ROS 2 检查", "ros_control": "ROS 2 控制",
    "admission": "受理回执", "navigation_status": "导航状态 1007/1",
    "origin": "起点定位 1007/2", "submit": "目标下发 1003/1",
    "navigating": "导航中", "verify": "终点复核",
}


def _progress(snapshot):
    if snapshot["state"] == "cancelling":
        return "正在取消，尚未确认停稳，请查状态并现场核实。"
    if snapshot["state"] == "error":
        sent = {True: "目标已写出", False: "未发目标", None: "写入不明"}[snapshot.get("goal_sent")]
        if snapshot.get("transport") == "ros2":
            sent = {True: "已发速度", False: "未发速度", None: "发布不明"}[snapshot["command_sent"]]
        stage = _STAGES.get(snapshot.get("stage"), "任务")
        warning = "停稳未确认！禁止重发，请现场核实。" if snapshot.get("stop_unconfirmed") else ""
        return f"{stage}，{sent}。{warning}{snapshot['error']}。"
    if snapshot["state"] == "completed":
        return (f"到达反馈已通过，位置误差 {snapshot['distance_m']:.3f} 米，"
                f"朝向误差 {snapshot['yaw_error_deg']:.1f}°。请现场核对。")
    if snapshot["state"] == "navigating" and snapshot.get("transport") == "ros2":
        if snapshot["stage"] == "verify":
            return "已发零速，正在核验终点和停稳情况。"
        return "ROS 2 速度控制中，停止请选 stop 并执行。"
    return {
        "idle": "本卡无任务。ROS 2 移动和 run 均会请求真机移动。",
        "queued": "已受理，勿重复执行。选「查状态」执行或点 ⓘ 看结果。停止请选 stop 执行。",
        "navigating": "目标已写出，正在核验终点。" if snapshot.get("stage") == "verify"
                      else "导航中，勿重复执行。需要中止请选 stop 并执行。",
        "cancelled": "任务已取消，请现场核实停稳。",
    }[snapshot["state"]]


class RelativeLoco:
    PREFIX = "relativeloco"
    TIMEOUT = 90.0
    POLL = 0.4

    def __init__(self, nodes):
        self.nodes = nodes
        self._lock = threading.Lock()
        self._gate = CompletionGate()
        self._failed_response = None
        self._checking = False
        self._worker = None
        self._cancel = threading.Event()
        self._closed = False
        self._other_writes = 0
        self._last_write = 0.0
        self._uncertain = False
        self._stop_generation = None
        self._motion_stamp = None
        self._emergency = threading.Event()
        self._last = {"state": "idle"}

    def get_tool(self):
        # Core hides lifecycle stop from the action menu. Expose our own cancel as stop.
        schema = action_schema({
            "ros2": (["x_m", "y_m", "yaw_deg"], "ROS 2 低速相对移动，不规划绕障"),
            "cancel": ([], "取消本卡任务，现场确认停稳后可再次执行以复核"),
            "status": ([], "查看最近一次任务，不发设备指令"),
            "check_ros2": ([], "只读检查 ROS 2 和定位条件，不发布控制"),
            "run": (["x_m", "y_m", "yaw_deg"], "原厂自主导航相对移动"),
            "check": ([], "只读查询当前地图定位，不移动、不重置定位"),
        }, {
            "x_m": {"type": "number", "minimum": -3, "maximum": 3,
                    "description": "前进为正，后方为负（米）。留空为 0"},
            "y_m": {"type": "number", "minimum": -3, "maximum": 3,
                    "description": "左正右负（米）。留空为 0，合计不超过 3 米"},
            "yaw_deg": {"type": "number", "minimum": -180, "maximum": 180,
                        "description": "左转为正，右转为负（度）。留空保持原朝向"},
        })
        schema["properties"]["action"].update(
            description="ros2 和 run 请求真机移动，stop 请求停止。检查和查状态不移动",
            oneOf=[{"const": "ros2", "title": "ROS 2 移动（无绕障）"}, {"const": "cancel", "title": "stop"},
                   {"const": "status", "title": "查状态（不动作）"},
                   {"const": "check_ros2", "title": "检查 ROS 2（不动作）"},
                   {"const": "run", "title": "run（原厂导航）"},
                   {"const": "check", "title": "检查定位（不动作）"}],
        )
        schema["x-completion"] = {"actions": ["ros2", "run"], "timeout": 120}
        schema["x-is-dangerous"] = True
        schema["x-resource"] = "base"
        return tool(self.PREFIX, "actuator", "山猫 M20 Pro 相对移动。前、左位移和最终偏航均相对起始机体。"
                    "仅限已定位平地。ros2 直接发速度，无绕障。run 走原厂导航，stop 请求停止。", schema)

    def start(self):
        pass

    def stop(self):
        with self._lock:
            self._closed = True
            worker = self._worker
            self._cancel.set()
        if worker is not None:
            worker.join(timeout=22)

    def response_sent(self, action_id):
        if isinstance(action_id, _Admission):
            self._gate.release(action_id)

    def response_failed(self, action_id):
        if isinstance(action_id, _Admission):
            with self._lock:
                if self._last.get("action_id") == action_id:
                    self._failed_response = action_id
            self._gate.release(action_id)

    @contextmanager
    def other_control(self, interrupt=False):
        """Serialize admission, never hold the lock across a TCP round trip."""
        with self._lock:
            if interrupt:
                self._cancel.set()
            elif self._worker or self._uncertain:
                raise ValueError("relativeloco 占用底盘或停止未确认，先取消并核对")
            self._other_writes += 1
            active = self._worker is not None
        try:
            yield active
        finally:
            with self._lock:
                self._other_writes -= 1
                self._last_write = time.monotonic()

    def cancel(self):
        with self._lock:
            if self._worker is None:
                return {"message": "本卡无进行中任务，未发送取消，请现场核实停稳。",
                        "state": "idle", "stop_unconfirmed": self._uncertain}
            self._cancel.set()
            return self._snapshot()

    def _snapshot(self):
        # Caller holds _lock. Do not overwrite the worker's terminal result.
        snapshot = dict(self._last, stop_unconfirmed=self._uncertain)
        if self._worker and self._cancel.is_set():
            snapshot.update(state="cancelling", stop_unconfirmed=True)
        return {"message": _progress(snapshot), **snapshot}

    def _check_estop(self):
        # ROS and the native heartbeat are independent sources. A fresh unsafe
        # or malformed reading must never be masked by a clear reading elsewhere.
        sample = self.nodes.native.latest_estop()
        if not isinstance(sample, tuple) or len(sample) != 2 or not isinstance(sample[1], dict):
            raise ValueError("原厂硬急停反馈格式无效")
        received, report = sample
        if received is not None and (type(received) not in (int, float) or not math.isfinite(received)):
            raise ValueError("原厂硬急停反馈时间无效")
        if report.get("state") in ("invalid", "error"):
            raise ValueError("硬急停触发或状态未知，原厂 1002/6 报文无效")
        with self.nodes.lock:
            now = time.monotonic()
            ros_at = self.nodes._received_at.get("hard_estop")
            ros = self.nodes.values.get("hard_estop")
        sources = {}
        if ros_at is not None and 0 <= now - ros_at < 2.5:
            sources["/HES_STATUS"] = [ros[k] for k in ("value", "data")
                                      if isinstance(ros, dict) and k in ros]
        if received is not None and 0 <= now - received < 2.5:
            body = report.get("PatrolDevice", {})
            items = body.get("Items", {})
            if body.get("Type") == 1002 and body.get("Command") == 6 and isinstance(items, dict):
                codes = [part["HES"] for part in (items, items.get("BasicStatus"))
                         if isinstance(part, dict) and "HES" in part]
                if codes:
                    sources["1002/6"] = codes
        if not sources:
            raise ValueError("硬急停反馈缺失或过期，请查 /HES_STATUS 和原厂 1002/6 的 HES")
        for values in sources.values():
            if not values or any(type(code) is not int or code != 0 for code in values):
                raise EmergencyStop("硬急停触发或状态未知，请现场核查")
        return "、".join(sources)

    def _stop_counters(self):
        return (getattr(self.nodes, "_motion_stop_generation", 0),
                getattr(self.nodes.native, "estop_generation", 0))

    def _emergency_seen(self):
        return self._emergency.is_set() or (
            self._stop_generation is not None and self._stop_generation != self._stop_counters())

    def _check_motion(self, stationary=False, *, after=0.0, require_rl=True, ros=False):
        try:
            self._check_estop()
            sample = read_motion(self.nodes, stationary=stationary, after=after, require_rl=require_rl, ros=ros)
            if self._stop_generation is not None and self._emergency_seen():
                raise EmergencyStop("任务期间收到急停反馈，等待现场确认")
            return sample
        except EmergencyStop:
            if self._stop_generation is not None:
                self._emergency.set()
            raise

    def _verify_stopped(self, *, samples=1):
        # Never reuse the stationary sample taken before a goal or cancel.
        after = time.monotonic()
        until = after + 0.8
        previous = None
        ros = samples > 1
        while time.monotonic() < until:
            with self.nodes.lock:
                received = self.nodes._received_at.get("motion_info", 0)
            if received > after and (previous is None or received > previous.received_at):
                require_motion_source(self.nodes)
                sample = self._check_motion(stationary=True, require_rl=False, ros=ros)
                sample.check_stamp(self._motion_stamp)
                if sample.sampled_at > after and (previous is None or sample.newer_than(previous)):
                    samples -= 1
                    if not samples:
                        return
                    previous = sample
            time.sleep(0.02)
        raise ValueError("缺少动作后的新运动反馈")

    def _pose(self):
        started = time.monotonic()
        items = _items(self.nodes.native.request(1007, 2), 1007, 2)
        pose = parse_pose(items, query_location=lambda: _items(
            self.nodes.native.request(2002, 1), 2002, 1))
        if time.monotonic() - started >= 1.0:
            raise TimeoutError("定位回包超过 1 秒，位姿已过期")
        return pose, "1007/2" if "Location" in items else "1007/2 + 2002/1"

    def _check_location_status(self):
        items = _items(self.nodes.native.request(2002, 1), 2002, 1)
        require_localized(items)
        obs = items.get("ObsState")
        if type(obs) not in (float, int) or obs != 0:
            raise ValueError("2002/1 ObsState 有障碍或状态未知，不发速度")

    def _check_location(self, *, ros=False):
        # This action must neither contend with a running goal nor replace its result.
        with self._lock:
            if self._worker or self._checking or self._closed:
                raise ValueError("任务进行中或驱动已关闭，请选「查状态」")
            self._checking = True
        try:
            if ros:
                with self._lock:
                    initial, _ = self._check_admission_locked(ros=True)
                controller = RosRelative(self)
                controller.motion_stamp = initial.source_ns
                pose = controller.prepare()
                # A different card can take the chassis during ROS discovery.
                with self._lock:
                    sample, battery = self._check_admission_locked(ros=True)
                sample.check_stamp(controller.motion_stamp)
                return {"message": "ROS 2 检查通过，未发速度。移动无绕障，请现场确认路径安全。",
                        "state": "ok", "transport": "ros2", "command_sent": False,
                        "pose": pose, "motion_feedback": sample.report(), "battery_feedback": battery}
            pose, source = self._pose()
            return {"message": f"Location=0 定位正常（{source}）。仅检查定位，未发目标。",
                    "state": "ok", "goal_sent": False, "source": source, "pose": pose}
        except (OSError, ValueError) as exc:
            error = str(exc) or type(exc).__name__
            if ros:
                details = {"motion_feedback": exc.report} if isinstance(exc, FeedbackError) else {}
                return {"message": f"ROS 2 检查失败。{error}。未发速度。",
                        "state": "error", "transport": "ros2", "command_sent": False, "error": error, **details}
            return {"message": f"定位检查失败。{error}。未发目标。",
                    "state": "error", "goal_sent": False, "error": error}
        finally:
            with self._lock:
                self._checking = False

    def _status(self):
        items = _items(self.nodes.native.request(1007, 1), 1007, 1)
        return _task(items), items["Value"]

    def _verify_idle(self):
        with self._lock:
            if self._worker:
                raise ValueError("请等待当前任务结束")
            if not self._uncertain:
                return {"message": "本卡无运行任务，未发送取消，请现场核实停稳。", "state": "idle"}
            previous = self._last
            generation = self._stop_counters()
        require_motion_source(self.nodes)
        current = self._check_motion(require_rl=False, ros=previous.get("transport") == "ros2")
        current.check_stamp(self._motion_stamp)
        if self._status()[0] not in ("idle", "cancelled", "completed"):
            raise ValueError("原厂导航尚未结束")
        self._verify_stopped(samples=2 if previous.get("transport") == "ros2" else 1)
        with self._lock:
            if (previous is not self._last or self._worker or self._other_writes
                    or generation != self._stop_counters()):
                raise ValueError("底盘状态已改变，请重新复核")
            self._uncertain = False
            self._emergency.clear()
        return {"message": "导航已结束，底盘静止反馈通过，本卡已解除联锁。",
                "state": "idle", "stop_verified": True, "stop_unconfirmed": False}

    def dispatch(self, action, args):
        if action in ("info", "start", "status"):
            with self._lock:
                snapshot = self._snapshot()
            if action == "status":
                return snapshot
            model = "已识别为 M20 Pro" if self.nodes.is_pro else "未识别为 M20 Pro，请核对部署型号"
            service = "原厂导航已启用" if self.nodes.native.enabled else "原厂导航未启用"
            try:
                estop = "硬急停来源 " + self._check_estop()
            except ValueError as exc:
                estop = str(exc)
            return {"state": "ready", "pro": self.nodes.is_pro, "last": snapshot,
                    "description": f"{snapshot['message']} {model}，{service}。{estop}。"}
        if action in ("stop", "cancel"):
            result = self.cancel()
            if action == "stop":
                return {**result, "state": "idle", "cancellation": result["state"]}
            if result.get("stop_unconfirmed") and result["state"] == "idle":
                return self._verify_idle()
            return result
        if action not in ("run", "check", "ros2", "check_ros2"):
            raise ValueError("请选择 ros2、run、stop、查状态或检查")
        if not self.nodes.is_pro or not self.nodes.native.enabled:
            raise ValueError("仅支持已启用原厂导航的山猫 M20 Pro，请核对部署型号和 basic_server")
        if action in ("check", "check_ros2"):
            return self._check_location(ros=action == "check_ros2")
        extra = {k for k in args if not k.startswith("_")} - {"x_m", "y_m", "yaw_deg"}
        if extra:
            raise ValueError(f"未知相对位姿参数 {sorted(extra)}")
        offset = parse_offset(args)
        if not any(offset):
            raise ValueError("位移和偏航均为零，请填写本次要移动的距离或转角")
        if action == "ros2":
            RosRelative.validate_offset(offset)
        return self._admit(offset, action == "ros2")

    def _check_power(self, *, cached_only=False):
        # Local motion policy uses the project's low-charge warning level.
        # It never gates cancellation, zero writes or stop reconciliation.
        read = getattr(self.nodes, "battery_feedback", None)
        if not callable(read):
            raise ValueError("无法核实电量，请检查 battery.enabled 和电池订阅")
        battery = read(cached_only=True) if cached_only else read()
        lower = battery.get("min_soc_percent") if isinstance(battery, dict) else None
        if type(lower) is not int or not 0 <= lower <= 100:
            raise ValueError("电量反馈无效")
        if lower <= 20:
            raise ValueError(f"{battery['topic']} 最低电量 {lower}%，相对移动要求两槽均高于 20%")
        return battery

    def _check_admission_locked(self, *, ros):
        """Same chassis checks for read-only ROS preflight and actual admission."""
        if self._closed or self._worker or self._other_writes:
            raise ValueError("底盘忙或驱动已关闭")
        if self._uncertain:
            raise ValueError("停止未确认，请先现场核实停稳，再用 stop 复核")
        with self.nodes._motion_condition:
            if self.nodes._motion_shutdown or self.nodes._motion_command is not None:
                raise ValueError("驱动正在停止或速度流占用底盘")
        if getattr(self.nodes, "_stand_transition", None) is not None:
            raise ValueError("正在切换站立状态")
        sample = self._check_motion(stationary=True, after=self._last_write, ros=ros)
        return sample, self._check_power()

    def _admit(self, offset, ros):
        with self._lock:
            if self._checking:
                raise ValueError("底盘忙，正在检查定位或 ROS 2")
            generation = self._stop_counters()
            sample, _ = self._check_admission_locked(ros=ros)
            self._motion_stamp = sample.source_ns
            self._stop_generation = generation
            self._emergency.clear()
            self._cancel.clear()
            action_id = _Admission("relativeloco_" + uuid4().hex)
            self._gate.open(action_id)
            self._failed_response = None
            self._last = {"state": "queued", "stage": "admission", "goal_sent": False,
                          "action_id": str(action_id)}
            if ros:
                self._last.update(transport="ros2", command_sent=False)
            self._worker = threading.Thread(target=self._run, args=(action_id, offset, ros),
                                            name="m20-relativeloco", daemon=True)
            try:
                self._worker.start()
            except Exception:
                self._worker = None
                self._stop_generation = None
                self._gate.close(action_id)
                self._last = {"state": "error", "error": "任务线程启动失败"}
                raise
            return {"message": _progress(self._last), "state": "queued", "action_id": action_id}

    def _guard(self, deadline, stationary=False, *, ros=False):
        if self._cancel.is_set():
            raise ValueError("收到取消请求")
        self._check_power()
        if time.monotonic() >= deadline:
            raise TimeoutError("相对移动超时")
        return self._check_motion(stationary, ros=ros)

    def _await_goal(self, result, deadline):
        # 1007/1 can refer to a previous goal. Only a matching 1003/1
        # terminal response can advance this action to pose verification.
        while not self._cancel.wait(self.POLL):
            self._guard(deadline)
            try:
                self._pose()
            except (OSError, ValueError) as exc:
                # The same TCP read can carry a rejection as well as a lost fix.
                feedback = self.nodes.native.navigation_goal_feedback()
                if (feedback and feedback.get("request_id") == result["request_id"]
                        and feedback.get("reply_state") == "received"):
                    items = _items(feedback["reply"], 1003, 1)
                    code = items.get("ErrorCode")
                    if type(code) is int and code not in (0, 0x2300, 0x2302):
                        result["needs_cancel"] = False
                        raise ValueError(f"原厂导航拒绝 0x{code:04X}，{exc}") from exc
                raise
            feedback = self.nodes.native.navigation_goal_feedback()
            if not feedback or feedback["request_id"] != result["request_id"]:
                raise ValueError("导航请求编号不匹配")
            if feedback["reply_state"] == "pending":
                continue
            if feedback["reply_state"] != "received":
                raise ValueError("已失去原厂导航连接")
            items = _items(feedback["reply"], 1003, 1)
            # A rejection for a busy navigator must never cancel the other owner's task.
            if items.get("ErrorCode") == 0xA341:
                result["needs_cancel"] = False
            state = _task(items)
            if items["Value"] != 0:
                raise ValueError("导航任务点编号不匹配")
            if state in ("completed", "cancelled"):
                result["needs_cancel"] = False
            if state != "completed":
                raise ValueError(f"任务未报告到达，状态 {state}")
            return
        raise ValueError("收到取消请求")

    def _verify_target(self, result, deadline, offset):
        # Re-read *after* the terminal reply. A status flag or a pre-turn
        # position alone does not prove the final pose.
        distance = math.hypot(*offset[:2])
        eps_m = min(0.10, distance / 2) if distance else 0.10
        eps_deg = min(5, abs(offset[2]) / 2) if offset[2] else 5
        consecutive = 0
        for _ in range(5):
            after = time.monotonic()
            self._cancel.wait(self.POLL)
            self._guard(deadline)
            actual, _ = self._pose()
            self._guard(deadline)
            require_motion_source(self.nodes)
            sample = self._check_motion(stationary=True, after=after)
            sample.check_stamp(self._motion_stamp)
            self._motion_stamp = sample.source_ns
            error = pose_error(actual, result["target"])
            result.update(actual=actual, **error)
            if error["distance_m"] <= eps_m and error["yaw_error_deg"] <= eps_deg:
                consecutive += 1
                if consecutive == 2:
                    return
            else:
                consecutive = 0
        raise ValueError("终点位置或朝向超出容差")

    def _abort(self, result):
        # Cancel is global on the robot. Never retry a write, and never
        # infer a physical stop solely from the cancellation acknowledgement.
        result["stop_unconfirmed"] = True
        def still_owned():
            feedback = self.nodes.native.navigation_goal_feedback()
            if ("request_id" not in result or not feedback
                    or feedback.get("request_id") != result["request_id"]
                    or feedback.get("reply_state") != "pending"
                    or feedback.get("active_confirmed") is not True):
                raise ValueError("无法确认仍是本卡的活动目标，未发全局取消，请现场核实")

        try:
            if "request_id" not in result:
                raise ValueError("写入结果未知，未发全局取消")
            # Drain a queued rejection before deciding. The global status and
            # default point 0 alone cannot identify the owner of an active goal.
            for attempt in range(2):
                state, value = self._status()
                if state != "running" or value != 0:
                    raise ValueError("未确认原厂仍在执行本卡目标，未发全局取消")
                feedback = self.nodes.native.navigation_goal_feedback()
                if (not feedback or feedback.get("request_id") != result["request_id"]
                        or feedback.get("reply_state") != "pending" or feedback.get("active_confirmed")):
                    break
                # A matching progress frame can follow the global status.
                # Allow one more bounded read, never retry a cancel write.
                if attempt == 0:
                    time.sleep(0.05)
            still_owned()
            reply = _items(self.nodes.native.request(1004, 1, before_send=still_owned), 1004, 1)
            code = reply.get("ErrorCode")
            if type(code) is not int or code != 0:
                raise ValueError("原厂未确认取消")
            result["cancel_acknowledged"] = True
            state, _ = self._status()
            if state not in ("idle", "cancelled"):
                raise ValueError("未确认导航已取消")
            self._verify_stopped()
            result["stop_unconfirmed"] = False
        except Exception as exc:
            result["cancel_error"] = str(exc)

    def _run(self, action_id, offset, ros):
        result = {"action_id": str(action_id), "arrival_verified": False,
                  "stage": "admission", "goal_sent": False}
        if ros:
            result.update(transport="ros2", command_sent=False)
        deadline = time.monotonic() + self.TIMEOUT

        def stage(name):
            result["stage"] = name
            with self._lock:
                self._last.update({k: v for k, v in result.items() if k != "needs_cancel"})

        try:
            if not self._gate.wait(action_id, timeout=3):
                raise ValueError("未收到调用响应完成通知")
            with self._lock:
                if self._failed_response == action_id:
                    raise ValueError("受理回执写入失败")
            initial = self._guard(deadline, stationary=True, ros=ros)
            initial.check_stamp(self._motion_stamp)
            self._motion_stamp = initial.source_ns
            if ros:
                controller = RosRelative(self)
                controller.motion_stamp = self._motion_stamp
                try:
                    controller.run(result, offset, deadline, stage)
                finally:
                    # Retain the last source clock for error cleanup and later stop verification.
                    self._motion_stamp = controller.motion_stamp
                return
            require_motion_source(self.nodes)
            stage("navigation_status")
            state, _ = self._status()
            if state == "running":
                raise ValueError("原厂导航正在执行其他任务")
            self._guard(deadline, stationary=True)
            stage("origin")
            send_by = min(deadline, time.monotonic() + 1.0)
            start, source = self._pose()
            target = target_pose(start, offset)
            result.update(start=start, target=target, location_source=source)
            stage("submit")

            @contextmanager
            def write_goal():
                # Serialize only the final commit and sendall with cancel().
                # No feedback acquisition or waiting for a reply under this lock.
                with self._lock:
                    if self._closed or self._cancel.is_set():
                        raise ValueError("已取消，未下发目标")
                    if self._emergency_seen():
                        raise EmergencyStop("下发目标前收到急停反馈，等待现场确认")
                    if time.monotonic() >= send_by:
                        raise TimeoutError("起点已过期，未下发目标")
                    result.update(needs_cancel=True, goal_sent=None, stop_unconfirmed=True)
                    self._last["goal_sent"] = None
                    yield
                    result["goal_sent"] = self._last["goal_sent"] = True

            def before_send():
                require_motion_source(self.nodes)
                self._guard(send_by, stationary=True).check_stamp(self._motion_stamp)
                return write_goal()

            sent = self.nodes.native.submit_navigation_goal(goal_items(target), before_send=before_send)
            if sent.get("state") != "submitted":
                raise ValueError("原厂导航不可用")
            result.update(state="navigating", request_id=sent["request_id"])
            stage("navigating")
            self._await_goal(result, deadline)
            stage("verify")
            self._verify_target(result, deadline, offset)
            result.update(state="completed", arrival_verified=True, stop_unconfirmed=False)
        except Exception as exc:
            result.update(error=str(exc) or type(exc).__name__,
                          state="cancelled" if self._cancel.is_set() else "error")
            if isinstance(exc, FeedbackError):
                result["motion_feedback"] = exc.report
            if (ros and result.get("command_sent") is True and result.get("zero_frames") == 3
                    and not result.get("publish_uncertain") and not self._emergency_seen()):
                try:
                    self._verify_stopped(samples=2)
                    result["stop_unconfirmed"] = False
                except Exception as stop_error:
                    result["cancel_error"] = str(stop_error)
            if result.get("needs_cancel"):
                self._abort(result)
            if result.get("stop_unconfirmed"):
                result["state"] = "error"
        finally:
            result.pop("needs_cancel", None)
            with self._lock:
                if self._emergency_seen():
                    result.update(state="error", stop_unconfirmed=True, arrival_verified=False)
                    if "急停" not in result.get("error", ""):
                        result["error"] = "任务期间收到急停反馈，等待现场确认" + (
                            "，" + result["error"] if result.get("error") else "")
                self._stop_generation = None
                self._uncertain = result.get("stop_unconfirmed", False)
                self._last = result
                self._worker = None
            if result["state"] == "error":
                logging.getLogger(__name__).warning(
                    "relativeloco %s stage=%s goal_sent=%s command_sent=%s request_id=%s error=%s cancel_error=%s",
                    action_id, result["stage"], result["goal_sent"], result.get("command_sent"), result.get("request_id"),
                    result.get("error"), result.get("cancel_error"))
            acp_notify(str(action_id), result["state"], result, self.PREFIX)
