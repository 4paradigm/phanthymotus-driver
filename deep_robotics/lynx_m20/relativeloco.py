"""山猫 M20 Pro 原厂单点导航的机体相对位姿入口。"""

from __future__ import annotations

import math
import threading
import time
from contextlib import contextmanager
from uuid import uuid4

from common.snapshot_archive import CompletionGate, acp_notify
from common.vendor_runtime import action_schema, tool
from deep_robotics.lynx_m20.relative_pose import (
    goal_items, parse_offset, parse_pose, pose_error, target_pose,
)


class _Admission(str):
    __slots__ = ()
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


def _progress(snapshot):
    if snapshot["state"] == "cancelling":
        return "正在取消，尚未确认停稳，请查状态并现场核实。"
    if snapshot.get("stop_unconfirmed"):
        return "停稳未确认，禁止重发。现场确认停稳后用 stop 复核。"
    if snapshot["state"] == "completed":
        return (f"到达反馈已通过，位置误差 {snapshot['distance_m']:.3f} 米，"
                f"朝向误差 {snapshot['yaw_error_deg']:.1f}°。请现场核对。")
    if snapshot["state"] == "error":
        return f"任务失败，{snapshot['error']}。请核对现场，勿直接重发。"
    return {
        "idle": "本卡无任务。run 会请求实际移动。",
        "queued": "已受理，勿重复执行。点 ⓘ 查结果，停止请选 stop 并执行。",
        "navigating": "导航中，勿重复执行。需要中止请选 stop 并执行。",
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
        self._worker = None
        self._cancel = threading.Event()
        self._closed = False
        self._other_writes = 0
        self._last_write = 0.0
        self._uncertain = False
        self._last = {"state": "idle"}

    def get_tool(self):
        # Core hides lifecycle stop from the action menu. Expose our own cancel as stop.
        schema = action_schema({
            "run": (["x_m", "y_m", "yaw_deg"], "执行一次真机相对移动"),
            "cancel": ([], "取消本卡任务，现场确认停稳后可再次执行以复核"),
        }, {
            "x_m": {"type": "number", "minimum": -3, "maximum": 3,
                    "description": "前进为正，后方为负（米）。留空为 0"},
            "y_m": {"type": "number", "minimum": -3, "maximum": 3,
                    "description": "左正右负（米）。留空为 0，合计不超过 3 米"},
            "yaw_deg": {"type": "number", "minimum": -180, "maximum": 180,
                        "description": "左转为正，右转为负（度）。留空保持原朝向"},
        })
        schema["properties"]["action"].update(
            description="run 立即请求真机移动，stop 请求停止",
            oneOf=[{"const": "run", "title": "run"}, {"const": "cancel", "title": "stop"}],
        )
        schema["x-completion"] = {"actions": ["run"], "timeout": 120}
        schema["x-is-dangerous"] = True
        schema["x-resource"] = "base"
        return tool(self.PREFIX, "actuator", "山猫 M20 Pro 相对移动。前、左位移和最终偏航均相对起始机体。"
                    "仅限已定位平地，run 请求真机移动，stop 请求停止。", schema)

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
                raise ValueError("硬急停触发或状态未知，请现场核查")
        return "、".join(sources)

    def _check_motion(self, stationary=False, *, after=0.0, require_rl=True):
        self._check_estop()
        with self.nodes.lock:
            motion_at = self.nodes._received_at.get("motion_info")
            if motion_at is None or not 0 <= time.monotonic() - motion_at < 1.0:
                raise ValueError("motion_info 无新鲜反馈，请查 /MOTION_INFO")
            if motion_at <= after:
                raise ValueError("缺少动作后的新运动反馈")
            info = self.nodes.values.get("motion_info")
            motion = info.get("data") if isinstance(info, dict) else None
        if not isinstance(motion, dict):
            raise ValueError("无法识别底盘反馈")
        state = motion.get("motion_state")
        code = state.get("state") if isinstance(state, dict) else None
        if type(code) is not int or code not in (0, 1, 2, 3, 4, 17):
            raise ValueError("运动状态未知")
        if require_rl and code != 17:
            raise ValueError(f"当前运动状态 {code}，请确认已站稳并进入可移动状态 17")
        if stationary:
            for key in ("vel_x", "vel_y", "vel_yaw"):
                speed = motion.get(key)
                if type(speed) not in (float, int) or not abs(speed) <= 0.05:
                    raise ValueError("底盘尚未静止或速度未知")

    def _verify_stopped(self):
        # Never reuse the stationary sample taken before a goal or cancel.
        after = time.monotonic()
        while time.monotonic() - after < 0.8:
            with self.nodes.lock:
                if self.nodes._received_at.get("motion_info", 0) > after:
                    break
            time.sleep(0.02)
        self._check_motion(stationary=True, after=after, require_rl=False)

    def _pose(self):
        return parse_pose(_items(self.nodes.native.request(1007, 2), 1007, 2))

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
        if self._status()[0] not in ("idle", "cancelled", "completed"):
            raise ValueError("原厂导航尚未结束")
        self._verify_stopped()
        with self._lock:
            if previous is not self._last or self._worker or self._other_writes:
                raise ValueError("底盘状态已改变，请重新复核")
            self._uncertain = False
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
                    "description": f"山猫相对移动。{model}，{service}。{estop}。{snapshot['message']}"}
        if action in ("stop", "cancel"):
            result = self.cancel()
            if action == "stop":
                return {**result, "state": "idle", "cancellation": result["state"]}
            if result.get("stop_unconfirmed") and result["state"] == "idle":
                return self._verify_idle()
            return result
        if action != "run":
            raise ValueError("请选择 run 或 stop")
        if not self.nodes.is_pro or not self.nodes.native.enabled:
            raise ValueError("仅支持已启用原厂导航的山猫 M20 Pro，请核对部署型号和 basic_server")
        extra = {k for k in args if not k.startswith("_")} - {"x_m", "y_m", "yaw_deg"}
        if extra:
            raise ValueError(f"未知相对位姿参数 {sorted(extra)}")
        offset = parse_offset(args)
        if not any(offset):
            raise ValueError("位移和偏航均为零，请填写本次要移动的距离或转角")
        return self._admit(offset)

    def _admit(self, offset):
        with self._lock:
            if self._closed or self._worker or self._other_writes or self._uncertain:
                raise ValueError("底盘忙、已关闭或停止未确认")
            with self.nodes._motion_condition:
                if self.nodes._motion_shutdown or self.nodes._motion_command is not None:
                    raise ValueError("驱动正在停止或速度流占用底盘")
            if getattr(self.nodes, "_stand_transition", None) is not None:
                raise ValueError("正在切换站立状态")
            self._check_motion(stationary=True, after=self._last_write)
            self._cancel.clear()
            action_id = _Admission("relativeloco_" + uuid4().hex)
            self._gate.open(action_id)
            self._last = {"state": "queued", "action_id": str(action_id)}
            self._worker = threading.Thread(target=self._run, args=(action_id, offset),
                                            name="m20-relativeloco", daemon=True)
            try:
                self._worker.start()
            except Exception:
                self._worker = None
                self._gate.close(action_id)
                self._last = {"state": "error", "error": "任务线程启动失败"}
                raise
            return {"message": _progress(self._last), "state": "queued", "action_id": action_id}

    def _guard(self, deadline, stationary=False):
        if self._cancel.is_set():
            raise ValueError("收到取消请求")
        if time.monotonic() >= deadline:
            raise TimeoutError("相对移动超时")
        self._check_motion(stationary)

    def _await_goal(self, result, deadline):
        # 1007/1 can refer to a previous goal. Only a matching 1003/1
        # terminal response can advance this action to pose verification.
        while not self._cancel.wait(self.POLL):
            self._guard(deadline)
            self._pose()  # Fail closed on loss of map localization.
            feedback = self.nodes.native.navigation_goal_feedback()
            if not feedback or feedback["request_id"] != result["request_id"]:
                raise ValueError("导航请求编号不匹配")
            if feedback["reply_state"] == "pending":
                continue
            if feedback["reply_state"] != "received":
                raise ValueError("已失去原厂导航连接")
            items = _items(feedback["reply"], 1003, 1)
            if type(items.get("Value")) is not int or items["Value"] != 0:
                raise ValueError("导航任务点编号不匹配")
            # A rejection for a busy navigator must never cancel the other owner's task.
            if items.get("ErrorCode") == 0xA341:
                result["needs_cancel"] = False
                raise ValueError("原厂导航已有其他任务")
            state = _task(items)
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
            actual = self._pose()
            self._guard(deadline)
            self._check_motion(stationary=True, after=after)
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
                    or feedback.get("reply_state") != "pending"):
                raise ValueError("无法确认仍是本卡的活动目标，未发全局取消，请现场核实")

        try:
            # The heartbeat may process a late terminal reply while cancel waits for TCP.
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

    def _run(self, action_id, offset):
        result = {"action_id": str(action_id), "arrival_verified": False}
        deadline = time.monotonic() + self.TIMEOUT
        try:
            if not self._gate.wait(action_id, timeout=3):
                raise ValueError("未收到调用响应完成通知，未下发目标")
            self._guard(deadline, stationary=True)
            state, _ = self._status()
            if state == "running":
                raise ValueError("原厂导航正在执行其他任务")
            self._guard(deadline, stationary=True)
            send_by = min(deadline, time.monotonic() + 1.0)
            start = self._pose()
            target = target_pose(start, offset)
            result.update(start=start, target=target)

            def before_send():
                self._guard(send_by, stationary=True)
                # A stop can arrive while the feedback checks wait on a lock.
                with self._lock:
                    if self._closed or self._cancel.is_set():
                        raise ValueError("已取消，未下发目标")
                    if time.monotonic() >= send_by:
                        raise TimeoutError("起点已过期，未下发目标")
                    result.update(needs_cancel=True, stop_unconfirmed=True)

            sent = self.nodes.native.submit_navigation_goal(goal_items(target), before_send=before_send)
            if sent.get("state") != "submitted":
                raise ValueError("原厂导航不可用")
            result["request_id"] = sent["request_id"]
            with self._lock:
                self._last.update(state="navigating", start=start, target=target, request_id=sent["request_id"])
            self._await_goal(result, deadline)
            self._verify_target(result, deadline, offset)
            result.update(state="completed", arrival_verified=True, stop_unconfirmed=False)
        except Exception as exc:
            result.update(error=str(exc), state="cancelled" if self._cancel.is_set() else "error")
            if result.get("needs_cancel"):
                self._abort(result)
            if result.get("stop_unconfirmed"):
                result["state"] = "error"
        finally:
            result.pop("needs_cancel", None)
            with self._lock:
                self._uncertain = result.get("stop_unconfirmed", False)
                self._last = result
                self._worker = None
            acp_notify(str(action_id), result["state"], result, self.PREFIX)
