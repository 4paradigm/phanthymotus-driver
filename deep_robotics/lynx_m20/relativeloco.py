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
        params = ["x_m", "y_m", "yaw_deg"]
        schema = action_schema({
            "preview": (params, "只查当前地图位姿并计算目标，不下发运动"),
            "move": (params + ["confirm"], "重新取起点并导航到目标位姿，可能切换模式并起立"),
            "status": ([], "查看本卡当前任务或最近一次结果"),
            "cancel": ([], "请求取消本卡正在执行的任务，须另核实停稳"),
            "verify_idle": ([], "异常后只读复核导航空闲和底盘静止，解除本卡联锁"),
        }, {
            "x_m": {"type": "number", "minimum": -3, "maximum": 3,
                    "description": "相对起点向前为正，米。水平距离不超过 3 米"},
            "y_m": {"type": "number", "minimum": -3, "maximum": 3,
                    "description": "相对起点向左为正，米"},
            "yaw_deg": {"type": "number", "minimum": -180, "maximum": 180,
                        "description": "相对起始朝向，左转为正，度。省略时保持起始朝向"},
            "confirm": {"type": "boolean", "default": False,
                        "description": "已核对地图、目标、场地、急停及独占控制，确认执行"},
        })
        schema["x-completion"] = {"actions": ["move"], "timeout": 120}
        schema["x-resource"] = "base"
        return tool(self.PREFIX, "actuator", "山猫 M20 Pro 相对移动。前、左位移和最终偏航均相对起始机体。"
                    "仅限已定位平地，先预览，确认后才移动。", schema)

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
                return {"state": "idle", "stop_unconfirmed": self._uncertain}
            self._cancel.set()
            return {"state": "cancelling", "action_id": self._last["action_id"]}

    def _check_motion(self, stationary=False, *, after=0.0, require_rl=True):
        with self.nodes.lock:
            now = time.monotonic()
            for key, age in (("hard_estop", 2.5), ("motion_info", 1.0)):
                stamp = self.nodes._received_at.get(key)
                if stamp is None or not 0 <= now - stamp < age:
                    raise ValueError(f"{key} 无新鲜反馈")
            motion_at = self.nodes._received_at["motion_info"]
            if motion_at <= after:
                raise ValueError("缺少动作后的新运动反馈")
            hes = self.nodes.values.get("hard_estop")
            info = self.nodes.values.get("motion_info")
            motion = info.get("data") if isinstance(info, dict) else None
        if not isinstance(hes, dict) or not isinstance(motion, dict):
            raise ValueError("无法识别底盘反馈")
        # Pinned drdds names the field value, newer firmware documentation uses data.
        codes = [hes[k] for k in ("value", "data") if k in hes]
        if not codes or any(type(c) is not int or c != 0 for c in codes):
            raise ValueError("硬急停触发或状态未知")
        state = motion.get("motion_state")
        code = state.get("state") if isinstance(state, dict) else None
        if type(code) is not int or code not in (0, 1, 2, 3, 4, 17):
            raise ValueError("运动状态未知")
        if require_rl and code != 17:
            raise ValueError("底盘未处于可移动状态 17")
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
                return {"state": "idle", "stop_unconfirmed": False}
            previous = self._last
        if self._status()[0] not in ("idle", "cancelled", "completed"):
            raise ValueError("原厂导航尚未结束")
        self._verify_stopped()
        with self._lock:
            if previous is not self._last or self._worker or self._other_writes:
                raise ValueError("底盘状态已改变，请重新复核")
            self._uncertain = False
        return {"state": "idle", "stop_unconfirmed": False}

    def dispatch(self, action, args):
        if action in ("info", "start", "status"):
            with self._lock:
                snapshot = dict(self._last, stop_unconfirmed=self._uncertain)
            if action == "status":
                return snapshot
            return {"state": "ready", "pro": self.nodes.is_pro, "last": snapshot}
        if action in ("stop", "cancel"):
            result = self.cancel()
            if action == "stop":
                return {"state": "idle", "cancellation": result["state"]}
            return result
        if not self.nodes.is_pro or not self.nodes.native.enabled:
            raise ValueError("仅支持已启用原厂导航的山猫 M20 Pro，请核对部署型号和 basic_server")
        if action == "verify_idle":
            return self._verify_idle()
        if action not in ("preview", "move"):
            raise ValueError(f"未知动作 {action}")
        extra = {k for k in args if not k.startswith("_")} - {"x_m", "y_m", "yaw_deg", "confirm"}
        if extra:
            raise ValueError(f"未知相对位姿参数 {sorted(extra)}")
        offset = parse_offset(args)
        if action == "preview":
            start = self._pose()
            return {"state": "preview", "start": start, "target": target_pose(start, offset)}
        if args.get("confirm") is not True:
            raise ValueError("执行相对移动须明确 confirm=true")
        if not any(offset):
            raise ValueError("位移和偏航均为零，无需移动")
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
            return {"state": "queued", "action_id": action_id}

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
        for _ in range(2):
            after = time.monotonic()
            self._cancel.wait(self.POLL)
            self._guard(deadline)
            actual = self._pose()
            self._guard(deadline)
            self._check_motion(stationary=True, after=after)
            error = pose_error(actual, result["target"])
            result.update(actual=actual, **error)
            if error["distance_m"] > eps_m or error["yaw_error_deg"] > eps_deg:
                raise ValueError("终点位置或朝向超出容差")

    def _abort(self, result):
        # Cancel is global on the robot. Never retry a write, and never
        # infer a physical stop solely from the cancellation acknowledgement.
        result["stop_unconfirmed"] = True
        def still_owned():
            if "request_id" in result:
                feedback = self.nodes.native.navigation_goal_feedback()
                if not feedback or feedback["request_id"] != result["request_id"]:
                    raise ValueError("目标归属不明，未发全局取消")
                if feedback["reply_state"] == "received":
                    # A terminal reply may have arrived during a failed pose read.
                    raise ValueError("已收到任务回执，未重复取消，请复核停稳")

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
