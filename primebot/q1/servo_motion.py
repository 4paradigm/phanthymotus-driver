"""Q1 vendor-side lease. Only the single-threaded LinkSession calls this module."""
import math
import time

from led import BATTERY_MAX_AGE_S, warnings_for
from servo_limits import (LOWER, MAX_VX_M_S, MAX_VY_M_S, MAX_YAW_RAD_S, UPPER,
                          WATCHDOG_MS, check_deadband)

SOURCE = "phanthymotus_q1_navi"
PRIORITY = 20  # SDK secondary development range 20–39, below rc/vr/app_proxy.
RELEASE_TIMEOUT = 3.  # As in motion.call: up to 1 s discovery and 2 s for a response.
ZERO = (0., 0., 0.)
# SDK v1.1.8.0 §2.1.1.3 specifies 50–100 Hz for the vendor publisher.
# A 60 Hz target leaves scheduling margin. Never extrapolate past a lease.
VENDOR_HZ = 60
PERIOD = 1 / VENDOR_HZ
MAX_INTERVAL_NS = 1_000_000_000 // 50  # SDK publisher floor. Diagnostic only.
# Bundled motion_msgs/McHandHeldState.msg and McFsmState.msg.
BOTH_NOT_HELD, STABLE, MOVING = 1, 2, 3
# Required McAction value, descriptor and McActionStatus, plus the biped form.
WALK_RUN_MODE = (1002, "BIPED_WALK_RUN", 100)
BIPED_FORM = 2
# Only a zero handshake can wait for the owner echo. Nonzero output needs OWNED.
OWNED, RELEASED, AWAITING_OWNER = True, False, None
# Constant velocities at these limits would accumulate 5 mm per axis / 1°
# during the quiet window. This is a software tolerance, not a sensor floor.
QUIET_S = .6
# Match MotionController.wait_for_standstill: allow the controller to
# settle and then prove 0.6 s quiet. Software wait budget, not measured braking.
STANDSTILL_TIMEOUT_S = 4.
STILL = (.005 / QUIET_S, .005 / QUIET_S, math.radians(1) / QUIET_S)


def require(condition, message):
    if not condition:
        raise ValueError(message)


def age(sample, name, maximum, report=None):
    require(sample is not None, f"{name} 缺失")
    received, msg = sample
    stamp = msg.header.stamp
    require(stamp.sec >= 0 and 0 <= stamp.nanosec < 1_000_000_000 and (stamp.sec or stamp.nanosec),
            f"{name} 源时间戳无效")
    elapsed = time.monotonic() - received
    source_age = time.time() - stamp.sec - stamp.nanosec * 1e-9
    require(math.isfinite(elapsed) and math.isfinite(source_age), f"{name} 时间戳无效")
    # Wall-clock age includes transport delay and clock offset. It cannot
    # calibrate either. Round only for display, never for a safety decision.
    if report is not None:
        report.setdefault("timestamps", {})[name] = {
            "source_age_ms": round(source_age * 1000, 6),
            "received_age_ms": round(elapsed * 1000, 6),
            "max_age_ms": maximum * 1000}
    if elapsed < 0:
        raise ValueError(f"{name} 接收时间戳超前 {-elapsed * 1000:g} ms，请核对主机单调时钟")
    if source_age < 0:
        raise ValueError(f"{name} 源时间戳超前 {-source_age * 1000:g} ms，允许超前 0 ms，请核对设备与主机时钟同步")
    seconds = max(elapsed, source_age)
    if report is not None and name == "/odom":
        report["age_ms"] = round(seconds * 1000, 2)
    if seconds > maximum:
        raise ValueError(f"{name} 已过期，源时间距今 {source_age * 1000:g} ms，接收距今 {elapsed * 1000:g} ms，"
                         f"限值 {maximum * 1000:g} ms，请核对时钟同步及传输延迟")
    return msg, seconds


class NativeIO:
    """A bounded read/claim/release path on the existing idle motion controller."""
    def __init__(self, motion, guard):
        from aimdk_msgs.srv import GetCurrentInputSource, GetMcAction, SetMcInputSource
        self.guard = guard
        self.motion = motion
        self.action, self.owner, self.source = GetMcAction, GetCurrentInputSource, SetMcInputSource
        self.current = motion.node.create_client(GetCurrentInputSource, "/aimdk_5Fmsgs/srv/GetCurrentInputSource")

    def call(self, client, request, deadline):
        require(client.service_is_ready() and time.monotonic() < deadline, f"{client.srv_name} 不可用或已超时")
        request.request.header.stamp = self.motion.node.get_clock().now().to_msg()
        future = client.call_async(request)
        try:
            self.motion.executor.spin_until_future_complete(future, timeout_sec=max(0., deadline - time.monotonic()))
            require(future.done() and time.monotonic() < deadline, f"{client.srv_name} 响应超时")
            reply = future.result()
            if client is self.motion.mode:
                require(reply.header.code == 0, "GetMcAction 失败")
            else:
                from aimdk_msgs.msg import CommonState
                status = reply.response
                value = status.state.value
                label = "UNKNOWN(0)" if value == CommonState.UNKNOWN else str(value)
                require(status.header.code == 0 and status.state.value == CommonState.SUCCESS,
                        f"{client.srv_name} 未确认成功 code={status.header.code} state={label} reason={status.state.reason}")
            return reply
        finally:
            if not future.done():
                client.remove_pending_request(future)

    def read(self, deadline):
        # Refuse an unconnected velocity publisher before any ADD request.
        self.require_subscriber()
        info = self.call(self.motion.mode, self.action.Request(), deadline).info
        owner = self.call(self.current, self.owner.Request(), deadline).input_source
        return info, owner

    def register(self, add, deadline):
        from aimdk_msgs.msg import McInputAction
        request = self.source.Request()
        request.action.value = McInputAction.INPUTACTION_ADD if add else McInputAction.INPUTACTION_DELETE
        request.input_source.name = SOURCE
        if add:
            request.input_source.priority = PRIORITY
            request.input_source.timeout = WATCHDOG_MS
        else:
            remaining = deadline - time.monotonic()
            require(remaining > 0 and self.motion.source.wait_for_service(timeout_sec=min(1., remaining)),
                    "释放输入源服务不可用")
            deadline = min(deadline, time.monotonic() + 2.)
        self.call(self.motion.source, request, deadline)

    def require_subscriber(self):
        if not self.motion.publisher.get_subscription_count():
            raise ConnectionError("原厂速度话题无订阅者，无法确认速度发送")

    def publish(self, velocity):
        self.require_subscriber()
        if velocity != ZERO:
            self.guard()
        self.motion.publish(velocity, source=SOURCE)


def check_mode(info):
    # McAction.msg: PASSIVE=1 and DAMPING=2 are both emergency modes.
    # Require a positive, matching action number, string and RUNNING status.
    require((info.current_action.value, info.action_desc, info.status.value) == WALK_RUN_MODE,
            f"未确认走跑模式，急停、保护或切换状态禁止驱动，当前 {info.action_desc}/{info.current_action.value}")


def check_owner(owner, active):
    if active:
        require((owner.name, owner.priority, owner.timeout) == (SOURCE, PRIORITY, WATCHDOG_MS),
                f"未确认本次控制权，当前输入源 {owner.name!r}")
    else:
        require(owner.name != SOURCE, f"信源 {SOURCE} 仍在活动，须现场核实控制权和原会话，禁止自动 DELETE")
        require(owner.name == "", f"其他输入源 {owner.name!r} 仍持有底盘")


class ServoMotion:
    def __init__(self, motion, io=None, *, cancelled=None):
        self.motion = motion
        self.io = io or NativeIO(motion, self.guard)
        self.cancelled = cancelled
        self.odom = self.battery = None
        self.session = self.fault = self.stop_fault = None
        self.registered = self.priming = False
        self.velocity = None
        self.expires = 0.
        self.target = self.next_publish = self.published_command = None
        self.feedback = {}
        self.last = {}
        self.braking = self.brake_stamp_ns = self.last_closed = None
        self.last_refused = None
        self.quiet = {}
        self.standstill = self.brake_error = None
        self.transport_error = None
        self._reset_timing()

    def _reset_timing(self):
        self._previous_nonzero_ns = None
        self._timing = {"stream": "inactive", "interval_count": 0, "last_ms": None,
                        "max_ms": None, "over_20ms": 0, "warning": None}

    def _record_publish(self, completed):
        # Measure consecutive valid nonzero publish returns, not requests or
        # receipt by the robot. A full zero breaks the pair, not the history.
        timing = self._timing
        previous = self._previous_nonzero_ns
        if self.velocity == ZERO:
            self._previous_nonzero_ns = None
            timing["stream"] = "inactive"
            return
        self._previous_nonzero_ns = round(completed * 1_000_000_000)
        if previous is None:
            timing["stream"] = "first"
            return
        interval = self._previous_nonzero_ns - previous
        timing["stream"] = "measured"
        timing["interval_count"] += 1
        timing["last_ms"] = interval / 1_000_000
        timing["max_ms"] = max(timing["last_ms"], timing["max_ms"] or 0)
        if interval > MAX_INTERVAL_NS:
            timing["over_20ms"] += 1
            timing["warning"] = (f"厂家非零速度发布间隔超过 20 ms，未持续达到 SDK 的 50 Hz 下限，"
                                 f"本会话共 {timing['over_20ms']} 次，最长 {timing['max_ms']} ms")

    @property
    def busy(self):
        return bool(self.session or self.stop_fault or self.braking is not None)

    def observe_odom(self, msg):
        self.odom = time.monotonic(), msg

    def observe_battery(self, msg):
        self.battery = time.monotonic(), msg

    def check(self, stationary, owner, rpc_deadline=None):
        limits = STILL if stationary else (MAX_VX_M_S, MAX_VY_M_S, MAX_YAW_RAD_S)
        self.feedback = {"axes": {axis: {"value": None, "limit": limit, "unit": unit}
                                  for axis, limit, unit in zip(("vx", "vy", "wz"), limits, ("m/s", "m/s", "rad/s"))},
                         "age_ms": None}
        if rpc_deadline is not None:
            try:
                info, current = self.io.read(rpc_deadline)
            except ConnectionError as exc:
                self.transport_error = str(exc)
                raise
            check_mode(info)
            check_owner(current, owner)
        odom, elapsed = age(self.odom, "/odom", .5, self.feedback)
        require((odom.header.frame_id, odom.child_frame_id) == ("odom", "base_link"), "/odom 坐标系冲突")
        pose = odom.pose.pose
        p, q = pose.position, pose.orientation
        require(all(map(math.isfinite, (p.x, p.y, p.z))) and
                math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1., abs_tol=.001), "/odom 位姿无效")
        twist = odom.twist.twist
        issues = []
        for axis, value in zip(("vx", "vy", "wz"), (twist.linear.x, twist.linear.y, twist.angular.z)):
            item = self.feedback["axes"][axis]
            if not math.isfinite(value):
                issues.append(f"/odom {axis} 无效")
            else:
                item["value"] = value
                if abs(value) > item["limit"]:
                    issues.append(f"/odom {axis} 实测 {value:g} {item['unit']} 超限 {item['limit']:g}，采样距今 {elapsed:.3f} s")
        require(not issues, "，".join(issues))
        state, _ = age(self.motion.sample, "运控状态", .5, self.feedback)
        check_mode(state.action_info)
        require(state.form_state.current_form == BIPED_FORM and not state.is_fallen and not state.lift_state.is_lifted,
                "非双足、跌倒或被提起")
        roll, pitch = state.posture.roll, state.posture.pitch
        require(math.isfinite(roll) and math.isfinite(pitch) and math.cos(roll) * math.cos(pitch) > .85,
                "机身未直立")
        require(state.motion_status.player_state.value == 0 and state.held_state.hand_held == BOTH_NOT_HELD
                and not state.held_state.is_held, "姿态动作、牵手或牵手状态未知")
        require(state.fsm_state.current_state in ((STABLE,) if stationary else (STABLE, MOVING)), "运控状态机未就绪")
        require(not stationary or not state.is_moving, "机器人仍在移动")
        if owner is not AWAITING_OWNER:
            check_owner(state.input_source, owner)
        battery, _ = age(self.battery, "电池", BATTERY_MAX_AGE_S, self.feedback)
        pct, bits = battery.remaining_capacity_percentage, battery.status
        require(type(pct) is int and 0 <= pct <= 100 and type(bits) is int and bits >= 0, "电池反馈无效")
        warnings, known = warnings_for((self.battery[0], {"percentage": pct, "status_bits": bits}), time.monotonic())
        require(not battery.power_request and not bits & (1 | 1 << 25 | 1 << 26), "充电、连接充电器或关机请求")
        require(known and not warnings, "电池状态不允许移动 " + "、".join(warnings))

    def stop(self, reason=None):
        self.target = self.next_publish = None
        self._previous_nonzero_ns = None
        self._timing["stream"] = "inactive"
        self.fault = self.fault or reason
        if self.registered:
            errors = []
            if not self.stop_fault:
                try:
                    self.io.publish(ZERO)
                    self.velocity = ZERO
                    self.published_command = None
                except Exception as exc:
                    if isinstance(exc, ConnectionError):
                        self.transport_error = str(exc)
                    errors.append(f"零速发布失败 {exc}")
            try:
                self.io.register(False, time.monotonic() + RELEASE_TIMEOUT)
            except Exception as exc:
                errors.append(f"释放输入源失败 {exc}")
            self.registered = self.priming = False
            if errors:
                self.stop_fault = "，".join(([self.stop_fault] if self.stop_fault else []) + errors)
            self.braking = time.monotonic()
            self.brake_stamp_ns = math.ceil(time.time() * 1e9)
            self.quiet.clear()
            self.standstill = False

    def _confirmed_still(self):
        # A repeated header is the same observation, even if DDS delivered
        # it again. Require overlapping source AND arrival windows on both
        # streams. Do not bridge backwards time or gaps beyond freshness.
        for name, (received, message) in (("运控", self.motion.sample), ("/odom", self.odom)):
            stamp = message.header.stamp
            ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            if ns <= self.brake_stamp_ns:
                lag_ms = (self.brake_stamp_ns - ns) / 1_000_000
                raise ValueError(f"{name} 源时间未晚于停车时刻，相差 {lag_ms:g} ms，请核对时钟同步及传输延迟")
            require(received > self.braking, f"{name} 尚未收到停车后的新样本")
            if name in self.quiet:
                first, first_rx, previous, previous_rx = self.quiet[name]
                require(ns >= previous and received >= previous_rx, f"{name} 时间戳倒退")
                if ns == previous:
                    continue
                require(ns - previous <= 500_000_000 and received - previous_rx <= .5,
                        f"{name} 静止采样间隔超过 500 ms")
            else:
                first, first_rx = ns, received
            self.quiet[name] = first, first_rx, ns, received
        starts, arrivals, ends, latest = zip(*self.quiet.values())
        return (min(ends) - max(starts) >= int(QUIET_S * 1e9)
                and min(latest) - max(arrivals) >= QUIET_S)

    def guard(self):
        require(self.session and self.registered and not self.fault and not self.stop_fault, "速度会话已关闭或故障")
        require(self.cancelled is None or not self.cancelled.is_set(), "速度发送已取消")
        require(time.monotonic() < self.expires, "速度或观测过期，已请求停车，须停止后重新启动")

    def poll_timeout(self, maximum):
        if not self.registered:
            return maximum
        wake = min(self.expires, self.next_publish) if self.next_publish is not None else self.expires
        return min(maximum, max(0., wake - time.monotonic()))

    def emit(self):
        # Caller has just checked battery, odometry, mode and MC ownership.
        # Only an incoming frame can change expires, never this local timer.
        self.guard()
        self.publish(self.target)
        completed = time.monotonic()
        self.published_command = self.last
        self.guard()
        self._record_publish(completed)
        # Schedule from completion. Missed periods are discarded, not batched.
        self.next_publish = time.monotonic() + PERIOD

    def tick(self, *, allow_publish=True):
        if self.registered:
            try:
                self.guard()
                self.check(False, AWAITING_OWNER if self.priming else OWNED)
                self.guard()
                if (allow_publish and not self.priming and self.next_publish is not None
                        and time.monotonic() >= self.next_publish):
                    self.emit()
            except Exception as exc:
                self.stop(str(exc))
        elif self.braking is not None and not self.stop_fault:
            try:
                self.check(True, RELEASED)
                self.brake_error = None
                if self._confirmed_still() and time.monotonic() - self.braking <= STANDSTILL_TIMEOUT_S:
                    self.braking = None
                    self.standstill = True
            except Exception as exc:
                self.quiet.clear()
                self.brake_error = str(exc)
            if self.braking is not None and time.monotonic() - self.braking > STANDSTILL_TIMEOUT_S:
                self.stop_fault = f"停车后 {STANDSTILL_TIMEOUT_S:g} 秒未确认停稳 " + (self.brake_error or "静止反馈不足")
                if self.brake_error and "超限" in self.brake_error:
                    self.stop_fault += "。请现场核实残余运动与静止反馈噪声，不能据此判定已停稳"

    def frame(self, payload, deadline):
        values = payload["values"]
        # This process receives only the clamped vector, not the control frame.
        # Independently reject corrupt IPC before indexing or publishing.
        require(isinstance(values, (list, tuple)) and len(values) == len(UPPER)
                and all(type(v) in (int, float) and lo <= v <= hi
                        for v, lo, hi in zip(values, LOWER, UPPER)), "厂家进程收到错误速度向量")
        check_deadband(values)
        velocity = values[0], values[1], values[5]
        expires = payload["expires"]
        now = time.monotonic()
        require(math.isfinite(expires) and now < expires <= now + WATCHDOG_MS / 1000, "速度帧已过期或租期无效")
        deadline = min(deadline, expires)
        if not self.registered:
            if velocity == ZERO:
                return
            # No velocity command, including a nonzero retained target, is
            # queued while the firmware is assigning ownership.
            self.check(True, RELEASED, deadline)
            require(time.monotonic() < deadline, "申请输入源前速度帧已过期")
            require(self.cancelled is None or not self.cancelled.is_set(), "申请信源前已取消")
            try:
                self.io.register(True, deadline)
            except Exception as exc:
                # ADD can finish after its RPC deadline. Never delete a
                # possibly pre-existing source or retry an ambiguous claim.
                self.stop_fault = (f"输入源 {SOURCE} 注册结果未确认 ADD {exc}。可能存在同名残留注册，"
                                   "请现场核实原会话、控制权和停稳状态。禁止自动重试或 DELETE")
                raise
            self.registered = self.priming = True
            self.expires = deadline
            self.guard()
            self.publish(ZERO)
            self.guard()
            return
        if self.priming:
            self.check(True, OWNED, min(self.expires, deadline))
        else:
            self.check(False, OWNED)
        require(time.monotonic() < min(self.expires, deadline), "发送前速度帧或前一租期已过期")
        self.guard()
        # A new target replaces the pending one, never adds a catch-up send.
        # Braking an axis must not have to wait for a periodic dispatch.
        brake = velocity == ZERO or any(old and not new for old, new in zip(self.velocity, velocity))
        self.target, self.expires = velocity, deadline
        self.priming = False
        if brake or self.next_publish is None or time.monotonic() >= self.next_publish:
            self.emit()

    def publish(self, velocity):
        try:
            self.io.publish(velocity)
            self.velocity = velocity
        except Exception as exc:
            if isinstance(exc, ConnectionError):
                self.transport_error = str(exc)
            if velocity == ZERO:
                self.stop_fault = f"零速发布失败 {exc}"
            raise

    def status(self):
        reason = self.stop_fault or self.fault
        state = ("error" if reason else "stopping" if self.braking is not None else
                 "priming" if self.priming else "running" if self.session else "idle")
        return {"ok": not reason, "state": state, "message": reason or self._timing["warning"],
                "vendor_timing": self._timing.copy(),
                "feedback": self.feedback, "published": list(self.velocity) if self.velocity and not self.stop_fault else None,
                "standstill_confirmed": self.standstill, "brake_error": self.brake_error,
                "execution_confirmed": False, "command": self.last, "stop_fault": self.stop_fault,
                "vendor_target_hz": VENDOR_HZ, "published_command": self.published_command,
                "transport_error": self.transport_error}

    def record_refused_open(self, token):
        # Only an actual decision by this child can prove a read-only open
        # never armed. Do not manufacture evidence from a missing session.
        self.last_refused = None
        if token and not self.busy and not self.registered and not self.priming:
            self.last_closed, self.last_refused = None, token

    def handle(self, token, action, payload, deadline):
        # A close or new target must never first replay the preceding frame.
        self.tick(allow_publish=False)
        if action == "open":
            if self.busy or not token or time.monotonic() >= deadline:
                self.record_refused_open(token)
                return {"ok": False, "message": self.stop_fault or "底盘忙、停车未确认或会话无效"}
            self.last_closed = self.last_refused = None
            self.session, self.fault, self.last = token, None, {}
            self.transport_error = None
            self.velocity = self.published_command = self.standstill = self.brake_error = None
            try:
                self.check(True, RELEASED, deadline)
                self._reset_timing()
            except Exception as exc:
                self.fault = str(exc) or type(exc).__name__
                self.session = None
                self.record_refused_open(token)
        elif token and token == self.last_refused and action == "close":
            if self.busy or self.registered or self.priming or time.monotonic() >= deadline:
                return {"ok": False, "message": "无法确认本次启动未发令"}
            # Retain the decision until the next open in case this close reply
            # is lost. Never report a physical standstill for an unused token.
            return {"ok": True, "state": "idle", "open_refused": True, "published": None,
                    "standstill_confirmed": None, "execution_confirmed": False}
        elif token == self.last_closed and token and action in ("info", "close") and not self.session:
            return self.status()
        elif not token or token != self.session:
            return {"ok": False, "message": "伺服会话不匹配或厂家进程已重启"}
        elif action == "close":
            self.stop()
            if not self.stop_fault:
                self.last_closed = token
                self.session = self.fault = None
        elif action == "frame" and not self.fault and not self.stop_fault:
            self.last = {"source": payload.get("source"), "seq": payload.get("seq")}
            try:
                self.frame(payload, deadline)
            except Exception as exc:
                self.stop(str(exc))
        return self.status()
