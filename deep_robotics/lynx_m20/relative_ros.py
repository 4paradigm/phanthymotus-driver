"""M20 Pro ROS 2 低速相对移动。控制只用 NavCmd，不切模式、不接管规划器。"""

import math
import threading
import time

from deep_robotics.lynx_m20.relative_motion import STILL_LIMIT, require_motion_source
from deep_robotics.lynx_m20.relative_pose import (
    parse_ros_odom, pose_error, ros_velocity, target_pose,
)


_ZERO = (0.0, 0.0, 0.0)


class RosRelative:
    PERIOD = 0.05
    ODOM_AGE = 0.30
    SAFETY_AGE = 0.75
    RESPONSE_TIMEOUT = SAFETY_AGE

    @staticmethod
    def validate_offset(offset):
        # The 1/s controller cannot request more than the remaining error.
        # Reject both components up front, before a mixed move can start.
        component = max(map(abs, offset[:2]))
        angle = abs(math.radians(offset[2]))
        # At 2x the still threshold, the final quiet portion to 1/3 tolerance
        # takes ln(1.5) s for ideal tracking. Leave room for a feedback period.
        minimum = 2 * STILL_LIMIT
        if 0 < component < minimum:
            raise ValueError(f"平移量太小，无法通过速度反馈核验，至少一轴位移绝对值需达到 {minimum} 米")
        if 0 < angle < minimum:
            raise ValueError(f"转角太小，无法通过速度反馈核验，非零转角绝对值需达到 {minimum} 弧度")

    def __init__(self, card):
        self.card = card
        self.nodes = card.nodes
        topics = getattr(self.nodes, "config", {}).get("topics", {})
        self.topic = topics.get("nav_cmd", "/NAV_CMD")
        self.charge = topics.get("charge_status", "/CHARGE_STATUS")
        self.done = threading.Event()
        self.safety_at = 0.0
        self.failure = None
        self.last_sample = None
        self.last_speed = None
        self.motion_stamp = None

    def _safety(self):
        requested = time.monotonic()
        self.card._check_motion(ros=True)
        if self.card._status()[0] == "running":
            raise ValueError("原厂导航正在执行其他任务")
        if self.done.is_set() or self.card._closed:
            return
        self.card._check_motion(ros=True)
        self.card._check_location_status()
        if time.monotonic() - requested >= self.SAFETY_AGE:
            raise ValueError("导航或定位检查超时")
        self.safety_at = requested

    def _monitor(self):
        # Slow TCP reads must not delay a zero frame or extend a stale check.
        while not self.done.wait(0.30):
            try:
                self._safety()
            except Exception as exc:
                self.failure = str(exc) or type(exc).__name__
                return

    def _check_mode(self):
        at, mode = self.nodes.native.latest_usage_mode()
        if at is None or not 0 <= time.monotonic() - at < 2.0:
            raise ValueError("导航模式未知或过期，请核对 1002/6 的 ControlUsageMode")
        if type(mode) is not int or mode != 1:
            raise ValueError(f"请核对导航模式，需 1002/6 的 ControlUsageMode=1，实际为 {mode}")

    def _ready(self):
        readers = self.nodes.nav_cmd_pub.get_subscription_count()
        writers = self.nodes.robot.count_publishers(self.topic)
        charge_present = self.nodes.robot.count_publishers(self.charge)
        require_motion_source(self.nodes)
        if self.failure:
            raise ValueError(self.failure)
        if time.monotonic() - self.safety_at >= self.SAFETY_AGE:
            raise ValueError("原厂任务或定位反馈已过期")
        self._check_mode()
        if readers < 1:
            raise ValueError(f"{self.topic} 未匹配运动控制订阅端")
        if writers != 1:
            raise ValueError(f"{self.topic} 发布端数量为 {writers}，需要唯一发布端，请核对规划器和充电控制")
        sample = self.card._check_motion(stationary=self.last_speed is None, ros=True)
        self._check_sample(sample)
        with self.nodes.lock:
            charge_at = self.nodes._received_at.get("charge_status")
            charge = self.nodes.values.get("charge_status")
        if charge_at is not None or charge_present:
            if (charge_at is None or not 0 <= time.monotonic() - charge_at < 2.5
                    or not isinstance(charge, dict)
                    or any(type(charge.get(k)) is not int or charge[k] != 0 for k in ("state", "error_code"))):
                raise ValueError("自主充电未确认空闲，请核对 /CHARGE_STATUS")
        return sample

    def _check_sample(self, sample):
        sample.check_stamp(self.motion_stamp)
        self.motion_stamp = sample.source_ns
        if sample.gait != 0x3002:
            actual = f"0x{sample.gait:04X}" if sample.gait is not None else "未知"
            raise ValueError(f"请确认平地导航步态 0x3002，实际为 {actual}")

    def _odom(self):
        with self.nodes.lock:
            at = self.nodes._received_at.get("odometry")
            data = self.nodes.values.get("odometry")
        now = time.monotonic()
        if at is None or not 0 <= now - at < self.ODOM_AGE:
            raise ValueError("/ODOM 无新鲜地图位姿，请检查定位服务")
        pose, stamp = parse_ros_odom(data)
        lag = time.time_ns() - stamp
        if not -100_000_000 <= lag < 500_000_000:
            raise ValueError(f"/ODOM 源时间异常，主机减消息时间为 {lag / 1e6:.1f} ms，请核对时钟同步和消息延迟")
        if self.last_sample:
            previous, old_stamp, old_at = self.last_sample
            dt = (stamp - old_stamp) * 1e-9
            if dt == 0 and pose == previous and now - old_at < self.ODOM_AGE:
                return pose, stamp, old_at
            if not 0 < dt <= 0.4 or at <= old_at:
                raise ValueError("/ODOM 时间戳停滞、倒退或跳变")
            delta = pose_error(pose, previous)
            if delta["distance_m"] > 0.035 + 0.2 * dt or delta["yaw_error_deg"] > 3 + 20 * dt:
                raise ValueError("/ODOM 位姿跳变，请核对定位")
        self.last_sample = pose, stamp, at
        return self.last_sample

    def prepare(self):
        self._safety()
        initial = self._ready()
        first, stamp, _ = self._odom()
        until = time.monotonic() + self.ODOM_AGE
        advanced = False
        while time.monotonic() < until:
            time.sleep(0.01)
            sample = self.card._check_motion(stationary=True, ros=True)
            self._check_sample(sample)
            current, new_stamp, _ = self._odom()
            if new_stamp > stamp:
                advanced = True
                delta = pose_error(current, first)
                if delta["distance_m"] > 0.015 or delta["yaw_error_deg"] > 1.5:
                    raise ValueError("起点不稳定，请核对静止状态和定位")
                if sample.newer_than(initial) and self._ready().newer_than(initial):
                    return current
        if advanced:
            raise ValueError(f"{initial.topic} 缺少连续更新的速度反馈")
        raise ValueError("/ODOM 没有连续更新")

    def _publish(self, velocity, deadline, result):
        self.card._check_power()
        with self.card._lock, self.nodes._motion_condition:
            # Graph discovery and waiting for the writer lock can outlive a
            # sample. Read both E-stops after the final local mode lookup.
            self.card._check_power(cached_only=True)
            self._check_mode()
            sample = self.card._check_motion(stationary=self.last_speed is None, ros=True)
            self._check_sample(sample)
            now = time.monotonic()
            if self.card._closed or self.card._cancel.is_set() or self.nodes._motion_shutdown:
                raise ValueError("收到停止请求")
            if self.nodes._motion_command is not None or getattr(self.nodes, "_stand_transition", None) is not None:
                raise ValueError("底盘被占用")
            if self.last_speed is not None and now - self.last_speed >= 0.18:
                raise ValueError("ROS 2 发送间隔过长，停止控制")
            if (self.failure or now >= deadline or now - self.safety_at >= self.SAFETY_AGE
                    or now - self.last_sample[2] >= self.ODOM_AGE):
                raise ValueError(self.failure or "ROS 2 控制超时或反馈过期")
            self.last_speed = now
            result["stop_unconfirmed"] = True
            if not result["velocity_frames"]:
                result["command_sent"] = None
            try:
                self.nodes._publish_nav_cmd(velocity)
            except Exception:
                result["publish_uncertain"] = True
                raise
            result["velocity_frames"] += 1
            result.update(command_sent=True, state="navigating")
            self.card._last.update(command_sent=True, state="navigating")
            return sample

    def _zero(self, result):
        failures = []
        for _ in range(3):
            try:
                self.nodes._publish_nav_cmd(_ZERO)
            except Exception as exc:
                failures.append(str(exc) or type(exc).__name__)
        result["zero_frames"] = 3 - len(failures)
        if failures:
            raise ValueError(f"停止零速帧发布异常，{failures[0]}")

    def _drive(self, result, deadline, tolerances, offset):
        best = math.inf
        progress_at = time.monotonic()
        result.update(velocity_frames=0, translation_observed=False, rotation_observed=False)
        previous = None
        command = _ZERO
        phase_started = response_at = None
        responses = 0
        while True:
            self.card._guard(deadline, stationary=self.last_speed is None, ros=True)
            motion = self._ready()
            pose, _, _ = self._odom()
            error = pose_error(pose, result["target"])
            result.update(actual=pose, **error)
            # An advancing odometer alone must not keep a blind controller alive.
            # Require independent, post-publish feedback in each commanded phase.
            if previous is not None:
                if (motion.sampled_at > phase_started and motion.newer_than(previous)
                        and self._matches(command, motion.speeds)):
                    response_at = motion.sampled_at
                    responses += 1
                    if responses >= 2:
                        result["rotation_observed" if command[2] else "translation_observed"] = True
                if time.monotonic() - response_at >= self.RESPONSE_TIMEOUT:
                    raise ValueError(f"已发布 {result['velocity_frames']} 帧速度，未检测到运动反馈持续响应，"
                                     f"请核对 {motion.topic} 和 {self.topic}")
            velocity = ros_velocity(pose, result["target"], **tolerances)
            if (command[2] or not any(offset[:2])) and any(velocity[:2]):
                raise ValueError("转向时位置漂移超限，停止控制")
            if not offset[2] and velocity[2]:
                raise ValueError("平移时朝向漂移超限，停止控制")
            if any(offset[:2]) and not any(velocity[:2]) and not result["translation_observed"]:
                raise ValueError("位姿变化缺少同向平移运动反馈，请核对定位")
            if velocity == _ZERO:
                if self.last_speed is None or (offset[2] and not result["rotation_observed"]):
                    raise ValueError("位姿变化缺少同向旋转运动反馈，请核对定位")
                return
            score = error["distance_m"] + math.radians(error["yaw_error_deg"]) * 0.25
            now = time.monotonic()
            if score < best - 0.002:
                best, progress_at = score, now
            if score > best + 0.04 or now - progress_at > 1.5:
                if not result["translation_observed"] and not result["rotation_observed"]:
                    raise ValueError(f"已发布 {result['velocity_frames']} 帧速度，未检测到运动反馈，"
                                     "请核对 /NAV_CMD 接收端和当前步态的有效速度范围")
                raise ValueError("未持续接近目标，请核对运动模式和定位")
            previous = self._publish(velocity, deadline, result)
            if phase_started is None or bool(command[2]) != bool(velocity[2]):
                phase_started = response_at = time.monotonic()
                responses = 0
            command = velocity
            self.card._cancel.wait(self.PERIOD)

    @staticmethod
    def _matches(command, speeds):
        # A quiet frame (including diagonal bias) cannot confirm a move.
        # Only credit feedback along the last command, in the same body frame.
        x, y, yaw = command
        vx, vy, omega = speeds
        if (x or y) and max(abs(vx), abs(vy)) > STILL_LIMIT:
            projection = (x * vx + y * vy) / math.hypot(x, y)
            if projection < -STILL_LIMIT:
                raise ValueError("平移运动反馈与指令反向，停止控制")
            return projection > STILL_LIMIT
        if yaw and abs(omega) > STILL_LIMIT:
            if yaw * omega < 0:
                raise ValueError("旋转运动反馈与指令反向，停止控制")
            return True
        return False

    def _verify(self, result, deadline, tolerances):
        # Both the source and the receipt must follow the last zero write.
        after = time.monotonic()
        after_ns = time.time_ns()
        last_motion = None
        stamp = self.last_sample[1]
        count = 0
        while time.monotonic() - after < 1.2:
            self.card._cancel.wait(self.PERIOD)
            self.card._guard(deadline, ros=True)
            motion = self._ready()
            pose, new_stamp, received_at = self._odom()
            # The two topics advance independently. A bad observation on either
            # one breaks the streak even when its counterpart has not changed.
            result.update(actual=pose, **pose_error(pose, result["target"]))
            if (max(map(abs, motion.speeds)) > STILL_LIMIT
                    or ros_velocity(pose, result["target"], **tolerances) != _ZERO):
                count = 0
                stamp, last_motion = new_stamp, motion
                continue
            if (new_stamp <= max(stamp, after_ns) or received_at <= after or motion.sampled_at <= after
                    or (last_motion is not None and not motion.newer_than(last_motion))):
                continue
            last_motion = motion
            stamp = new_stamp
            count += 1
            if count == 2:
                result["motion_feedback"] = motion.report()
                return
        raise ValueError("零速后未确认连续到达并停稳")

    def run(self, result, offset, deadline, stage):
        stage("ros_check")
        start = self.prepare()
        result.update(start=start, target=target_pose(start, offset), topic=self.topic)
        distance = math.hypot(*offset[:2])
        tolerances = dict(position_tolerance=min(0.015, distance / 3) if distance else 0.025,
                          yaw_tolerance_deg=min(2.0, abs(offset[2]) / 3) if offset[2] else 2.0)
        monitor = threading.Thread(target=self._monitor, daemon=True, name="m20-relative-status")
        monitor.start()
        try:
            stage("ros_control")
            try:
                self._drive(result, deadline, tolerances, offset)
            finally:
                if self.last_speed is not None:
                    self._zero(result)
            stage("verify")
            self._verify(result, deadline, tolerances)
        finally:
            self.done.set()
            monitor.join(timeout=0.5)
        if monitor.is_alive() or self.failure:
            raise ValueError(self.failure or "无法确认最后一次定位检查")
        self.card._guard(deadline, stationary=True, ros=True)
        result.update(state="completed", arrival_verified=True, stop_unconfirmed=False)
