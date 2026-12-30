"""ActuCore joint-position stream for the Q1's two four-axis arms."""
import json
import math
from collections import deque
from contextlib import contextmanager
from functools import partial
from pathlib import Path
from threading import Event, RLock, Thread
import time

from common.control.sink import ControlSink, Verdict
from common.teleop_contract import unique_json_pairs
from common.vendor_runtime import action_schema, tool
from imu_source import FULL_IMU, imu_quaternion, roll_pitch_yaw
from teleop_kinematics import (
    BASE_LINK, DUAL_ARM_INDICES, DUAL_ARM_JOINTS, Q1ArmKinematics, UPPER_BODY_JOINTS, WAIST_INDICES,
)
from teleop_robot import CUSTOM_UPPER_MODE, UpperBodyTeleopBackend
from waist import MC_FRESH_S, RATE_HZ as VENDOR_RATE_HZ, WALK

RATE_HZ = 30
MAX_SPEED = 0.25
WATCHDOG_MS = 300
MAX_OBS_AGE_MS = 300
TRACKING_LIMIT_RAD = 0.12
WAIT_FOR_TRAJECTORY_S = 8
# The operator can allow extra time for a language-model tool call.
MAX_WAIT_FOR_TRAJECTORY_S = 25
OWNER = "joint_servo"
JOINT_STREAM_SOURCE = "primebot:q1_ik"
# Conservative bounds for the standalone demonstration, in radians.
MAX_ENTRY_TILT = math.radians(5)
MAX_TILT_CHANGE = math.radians(2)
MAX_WAIST_DRIFT = 0.01
MAX_LEFT_DRIFT = 0.02


class JointServoVendorBackend(UpperBodyTeleopBackend):
    """Use the joint_command firmware format under the existing teleop reservation."""

    def __init__(self, motion, wait_for_state, imu):
        super().__init__(motion, wait_for_state)
        self._stream = {"sequence": 0, "pose": None}
        self._imu = imu
        self._entry_rp = None
        self._tilt = {}

    def _attitude(self):
        sample = self._imu.get(FULL_IMU)
        if sample and 0 <= time.monotonic() - sample[0] <= 0.25:
            quat = imu_quaternion(FULL_IMU, sample[1])
            if quat is not None:
                return roll_pitch_yaw(quat)[:2]
        raise RuntimeError("机身 IMU 姿态不可用或已过期")

    def _check_tilt(self):
        rp = self._attitude()
        delta = math.dist(rp, self._entry_rp)
        peak = max(math.degrees(delta), self._tilt.get("peak_tilt_deg", 0.0))
        self._tilt = {"entry_rp_rad": self._entry_rp, "body_rp_rad": rp,
                      "tilt_change_deg": math.degrees(delta), "peak_tilt_deg": peak}
        if math.hypot(*rp) > MAX_ENTRY_TILT or delta > MAX_TILT_CHANGE:
            raise RuntimeError("机身倾斜超限，已停止画圆")

    def _switch_mode(self, mode_desc, mode_code, timeout_s=8.0, *, check_cancel=None):
        def watch_entry():
            if check_cancel is not None:
                check_cancel()
            self._check_tilt()

        monitor = self._entry_rp is not None and mode_desc == CUSTOM_UPPER_MODE
        return super()._switch_mode(mode_desc, mode_code, timeout_s,
                                    check_cancel=watch_entry if monitor else check_cancel)

    def acquire(self, *, circle=False, **options):
        if not self.active:
            self._entry_rp = None
            self._tilt = {}
            if circle:
                try:
                    self._motion.custom_state((WALK[0],), MC_FRESH_S)
                    rp = self._attitude()
                    if math.hypot(*rp) > MAX_ENTRY_TILT:
                        raise RuntimeError("机身倾斜超过 5°，未接管上肢")
                    self._entry_rp = rp
                except (RuntimeError, ValueError) as exc:
                    return {"ok": False, "error": str(exc)}
        return {**super().acquire(**options), **self._tilt}

    def command(self, payload):
        if payload.get("owner") != OWNER:
            return super().command(payload)
        with self._lock:
            try:
                if not self._authority:
                    raise RuntimeError("上肢控制权已释放")
                self._check_standing(require_custom_upper=True)
                if self._entry_rp is not None:
                    self._check_tilt()
                positions = (*payload["waist_position"], *payload["arm_position"])
                pose = dict(zip(UPPER_BODY_JOINTS, positions, strict=True))
                if not self._pub.get_subscription_count():
                    raise RuntimeError("厂家关节指令话题没有订阅者")
                now = time.monotonic()
                if now >= self._lease_deadline:
                    raise RuntimeError("上肢控制租约已过期")
                if now >= payload["deadline_monotonic"]:
                    return {"ok": False, "code": "ik_frame_expired"}
                self._stream["pose"] = pose
                self._motion.publish_upper(self._pub, self._stream)
                self._lease_deadline = now + self._lease_seconds
                return {"ok": True, **self._tilt}
            except (KeyError, TypeError, ValueError, RuntimeError) as exc:
                return {"ok": False, "error": str(exc), **self._tilt}


def _servo_session(transport, send, motion, light, *, acquire_cancel):
    from teleop_vendor_link import TeleopLinkSession

    def wait_for_state(delay):
        transport.rclpy.spin_once(transport.node, timeout_sec=delay)

    backend = JointServoVendorBackend(motion, wait_for_state, transport.imu) if motion is not None else None
    return TeleopLinkSession(transport, send, motion, light, backend, acquire_cancel=acquire_cancel)


def _install_vendor_backend(client):
    from teleop_control import Q1TeleopLinkClient
    from teleop_vendor_link import run_teleop_link
    from vendor_link import run_link

    if isinstance(client, Q1TeleopLinkClient):
        # Plugins are constructed before the shared vendor process starts.
        # Keep its domain, queues and cancellation event while selecting this session.
        link = client._link
        target = link.target
        if isinstance(target, partial) and target.func is run_teleop_link:
            options = dict(target.keywords)
            acquire_cancel = options.pop("acquire_cancel")
            link.target = partial(run_link, *target.args, **options, session_factory=partial(
                _servo_session, acquire_cancel=acquire_cancel))
        else:
            raise RuntimeError("不支持的 Q1 joint_servo 厂家连接")


def joint_descriptor(model_topic, limits):
    bounds = [limits[name] for name in DUAL_ARM_JOINTS]
    return {
        "control_interface": "motus.control/1",
        "mode": "joint_position",
        "dof": len(bounds),
        "joint_names": list(DUAL_ARM_JOINTS),
        "units": {"angle": "rad", "time": "s"},
        "frame": BASE_LINK,
        "urdf_topic": model_topic,
        "groups": [
            {"name": "arm_l", "resource": "arm_l", "offset": 0, "count": 4, "unit": "rad"},
            {"name": "arm_r", "resource": "arm_r", "offset": 4, "count": 4, "unit": "rad"},
        ],
        "limits": {
            "lower": [lo for lo, _ in bounds],
            "upper": [hi for _, hi in bounds],
            "max_velocity": [MAX_SPEED] * len(bounds),
        },
        "rate": {"expected_hz": RATE_HZ, "max_hz": 50, "watchdog_ms": WATCHDOG_MS,
                 "max_obs_age_ms": MAX_OBS_AGE_MS, "max_command_ttl_ms": WATCHDOG_MS},
        "force_torque": None,
    }


class JointServoCard:
    PREFIX = "joint_servo"
    INPUT = [{"format": "control/joint", "desc": "ActuCore 双臂关节位置流（8 轴，弧度）"}]

    def __init__(self, namespace, ros, link, read_joints, urdf_path):
        self._ros = ros
        self._link = link
        _install_vendor_backend(link)
        self._read_joints = read_joints
        self._model_path = Path(urdf_path)
        self._model_topic = f"/{namespace}/robot_description"
        self._model = Q1ArmKinematics(self._model_path)
        self._limits = self._model.upper_body_limits
        self._descriptor = joint_descriptor(self._model_topic, self._limits)
        self._lifecycle = RLock()
        self._lock = RLock()
        self._worker = None
        self._cancel = Event()
        self._node = None
        self._subscription = None
        self._topic = ""
        self._packet = None
        self._enabled = False
        self._authority = False
        self._applied = 0
        self._received = 0
        self._accepted = 0
        self._last_seq = None
        self._last_measured = None
        self._last_target = None
        self._last_error = None
        self._run_status = None
        self._stream_session = None
        self._circle = False
        self._circle_trace = []
        self._wait_for_trajectory_s = WAIT_FOR_TRAJECTORY_S

    def get_tool(self):
        schema = action_schema({
            "start": (["input_topic"], "可选订阅 IK 输出，独立画圆无需话题"),
            "enable": (["confirm", "wait_for_ik_s"], "现场确认后启用双臂执行"),
            "draw_right_circle": (["confirm"], "站稳后单独执行右腕水平画圆，半径 6 毫米，机身倾斜超限会中止"),
            "preview_right_circle": ([], "只检查当前姿态和画圆轨迹，不接管电机"),
            "circle_trace": ([], "读取最近一次单卡画圆的逐帧目标和实测关节角"),
            "pause": ([], "停止执行并释放上肢控制权"),
            "stop": ([], "释放控制权并停止订阅"),
            "info": ([], "查看控制接口和执行状态"),
        }, {
            "input_topic": {"type": "string"}, "confirm": {"type": "boolean"},
            "wait_for_ik_s": {"type": "number", "minimum": WAIT_FOR_TRAJECTORY_S,
                              "maximum": MAX_WAIT_FOR_TRAJECTORY_S,
                              "description": "等待首个有效 IK 帧的秒数，默认 8 秒"},
        })
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "pause"},
                             "on_interrupt_all": {"action": "pause"}}
        schema["x-is-dangerous"] = True
        schema["x-resource"] = ["base", "waist", "arm_l", "arm_r"]
        # Physical enable is an explicit operator action on the card.
        schema["x-action-params"].pop("enable")
        return tool(self.PREFIX, "actuator", "Q1 双臂关节伺服，支持 Q1 IK 和独立右臂画圆。",
                    schema, topic_in=self.INPUT)

    def start(self):
        """Publish the installed model, without subscribing to motion."""
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        node = Node("primebot_q1_joint_servo", context=self._ros.ctx_core)
        try:
            if self._model.from_urdf:
                publisher = node.create_publisher(String, self._model_topic, QoSProfile(
                    depth=1, reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL))
                publisher.publish(String(data=self._model_path.read_text(encoding="utf-8")))
            self._ros.executor_core.add_node(node)
        except Exception:
            node.destroy_node()
            raise
        self._node = node

    def stop(self):
        with self._lifecycle:
            self._stop_subscription()
            if self._node is not None:
                self._ros.executor_core.remove_node(self._node)
                self._node.destroy_node()
                self._node = None

    def dispatch(self, action, args):
        with self._lifecycle:
            if action in (self.PREFIX, "info", "status"):
                return self._info()
            if action == "start":
                if not args.get("input_topic") and not args.get("input_topics"):
                    return self._info()
                return self._subscribe(args)
            if action == "preview_right_circle":
                return self._preview_circle()
            if action == "circle_trace":
                with self._lock:
                    return {"samples": list(self._circle_trace), "error": self._last_error}
            if action in ("enable", "draw_right_circle"):
                return self._enable(args, circle=action == "draw_right_circle")
            if action == "pause":
                self._pause()
                return self._info()
            if action == "stop":
                return self._stop_subscription()
        return None

    def ik_session(self, topic):
        """Return the current stream identity only while it can accept IK frames."""
        with self._lock:
            if self._enabled and self._authority and self._topic == topic:
                return self._stream_session
            return None

    def _info(self):
        with self._lock:
            return {
                "state": "running" if self._enabled or self._topic else "idle",
                "control_enabled": self._enabled,
                "has_authority": self._authority,
                "ik_ready": self._enabled and self._stream_session is not None,
                "input": self._topic,
                "input_topics": [self._topic] if self._topic else [],
                "control_interface": self._descriptor,
                "applied": self._applied,
                "ik_frames_received": self._received,
                "ik_frames_accepted": self._accepted,
                "last_ik_seq": self._last_seq,
                "last_measured_rad": self._last_measured,
                "last_target_rad": self._last_target,
                "last_error": self._last_error,
                "last_run": self._run_status,
            }

    def _subscribe(self, args):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        topic = args.get("input_topic") or (args.get("input_topics") or [""])[0]
        if not isinstance(topic, str) or not topic.startswith("/") or self._node is None:
            return {"state": "error", "message": "需要已连接的绝对 control/joint 话题"}
        if self._subscription is not None:
            if topic == self._topic:
                return self._info()
            return {"state": "error", "message": "更改输入话题前请停止本卡"}
        try:
            self._subscription = self._node.create_subscription(
                String, topic, self._receive, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        except Exception as exc:
            return {"state": "error", "message": str(exc)}
        with self._lock:
            self._topic = topic
        return self._info()

    def _stop_subscription(self):
        self._pause()
        if self._subscription is not None:
            self._node.destroy_subscription(self._subscription)
            self._subscription = None
        with self._lock:
            self._topic = ""
        return self._info()

    def _prepare_circle(self):
        import numpy as np
        from q1_ik import plan_circle

        if self._enabled or not self._model.from_urdf:
            raise ValueError("请在伺服空闲且 Q1 URDF 已加载时预检")
        waist, arms = self._positions()
        return np.asarray(waist + arms), plan_circle(self._model, arms[4:], waist, Event())

    def _preview_circle(self):
        from q1_ik import RADIUS_M

        try:
            held, path = self._prepare_circle()
        except (ValueError, RuntimeError) as exc:
            return {"ok": False, "error": str(exc)}
        return {"ok": True, "radius_m": RADIUS_M, "steps": len(path),
                "duration_s": round(len(path) / RATE_HZ, 2), "start_rad": held[6:].tolist()}

    def _enable(self, args, *, circle=False):
        if args.get("confirm") is not True:
            return {"state": "error", "message": "请在现场确认机器人站稳且两臂周围无障碍后传入 confirm=true"}
        if circle and self._node is None:
            return {"state": "error", "message": "Q1 驱动未就绪"}
        if not self._model.from_urdf or (not circle and not self._topic):
            return {"state": "error", "message": "启用前需要已连接的指令话题和本机 Q1 URDF"}
        wait_s = args.get("wait_for_ik_s", WAIT_FOR_TRAJECTORY_S)
        if type(wait_s) not in (int, float) or not WAIT_FOR_TRAJECTORY_S <= wait_s <= MAX_WAIT_FOR_TRAJECTORY_S:
            return {"state": "error", "message": "wait_for_ik_s 必须在 8 至 25 秒之间"}
        if self._worker is not None and self._worker.is_alive():
            return {"state": "error", "message": "执行已经启用或正在释放控制权"}
        try:
            prepared = self._prepare_circle() if circle else None
        except (ValueError, RuntimeError) as exc:
            return {"state": "error", "message": str(exc)}
        with self._lock:
            self._packet = None
            self._circle = circle
            if circle:
                self._circle_trace.clear()
            self._enabled = True
            self._last_error = None
            self._run_status = {"phase": "acquiring", "action": "draw_right_circle" if circle else "enable"}
            self._wait_for_trajectory_s = wait_s
            self._cancel = Event()
        self._worker = Thread(target=self._run, args=(self._cancel, prepared), name="q1-joint-servo", daemon=True)
        self._worker.start()
        return self._info()

    def _pause(self):
        with self._lock:
            self._cancel.set()
            self._enabled = False
            self._packet = None
        if self._worker is not None:
            self._worker.join(timeout=17)
            if self._worker.is_alive():
                with self._lock:
                    self._last_error = "上肢控制权正在释放"

    def _receive(self, msg):
        if len(msg.data) > 8192:
            return
        with self._lock:
            self._received += 1
            if self._enabled and not self._circle:
                self._packet = msg.data

    def _observation(self):
        positions, error, age = self._read_joints()
        if positions is None or error is not None or age is None or not 0 <= age * 1000 < MAX_OBS_AGE_MS:
            raise RuntimeError(error or "Q1 关节反馈不可用")
        upper = tuple(positions[i] for i in WAIST_INDICES + DUAL_ARM_INDICES)
        for name, value in zip(UPPER_BODY_JOINTS, upper):
            lower, upper_bound = self._limits[name]
            if not lower <= value <= upper_bound:
                raise RuntimeError(f"实测关节超限：{name}")
        return upper, age

    def _positions(self):
        upper, _ = self._observation()
        return upper[:2], upper[2:]

    def _run(self, cancel, prepared=None):
        acquired = False
        reason = "failed"
        try:
            current, _ = self._observation()
            if prepared is not None and max(abs(a - b) for a, b in zip(current, prepared[0])) > 0.005:
                raise RuntimeError("预检后起点已变化，未接管上肢")
            acquired = True  # A timed-out acquire may still need owner-scoped cleanup.
            reply = self._link.acquire(cancel, circle=True) if prepared is not None else self._link.acquire(cancel)
            if prepared is not None and "body_rp_rad" in reply:
                with self._lock:
                    self._run_status.update(entry_rp_rad=reply["entry_rp_rad"], body_rp_rad=reply["body_rp_rad"],
                                            peak_tilt_deg=reply["peak_tilt_deg"])
            if not reply.get("ok"):
                raise RuntimeError(reply.get("error") or "上肢接管失败")
            with self._lock:
                self._authority = True
            reason = self._draw_circle(cancel, prepared) if prepared is not None else self._stream(cancel)
        except Exception as exc:
            if not cancel.is_set():
                with self._lock:
                    self._last_error = str(exc)
        finally:
            with self._lock:
                self._stream_session = None
            try:
                if acquired:
                    reply = self._link.release()
                    if not reply.get("ok"):
                        reason = "release_failed"
                        with self._lock:
                            failure = reply.get("error") or "上肢释放失败"
                            self._last_error = f"{self._last_error}，{failure}" if self._last_error else failure
            finally:
                with self._lock:
                    self._authority = False
                    self._enabled = False
                    self._packet = None
                    self._run_status = {**(self._run_status or {}), "phase": "ended",
                                        "reason": reason}

    def _circle_frames(self, cancel, prepared):
        import numpy as np
        from q1_ik import START_DRIFT_RAD, circle_steps

        held, _ = prepared

        def sample():
            upper, age = self._observation()
            with self._lock:
                self._last_measured = list(upper[2:])
            measured = np.asarray(upper)
            if np.max(np.abs(measured[:2] - held[:2])) > MAX_WAIST_DRIFT:
                raise RuntimeError("画圆期间腰部偏移超限")
            if np.max(np.abs(measured[2:6] - held[2:6])) > MAX_LEFT_DRIFT:
                raise RuntimeError("画圆期间左臂偏移超限")
            return measured, age

        # Hold all ten pre-entry targets through the controller's initial
        # transient. Do not count this motion towards the circle.
        recent = deque(maxlen=RATE_HZ // 3)
        origin = self._model.fk_arm("right", held[6:], waist=held[:2])["position"]
        for i in range(2 * RATE_HZ):
            if cancel.is_set():
                return
            measured, age = sample()
            if np.max(np.abs(measured - held)) > START_DRIFT_RAD:
                raise RuntimeError("接管后上肢偏移超限，已取消画圆")
            recent.append(measured)
            if i >= RATE_HZ and np.max(np.ptp(recent, axis=0)) <= 0.002:
                break
            actual = self._model.fk_arm("right", measured[6:], waist=measured[:2])["position"]
            yield held[:2], held[2:], age, None, {
                "phase": "settling", "frame_index": i, "waiting": True,
                "waist_rad": measured[:2].tolist(), "actual_rad": measured[6:].tolist(),
                "target_rad": held[6:].tolist(), "command_rad": held[6:].tolist(),
                "actual_m": actual, "actual_pelvis_m": actual, "target_m": origin, "command_m": origin,
                "error_m": math.dist(actual, origin),
            }
        else:
            raise RuntimeError("接管后上肢未稳定，已取消画圆")
        yield from circle_steps(self._model, sample, cancel, lambda: not cancel.is_set(), prepared=prepared)

    def _draw_circle(self, cancel, prepared):
        from q1_ik import CLOSE_TIMEOUT_FRAMES, MAX_DURATION_S

        previous = prepared[0][2:]
        next_send = time.monotonic()
        end = next_send + 2 + MAX_DURATION_S + CLOSE_TIMEOUT_FRAMES / RATE_HZ
        sent_count = 0
        for waist, target, age, closure, point in self._circle_frames(cancel, prepared):
            tick = time.monotonic()
            if tick >= end:
                raise RuntimeError("画圆总时长超限，已停止")
            if max(abs(a - b) for a, b in zip(previous, target)) > MAX_SPEED / RATE_HZ:
                raise RuntimeError("画圆指令超过关节速度限制")
            next_frame = tick + 1 / RATE_HZ
            deadline = tick + min(0.09, MAX_OBS_AGE_MS / 1000 - age)
            stamp = time.time_ns() // 1_000_000
            attitude = {}
            while next_send < next_frame and not cancel.is_set():
                if cancel.wait(max(0, next_send - time.monotonic())):
                    return "paused"
                sent = time.monotonic()
                reply = self._send(cancel, deadline, tuple(waist), tuple(target))
                if "body_rp_rad" in reply:
                    attitude = {k: reply[k] for k in ("entry_rp_rad", "body_rp_rad", "tilt_change_deg", "peak_tilt_deg")}
                if not reply.get("ok"):
                    if cancel.is_set():
                        return "paused"
                    with self._lock:
                        self._run_status = {**self._run_status, **attitude, "sent_count": sent_count}
                        self._circle_trace.append(dict(point, stamp_ms=stamp, **attitude, error=reply.get("error")))
                    raise RuntimeError(reply.get("error") or "画圆指令下发超时")
                with self._lock:
                    self._applied += 1
                    self._last_target = list(target)
                sent_count += 1
                next_send = sent + 1 / VENDOR_RATE_HZ
            with self._lock:
                self._circle_trace.append(dict(point, stamp_ms=stamp, observation_ms=stamp - math.ceil(age * 1000),
                                               **attitude, sent_count=sent_count))
                self._run_status = {"action": "draw_right_circle", "phase": point["phase"],
                                    "frame_index": point["frame_index"], "waiting": point["waiting"],
                                    "error_m": point["error_m"], "sent_count": sent_count,
                                    **attitude,
                                    "closure": closure, "actual_m": point["actual_m"],
                                    "target_m": point["target_m"]}
            cancel.wait(max(0, next_frame - time.monotonic()))
            previous = target
        return "paused" if cancel.is_set() else "circle_complete"

    def _stream(self, cancel):
        waist, last = self._positions()
        desired = last
        start = None
        peak_delta = (0.0,) * len(last)
        def accept(values, _gripper):
            nonlocal desired
            desired = values

        sink = ControlSink(self._descriptor, accept, require_observation=True,
                           future_tolerance_ms=50, require_live_lease=True,
                           min_stamp_ms=time.time_ns() // 1_000_000)
        waits_until = time.monotonic() + self._wait_for_trajectory_s
        vendor_period = 1 / VENDOR_RATE_HZ
        previous_send = time.monotonic() - vendor_period
        expires = None
        with self._lock:
            self._run_status = {"phase": "waiting_for_ik"}
            self._stream_session = object()
        while not cancel.is_set():
            tick = time.monotonic()
            with self._lock:
                raw, self._packet = self._packet, None
            if raw is not None:
                try:
                    packet = json.loads(raw, object_pairs_hook=unique_json_pairs)
                    if isinstance(packet, dict) and packet.get("source") == JOINT_STREAM_SOURCE:
                        outcome = sink.submit(packet)
                        if outcome.verdict in (Verdict.APPLIED, Verdict.CLAMPED):
                            expires = outcome.expires_at_ms / 1000.0
                            with self._lock:
                                self._accepted += 1
                                self._last_seq = packet["seq"]
                                self._last_error = None
                        else:
                            with self._lock:
                                self._last_error = outcome.reason
                except (ValueError, TypeError, OverflowError) as exc:
                    with self._lock:
                        self._last_error = str(exc)
            deadline = expires if expires is not None else waits_until
            expiry_reason = "ik_stream_expired" if expires is not None else "no_valid_ik_frame"
            if tick >= deadline:
                return expiry_reason
            measured_waist, measured = self._positions()
            if (any(abs(a - b) > TRACKING_LIMIT_RAD for a, b in zip(desired, measured))
                    or any(abs(a - b) > TRACKING_LIMIT_RAD for a, b in zip(last, measured))
                    or any(abs(a - b) > TRACKING_LIMIT_RAD for a, b in zip(waist, measured_waist))):
                raise RuntimeError("Q1 未跟随关节目标，已释放控制权")
            dt = min(0.05, max(0.001, tick - previous_send))
            step = MAX_SPEED * dt
            target = tuple(a + max(-step, min(step, b - a)) for a, b in zip(last, desired))
            reply = self._send(cancel, deadline, waist, target)
            if not reply.get("ok"):
                if cancel.is_set():
                    return "paused"
                if reply.get("code") == "ik_frame_expired":
                    return expiry_reason
                raise RuntimeError(reply.get("error") or "Q1 关节指令未发送")
            last, previous_send = target, tick
            if expires is not None:
                if start is None:
                    start = measured
                delta = tuple(value - initial for value, initial in zip(measured, start))
                peak_delta = tuple(max((previous, current), key=abs)
                                   for previous, current in zip(peak_delta, delta))
                with self._lock:
                    self._applied += 1
                    self._last_target = list(target)
                    self._last_measured = list(measured)
                    self._run_status = {"phase": "tracking", "start_rad": list(start),
                                        "peak_delta_rad": list(peak_delta),
                                        "last_delta_rad": list(delta),
                                        "target_error_rad": [goal - actual
                                                             for goal, actual in zip(target, measured)]}
            cancel.wait(max(0.0, vendor_period - (time.monotonic() - tick)))
        return "paused"

    def _send(self, cancel, deadline, waist, target):
        @contextmanager
        def guard():
            with self._lock:
                if cancel.is_set():
                    yield {"ok": False, "code": "paused"}
                elif time.monotonic() >= deadline:
                    yield {"ok": False, "code": "ik_frame_expired"}
                else:
                    yield None

        return self._link.send_command({
            "waist_position": waist, "arm_position": target,
            "deadline_monotonic": deadline,
        }, guard)
