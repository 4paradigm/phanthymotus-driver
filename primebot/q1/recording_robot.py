"""App-compatible upper-body teaching and playback on the Q1 vendor DDS domain."""
import math
import multiprocessing
import os
import time
from collections import Counter
from pathlib import Path, PurePosixPath
from threading import Event, Lock


SERVICE_PREFIX = "/aimdk_5Fmsgs/srv/"
SOURCE = "motus_q1_action_recording"
FRESH_SECONDS = 0.5
VENDOR_STATES = {0: "unknown", 1: "success", 2: "failure", 3: "aborted", 4: "timeout",
                 5: "invalid", 6: "in_manual", 100: "not_ready", 200: "pending",
                 300: "created", 400: "running"}
# Position stand, locomotion WBC, ordinary Q1 walk/stand and whole-body control.
# The App task engine additionally checks its own mode, ownership and power rules.
STANDING_MODES = {201, 300, 1002, 1005}


def _result(header):
    code, state = header.header.code, header.status.value
    if state in (0, 4):
        accepted = None
    elif code != 0 or state in (2, 3, 5, 6, 100):
        accepted = False
    elif state in (1, 200, 300, 400):
        accepted = True
    else:
        accepted = None
    return {"accepted": accepted, "code": code, "status": state,
            "vendor_state": VENDOR_STATES.get(state, "unknown"),
            "reason": header.status.reason, "message": header.message}


def _printable(value):
    return isinstance(value, str) and bool(value.strip()) and value.isprintable()


def _catalog(motions):
    """A resource key selects a row. PlayCustomMotion takes the row's file name."""
    rows = []
    keys, names = Counter(), Counter()
    for motion in motions:
        if motion.resource_type != motion.RESOURCE_TYPE_TEACH:
            continue
        key, path = motion.resource_key, motion.resource_path
        name = PurePosixPath(path).name
        if _printable(key):
            keys[key] += 1
        valid_name = (_printable(name) and "\\" not in name and name not in (".", "..")
                      and not path.endswith("/"))
        if valid_name:
            names[name] += 1
        if not _printable(key) or not valid_name:
            continue
        rows.append({"resource_key": key, "name": name,
                     "duration": motion.duration, "timestamp": motion.timestamp})
    return [row for row in rows if keys[row["resource_key"]] == 1 and names[row["name"]] == 1]


def _upright(q):
    values = (q.w, q.x, q.y, q.z)
    norm = math.hypot(*values)
    if not math.isfinite(norm) or norm < 1e-8:
        return None
    return 1 - 2 * ((q.x / norm) ** 2 + (q.y / norm) ** 2) > 0.85


def _guard(info, native, orientations, now):
    if native is None or not 0 <= now - native[0] <= FRESH_SECONDS:
        raise ValueError("运控状态未更新，无法确认机器人稳定站立")
    state = native[1]
    mode, status = info.current_action.value, info.status.value
    if ((mode, status) != (state.action_info.current_action.value, state.action_info.status.value)
            or status != 100 or mode not in STANDING_MODES or not state.action_info.switch_ready
            or state.is_moving or state.is_fallen or state.lift_state.is_lifted):
        raise ValueError("机身未稳定站立、运控未就绪或状态不一致")
    samples = [upright for stamp, upright in orientations.values()
               if 0 <= now - stamp <= FRESH_SECONDS and upright is not None]
    if not samples or not all(samples):
        raise ValueError("缺少新鲜、一致的直立姿态反馈")


class _Vendor:
    def __init__(self, domain):
        from ament_index_python.packages import get_package_share_directory
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from aimdk_msgs.msg import McCommonState
        from aimdk_msgs.srv import GetCustomMotionList, GetMcAction, PlayCustomMotion, RecordMotion
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu

        profile = Path(get_package_share_directory("aimdk_msgs")) / "config/fastdds_profiles.xml"
        for var in ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE"):
            os.environ[var] = os.environ.get("Q1_FASTDDS_PROFILE", str(profile))
        self.ros = rclpy
        rclpy.init(domain_id=domain)
        self.node = rclpy.create_node(f"q1_action_recording_{os.getpid()}", start_parameter_services=False)
        self.clients = {srv.__name__: self.node.create_client(srv, SERVICE_PREFIX + srv.__name__)
                        for srv in (GetCustomMotionList, GetMcAction, PlayCustomMotion, RecordMotion)}
        self.native = None
        self.orientations = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.node.create_subscription(McCommonState, "/aima/mc/common/state", self._state, qos)
        self.node.create_subscription(Imu, "/aima/hal/imu/state", self._imu, qos)
        self.node.create_subscription(Odometry, "/torso_imu_orientation", self._torso, qos)

    def _state(self, msg):
        self.native = (time.monotonic(), msg)

    def _imu(self, msg):
        upright = None if msg.orientation_covariance[0] == -1 else _upright(msg.orientation)
        self.orientations["imu"] = (time.monotonic(), upright)

    def _torso(self, msg):
        self.orientations["torso"] = (time.monotonic(), _upright(msg.pose.pose.orientation))

    def _spin(self, deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("厂家服务回应超时")
        self.ros.spin_once(self.node, timeout_sec=min(0.05, remaining))

    def _request(self, name, deadline):
        client = self.clients[name]
        while not client.service_is_ready():
            if time.monotonic() >= deadline:
                raise TimeoutError(f"{name} 未就绪")
            self._spin(deadline)
        req = client.srv_type.Request()
        header = req.request if name == "GetMcAction" else req.header
        header.header.stamp = self.node.get_clock().now().to_msg()
        return req

    def _rpc(self, name, request, deadline):
        client = self.clients[name]
        future = client.call_async(request)
        try:
            while not future.done():
                self._spin(deadline)
            response = future.result()
            if response is None:
                raise RuntimeError(f"{name} 返回空响应")
            return response
        finally:
            if not future.done():
                client.remove_pending_request(future)
                future.cancel()

    def catalog(self, deadline):
        name = "GetCustomMotionList"
        response = self._rpc(name, self._request(name, deadline), deadline)
        if response.header.header.code != 0 or response.header.status.value != 1:
            raise RuntimeError(response.header.message or "读取厂家动作库失败")
        return _catalog(response.motion_list)

    def ready(self, deadline):
        name = "GetMcAction"
        response = self._rpc(name, self._request(name, deadline), deadline)
        if response.header.code != 0:
            raise RuntimeError("无法读取当前运控模式")
        _guard(response.info, self.native, self.orientations, time.monotonic())

    def execute(self, action, target, deadline, channel):
        if action == "list":
            return self.catalog(deadline)
        name = "RecordMotion" if action in ("record", "save") else "PlayCustomMotion"
        req = self._request(name, deadline)
        req.token.source = SOURCE
        if name == "RecordMotion":
            req.record_area = req.RECORD_AREA_UPPER
            req.operation_type = req.RECORD_OP_START if action == "record" else req.RECORD_OP_STOP
        else:
            if action == "play":
                catalog = self.catalog(deadline)
                selected = next((m for m in catalog if m["resource_key"] == target), None)
                if selected is None:
                    raise ValueError("所选动作不在当前机身的示教动作库中，请重新检测")
                target = selected["name"]
            req.operation_type = req.START_PLAY if action == "play" else req.STOP_PLAY
            req.resource_type = 2  # CustomMotionInfo.RESOURCE_TYPE_TEACH
            req.resource_name = target
        if action in ("record", "play"):
            self.ready(deadline)
        if time.monotonic() >= deadline:
            raise TimeoutError("请求已过期")
        # The parent acknowledges this barrier before any write. A deadline, a
        # dead caller, or an unread packet cannot leave a delayed motion queued.
        channel.send(("ready", target))
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not channel.poll(remaining) or channel.recv() != "dispatch":
            raise TimeoutError("操作未获本次调度确认")
        if time.monotonic() >= deadline:
            raise TimeoutError("操作已过期")
        req.header.header.stamp = self.node.get_clock().now().to_msg()
        return _result(self._rpc(name, req, deadline).header)

    def close(self):
        self.node.destroy_node()
        self.ros.try_shutdown()


def _worker(domain, channel):
    from common import logsafe
    logsafe.install(check_fd=False)
    vendor = None
    try:
        vendor = _Vendor(domain)
        while vendor.ros.ok():
            if not channel.poll():
                vendor.ros.spin_once(vendor.node, timeout_sec=0.05)
                continue
            packet = channel.recv()
            if packet is None:
                return
            try:
                result = vendor.execute(*packet, channel)
            except Exception as exc:
                channel.send(("error", str(exc)))
            else:
                channel.send(("result", result))
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        channel.send(("error", str(exc)))
    finally:
        channel.close()
        if vendor is not None:
            vendor.close()


class RecordingRobot:
    """One isolated DDS participant. It only sends hardware writes on explicit calls."""

    def __init__(self, domain, timeout=10.0):
        self.domain, self.timeout = domain, timeout
        self._ctx = multiprocessing.get_context("spawn")
        self._lock = Lock()
        self._closed = Event()
        self._process = self._channel = None
        self._play_target = None

    def _disconnect(self):
        if self._channel is not None:
            self._channel.close()
        if self._process is not None and self._process.pid is not None:
            self._process.join(timeout=0.15)
            if self._process.is_alive():
                self._process.terminate()
                self._process.join(timeout=1)
        self._process = self._channel = None

    def _connect(self):
        if self._process is not None and self._process.is_alive():
            return
        self._disconnect()
        self._channel, peer = self._ctx.Pipe()
        try:
            self._process = self._ctx.Process(target=_worker, args=(self.domain, peer), daemon=True)
            self._process.start()
        finally:
            peer.close()

    def _call(self, action, target=None):
        if not self._lock.acquire(blocking=False):
            if action == "list":
                raise RuntimeError("上一次厂家服务调用仍在处理中")
            return {"accepted": False, "message": "上一次厂家服务调用仍在处理中"}
        sent = False
        try:
            if self._closed.is_set():
                raise RuntimeError("动作录制驱动已关闭")
            if action == "stop":
                if self._play_target is None or self._play_target[0] != target:
                    raise ValueError("没有由此卡片发起的对应回放")
                target = self._play_target[1]
            self._connect()
            deadline = time.monotonic() + self.timeout
            self._channel.send((action, target, deadline))
            while not self._closed.is_set() and time.monotonic() < deadline + 0.3:
                if not self._channel.poll(0.05):
                    continue
                kind, value = self._channel.recv()
                if kind == "ready":
                    if self._closed.is_set() or time.monotonic() >= deadline:
                        raise TimeoutError("操作已过期，未向机器人下发")
                    sent = True
                    if action == "play":
                        self._play_target = (target, value)
                    self._channel.send("dispatch")
                elif kind == "error":
                    raise RuntimeError(value)
                elif kind == "result":
                    if (action == "stop" and value["accepted"] is True
                            or action == "play" and value["accepted"] is False):
                        self._play_target = None
                    return value
            raise TimeoutError("厂家服务连接中断或等待超时")
        except Exception as exc:
            self._disconnect()
            if action == "list":
                raise RuntimeError(str(exc)) from exc
            return {"accepted": None if sent else False, "message": str(exc)}
        finally:
            self._lock.release()

    def list_recordings(self):
        return self._call("list")

    def start_recording(self):
        return self._call("record")

    def finish_recording(self):
        return self._call("save")

    def play_recording(self, key):
        return self._call("play", key)

    def stop_playback(self, key):
        return self._call("stop", key)

    def close(self):
        self._closed.set()
        with self._lock:
            if self._channel is not None:
                try:
                    self._channel.send(None)
                except (BrokenPipeError, EOFError, OSError):
                    pass
            self._disconnect()
