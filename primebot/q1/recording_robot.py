"""App-compatible upper-body teaching and playback on the Q1 vendor DDS domain."""
import json
import math
import multiprocessing
import os
import time
from collections import Counter
from pathlib import PurePosixPath
from threading import Event, Lock


SERVICE_PREFIX = "/aimdk_5Fmsgs/srv/"
SOURCE = "motus_q1_action_recording"
FRESH_SECONDS = 0.5
PLAYBACK_QUERY_S = 0.3
CATALOG_SERVICE = "GetCustomMotionList"
CATALOG_MATCH_S = 0.2
CATALOG_REPLY_S = 0.75
CATALOG_QUERY_S = 2.5
SAVE_VERIFY_S = 2.0
CUSTOM_MOTION = 3  # ResourceUpdate.RESOURCE_TYPE_CUSTOM_MOTION (not the playback enum)
DEFAULT_KEY = "unnamed"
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


def _catalog(motions, *, strict=False, reserved=()):
    """Keep the playback key separate from the timestamped file name used for edits."""
    rows = []
    keys, names = Counter(), Counter()
    other_keys = set()
    for motion in motions:
        if motion.resource_type != motion.RESOURCE_TYPE_TEACH:
            other_keys.add(motion.resource_key.casefold())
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
    unique = [row for row in rows if keys[row["resource_key"]] == 1 and names[row["name"]] == 1]
    if strict:
        normalized = {key.casefold() for key in keys}
        if (len(unique) != sum(m.resource_type == m.RESOURCE_TYPE_TEACH for m in motions)
                or len(normalized) != len(unique)
                or other_keys & normalized
                or any(key and key.casefold() in other_keys for key in reserved)):
            raise ValueError("动作库存在重名或无效记录，无法安全修改，请在厂家 App 中核对")
    return unique


def _snapshot(rows):
    return frozenset((r["resource_key"], r["name"], r["timestamp"], r["duration"]) for r in rows)


def _check_name_available(rows, name):
    if any(r["resource_key"].casefold() == name.casefold() for r in rows):
        raise ValueError(f"动作名称“{name}”已存在，请换一个名称")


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
            or state.is_moving or state.is_fallen or state.lift_state.is_lifted
            or state.motion_status.player_state.value != 0):
        raise ValueError("机身未稳定站立、运控未就绪或状态不一致")
    samples = [upright for stamp, upright in orientations.values()
               if 0 <= now - stamp <= FRESH_SECONDS and upright is not None]
    if not samples or not all(samples):
        raise ValueError("缺少新鲜、一致的直立姿态反馈")


class _Vendor:
    def __init__(self, node):
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from aimdk_msgs.msg import McCommonState
        from aimdk_msgs.srv import (DeleteResource, GetCustomMotionList, GetMcAction, GetTaskInfo,
                                    PlayCustomMotion, RecordMotion, RenameResource)
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu

        self.ros = rclpy
        self.node = node
        self.clients = {srv.__name__: self.node.create_client(srv, SERVICE_PREFIX + srv.__name__)
                        for srv in (GetCustomMotionList, GetMcAction, PlayCustomMotion, RecordMotion,
                                    RenameResource, DeleteResource, GetTaskInfo)}
        self._catalog_matched = False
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
            if name == CATALOG_SERVICE:
                self._catalog_matched = False
            if time.monotonic() >= deadline:
                raise TimeoutError(f"{name} 未就绪")
            self._spin(deadline)
        if name == CATALOG_SERVICE and not self._catalog_matched:
            # DDS can announce the service before both RPC endpoints match.
            ready_at = time.monotonic() + CATALOG_MATCH_S
            while time.monotonic() < ready_at:
                self._spin(deadline)
            self._catalog_matched = True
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

    def catalog(self, deadline, *, strict=False, reserved=()):
        # Only retry this read. Never replay a surrounding command or GetTaskInfo.
        for attempt in range(2):
            request = self._request(CATALOG_SERVICE, deadline)
            now = time.monotonic()
            if now >= deadline:
                raise TimeoutError("动作库查询已超时")
            try:
                response = self._rpc(CATALOG_SERVICE, request, min(deadline, now + CATALOG_REPLY_S))
                break
            except TimeoutError:
                self._catalog_matched = False
                if attempt or time.monotonic() + CATALOG_MATCH_S >= deadline:
                    raise
        if response.header.header.code != 0 or response.header.status.value != 1:
            raise RuntimeError(response.header.message or "读取厂家动作库失败")
        return _catalog(response.motion_list, strict=strict, reserved=reserved)

    def playback_info(self, deadline):
        name = "GetTaskInfo"
        req = self._request(name, deadline)
        req.task_type.task_type = req.task_type.TASK_PLAY_CUS_MOTION
        response = self._rpc(name, req, deadline)
        if response.header.header.code != 0 or response.header.status.value != 1:
            raise RuntimeError(response.header.message or "读取机身回放状态失败")
        try:
            info = json.loads(response.data)
        except (TypeError, ValueError) as exc:
            raise ValueError("机身回放状态不是有效 JSON") from exc
        # An idle Q1 omits task_type and finish_time_ms. Do not coerce strings,
        # booleans or missing timestamps to valid task state.
        if (not isinstance(info, dict) or type(info.get("is_playing")) is not bool
                or not isinstance(info.get("resource_name"), str)
                or "start_time_ms" not in info or "finish_reason" not in info
                or any(type(info[field]) is not int or info[field] < 0
                       for field in ("task_type", "start_time_ms", "finish_time_ms", "finish_reason", "duration")
                       if field in info)
                or info.get("task_type", req.task_type.task_type) != req.task_type.task_type):
            raise ValueError("机身回放状态字段无效")
        return info

    def ready(self, deadline):
        name = "GetMcAction"
        response = self._rpc(name, self._request(name, deadline), deadline)
        if response.header.code != 0:
            raise RuntimeError("无法读取当前运控模式")
        _guard(response.info, self.native, self.orientations, time.monotonic())

    def execute(self, action, target, deadline, channel):
        if action == "list":
            return self.catalog(deadline)
        if action == "playback_info":
            return self.playback_info(deadline)
        if action in ("rename_saved", "rename", "delete"):
            return self._edit(action, target, deadline, channel)
        if action not in ("record", "save", "play", "stop"):
            raise ValueError("未知的示教操作")
        baseline = None
        if action == "record":
            # RecordMotion creates a temporary "unnamed" entry. Never overwrite
            # an earlier recording or start named teaching without rename support.
            if target:
                self._request("RenameResource", deadline)
            rows = self.catalog(deadline, strict=True, reserved=(DEFAULT_KEY, target or ""))
            if any(r["resource_key"].casefold() == DEFAULT_KEY for r in rows):
                raise ValueError("机身已有 unnamed 动作，请先用 rename_recording 为它改名")
            if target:
                _check_name_available(rows, target)
            baseline = _snapshot(rows)
        elif action == "save":
            # Keep the snapshot local to verification, out of the write handshake.
            baseline, target = target, None
        name = "RecordMotion" if action in ("record", "save") else "PlayCustomMotion"
        req = self._request(name, deadline)
        req.token.source = SOURCE
        if name == "RecordMotion":
            req.record_area = req.RECORD_AREA_UPPER
            req.operation_type = req.RECORD_OP_START if action == "record" else req.RECORD_OP_STOP
        else:
            if action == "play":
                if not any(m["resource_key"] == target for m in self.catalog(deadline)):
                    raise ValueError("所选动作不在当前机身的示教动作库中，请重新检测")
                # GetTaskInfo consumes the last finish result. Drain it before
                # dispatch so a repeat of the same name cannot finish early.
                prior = self.playback_info(min(deadline, time.monotonic() + PLAYBACK_QUERY_S))
                if prior["is_playing"]:
                    raise ValueError("机身仍有回放任务，未发送新动作")
                if prior["resource_name"] or prior["start_time_ms"] or prior.get("finish_time_ms") or prior["finish_reason"]:
                    if (not prior["resource_name"] or prior.get("task_type") != 4
                            or not prior["finish_reason"] or prior.get("finish_time_ms", 0) <= prior["start_time_ms"]):
                        raise ValueError("机身回放状态不明确，未发送新动作")
                after_ms = max(prior["start_time_ms"], prior.get("finish_time_ms", 0))
            req.operation_type = req.START_PLAY if action == "play" else req.STOP_PLAY
            req.resource_type = 2  # CustomMotionInfo.RESOURCE_TYPE_TEACH
            # Q1's task engine looks up resource_name by CustomMotionInfo.resource_key.
            req.resource_name = target
        if action in ("record", "play"):
            self.ready(deadline)
        response = self._write(name, req, target, deadline, channel)
        result = _result(response.header)
        if action == "play":
            result["_playback_after_ms"] = after_ms
        elif action == "record" and result["accepted"] is True:
            result["_baseline"] = baseline
        elif action == "save":
            result["save_confirmed"] = False
            if result["accepted"] is True:
                try:
                    rows, _ = self._saved_recording(baseline, min(deadline, time.monotonic() + SAVE_VERIFY_S))
                except Exception as exc:
                    result["message"] = f"保存请求已受理，保存结果未确认（{exc}）。请核对动作库，勿重复提交。"
                else:
                    result["save_confirmed"] = True
                    result["_catalog"] = rows
        return result

    def _write(self, name, req, target, deadline, channel):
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
        return self._rpc(name, req, deadline)

    def _saved_recording(self, before, deadline, *, reserved=()):
        # RecordMotion returns no recording ID. Only a single new unnamed
        # entry with all previous rows unchanged can confirm this save.
        if before is None:
            raise ValueError("缺少录制前的动作库快照")
        if time.monotonic() >= deadline:
            raise TimeoutError("核对动作库超时")
        rows = self.catalog(deadline, strict=True, reserved=reserved)
        while _snapshot(rows) == before and time.monotonic() + 0.15 < deadline:
            time.sleep(0.1)
            rows = self.catalog(deadline, strict=True, reserved=reserved)
        selected = next((r for r in rows if r["resource_key"] == DEFAULT_KEY), None)
        if (not selected or len(rows) != len(before) + 1
                or _snapshot(rows) != before | _snapshot([selected])):
            raise ValueError("无法唯一确定刚保存的动作")
        return rows, selected

    def _edit(self, action, target, deadline, channel):
        deleting = action == "delete"
        service = "DeleteResource" if deleting else "RenameResource"
        req = self._request(service, deadline)
        reserved = () if deleting else (target["new_name"],)
        if action == "rename_saved":
            # Recheck right before renaming even if the save was confirmed.
            rows, selected = self._saved_recording(target["baseline"], deadline, reserved=reserved)
        else:
            rows = self.catalog(deadline, strict=True, reserved=reserved)
            selected = target["recording"]
            if selected not in rows:
                raise ValueError("所选动作已变化或不存在，请重新检测动作库")
        key = selected["resource_key"]
        if (key in (".", "..") or "/" in key or "\\" in key
                or not selected["name"].startswith(f"{key}_{selected['timestamp']}_")
                or not selected["name"].endswith(".csv")):
            raise ValueError("文件名与机身动作标识或时间戳不匹配，未修改动作库")
        if deleting:
            # Despite the field name the Q1 resource manager resolves resource keys.
            req.custome_motion_files = [key]
        else:
            _check_name_available(rows, target["new_name"])
            req.resource_type = CUSTOM_MOTION
            req.old_resource_name = key
            req.new_resource_name = target["new_name"]
            req.duration = selected["duration"]
        response = self._write(service, req, key, deadline, channel)
        result = _result(response.header)
        if deleting:
            result["deleted_files"] = list(response.deleted_files)
            result["failed_files"] = list(response.failed_files)
            if response.failed_files:
                result.update(accepted=False, message="机身报告删除失败，请重新检测")
        if result["code"] != 0:
            result["accepted"] = False
        if result["accepted"] is False:
            return result

        # A successful RPC alone is not evidence that the library changed.
        current = self.catalog(deadline, strict=True)
        remaining = _snapshot(rows) - _snapshot([selected])
        if deleting:
            deleted = result["deleted_files"]
            verified = (len(deleted) == 1 and PurePosixPath(deleted[0]).name in (key, selected["name"])
                        and _snapshot(current) == remaining)
        else:
            updated = next((r for r in current if r["resource_key"] == req.new_resource_name
                            and r["timestamp"] == selected["timestamp"]
                            and r["duration"] == selected["duration"]), None)
            verified = updated is not None and _snapshot(current) == remaining | _snapshot([updated])
        if not verified:
            return {**result, "accepted": None, "message": "动作库变更尚未确认，请重新检测，勿重复提交"}
        return {**result, "accepted": True, "resource_key": key if deleting else req.new_resource_name,
                "previous_key": key, "catalog_confirmed": True, "_catalog": current}


def _worker(domain, channel):
    from common import logsafe
    logsafe.install(check_fd=False)
    try:
        from sdk_network import vendor_node

        with vendor_node(f"q1_action_recording_{os.getpid()}", domain) as node:
            vendor = _Vendor(node)
            while vendor.ros.ok():
                if not channel.poll():
                    vendor.ros.spin_once(node, timeout_sec=0.05)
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
        channel.send(("fatal", str(exc)))
    finally:
        channel.close()


class RecordingRobot:
    """One isolated DDS participant. It only sends hardware writes on explicit calls."""

    def __init__(self, domain, timeout=10.0):
        self.domain, self.timeout = domain, timeout
        self._ctx = multiprocessing.get_context("spawn")
        self._lock = Lock()
        self._closed = Event()
        self._process = self._channel = None
        self._play_key = None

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
        # A stop can wait through a short status read plus the IPC grace period.
        if not self._lock.acquire(timeout=PLAYBACK_QUERY_S + 0.4 if action == "stop" else 0):
            if action == "playback_info":
                return None
            if action == "list":
                raise RuntimeError("上一次厂家服务调用仍在处理中")
            return {"accepted": False, "message": "上一次厂家服务调用仍在处理中"}
        sent = False
        kind = None
        try:
            if self._closed.is_set():
                raise RuntimeError("动作录制驱动已关闭")
            if action == "stop" and (self._play_key is None or self._play_key != target):
                return {"accepted": False, "message": "没有由此卡片发起的对应回放"}
            self._connect()
            budget = self.timeout
            if action == "list":
                budget = min(budget, CATALOG_QUERY_S)
            elif action == "playback_info":
                budget = min(budget, PLAYBACK_QUERY_S)
            elif action in ("rename_saved", "rename", "delete"):
                budget = min(budget, 2.0)
            deadline = time.monotonic() + budget
            self._channel.send((action, target, deadline))
            while not self._closed.is_set() and time.monotonic() < deadline + 0.3:
                if not self._channel.poll(0.05):
                    continue
                kind, value = self._channel.recv()
                if kind == "ready":
                    if action in ("list", "playback_info"):
                        raise RuntimeError("只读查询不能派发控制请求")
                    if self._closed.is_set() or time.monotonic() >= deadline:
                        raise TimeoutError("操作已过期，未向机器人下发")
                    if action in ("play", "stop") and value != target:
                        raise ValueError("回放动作标识不一致，未向机器人下发")
                    sent = True
                    if action == "play":
                        self._play_key = target
                    self._channel.send("dispatch")
                elif kind == "fatal":
                    raise RuntimeError(value)
                elif kind == "error":
                    if action == "playback_info":
                        return None  # A failed read leaves the worker available for stop.
                    if action == "play" and not sent:
                        # Keep DDS discovery alive if GetTaskInfo is not yet ready.
                        return {"accepted": False, "message": value}
                    raise RuntimeError(value)
                elif kind == "result":
                    if (action == "stop" and value["accepted"] is True
                            or action == "play" and value["accepted"] is False):
                        self._play_key = None
                    return value
            raise TimeoutError("厂家服务连接中断或等待超时")
        except Exception as exc:
            # A complete list error leaves the pipe in sync and DDS discovery
            # running. A lost IPC reply still requires a fresh worker.
            if action != "list" or kind != "error":
                self._disconnect()
            if action == "playback_info":
                return None
            if action == "list":
                raise RuntimeError(str(exc)) from exc
            return {"accepted": None if sent else False, "message": str(exc)}
        finally:
            self._lock.release()

    def list_recordings(self):
        return self._call("list")

    def start_recording(self, name=""):
        return self._call("record", name)

    def finish_recording(self, baseline):
        return self._call("save", baseline)

    def rename_saved(self, name, baseline):
        return self._call("rename_saved", {"new_name": name, "baseline": baseline})

    def rename_recording(self, recording, name):
        return self._call("rename", {"recording": recording, "new_name": name})

    def delete_recording(self, recording):
        return self._call("delete", {"recording": recording})

    def play_recording(self, key):
        return self._call("play", key)

    def playback_info(self):
        return self._call("playback_info")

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
