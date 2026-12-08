"""A3 dual-arm teach and replay."""

import bisect
import json
import math
import os
import re
import tempfile
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

from agibot.A3.preview_pause import RecordingPreviewPause


class Teach:
    MAX_TRAJECTORY_S = 600
    MAX_TRAJECTORY_POINTS = MAX_TRAJECTORY_S * 120 + 1
    MAX_RECORD_FEEDBACK_GAP_NS = 100_000_000
    MAX_RECORDED_STEP_RAD = 0.30  # Preserve the displacement bound of 4 rad/s over 75 ms.
    MAX_PLAYBACK_FEEDBACK_GAP_NS = 75_000_000
    COMPLETION_TIMEOUT_S = 750

    def __init__(self, nodes, config, joints, limits, limit_for, motion_gate, tool, schema, notify,
                 *, preview_control_file=None):
        self.nodes = nodes
        self.names = joints["left"] + joints["right"]
        self.limits = [limit_for(name, limits) for name in self.names]
        self.directory = Path(config["data_dir"])
        self.speed = float(config.get("approach_speed_rad_s", 0.15))
        self.accel = float(config.get("approach_accel_rad_s2", 0.3))
        if not 0 < self.speed <= 4 or not 0 < self.accel <= 4:
            raise ValueError("invalid teach approach limits")
        self.field = config.get("compliance_field", "enabled")
        self.on_value = config.get("compliance_on_value", True)
        self.off_value = config.get("compliance_off_value", False)
        if self.on_value == self.off_value:
            raise ValueError("柔顺开启和关闭的回读值必须不同")
        self.motion_gate = motion_gate
        self.notify = notify
        self.preview_control_file = preview_control_file
        actions = {key: (["name"] if key in ("record", "play", "info", "delete") else [], label)
                   for key, label in (("record", "按名开始拖动录制"), ("save", "结束并保存"),
                                      ("play", "缓速回起点并回放"), ("abort", "中止并关闭柔顺"),
                                      ("info", "动作详情"), ("list", "动作列表"), ("delete", "删除动作"),
                                      ("status", "当前状态及最近结果"))}
        definition = schema(actions, {"name": {"type": "string"}})
        definition["x-completion"] = {"actions": ["record", "play"], "timeout": self.COMPLETION_TIMEOUT_S}
        definition["x-hooks"] = {
            "on_interrupt_motion": {"action": "abort"},
            "on_interrupt_all": {"action": "abort"},
        }
        definition["x-resource"] = ["arm_l", "arm_r"]
        self.definition = tool("teach", "actuator", "A3 双臂拖动示教", definition)
        self.lock = threading.RLock()
        self.sample_lock = threading.Lock()
        self.sample = None
        self.frames = None
        self.sample_error = ""
        self.state = "idle"
        self.result = {}
        self.cancel = threading.Event()
        self.worker = None
        self.players = []
        self.arm_workers = []
        self.save_requested = False
        self.fault = False

    def guard(self, plugin):
        dispatch = plugin.dispatch
        self.players.append(plugin)

        def guarded(action, args):
            with self.lock:
                if self.worker or self.fault:
                    if action not in ("start", "stop", "list", "info", "compliance_check", "stop_play"):
                        raise ValueError("teach owns the arms")
                self.arm_workers[:] = [worker for worker in self.arm_workers if worker.is_alive()]
                return dispatch(action, args)
        plugin.dispatch = guarded

    def get_tool(self):
        return self.definition

    def start(self):
        pass

    def stop(self):
        self.dispatch("abort", {})

    def path(self, name):
        if not isinstance(name, str) or not re.fullmatch(r"[\w-]{1,64}", name):
            raise ValueError("动作名须为 1–64 个字母、汉字、数字、下划线或连字符")
        return self.directory / (name + ".json")

    def validate_pose(self, pose):
        if len(pose) != len(self.names) or not all(
                type(value) in (int, float) and low <= value <= high
                for value, (low, high) in zip(pose, self.limits)):
            raise ValueError("invalid joint positions")

    def feedback(self, msg):
        now = time.monotonic_ns()
        with self.sample_lock:
            if self.sample_error:
                return
            try:
                if len(msg.name) != len(set(msg.name)) or len(msg.position) != len(msg.name):
                    raise ValueError("invalid joint layout")
                mapping = dict(zip(msg.name, msg.position))
                if all(name in mapping for name in self.names):
                    pose = [mapping[name] for name in self.names]
                else:
                    pose = [mapping[f"arm_joint_{index}"] for index in range(len(self.names))]
                self.validate_pose(pose)
                stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
                previous = self.sample
                if stamp <= 0 or previous and stamp <= previous[1]:
                    return
                if self.frames is not None:
                    if self.frames:
                        source_gap = stamp - previous[1]
                        delivery_gap = now - previous[0]
                        if max(source_gap, delivery_gap) > self.MAX_RECORD_FEEDBACK_GAP_NS:
                            raise ValueError(
                                f"arm feedback gap exceeds {self.MAX_RECORD_FEEDBACK_GAP_NS / 1e6:g} ms "
                                f"(source {source_gap / 1e6:.2f} ms, delivery {delivery_gap / 1e6:.2f} ms)"
                            )
                    else:
                        self.origin = stamp
                    elapsed = (stamp - self.origin) / 1_000_000_000
                    if elapsed > self.MAX_TRAJECTORY_S:
                        raise ValueError("recording duration exceeded")
                    if len(self.frames) >= self.MAX_TRAJECTORY_POINTS:
                        raise ValueError("recording point limit exceeded")
                    self.frames.append([elapsed, pose])
                self.sample = now, stamp, pose
            except (AttributeError, KeyError, TypeError, ValueError) as exc:
                self.sample = None
                if self.frames is not None:
                    self.sample_error = str(exc)

    def fresh(self, max_gap_ns=MAX_PLAYBACK_FEEDBACK_GAP_NS):
        with self.sample_lock:
            if self.sample_error or not self.sample:
                raise ValueError(self.sample_error or f"arm feedback stale during {self.state}: no valid sample")
            age = time.monotonic_ns() - self.sample[0]
            if age > max_gap_ns:
                raise ValueError(f"arm feedback stale during {self.state}: {age / 1e6:.6f} ms since update "
                                 f"(limit {max_gap_ns / 1e6:g} ms)")
            return self.sample[2]

    def wait_for_feedback(self, stage, max_gap_ns):
        started = time.monotonic_ns()
        deadline = started + 2_000_000_000
        previous = None
        consecutive = 0
        while not self.cancel.wait(0.005):
            with self.sample_lock:
                sample = self.sample
                now = time.monotonic_ns()
            if sample is not None and started <= sample[0] and sample is not previous:
                gap = max(sample[0] - previous[0], sample[1] - previous[1]) if previous else 0
                if max(gap, now - sample[0]) <= max_gap_ns:
                    consecutive += 1
                    if consecutive >= 4:
                        return True
                else:
                    consecutive = 0
                previous = sample
            if now >= deadline:
                latest = f"{(now - sample[0]) / 1e6:.6f} ms since update" if sample else "no valid sample"
                raise RuntimeError(f"arm feedback did not stabilize {stage} during {self.state}: "
                                   f"{latest} (limit {max_gap_ns / 1e6:g} ms)")
        return False

    def compliance(self, enabled):
        last = None
        for attempt in range(1 if enabled else 3):
            try:
                self.nodes.rpc.arm_compliance("enable" if enabled else "disable")
                if self.read_compliance() is not enabled:
                    raise ValueError("unexpected compliance state")
                return
            except Exception as exc:
                last = exc
        raise RuntimeError(f"柔顺状态未确认 ({self.field}): {last}")

    def read_compliance(self):
        value = self.nodes.rpc.arm_compliance("check")
        for part in self.field.split("."):
            if not isinstance(value, dict) or part not in value:
                raise ValueError(f"请先核实 CheckArmCompliance 回读字段 {self.field}")
            value = value[part]
        for expected, enabled in ((self.on_value, True), (self.off_value, False)):
            if type(value) is type(expected) and value == expected:
                return enabled
        raise ValueError("未识别的柔顺回读值")

    def validate(self, data):
        frames = data["frames"]
        if (data["joints"] != self.names or data["unit"] != "rad"
                or not 2 <= len(frames) <= self.MAX_TRAJECTORY_POINTS
                or data["points"] != len(frames) or frames[0][0] != 0
                or data["duration_s"] != frames[-1][0] or frames[-1][0] > self.MAX_TRAJECTORY_S):
            raise ValueError("invalid trajectory metadata")
        previous = None
        for stamp, pose in frames:
            self.validate_pose(pose)
            if not math.isfinite(stamp):
                raise ValueError("invalid time")
            if previous:
                interval = stamp - previous[0]
                if (interval <= 0 or round(interval * 1_000_000_000) > self.MAX_RECORD_FEEDBACK_GAP_NS
                        or any(abs(new-old) > min(4 * interval, self.MAX_RECORDED_STEP_RAD)
                               for new, old in zip(pose, previous[1]))):
                    raise ValueError("invalid trajectory timing or speed")
            previous = stamp, pose

    def store(self, path, frames, recorded):
        data = dict(name=path.stem, joints=self.names, unit="rad", recorded_at=recorded,
                    points=len(frames), duration_s=frames[-1][0] if frames else 0, frames=frames)
        self.validate(data)
        self.directory.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=self.directory, delete=False, mode="w", encoding="utf8") as temp:
            try:
                json.dump(data, temp, ensure_ascii=False, allow_nan=False)
                temp.flush()
                os.fsync(temp.fileno())
                temp.close()
                os.link(temp.name, path)
            finally:
                temp.close()
                os.unlink(temp.name)
        return {key: value for key, value in data.items() if key != "frames"}

    def replay(self, frames):
        start = self.fresh()
        target = frames[0][1]
        distance = max(abs(end-begin) for begin, end in zip(start, target))
        duration = max(0.01, 1.5 * distance / self.speed, math.sqrt(6 * distance / self.accel))
        stamps = [frame[0] for frame in frames]
        origin = deadline = time.monotonic()
        playback = previous = None
        while True:
            wait_started = time.monotonic()
            wait_until = max(deadline, wait_started)
            if self.cancel.wait(wait_until - wait_started):
                break
            now = time.monotonic()
            if previous is not None and now - previous > 0.03:
                raise RuntimeError(f"arm command interval exceeded 30 ms during {self.state} "
                                   f"(cycle_ms={(now - previous) * 1000:.2f}, "
                                   f"feedback_compute_ms={(publish_started - previous) * 1000:.2f}, "
                                   f"publish_ms={(publish_finished - publish_started) * 1000:.2f}, "
                                   f"post_publish_ms={(wait_started - publish_finished) * 1000:.2f}, "
                                   f"planned_wait_ms={(wait_until - wait_started) * 1000:.2f}, "
                                   f"wake_late_ms={max(0, now - wait_until) * 1000:.2f})")
            pose = self.fresh()
            elapsed = now - origin
            if playback is None:
                ratio = min(1, elapsed / duration)
                weight = ratio * ratio * (3 - 2 * ratio)
                command = [begin + weight * (end-begin) for begin, end in zip(start, target)]
                if ratio == 1 and max(abs(actual-end) for actual, end in zip(pose, target)) <= 0.02:
                    playback = now
                    self.state = "playing"
                elif elapsed > duration + 2:
                    raise RuntimeError("start pose not reached")
            else:
                offset = min(now - playback, stamps[-1])
                index = min(bisect.bisect_right(stamps, offset), len(frames)-1)
                begin_time, begin = frames[index-1]
                end_time, end = frames[index]
                weight = (offset-begin_time) / (end_time-begin_time)
                command = [first + weight * (last - first) for first, last in zip(begin, end)]
            positions = dict(zip(self.names, command))
            if self.cancel.is_set():
                break
            publish_started = time.monotonic()
            self.nodes.publish_joint_command("arm_command_pub", positions)
            publish_finished = time.monotonic()
            if playback is not None and now-playback >= stamps[-1]:
                break
            previous = now
            deadline = max(deadline + 0.01, now + 0.005)

    def run(self, action, path, action_id):
        result = {}
        recorded = datetime.now(timezone.utc).isoformat()
        frames = []
        needs_cleanup = False
        preview_pause = None
        try:
            rejection = self.motion_gate(self.nodes.rpc, "teach")
            if rejection:
                raise ValueError(str(rejection))
            feedback_limit = (self.MAX_RECORD_FEEDBACK_GAP_NS if action == "record"
                              else self.MAX_PLAYBACK_FEEDBACK_GAP_NS)
            if self.preview_control_file:
                preview_pause = RecordingPreviewPause(self.preview_control_file, action_id)
                if not preview_pause.acquire(self.cancel) or not self.wait_for_feedback(
                        "after camera preview pause", feedback_limit):
                    return
            self.fresh(feedback_limit)
            self.read_compliance()
            if not self.cancel.is_set():
                if action == "record":
                    needs_cleanup = True
                    self.compliance(True)
                    if not self.wait_for_feedback("after enabling compliance", feedback_limit):
                        return
                    with self.sample_lock:
                        self.frames = frames
                    self.state = "recording"
                    deadline = time.monotonic() + self.MAX_TRAJECTORY_S
                    while not self.cancel.wait(0.01):
                        if time.monotonic() >= deadline:
                            raise RuntimeError("recording duration exceeded")
                        self.fresh(feedback_limit)
                else:
                    data = json.loads(path.read_text(encoding="utf8"))
                    self.validate(data)
                    needs_cleanup = True
                    self.compliance(False)
                    self.state = "approaching"
                    self.replay(data["frames"])
        except Exception as exc:
            result["error"] = str(exc)
        finally:
            with self.sample_lock:
                self.frames = None
                if self.sample_error:
                    result["error"] = self.sample_error
                self.sample_error = ""
            try:
                if needs_cleanup:
                    self.compliance(False)
            except Exception as exc:
                self.fault = True
                result["error"] = "; ".join(filter(None, (result.get("error"), str(exc))))
            if preview_pause:
                try:
                    preview_pause.release()
                except OSError as exc:
                    result["error"] = "; ".join(filter(None, (
                        result.get("error"), f"camera preview lease error: {exc}",
                    )))
            with self.lock:
                if self.save_requested and not result:
                    try:
                        result = self.store(path, frames, recorded)
                    except Exception as exc:
                        result["error"] = str(exc)
                self.result = result
                self.state = "fault" if self.fault else "error" if "error" in result else "idle"
                if "error" in result:
                    status = "error"
                elif self.cancel.is_set() and not self.save_requested:
                    status = "cancelled"
                else:
                    status = "completed"
                detail = dict(result, action=action, name=path.stem, state=self.state)
                self.worker = None
            self.notify(action_id, status, detail, "teach")

    def dispatch(self, action, args):
        with self.lock:
            if action == "start":
                return {"state": "ready"}
            if action == "status" or action == "info" and "name" not in args:
                return dict(self.result, state=self.state)
            if action == "list":
                return {"names": sorted(path.stem for path in self.directory.glob("*.json"))}
            if action in ("info", "record", "play", "delete"):
                path = self.path(args.get("name"))
            if action == "info":
                data = json.loads(path.read_text(encoding="utf8"))
                return {key: value for key, value in data.items() if key != "frames"}
            if action in ("record", "play", "delete"):
                if self.worker or self.fault:
                    raise ValueError("teach busy or compliance unconfirmed")
                if action == "delete":
                    path.unlink()
                    return {"deleted": path.stem}
                if any(worker.is_alive() for worker in self.arm_workers) or any(
                        getattr(plugin, "_play_action_id", None) for plugin in self.players):
                    raise ValueError("arms busy")
                if action == "record" and path.exists():
                    raise FileExistsError(path)
                if action == "play" and not path.is_file():
                    raise FileNotFoundError(path)
                self.state = "starting"
                self.result = {}
                self.cancel.clear()
                self.save_requested = False
                action_id = f"teach_{action}_{uuid4().hex}"
                self.worker = threading.Thread(target=self.run, args=(action, path, action_id), daemon=True)
                self.worker.start()
                return {"state": "starting", "name": path.stem, "action_id": action_id}
            if action not in ("abort", "stop", "save"):
                raise ValueError("unknown teach action")
            if action == "save" and (self.state != "recording" or self.cancel.is_set()):
                raise ValueError("no active recording")
            worker = self.worker
            if not worker and self.fault:
                self.compliance(False)
                self.fault = False
                self.result = {}
                self.state = "idle"
            self.save_requested = action == "save"
            self.cancel.set()
        if worker:
            worker.join()
        return dict(self.result, state=self.state)
