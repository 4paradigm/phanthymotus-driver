"""Q5 recording/replay operations for the downstream teaching adapter; no UI.

录制把遥操提交的双臂目标角与本体反馈逐帧落盘；回放先低速移到录制起点，
再按原时间重放目标角。shadow 模式只算不发（与遥操同一红线），live 回放走
遥操卡同一个 ControlSink 下发（契约/新鲜度/仲裁/步长钳制/硬限位/看门狗），
不另开一条绕过安全链的并行发布路径。
"""
import copy
import hashlib
import json
import math
from pathlib import Path
import secrets
import threading
import time

from common.control import SCHEMA
from trajectory import Recorder, list_recordings, read_recording

TEACHING_OWNER = "q5_teaching"
START_SPEED = .1
REPLAY_DEADLINE_NS = 200_000_000


class TrajectoryControl:
    def __init__(self, control, notify=None):
        self.control = control
        self.arm = control.executor
        cfg = getattr(control, "plugin_config", {}) or {}
        data_dir = cfg.get("data_dir", "/opt/phanthy-motus/data/q5")
        self.directory = Path(data_dir) / "recordings"
        self.notify = notify or (lambda *args: None)
        self.lock = threading.RLock()
        self.recorder = self.thread = None
        self.cancel = threading.Event()
        self.last_action = None
        self.last_q = None
        # ControlSink 按 source 维护单调序号；回放序列跨多次 play 不能归零，
        # 否则第二次回放会被当作旧序号丢弃。
        self._sink_seq = 0

    @property
    def busy(self):
        return self.thread is not None and self.thread.is_alive()

    # ---- binding / compatibility ----
    def binding(self):
        profile = self.arm.profile
        if not profile:
            raise ValueError("calibration_missing")
        geometry = {
            "joint_names": list(profile["arm_joint_names"]),
            "lower": [lo for lo, _ in self.arm.limits],
            "upper": [hi for _, hi in self.arm.limits],
        }
        return {"model_sha256": profile["urdf_sha256"],
                "geometry_sha256": hashlib.sha256(
                    json.dumps(geometry, sort_keys=True, allow_nan=False).encode()).hexdigest(),
                "locked_joints": dict(profile.get("locked_joints", {}))}

    def _check_binding(self, recording):
        current, stored = self.binding(), recording["binding"]
        if any(current[k] != stored.get(k) for k in ("model_sha256", "geometry_sha256")):
            raise ValueError("recording_binding_mismatch")
        if recording["joint_names"] != self.arm.profile["arm_joint_names"]:
            raise ValueError("recording_joint_order")

    def info(self):
        return {"recording": self.recorder.status() if self.recorder else None,
                "replay_active": self.busy, "last_action": copy.deepcopy(self.last_action)}

    # ---- recording ----
    def record_start(self):
        with self.lock:
            if self.busy:
                raise ValueError("replay_active")
            if self.recorder and self.recorder.thread.is_alive():
                raise ValueError("recording_busy")
            if not self.control.can_record():
                raise ValueError("live_mapped_teleop_required")
            self.arm._fresh()
            binding = self.binding()
            recorder = Recorder(self.directory, binding,
                                self.arm.profile["arm_joint_names"], self.arm.limits,
                                clock=self.control.clock)
            with self.control._lock:
                if not self.control.can_record():
                    recorder.fail("teleop_changed")
                    recorder.stop()
                    raise ValueError("live_mapped_teleop_required")
                self.recorder = recorder
                self.arm.record_sink = recorder
            return recorder.status()

    def record_stop(self):
        recorder = self.recorder
        if not recorder:
            return {"recording": False, "complete": False, "reason": "no_recording"}
        with self.control._lock:
            if self.arm.record_sink is recorder:
                self.arm.record_sink = None
        return recorder.stop()

    # ---- inspection ----
    def inspect(self, filename):
        recording = read_recording(self.directory, filename, self.arm.limits)
        self._check_binding(recording)
        frames = recording["frames"]
        step = max(1, (len(frames) + 179) // 180)
        sampled = frames[::step]
        if sampled[-1] is not frames[-1]:
            sampled.append(frames[-1])
        return {**{k: recording[k] for k in ("filename", "sha256", "binding", "joint_names", "duration_seconds")},
                "frames": len(frames), "complete": True,
                "preview": [{"t": f["t_ns"]/1e9, "kind": f["kind"], "target_q": f["target_q"],
                             "feedback_q": f["feedback_q"]} for f in sampled]}

    def start_difference(self, filename):
        recording = read_recording(self.directory, filename, self.arm.limits)
        self._check_binding(recording)
        return self._difference(recording)

    def _difference(self, recording):
        target = recording["frames"][0]["target_q"]
        _, q, dq = self.arm._fresh()
        delta = [a - b for a, b in zip(q, target)]
        return {"ready": max(map(abs, dq)) <= .02,
                "target_q": target, "current_q": q, "joint_delta_rad": delta}

    def _idle(self, exclude_current=False):
        if self.control._operator:
            raise ValueError("stop_teleop_before_replay")
        # 回放线程自己调用时必须排除自身：play() 先启动 self.thread，
        # _run() 再进这里；若不排除，正常回放会被自己的线程判成 replay_active。
        if self.busy and not (
                exclude_current and self.thread is threading.current_thread()):
            raise ValueError("replay_active")
        if self.recorder and self.recorder.thread.is_alive():
            raise ValueError("recording_busy")
        state = self.arm.status()
        if state["ownership_held"] or state["opening"]:
            raise ValueError("motion_busy")
        if state["state"] == "fault":
            raise ValueError("driver_fault")

    # ---- replay ----
    def play(self, args):
        if args.get("execute") is False:
            raise ValueError("use_inspect_before_replay")
        with self.lock:
            self._idle()
            generation = self.control._generation
            if args.get("expected_generation", generation) != generation:
                raise ValueError("replay_cancelled")
            recording = read_recording(self.directory, args.get("filename"), self.arm.limits)
            self._check_binding(recording)
            if args.get("expected_sha256", recording["sha256"]) != recording["sha256"]:
                raise ValueError("recording_changed_after_preview")
            if recording["frames"][0]["kind"] != "target":
                raise ValueError("recording_initial_target_missing")
            # 回放只能走 live 会话里由遥操卡建好的 ControlSink。shadow 下
            # _send_frame 只推进内部参考，绝不能把“没下发”报成 completed；
            # 没有 sink 也没有安全链，同样拒绝，而不是自建一条直发路径。
            if self.control._mode != "live" or self.control._sink is None:
                raise ValueError("live_replay_required")
            ident = secrets.token_hex(16)
            tool = args.get("_tool", TEACHING_OWNER)
            with self.control._lock:
                if generation != self.control._generation:
                    raise ValueError("replay_cancelled")
                self._idle()
                self.control._closed.set()
                self.control._generation += 1
                self.cancel.clear()
                self.last_action = {"action_id": ident, "status": "running",
                                    "phase": "moving_to_start", "result": {}}
                self.thread = threading.Thread(target=self._run, args=(ident, recording, tool),
                                               name="q5-replay", daemon=True)
                self.thread.start()
            return {"action_id": ident, "status": "running"}

    def _wait_until(self, deadline):
        while True:
            if self.cancel.is_set():
                raise ValueError("replay_cancelled")
            now = self.control.clock()
            with self.control._lock:
                if self.arm.state == "fault":
                    raise ValueError("replay_interrupted")
            remaining = (deadline - now) / 1e9
            if remaining <= 0:
                return
            self.cancel.wait(min(.02, remaining))

    def _send_frame(self, frame):
        """把一帧回放目标送进遥操卡同一个 ControlSink。

        回放不是独立控制通道：shadow 只推进内部参考；live 必须经过契约/新鲜度/
        仲裁/步长钳制/硬限位/看门狗，才由 sink 的 apply 经共享 router 到达本体。
        """
        values = [float(v) for v in frame["target_q"]]
        self.last_q = values
        if self.control._mode != "live":
            # shadow：只推进内部参考，不向硬件下发。
            return
        sink = self.control._sink
        if sink is None:
            raise ValueError("replay_requires_live_session")
        # stamp 用本机墙钟：回放命令是此刻生成的，不是录制时刻；obs 也用同一
        # 时刻，因为驱动回放的是刚校验过的录制而不是过期观测。
        wall_ms = int(self.control._wall_now_ms())
        outcome = sink.submit({
            "schema": SCHEMA, "mode": "joint_position",
            "dof": len(values), "source": TEACHING_OWNER,
            "seq": self._sink_seq,
            "stamp_ms": wall_ms, "obs_stamp_ms": wall_ms,
            "ttl_ms": self.control._live_ttl_ms, "values": values,
        })
        self._sink_seq += 1
        if not outcome.applied:
            raise ValueError(f"replay_rejected: {outcome.reason}")

    def _move_to_start(self, recording):
        first = recording["frames"][0]
        target = first["target_q"]
        current = self.last_q
        if current is None:
            _, current, _ = self.arm._fresh()
        while any(abs(a - b) > 1e-3 for a, b in zip(current, target)):
            self._wait_until(self.control.clock() + 20_000_000)
            dt = .02
            step = START_SPEED * dt
            current = [t if abs(t - p) <= step else p + math.copysign(step, t - p)
                      for p, t in zip(current, target)]
            self._send_frame(dict(first, target_q=current))

    def _run(self, ident, recording, tool=TEACHING_OWNER):
        status, result = "error", {}
        trajectory_completed = False
        try:
            if self.cancel.is_set():
                raise ValueError("replay_cancelled")
            # 纵深防御：即使有人绕过 play() 直接调 _run，也没有 shadow 完成态。
            if self.control._mode != "live" or self.control._sink is None:
                raise ValueError("live_replay_required")
            self._idle(exclude_current=True)
            self._move_to_start(recording)
            self.last_action["phase"] = "replaying"
            start = self.control.clock() + 50_000_000
            frames = recording["frames"]
            for index, frame in enumerate(frames):
                self._wait_until(start + frame["t_ns"])
                if frame["kind"] == "hold":
                    continue
                if (frame["kind"] == "target" and index + 1 < len(frames)
                        and frames[index + 1]["kind"] == "target"
                        and start + frames[index + 1]["t_ns"] <= self.control.clock()):
                    continue
                self._send_frame(frame)
            self._wait_until(start + recording["duration_ns"])
            status = "completed"
            trajectory_completed = True
            result = {"filename": recording["filename"], "sha256": recording["sha256"],
                      "frames": len(recording["frames"])}
        except Exception as exc:
            status = "cancelled" if self.cancel.is_set() else "error"
            result = {"reason": str(exc)}
        finally:
            # control.stop() 会调用 trajectory.stop() 置 cancel；必须在此之前
            # 记下是否真的被外部取消，否则正常完成也会被误判成 cancelled。
            cancelled = self.cancel.is_set()
            result["trajectory_completed"] = trajectory_completed
            self.last_action.update(phase="releasing", result=copy.deepcopy(result))
            try:
                stopped = self.control.stop()
                result["stop"] = stopped
            except Exception as exc:
                status = "error"
                result["stop_error"] = str(exc)
                result["failure_stage"] = "release"
                result["message"] = ("录制轨迹已结束，停止交权尚未确认。请查询同一次交权状态，不要重复执行动作。"
                    if trajectory_completed else "轨迹未完整结束，停止交权也未确认。请检查设备状态，不要重复执行动作。")
            if status == "completed" and cancelled:
                status = "cancelled"
            self.last_action = {"action_id": ident, "status": status, "result": result}
            # 与 q5_acp.notify(action_id, status, result, tool) 的签名一致；
            # 回放是从 q5_teaching 卡发起的，终态必须带回该卡名。
            self.notify(ident, status, result, tool)

    def stop(self):
        self.cancel.set()

    def dispatch(self, action, args):
        if action == "record_start":
            return self.record_start()
        if action == "record_stop":
            return self.record_stop()
        if action == "info":
            return self.info()
        if action == "recordings":
            return {"recordings": list_recordings(self.directory)}
        if action == "inspect":
            return self.inspect(args.get("filename"))
        if action == "start_difference":
            return self.start_difference(args.get("filename"))
        if action == "play":
            return self.play(args)
        if action == "action_status":
            if not self.last_action or args.get("action_id") != self.last_action["action_id"]:
                raise ValueError("unknown_action_id")
            return copy.deepcopy(self.last_action)
        raise ValueError("unknown_action")
