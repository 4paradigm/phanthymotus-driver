"""Bounded standalone actions on the existing G1 arm_servo SDK owner."""
import json
import logging
import math
import threading
import time
import uuid
from dataclasses import dataclass, field
from time import sleep

import numpy as np

from common.snapshot_archive import acp_notify
from g1_joints import NAMES
from motion.arm_paths import MARGIN, PARTS, SHAPES, SIZE_CM, SPEED_SCALE, Planner, request

log = logging.getLogger(__name__)


class ApplyRejected(RuntimeError):
    """A G1 arm callback refused the step before confirming a write."""


def submit_step(sink, command):
    try:
        return sink.submit(command)
    except ApplyRejected:
        # ControlSink commits only after apply returns. Count the refused
        # callback without advancing the baseline or refreshing the watchdog.
        sink.counters["rejected"] = sink.counters.get("rejected", 0) + 1
        raise


CHECK_TTL_S = .100
# Agent Core adds 10 s to expected_duration_s. Leave room for arrival,
# notification and scheduling after the final write.
MAX_STRETCH_S = 5.


def _point_schema(rows, cols, low, high, description):
    return {"anyOf": [
        {"type": "array", "minItems": rows[0], "maxItems": rows[1],
         "items": {"type": "array", "minItems": cols, "maxItems": cols,
                   "items": {"type": "number", "minimum": low, "maximum": high}}},
        {"type": "string", "maxLength": 4096, "description": "仅兼容画布文本框粘贴的 JSON 数组"}],
        "description": description}


def add_tools(tool):
    tool["description"] += (
        "。G1-23 独立 IK，双臂同时画图用一次 draw，其他连续动作一次 follow_path，禁止拆成单臂调用。"
        "执行前用 get_pose 核对模式。空跑与预览不能报告为真机已运动。"
        "失败时报告原始原因，不自动恢复、重试或切换模式。")
    tool["topic_in"].append({"format": "sensor/skeleton", "desc": "可选，本机 joints。与外部 control/joint 二选一"})
    schema = tool["inputSchema"]
    size = {"type": "number", "minimum": SIZE_CM[0], "maximum": SIZE_CM[1]}
    schema["properties"].update({
        "left": {"type": "string", "enum": list(SHAPES), "default": "circle", "description": "左手图形"},
        # The canvas selects the first option even if a default is declared.
        "right": {"type": "string", "enum": ["square"] + [s for s in SHAPES if s != "square"],
                  "default": "square", "description": "右手图形"},
        "left_outline": _point_schema((3, 16), 2, 0, 1, "仅左手选 custom 时填，按顺序给出轮廓顶点 [向内,向上]"),
        "right_outline": _point_schema((3, 16), 2, 0, 1, "仅右手选 custom 时填，按顺序给出轮廓顶点 [向内,向上]"),
        "size_cm": {**size, "default": 8,
                    "description": "双手共用尺寸，厘米。圆填直径（半径乘2），方形填边长，自定义填宽高中的较大值"},
        "left_size_cm": {**size, "description": "仅当左右手尺寸不同时指定，覆盖左手的 size_cm"},
        "right_size_cm": {**size, "description": "仅当左右手尺寸不同时指定，覆盖右手的 size_cm"},
        "speed_scale": {"type": "number", "minimum": SPEED_SCALE[0], "maximum": SPEED_SCALE[1], "default": 1.,
                        "description": "本次双手同步动作的倍速，半速填0.5，快25%填1.25。仅改变轨迹速度，准备阶段保持原速"},
        "laps": {"type": "integer", "minimum": 1, "maximum": 5,
                 "description": "圈数，draw 默认 3，follow_path 默认 1，开放路径仅 1"},
        "points_cm": _point_schema((2, 25), 6, -15, 15,
                                 "同步路径 [[左x,左y,左z,右x,右y,右z],...]。首行六个0，相对各自起点，厘米，非逐步累加"),
        "origin": {"type": "string", "enum": ["current", "ready"], "default": "current",
                   "description": "current 从实测位姿开始，ready 会先同步抬起双臂到准备位"},
        "preview": {"type": "boolean", "default": False, "description": "只规划检查，不发送关节指令"},
    })
    schema["properties"]["action"]["enum"][:0] = ["get_pose", "draw", "follow_path"]
    schema["properties"]["action"]["enum"].append("interrupt")
    schema["x-action-params"].update({
        "get_pose": {"params": [], "readOnly": True, "description": "查看实测位置、关节角、接管状态和当前动作"},
        "draw": {"params": ["left", "right", "left_outline", "right_outline", "size_cm",
                            "left_size_cm", "right_size_cm", "speed_scale", "laps", "preview"],
                 "readOnly": False,
                 "description": "帮我让机器人左臂画圆，右臂画方，两者同时进行。默认无参数即可，8cm 连续3圈。"
                                "可分别选 circle 圆、square 方、triangle 三角、heart 爱心、figure8 八字。"
                                "其他闭合图形选 custom，生成对应 left_outline 或 right_outline 二维数组，自动闭合，圆滑过角。"
                                "每点为0到1的[向内,向上]，例如菱形 [[0,0.5],[0.5,1],[1,0.5],[0.5,0]]。"
                                "例如直径和边长20厘米、1.5倍速画2圈，传 size_cm=20、speed_scale=1.5、laps=2。"
                                "左右大小不同时分别传 left_size_cm 和 right_size_cm。三角、八字、爱心以外框宽高计。"
                                "整段含准备限100秒。超时可建议减少圈数，未经确认不要缩小、提速或分段。"
                                "只预览时传 preview=true。若 speed_limited 为真，告知用户计划倍速和单圈时长。"
                                "一次调用含准备和所有圈数。仅用于明确要求双手画图的指令。"},
        "follow_path": {"params": ["points_cm", "origin", "speed_scale", "laps", "preview"], "required": ["points_cm"],
                        "description": "智能体按要求规划双手连续轨迹。一次传完整二维数组，不要字符串。"
                                       "控制点为固定假手质心。躯干系 +x前 +y左 +z上，每行一对同步控制点，平滑近似通过。"
                                       "未移动的手填三个0。闭合路径末行回零。示例 [[0,0,0,0,0,0],[0,0,2,0,0,2]]。"
                                       "自然垂臂可能没有足够间隙，用户要求先抬起双臂时可指定 origin=ready。"},
    })
    schema["x-completion"] = {"actions": ["draw", "follow_path"], "timeout": 120}
    # Explicit pause always latches. An interrupt of a finished local job
    # should not pause the next unrelated turn merely due to a stale ACP entry.
    schema["x-hooks"]["on_interrupt_all"] = {"action": "interrupt"}


@dataclass
class Job:
    ident: str = field(default_factory=lambda: "g1_arms_" + uuid.uuid4().hex[:12])
    cancel: threading.Event = field(default_factory=threading.Event)
    replied: threading.Event = field(default_factory=threading.Event)
    sent: int = 0
    target: tuple = ()
    valid_until: float = 0.
    counters: dict = field(default_factory=dict)
    local_only_frames: int = 0
    resyncs: int = 0
    timing_ms: dict = field(default_factory=dict)
    first_write: float | None = None
    last_write: float | None = None
    peak_tracking_rad: float | None = None

    def record(self, stage, elapsed):
        self.timing_ms[stage] = max(self.timing_ms.get(stage, 0.), elapsed * 1000)


class LocalMotion:
    """All session and job transitions use the owning card's lock."""

    def __init__(self, card):
        self.card = card
        self.planner = Planner(card.xml, card.raw)
        self.job = None
        self.skeleton = None
        self.last_result = None

    def observe(self, raw, generation):
        card = self.card
        try:
            data = json.loads(raw)
            by_name = {}
            for j in data["joints"]:
                name = j.get("name")
                if name in card.desc.joint_names:
                    if name in by_name or type(j["q"]) not in (int, float):
                        return
                    by_name[name] = float(j["q"])
            stamp = data["stamp_ms"]
            angles = np.array([by_name[n] for n in card.desc.joint_names])
            if type(stamp) is not int or not np.isfinite(angles).all():
                return
        except (AttributeError, KeyError, ValueError, TypeError, OverflowError):
            return
        with card.lock:
            if (generation == card.generation and card.local and not card.paused
                    and (self.skeleton is None or stamp > self.skeleton[0])
                    and 0 <= time.time_ns() // 1_000_000 - stamp <= 250):
                self.skeleton = (stamp, angles)

    def _read(self, sample=None, *, playback=False):
        card = self.card
        if sample is None:
            sample = card.low_state.snapshot()
        q = np.asarray(card._checked_feedback(sample))
        obs = {name: float(sample.message.motor_state[i].q) for i, name in enumerate(NAMES[:15])}
        if not all(map(math.isfinite, obs.values())):
            raise ValueError("invalid body feedback")
        local_only = False
        if card.local and card.topic and not card.paused:
            # The wired 10 Hz topic is a best-effort copy of this same
            # LowState. Require it for planning. Once accepted, a late copy
            # must not veto fresh native feedback or be used as a target.
            if self.skeleton is None:
                raise ValueError("stale joints input")
            age_ms = time.time_ns() // 1_000_000 - self.skeleton[0]
            if age_ms < 0 or (age_ms > 250 and not playback):
                raise ValueError("stale joints input")
            local_only = age_ms > 250
            if not local_only and np.max(abs(self.skeleton[1] - q)) > .1:
                raise ValueError("joints and low state disagree")
        return q, obs, local_only

    def _ready(self):
        card = self.card
        if not card.local or card.releasing or card.paused or card.interrupt.is_set():
            raise ValueError("start standalone arm_servo and check pause/ownership")
        if not card.dry and (card.channel is None or card.channel.weight != 1):
            raise ValueError("G1 arms are not under control")

    def dispatch(self, action, args):
        card = self.card
        job = Job()
        try:
            with card.lock:
                if action == "get_pose":
                    q, obs, _ = self._read()
                    tips = self.planner.pose(q, obs)
                    wrists = self.planner.pose(q, obs, wrists=True)
                    return dict(ok=True, standalone=card.local, dry_run=card.dry, enable_motion=card.enable_motion,
                                owns_arms=card.channel is not None, paused=card.paused, last_error=card.error,
                                frame="torso_link", tracking_point="rubber_hand_center_of_mass",
                                position_m=dict(zip(PARTS, tips.tolist())),
                                wrist_position_m=dict(zip(PARTS, wrists.tolist())),
                                joints_rad=dict(zip(card.desc.joint_names, q.tolist())),
                                active_action_id=self.job.ident if self.job else None,
                                last_result=self.last_result)
                self._ready()
                if self.job:
                    raise ValueError("arms busy, wait for completion")
                spec = request(action, args)
                if card.enable_motion and card.dry and not args.get("preview"):
                    raise ValueError("waiting for manual takeover on arm_servo, preview only")
                q, obs, _ = self._read()
                if card.topic:
                    q = self.skeleton[1].copy()
                baseline = q if card.dry else np.asarray(card.last)
                if np.max(abs(baseline - q)) > .1:
                    raise ValueError("held target and measured arms disagree")
                gravity = card.gravity
                self.job = job
            # Planning is cancellable. Never block pause/stop behind IK.
            plan = self.planner.plan(q, baseline, obs, spec, job.cancel)
            if gravity is not None:
                # Preflight all feedforward torques before accepting a live job.
                # The writer independently rechecks the command and its lease.
                for sample in plan.samples:
                    if job.cancel.is_set():
                        raise ValueError("planning cancelled")
                    gravity(sample)
            with card.lock:
                self._ready()
                actual, _, _ = self._read()
                if job.cancel.is_set() or np.max(abs(q - actual)) > .01:
                    raise ValueError("planning interrupted or starting pose changed")
                result = dict(ok=True, dry_run=card.dry, laps=plan.laps, frames=len(plan.samples),
                              duration_s=round(len(plan.samples)/self.planner.hz, 3),
                              speed_scale=spec.speed_scale, planned_speed_scale=round(plan.planned_speed_scale, 4),
                              speed_limited=plan.speed_limited,
                              clearance_m=round(plan.clearance, 5))
                if spec.sizes_cm:
                    result["left"] = args.get("left", "circle")
                    result["right"] = args.get("right", "square")
                    result["left_size_cm"], result["right_size_cm"] = spec.sizes_cm
                    if spec.sizes_cm[0] == spec.sizes_cm[1]:
                        result["size_cm"] = spec.sizes_cm[0]
                if plan.cycle_ticks:
                    result["lap_duration_s"] = round(plan.cycle_ticks / self.planner.hz, 3)
                if args.get("preview"):
                    self.job = None
                    return dict(result, status="preview")
                threading.Thread(target=self._run, args=(job, plan, card.dry), name="g1-arm-ik", daemon=True).start()
                return dict(result, status="accepted", action_id=job.ident,
                            expected_duration_s=result["duration_s"])
        except Exception as exc:
            with card.lock:
                if self.job is job:
                    self.job = None
            log.warning("arm_servo %s rejected: %s", action, exc)
            return {"ok": False, "error": str(exc), "hint": "停止本次请求，勿拆成单臂或自动重试"}

    def cancel(self):
        if self.job:
            self.job.cancel.set()
            self.job.replied.set()

    def response_sent(self, ident):
        # Only the HTTP handler arms playback, after writing the acceptance.
        with self.card.lock:
            if self.job and self.job.ident == ident:
                self.job.replied.set()

    def _play(self, job, plan, dry):
        """Each finite job owns a sink. Idle time between jobs is not a stall."""
        card = self.card
        with card.lock:
            if job.cancel.is_set() or card.interrupt.is_set():
                return False
            self._ready()
            # A simulated path did not move any motors. Rebase from observation
            # on the next dry run. Live sessions keep the actual held setpoint.
            baseline = card._feedback() if dry else card.last

            def apply(values, gripper):
                # A clamped frame would leave the preflighted coordinated path.
                if values != job.target:
                    raise ApplyRejected("unexpected joint discontinuity")
                try:
                    card._apply_step(values, valid_until=job.valid_until)
                except RuntimeError as exc:
                    raise ApplyRejected(str(exc)) from exc

            sink = card.new_sink(apply, baseline)
            card.sink = sink
        try:
            return self._stream(job, plan, dry, sink)
        finally:
            with card.lock:
                job.counters = dict(sink.counters)
                if card.sink is sink:
                    card.sink = None

    def _stream(self, job, plan, dry, sink):
        card = self.card
        interval = 1 / self.planner.hz
        watchdog = card.raw["rate"]["watchdog_ms"] / 1000
        start = last = due = time.monotonic()
        previous_late = False
        recovery_floor = None
        for i, sample in enumerate(plan.samples):
            # Use part of the inter-frame interval for FK instead of adding
            # its variable runtime to the intended write time.
            wake = due - (interval / 3 if not dry and i else 0.)
            delay = wake - time.monotonic()
            if delay > 0:
                sleep(delay)
            for attempt in range(2):
                with card.lock:
                    if job.cancel.is_set() or card.interrupt.is_set():
                        return False
                    self._ready()
                    began = time.monotonic()
                    if not attempt:
                        job.record("wake", began - wake)
                    feedback = card.low_state.snapshot()
                    if feedback is None:
                        raise RuntimeError("stale arm feedback")
                    actual, obs, local_only = self._read(feedback, playback=True)
                checked = time.monotonic()
                job.record("feedback", checked - began)
                if not dry:
                    gap = self.planner.clearance(actual, obs)
                    job.record("clearance", time.monotonic() - checked)
                    # A parked arm can start inside the model margin. Monitor
                    # the measured approach too and never re-enter after clearing.
                    if recovery_floor is None:
                        recovery_floor = min(MARGIN, gap)
                    required = (recovery_floor - .0001 if i < plan.approach and
                                recovery_floor < MARGIN else MARGIN)
                    if not math.isfinite(gap) or gap < required:
                        raise RuntimeError("measured self_collision margin")
                    recovery_floor = min(MARGIN, max(gap, recovery_floor))
                # A pause/stop during FK must be able to acquire the lock.
                delay = due - time.monotonic()
                if delay > 0:
                    sleep(delay)
                with card.lock:
                    if job.cancel.is_set() or card.interrupt.is_set():
                        return False
                    self._ready()
                    now = time.monotonic()
                    job.record("late", now - due)
                    job.record("gap", now - last)
                    limit = min(last + watchdog, start + i * interval + MAX_STRETCH_S)
                    sink.tick()
                    if card.watchdog_state or now >= limit:
                        raise RuntimeError("arm playback deadline missed: watchdog or total delay")
                    late = now - due >= CHECK_TTL_S
                    if late and previous_late:
                        raise RuntimeError("arm playback deadline missed: consecutive overruns")
                    # Discard an expired computation, never an arm target.
                    # After an isolated late tick require native feedback
                    # sampled AFTER the missed slot and a new collision check.
                    if (now - began >= CHECK_TTL_S or
                            (late and feedback.sampled_ns <= due * 1e9)):
                        if not attempt:
                            continue
                        raise RuntimeError("arm playback deadline missed: no fresh validation")
                    # Encode the real observation age, not the validation time.
                    # The sink checks the original target and its step, velocity,
                    # sequence and lease before the SDK callback can run.
                    wall_ms = time.time_ns() // 1_000_000
                    age_ms = (time.monotonic_ns() - feedback.sampled_ns) // 1_000_000
                    job.record("observation_age", age_ms / 1000)
                    if not dry:
                        job.peak_tracking_rad = max(job.peak_tracking_rad or 0., float(np.max(abs(sample - actual))))
                    job.target = tuple(map(float, sample))
                    job.valid_until = min(limit, began + CHECK_TTL_S)
                    outcome = submit_step(sink, dict(schema="motus.control/1", mode=card.desc.mode,
                        dof=card.desc.dof, source=job.ident, seq=i, values=job.target,
                        stamp_ms=wall_ms - int((now - began) * 1000),
                        obs_stamp_ms=wall_ms - age_ms, ttl_ms=int(CHECK_TTL_S * 1000)))
                    if not outcome.applied:
                        raise RuntimeError(outcome.reason)
                    finished = time.monotonic()
                    job.record("apply", finished - now)
                    if job.first_write is None:
                        job.first_write = now
                    job.last_write = now
                    job.sent += 1
                    job.local_only_frames += int(local_only)
                    job.resyncs += int(late)
                    if finished - now >= watchdog:
                        raise RuntimeError("arm playback deadline missed: SDK write stalled")
                    previous_late = late
                    last = now
                    # Count normal SDK time inside the frame budget. Charging it
                    # again on every tick drifts by seconds on long drawings.
                    # After a slow write, leave a full period before the next one.
                    due = max(due + interval, now + .95 * interval)
                    if finished - now >= interval / 3:
                        due = finished + interval
                    break
        return True

    def _run(self, job, plan, dry):
        card = self.card
        status, error = "cancelled", ""
        final_error = None
        endpoint = {}
        try:
            if not job.replied.wait(5):
                raise ValueError("acceptance response was not sent")
            if self._play(job, plan, dry):
                # A sent frame is not evidence of physical arrival. Require
                # feedback newer than the last write, without issuing extra targets.
                if dry:
                    status = "completed"
                else:
                    written_ns = time.monotonic_ns()
                    last_sample_ns = written_ns
                    samples = 0
                    initial_error = None
                    while not job.cancel.wait(1 / self.planner.hz):
                        with card.lock:
                            if job.cancel.is_set() or card.interrupt.is_set():
                                break
                            self._ready()
                            feedback = card.low_state.snapshot()
                            if feedback is None:
                                raise RuntimeError("stale arm feedback")
                            actual, obs, _ = self._read(feedback, playback=True)
                            if self.planner.clearance(actual, obs) < MARGIN:
                                raise RuntimeError("measured self_collision margin")
                            now_ns = time.monotonic_ns()
                            if now_ns - written_ns > 750_000_000:
                                raise RuntimeError("arm endpoint not confirmed")
                            if feedback.sampled_ns <= last_sample_ns:
                                continue
                            last_sample_ns = feedback.sampled_ns
                            samples += 1
                            errors = plan.samples[-1] - actual
                            worst = int(np.argmax(abs(errors)))
                            final_error = abs(float(errors[worst]))
                            if initial_error is None:
                                initial_error = errors.copy()
                            motor = feedback.message.motor_state[card.ids[worst]]
                            dq = getattr(motor, "dq", None)
                            endpoint = dict(joint=card.desc.joint_names[worst],
                                            measured_velocity_rad_s=(float(dq) if type(dq) in (float, int)
                                                                     and math.isfinite(dq) else None),
                                            initial_error_rad=abs(float(initial_error[worst])),
                                            final_error_rad=final_error, samples=samples,
                                            feedforward=card.gravity is not None,
                                            target_rad=float(plan.samples[-1, worst]),
                                            measured_rad=float(actual[worst]),
                                            settle_ms=round((now_ns - written_ns) / 1e6, 1),
                                            feedback_age_ms=round((now_ns - feedback.sampled_ns) / 1e6, 1))
                            if final_error <= .03:
                                status = "completed"
                                break
        except Exception as exc:
            with card.lock:
                if not job.cancel.is_set():
                    status, error = "error", str(exc)
                    card.paused, card.error = True, error
                    card.interrupt.set()
        finally:
            elapsed = job.last_write - job.first_write if job.sent > 1 else 0.
            result = dict(sent_frames=job.sent, planned_frames=len(plan.samples), dry_run=dry,
                          sink_counters=job.counters, endpoint=endpoint,
                          playback_hz=round((job.sent - 1) / elapsed, 2) if elapsed else None,
                          peak_tracking_rad=job.peak_tracking_rad,
                          local_only_frames=job.local_only_frames, final_error_rad=final_error, error=error,
                          resyncs=job.resyncs, max_ms={k: round(v, 2) for k, v in job.timing_ms.items()})
            with card.lock:
                if self.job is job:
                    self.job = None
                    self.last_result = dict(result, action_id=job.ident, status=status)
            log.warning("arm_servo %s %s %s", job.ident, status, result)
            acp_notify(job.ident, status, result, tool=card.PREFIX, retries=2, verify_ack=True)
