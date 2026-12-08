"""Record hand-guided feedback and replay one named single-arm trajectory."""

import asyncio
from contextlib import suppress
import time

from common.vendor_runtime import tool
from .arm_teach import TeachingCard, number
from .teach_inex import PART, PLAN, PLAY_TIMEOUT, TOPICS
from .teach_servo import PERIOD, native_servo
from .teach_store import label
from .teach_tracking import RecordingFrames
from .trajectory_data import MAX_RECORD_S, RATES, Trajectory, distance, trim_edges


RETURN_SPEED_PCT = 8

ACTIONS = {
    "status": ([], "查看录制、回起点、回放进度和最近结果"),
    "list": (["side"], "列出所选手臂已保存的轨迹"),
    "start_recording": (["side", "name", "confirm"], "切入自由拖动，开始录制所选手臂"),
    "stop_recording": ([], "退出拖动，裁首尾静止段并保存轨迹"),
    "preview": (["side", "name"], "查看时长、起终点、当前到起点的差值及整条轨迹软限位"),
    "play": (["side", "name", "timing", "rate", "speed_pct", "confirm"], f"以厂家速度的 {RETURN_SPEED_PCT}% 自动回起点，然后执行一次轨迹"),
    "pause": ([], "按录制节奏回放时减速停在轨迹上，保留续播位置"),
    "resume": (["confirm"], "核对手臂仍在暂停位置，从该处继续按录制节奏播放"),
    "set_rate": (["rate", "confirm"], "调整播放中或暂停中的节奏倍率"),
    "stop_motion": ([], "中止录制或回放，已采样的数据保留为不完整录制"),
    "delete": (["side", "name"], "删除所选手臂的指定轨迹"),
}


class TrajectoryTeach(TeachingCard):
    PREFIX = "trajectory_teach"

    def __init__(self, config, *, servo=native_servo, **kwargs):
        super().__init__(config, **kwargs)
        self.servo = servo
        self.allowed_rates = ()
        self.requested_rate = "1x"
        self.pause_requested = False

    def get_tool(self):
        props = {
            "side": {"type": "string", "enum": list(PART), "description": "选定手臂"},
            "name": {"type": "string", "description": "轨迹名称"},
            "timing": {"type": "string", "enum": ["recorded", "path"], "default": "recorded",
                       "description": "recorded 保留示范节奏和停顿，path 由厂家重新规划速度"},
            "rate": {"type": "string", "enum": list(RATES), "default": "1x", "description": "保留节奏时的播放倍率"},
            "speed_pct": {"type": "number", "minimum": 1, "maximum": 100, "default": 5,
                          "description": "仅 path 模式使用的原厂速度比例（%）"},
            "confirm": {"type": "boolean", "enum": [False, True], "default": False,
                        "description": "确认所选手臂进入拖动，或自动回起点并回放"},
        }
        schema = self.schema(ACTIONS, props, ("timing", "rate", "speed_pct"),
                             timeout=PLAY_TIMEOUT + int(MAX_RECORD_S / min(RATES.values())) + 60)
        schema["x-completion"]["actions"].append("resume")
        schema["x-action-params"]["set_rate"]["required"] = ["rate", "confirm"]
        return tool(self.PREFIX, "actuator", "Helios 单臂拖动轨迹录制、预览、回起点及节奏回放。", schema)

    def dispatch(self, action, args):
        if action in (self.PREFIX, "info"):
            return self.get_tool()
        if action in ("start", "config"):
            return {"state": "ready" if action == "start" else "configured"}
        if action == "status":
            return self.status()
        if action == "pause":
            with self.lock:
                if not self.allowed_rates or self.result["state"] not in ("playing", "pausing"):
                    raise ValueError("仅可暂停正在按录制节奏播放的轨迹")
                self.pause_requested = True
                worker = self.thread
                result = self.result
            worker.join(timeout=12)
            with self.lock:
                if self.thread is worker:
                    raise RuntimeError("暂停尚未确认，请查看 status")
                return dict(result)
        if action in ("resume", "set_rate") and args.get("confirm") is not True:
            raise ValueError(f"{action} 需要显式确认 confirm=true")
        if action == "set_rate":
            rate = args.get("rate")
            with self.lock:
                paused = self.result["state"] == "paused"
                if not paused and (self.result["state"] != "playing" or self.pause_requested):
                    raise ValueError("仅可调整正在回放或已暂停的录制节奏")
                allowed = self.result.get("allowed_rates", ()) if paused else self.allowed_rates
                if rate not in allowed:
                    raise ValueError(f"倍率不可用或超过关节速度上限，可选 {', '.join(allowed)}")
                self.requested_rate = rate
                self.result["rate"] = rate
                return {"state": self.result["state"], "rate": rate}
        if action == "resume":
            with self.lock:
                saved = dict(self.result)
                if saved["state"] != "paused":
                    raise ValueError("当前没有可继续的暂停回放")
            side, name = saved["side"], saved["name"]
            trace = Trajectory(self.store.trajectory(side, name))
            async def resume(session, report):
                return await self.play(session, trace, "recorded", self.requested_rate, None, report,
                                       name=name, checkpoint=saved)
            return self.launch("resume", side, resume, resume_id=saved["action_id"])
        if action == "stop_recording":
            return self.end(expected="start_recording", save=True)
        if action in ("stop", "stop_motion"):
            return self.end()
        if action not in ACTIONS:
            raise ValueError(f"未知轨迹动作 {action}")
        if action in ("start_recording", "play") and args.get("confirm") is not True:
            raise ValueError(f"{action} 需要显式确认 confirm=true")
        side = args.get("side")
        if side not in PART:
            raise ValueError("请选择 left 或 right")
        if action == "list":
            return {"side": side, "trajectories": self.store.trajectories(side)}
        name = label(args.get("name"))
        if action == "start_recording":
            if any(row["name"] == name for row in self.store.trajectories(side)):
                raise ValueError("同侧已有同名轨迹，请另取名称")
            return self.launch(action, side, lambda session, report: self.record(session, name, report))
        if action == "delete":
            with self.lock:
                if self.thread is not None or self.result["state"] == "paused":
                    raise ValueError("请先结束当前示教会话再删除轨迹")
                self.store.delete_trajectory(side, name)
            return {"side": side, "deleted": name}
        if action == "preview":
            partial = self.store.partial_summary(side, name)
            if partial is not None:
                return {"side": side, "name": name, **partial}
        trace = Trajectory(self.store.trajectory(side, name))
        if action == "preview":
            return {"side": side, "name": name, **trace.preview(asyncio.run(self.sample(side)))}
        timing = args.get("timing", "recorded")
        if timing not in ("recorded", "path"):
            raise ValueError("timing 必须是 recorded 或 path")
        rate = args.get("rate", "1x")
        if timing == "recorded" and rate not in RATES:
            raise ValueError(f"rate 可选 {', '.join(RATES)}")
        speed = number(args.get("speed_pct", 5), 1, 100, "speed_pct") if timing == "path" else None

        async def play(session, report):
            return await self.play(session, trace, timing, rate, speed, report, name=name)

        return self.launch(action, side, play)

    async def record(self, session, name, report):
        tracking = await session.enable_servo_tracking()
        if self.cancelled.is_set():
            return {"state": "cancelled"}
        samples = []
        with self.store.buffered_recording(session.side, name) as append:
            def capture(stamp, angles):
                append(stamp, angles)
                samples.append((stamp, angles))

            async with session.drag_mode():
                started = time.monotonic()
                recording = RecordingFrames(started, capture)
                tracking.recording = recording
                try:
                    updated = started
                    while not self.cancelled.is_set():
                        await session.refresh()
                        session.motor_ready()
                        now = time.monotonic()
                        if tracking.error:
                            raise RuntimeError(tracking.error)
                        recording.flush(now)
                        if now - started >= MAX_RECORD_S:
                            raise TimeoutError("录制超过 5 分钟，已结束拖动，请分段录制")
                        if samples and (updated == started or now - updated >= 0.25):
                            report("recording", name=name, samples=len(samples), elapsed_s=round(now - started, 2))
                            updated = now
                finally:
                    tracking.recording = None
        if not self.save_recording:
            self.store.mark_interrupted(session.side, name, "操作已中止")
            return {"state": "cancelled", "name": name, "complete": False, "samples": len(samples)}
        try:
            kept = trim_edges(samples)
            trace = Trajectory(kept)
        except ValueError as exc:
            self.store.mark_interrupted(session.side, name, str(exc))
            raise
        with self.lock:
            if not self.save_recording:
                self.store.mark_interrupted(session.side, name, "操作已中止")
                return {"state": "cancelled"}
            self.store.save_trajectory(session.side, name, kept, finish_recording=True)
        return {"state": "saved", "name": name, **trace.summary()}

    async def approach(self, session, trace, report):
        await session.refresh()
        session.idle()
        if self.cancelled.is_set():
            return False
        if distance(session.angles(), trace.angles[0]) > trace.tolerance():
            report("returning_to_start")
            point = {"name": "起点", "joints_deg": trace.angles[0]}
            result = await session.move_path([point], RETURN_SPEED_PCT, 0, self.cancelled, report,
                                             phase="returning_to_start")
            if result["state"] == "cancelled":
                return False
        await session.refresh()
        session.idle()
        if distance(session.angles(), trace.angles[0]) > trace.tolerance():
            raise RuntimeError("实测关节尚未到达示教起点")
        return not self.cancelled.is_set()

    async def play(self, session, trace, timing, rate, speed, report, *, name, checkpoint=None):
        snapshot = await session.snapshot()
        preview = trace.preview(snapshot)
        if not preview["within_limits"]:
            raise ValueError("轨迹超出所选臂当前软限位，请预览并重新示教")
        if timing == "recorded":
            async with self.servo(self.url, session.part, snapshot) as pipe:
                for axis, (peak, limit) in enumerate(zip(preview["peak_speed_deg_s"], pipe.velocity_limits), 1):
                    if peak * RATES[rate] > limit + 1e-6:
                        raise ValueError(f"J{axis} 按 {rate} 需要 {peak * RATES[rate]:.2f}°/s，"
                                         f"超过所选臂 ServoJ 的 J{axis} 速度上限 {limit:.2f}°/s")
                tracking = await session.enable_servo_tracking()
                if checkpoint is None and not await self.approach(session, trace, report):
                    return {"state": "cancelled"}
                allowed = tuple(key for key, value in RATES.items()
                                if all(peak * value <= limit + 1e-6 for peak, limit in
                                       zip(preview["peak_speed_deg_s"], pipe.velocity_limits)))
                with self.lock:
                    self.requested_rate = rate
                    self.allowed_rates = allowed
                    self.pause_requested = False
                try:
                    return await self.stream(session, pipe, tracking, trace, rate, report, name, checkpoint)
                finally:
                    with self.lock:
                        self.allowed_rates = ()

        path = trace.path()[1:]  # approach() verifies the first waypoint.
        limit = (await session.rpc("robot/plan_limits", {}))["max_waypoints"]
        if not isinstance(limit, int) or limit < 1:
            raise ValueError("原厂路点数量上限无效")
        if not await self.approach(session, trace, report):
            return {"state": "cancelled"}

        async def run_path():
            for start in range(0, len(path), limit):
                points = [{"name": str(i+1), "joints_deg": q}
                          for i, q in enumerate(path[start:start+limit], start)]
                result = await session.move_path(points, speed, 0, self.cancelled, report)
                if result["state"] != "completed":
                    return result
            return result

        return await asyncio.wait_for(run_path(), PLAY_TIMEOUT)

    async def stream(self, session, pipe, tracking, trace, rate, report, name, checkpoint):
        async def monitor():
            while True:
                await session.refresh()
                session.motor_ready()
                if session.state[PLAN][session.group].get("planner_state") == 4:
                    raise RuntimeError("ServoJ 规划器报告故障")

        # Select the joint position profile even if already at the starting pose.
        await session.profile(1)
        await session.refresh()
        session.idle()
        if self.cancelled.is_set():
            return {"state": "cancelled"}
        _, initial = tracking.position(time.monotonic())
        resuming = checkpoint is not None
        position = checkpoint["position_s"] if resuming else 0.0
        if distance(initial, trace.at(position)) > trace.tolerance():
            if resuming:
                raise RuntimeError("实测位置偏离暂停点，已拒绝续播")
            raise RuntimeError("切换模式前实测位置偏离起点")
        tolerance = trace.tolerance()
        moved = resuming and checkpoint["observed_motion"]
        servo_observed = False
        watch = asyncio.create_task(monitor())
        try:
            tracking.begin()
            await pipe.command("start")
            origin = previous = next_tick = time.monotonic()
            next_report = origin
            speed = 0.0 if resuming else RATES[rate]
            settle_since = None
            pause_issued = None
            final_issued = None
            while not self.cancelled.is_set():
                now = time.monotonic()
                if watch.done():
                    await watch
                if now - previous > 0.15 or any(now - session.received[t] > 1 for t in TOPICS):
                    raise TimeoutError("ServoJ 指令或 iNex 反馈更新中断")
                elapsed = now - origin
                sample_at, measured = tracking.position(now)
                moved |= distance(measured, trace.angles[0] if resuming else initial) >= tolerance
                servo_observed |= session.state[PLAN][session.group].get("plan_mode") == 4
                with self.lock:
                    rate = self.requested_rate
                    pausing = self.pause_requested
                goal = 0.0 if pausing else RATES[rate]
                dt = now - previous
                # Limit the change in playback rate to two units per second.
                step = 2.0 * dt
                new_speed = min(speed + step, max(speed - step, goal))
                advance = dt * (speed + new_speed) / 2
                remaining = trace.duration - position
                if final_issued is None:
                    if advance >= remaining and advance > 0:
                        duration = previous - origin + dt * remaining / advance
                    else:
                        duration = elapsed + (remaining - advance) / RATES[rate]
                position = min(trace.duration, position + advance)
                speed = new_speed
                target = trace.at(position)
                published_ns = await pipe.command(target, timeout=0.2)
                issued = tracking.sent(published_ns, target)
                if position >= trace.duration and final_issued is None:
                    final_issued = issued
                if now >= next_report:
                    report("pausing" if pausing else "playing", name=name, elapsed_s=round(elapsed, 2),
                           duration_s=duration, position_s=position, rate=rate)
                    next_report = now + 0.25
                if pausing and speed == 0 and pause_issued is None:
                    pause_issued = issued
                if pause_issued is not None and sample_at >= pause_issued and distance(measured, target) <= tolerance:
                    return {"state": "paused", "name": name, "position_s": position, "rate": rate,
                            "allowed_rates": self.allowed_rates, "observed_motion": moved}
                if final_issued is not None and sample_at >= final_issued:
                    error = distance(measured, trace.angles[-1])
                    if moved and servo_observed and error <= tolerance:
                        return {"state": "completed", "max_error_deg": error, "duration_s": duration}
                if final_issued is not None or pause_issued is not None:
                    settle_since = settle_since or now
                if settle_since is not None and now - settle_since > 2:
                    raise RuntimeError("未确认 ServoJ 模式、实测运动或末点到位")
                previous = now
                next_tick = max(next_tick + PERIOD, now)
                await asyncio.sleep(max(0, next_tick - time.monotonic()))
            return {"state": "cancelled"}
        finally:
            session.tracking = None
            watch.cancel()
            try:
                with suppress(asyncio.CancelledError):
                    await watch
            finally:
                await self.stop_servo(session, pipe)

    @staticmethod
    async def stop_servo(session, pipe):
        if not session.owned:
            await pipe.command("disown")
            return
        try:
            await pipe.command("halt")
            await session.wait_stopped()
        except Exception as exc:
            if not session.owned:
                await pipe.command("disown")
                raise
            # A lost or malformed ACK does not prove a stop. Confirm through the HMI.
            print(f"[trajectory_teach] SDK halt: {exc}; verifying via HMI", flush=True)
            await session.halt()
        await session.profile(1)
