"""Compare each iNex encoder sample with the ServoJ setpoint in effect at acquisition."""

from collections import deque
import math


SCOPE = "diagnostic/scope_stream"
MAX_AGE_S = 0.2
MAX_ERROR_DEG = 5.0


class RecordingFrames:
    """Reconstruct seven angles at J1 acquisition times inside the common sampling interval."""

    def __init__(self, start, capture):
        self.start = start
        self.capture = capture
        self.axes = [deque() for _ in range(7)]
        self.latest = [start] * 7

    def ingest(self, axis, stamp, angle, received):
        if stamp < self.start:
            return
        if stamp - self.latest[axis] > 1 or received - stamp > 1:
            raise ValueError(f"J{axis+1} 录制采样中断或过期")
        self.latest[axis] = stamp
        self.axes[axis].append((stamp, angle))

    def flush(self, now):
        if now - min(self.latest) > 1:
            raise ValueError("录制期间七轴反馈中断")
        reference, *others = self.axes
        while reference:
            stamp, angle = reference[0]
            if any(not axis or axis[-1][0] < stamp for axis in others):
                return
            reference.popleft()
            if any(axis[0][0] > stamp for axis in others):
                continue
            pose = [angle]
            for axis in others:
                while len(axis) > 1 and axis[1][0] <= stamp:
                    axis.popleft()
                t0, q0 = axis[0]
                if t0 == stamp:
                    pose.append(q0)
                else:
                    t1, q1 = axis[1]
                    pose.append(q0 + (q1-q0) * ((stamp-t0)/(t1-t0)))
            self.capture(stamp, pose)


class ServoTracking:
    def __init__(self, side, catalog, active):
        ids = {c["name"]: c["id"] for c in catalog}
        self.axes = {}
        for axis in range(7):
            name = f"state.joint.{side}_arm.jnt_pos_fb_{axis}"
            cid = ids.get(name)
            if cid is None or cid not in active or cid in self.axes:
                raise ValueError(f"厂家示波反馈通道不可用：{name}")
            self.axes[cid] = axis
        self.times = [0.0] * 7
        self.angles = [0.0] * 7
        self.targets = deque()
        self.recording = None
        self.pending = None
        self.error = None

    def ingest(self, events, received):
        # Latch errors instead of throwing in the shared WebSocket reader: the
        # same socket must still be able to receive a halt or lease release ACK.
        if not isinstance(events, list):
            self.error = "厂家示波反馈包格式无效"
            return
        for e in events:
            if not isinstance(e, dict):
                self.error = "厂家示波事件格式无效"
                return
            axis = self.axes.get(e.get("channel_id"))
            if axis is None or self.error:
                continue
            micros, angle = e.get("t_us"), e.get("value")
            if (type(micros) is not int or micros <= 0 or type(angle) not in (float, int)
                    or not math.isfinite(angle)):
                self.error = f"J{axis+1} 厂家反馈数据无效"
                return
            stamp = micros / 1_000_000
            age = received - stamp
            if age < 0 or stamp < self.times[axis]:
                self.error = f"J{axis+1} 厂家反馈时钟不同步或时间戳倒退"
                return
            if age > MAX_AGE_S and self.pending is not None:
                self.error = f"J{axis+1} 厂家反馈过期，采样年龄 {age*1000:.0f} ms"
                return
            if (self.pending is not None and self.times[axis]
                    and stamp - self.times[axis] > MAX_AGE_S):
                self.error = f"J{axis+1} 厂家采样中断 {(stamp-self.times[axis])*1000:.0f} ms"
                return
            if stamp == self.times[axis]:
                continue
            self.times[axis] = stamp
            self.angles[axis] = math.degrees(angle)
            if self.recording is not None:
                try:
                    self.recording.ingest(axis, stamp, self.angles[axis], received)
                except ValueError as exc:
                    self.error = str(exc)
                    return
            if self.pending is not None:
                self.pending.append((axis, stamp, self.angles[axis]))

        if self.recording is not None and not self.error:
            try:
                self.recording.flush(received)
            except (RuntimeError, ValueError) as exc:
                self.error = str(exc)

    def begin(self):
        self.pending = []

    def sent(self, published_ns, angles):
        if type(published_ns) is not int or published_ns <= 0:
            raise RuntimeError("缺少 ServoJ 目标发布时间")
        stamp = published_ns / 1_000_000_000
        if self.targets and stamp <= self.targets[-1][0]:
            raise RuntimeError("ServoJ 目标发布时间倒退")
        self.targets.append((stamp, angles))
        return stamp

    def position(self, now):
        if self.error:
            raise RuntimeError(self.error)
        oldest = min(self.times)
        if not oldest or now - oldest > MAX_AGE_S:
            axis = self.times.index(oldest) + 1
            age = f"{(now-oldest)*1000:.0f} ms" if oldest else "无样本"
            raise TimeoutError(f"J{axis} 厂家反馈过期（{age}，上限 {MAX_AGE_S*1000:.0f} ms）")
        if self.pending is None:
            return oldest, self.angles.copy()
        for axis, stamp, actual in self.pending:
            for issued, angles in reversed(self.targets):
                if issued <= stamp:
                    target = angles[axis]
                    error = abs(actual - target)
                    if error > MAX_ERROR_DEG:
                        raise RuntimeError(
                            f"J{axis+1} 同时刻偏差 {error:.2f}° 超过 {MAX_ERROR_DEG:g}°，"
                            f"目标 {target:.2f}°，实测 {actual:.2f}°，采样 t_us={round(stamp*1e6)}，"
                            f"样本年龄 {(now-stamp)*1000:.0f} ms")
                    break
        self.pending.clear()
        # Keep the last setpoint preceding the oldest still admissible sample.
        while len(self.targets) > 1 and self.targets[1][0] <= now - MAX_AGE_S:
            self.targets.popleft()
        return oldest, self.angles.copy()
