"""G1_23 right-arm contact study: compare observations, never command motion.

Each capture uses the bundle's LowStateSource. A torque residual is NOT a
contact label or a safety signal. No controller, publisher or hardware client.
"""
import math
import threading
import time
from typing import NamedTuple


JOINTS = range(22, 27)
WINDOW_NS = 100_000_000
MAX_AGE_NS = 100_000_000
MIN_SAMPLES = 5


class Window(NamedTuple):
    tick: int
    count: int
    q: tuple
    dq: tuple
    tau: tuple


def read_arm(message):
    motors = [message.motor_state[i] for i in JOINTS]
    if any(not m.mode or m.motorstate for m in motors):
        raise ValueError("arm_feedback_unavailable")
    values = tuple(float(v) for m in motors for v in (m.q, m.dq, m.tau_est))
    if not all(map(math.isfinite, values)):
        raise ValueError("invalid_feedback")
    return values


def residual(current, reference):
    # Match state, not wall-clock phase. Exclude the observed torque from
    # matching. These similarity scales are not robot motion limits.
    best, cost = None, math.inf
    for ref in reference:
        dq = [abs(a-b) for a, b in zip(current.q, ref.q)]
        dv = [abs(a-b) for a, b in zip(current.dq, ref.dq)]
        if max(dq) > 0.05 or max(dv) > 0.25:
            continue
        d = sum((x / 0.05)**2 for x in dq) + sum((x / 0.25)**2 for x in dv)
        if d < cost:
            best, cost = ref, d
    if best is None:
        return None
    return tuple(a-b for a, b in zip(current.tau, best.tau))


class Capture:
    """Aggregate unique feedback into complete, non-overlapping 100 ms windows."""

    def __init__(self, seconds):
        self.limit = seconds * 10
        self.windows = []
        self._rows = []
        self._start = None
        self._last = None

    def feed(self, sample):
        if self._last is not None:
            delta = (sample.source_tick - self._last.source_tick) & 0xffffffff
            if not delta:
                return False
            if delta >= 0x80000000 or sample.sampled_ns <= self._last.sampled_ns:
                raise ValueError("feedback_reordered")
            if (delta * 1_000_000 >= MAX_AGE_NS
                    or sample.sampled_ns - self._last.sampled_ns >= MAX_AGE_NS):
                raise ValueError("feedback_gap")
        row = read_arm(sample.message)
        if self._start is None:
            self._start = sample.sampled_ns
        self._last = sample
        if sample.sampled_ns - self._start >= WINDOW_NS:
            count = len(self._rows)
            if count < MIN_SAMPLES:
                raise ValueError("sparse_feedback")
            v = tuple(sum(col) / count for col in zip(*self._rows))
            self.windows.append(Window(self._tick, count, v[::3], v[1::3], v[2::3]))
            if len(self.windows) == self.limit:
                return True
            self._start += WINDOW_NS
            self._rows.clear()
        if not self._rows:
            self._tick = sample.source_tick
        self._rows.append(row)
        return False


class ArmContactProbe:
    PREFIX = "arm_contact_probe"

    def __init__(self, source, clock=time.monotonic_ns):
        self._source = source
        self._clock = clock
        self._lock = threading.Lock()
        self._cancel = threading.Event()
        self._thread = None
        self._closed = False
        self._reference = ()
        self._reference_id = None
        self._trace = []
        self._run = 0
        self._result = {"state": "idle"}

    def get_tool(self):
        actions = {
            "reference": (["seconds"], "录制右臂无接触参考。成功后替换上次参考"),
            "observe": (["seconds"], "只读对照右臂关节反馈，需先录制参考"),
            "status": ([], "查看采集进度和最近一次结果"),
            "trace": (["run_id", "offset"], "分页读取本次采集的 100 毫秒均值"),
            "cancel": ([], "取消当前采集，不控制机械臂"),
        }
        return {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": "G1_23 右臂接触研究（只读）。仅测量力矩偏差，不判定接触，不驱动或停止机械臂。",
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": list(actions)},
                    "seconds": {"type": "integer", "minimum": 1, "maximum": 60, "default": 10},
                    "run_id": {"type": "integer", "minimum": 1},
                    "offset": {"type": "integer", "minimum": 0, "default": 0},
                },
                "x-action-params": {k: {"params": p, "description": d}
                                    for k, (p, d) in actions.items()},
            },
        }

    def start(self):
        with self._lock:
            self._closed = False

    def stop(self):
        with self._lock:
            self._closed = True
            self._cancel.set()
            thread = self._thread
        if thread:
            thread.join()

    def _status(self):
        return {**self._result, "run_id": self._run, "contact": None,
                "reference_id": self._reference_id, "observation_only": True,
                "reference_windows": len(self._reference), "windows": len(self._trace)}

    def dispatch(self, action, args):
        if action == "stop":
            self.stop()
            return {"state": "idle"}
        with self._lock:
            if action == "start":
                self._closed = False
                return {"state": "running"}
            if action == "info":
                return {"state": "idle" if self._closed else "running"}
            if action == "status":
                return self._status()
            if action == "trace":
                offset = args.get("offset", 0)
                run = args.get("run_id")
                if type(run) is not int or run != self._run or not run:
                    return {"error": "unknown_run"}
                if type(offset) is not int or not 0 <= offset <= len(self._trace):
                    return {"error": "invalid_offset"}
                return {**self._status(), "offset": offset, "joint_ids": list(JOINTS),
                        "rows": self._trace[offset:offset+20]}
            if action == "cancel":
                self._cancel.set()
                return self._status()
            if action not in ("reference", "observe"):
                return {"error": "unsupported_action"}
            if self._closed:
                return {"error": "shutdown"}
            if self._result["state"] == "recording":
                return {"error": "busy"}
            seconds = args.get("seconds", 10)
            if type(seconds) is not int or not 1 <= seconds <= 60:
                return {"error": "invalid_seconds"}
            if action == "observe" and not self._reference:
                return {"error": "reference_required"}
            self._cancel.clear()
            self._run += 1
            self._trace = []
            self._result = {"state": "recording", "operation": action, "matched": 0}
            self._thread = threading.Thread(target=self._record, args=(action, seconds),
                                            name="g1-probe-observer", daemon=True)
            try:
                self._thread.start()
            except RuntimeError:
                self._thread = None
                self._result.update(state="failed", error="worker_unavailable")
            return self._status()

    def _record(self, action, seconds):
        capture = Capture(seconds)
        try:
            gaps = self._source.gaps
            deadline = self._clock() + (seconds+1) * 1_000_000_000
            while not self._cancel.is_set():
                sample = self._source.snapshot()
                now = self._clock()
                if now >= deadline:
                    raise ValueError("capture_timeout")
                if sample is None or not 0 <= now - sample.sampled_ns < MAX_AGE_NS:
                    raise ValueError("stale_feedback")
                if self._source.gaps != gaps:
                    raise ValueError("feedback_gap")
                complete = capture.feed(sample)
                if len(capture.windows) > len(self._trace):
                    win = capture.windows[-1]
                    diff = residual(win, self._reference) if action == "observe" else None
                    with self._lock:
                        self._trace.append({**win._asdict(), "residual_nm": diff})
                        if diff is not None:
                            self._result["matched"] += 1
                            peak = max(map(abs, diff))
                            if peak > self._result.get("peak_nm", -1):
                                self._result.update(peak_nm=peak, peak_tick=win.tick)
                if complete:
                    break
                self._cancel.wait(.005)
            with self._lock:
                if self._cancel.is_set():
                    self._result["state"] = "cancelled"
                elif action == "reference":
                    self._reference = tuple(capture.windows)
                    self._reference_id = self._run
                    self._result["state"] = "completed"
                else:
                    self._result["state"] = ("completed" if self._result["matched"] == capture.limit
                                             else "inconclusive")
        except Exception as exc:
            with self._lock:
                reason = str(exc) if isinstance(exc, ValueError) else "invalid_feedback"
                self._result.update(state="failed", error=reason)
