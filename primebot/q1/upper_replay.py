"""Retiming measured upper-body (waist + arm) paths on the Q1 MC interface, independent of PlayCustomMotion."""
from collections import deque
import json
import math
import os
from pathlib import Path
from uuid import uuid4
import time

from joints import STAMP_MAX_FUTURE
import waist

REPLAY_BUDGET_S = 300
MIN_SCALE, MAX_SCALE = .5, 2.


def validate_speed_scale(value):
    if type(value) not in (int, float) or not MIN_SCALE <= value <= MAX_SCALE:
        raise ValueError("invalid_speed_scale")
    return float(value)

# Reuse waist.UPPER_JOINTS as the single source of truth; keep list type for existing callers/tests.
UPPER = list(waist.UPPER_JOINTS)
UPPER_TOPIC = "/upper_body_joint_states"
CAPTURE_SECONDS = 30
# Derived torque limit: ~5.0 N·m at kp=20. Q1 028 replay measured 0.006-0.014 rad
# steady tracking error (0.110 rad transient on stop), leaving wide margin.
TRACKING_LIMIT = .25  # rad, hard stop for waist_yaw + arm joints (~5.0 N·m at kp=20)
# Estimate, not a measured limit: +0.05 rad above TRACKING_LIMIT for gravity droop.
# Q1 028 replay measured waist_roll_error_rad = 0.011-0.023 rad.
WAIST_ROLL_TRACKING_LIMIT = .30  # rad, hard stop for gravity-loaded waist_roll_joint
# Estimates, not measured limits: progressive slowdown and hysteretic hold bands
# placed below TRACKING_LIMIT before triggering the hard stop.
SLOW_START = .14
SLOW_FULL = .175
HOLD_ENTER = .18
HOLD_RELEASE = .12
# Estimate, not a measured limit: 1 s grace window to let a lagging joint catch up.
HOLD_TIMEOUT_NS = 1_000_000_000
# Estimates, not measured limits: ~2x the ~18 Hz (102 ms max gap) /aima/hal/joint/state
# rate measured in waist.py; target-image margins under load remain to be verified.
FEEDBACK_TIMEOUT_MS = 200
FEEDBACK_TIMEOUT_NS = FEEDBACK_TIMEOUT_MS * 1_000_000
CAPTURE_MAX_GAP_NS = 200_000_000
# Estimate, not a measured limit: 10x the 100 Hz control period to detect loop stalls;
# target-image margins under load remain to be verified.
TICK_TIMEOUT_NS = 100_000_000
# Estimate, not a measured limit: allowance for dynamic overshoot and sensor calibration.
FEEDBACK_LIMIT_MARGIN = .05  # rad, dynamic overshoot/calibration margin for live sensor feedback
# Estimate, not a measured physical limit: conservative arm retiming cap.
# On Q1 028, fist-bump capped at 1.176x ran smoothly (tracking_rad <= 0.0067 rad).
VELOCITY = 1.5  # Maximum retimed arm joint speed, rad/s
# Estimate, not a measured limit: conservative alignment speed below waist.MAX_SPEED_RAD_S (0.6).
# Q1 028 ran initial, inter-cycle, and replay-after-stop alignments smoothly.
APPROACH_VELOCITY = .40  # rad/s, smooth alignment speed to the first recorded frame (incl. waist neutral)
# Waist joints are held at frame-0 neutral during trajectory playback and only
# align during initial approach (<= APPROACH_VELOCITY); arms are capped at VELOCITY.
JOINT_VELOCITIES = (APPROACH_VELOCITY, APPROACH_VELOCITY) + (VELOCITY,) * 8
# Estimates, not measured limits: empirical feedforward and 100 Hz low-pass factors;
# Q1 028 replays at 0.44x-1.18x tracked smoothly.
VELOCITY_FEEDFORWARD_GAIN = .8  # Compensate ~80% of pure-position PD damping lag while keeping 20% margin
VELOCITY_SMOOTH_ALPHA = .35  # First-order low-pass factor at 100 Hz to damp segment slope steps
DEFAULT_REPLAY_DIR = "/opt/phanthy-motus/data/q1_replays"
MAX_CLIP_FILE_BYTES = 2 * 1024 * 1024  # 2 MiB guard against oversized stray JSON on startup
NS = 1_000_000_000
MAX_SOURCE_FUTURE_NS = int(STAMP_MAX_FUTURE * NS)

# Q1 SDK joint table, radians.
LIMITS = {
    "waist_roll_joint": (-.2618, .2618), "waist_yaw_joint": (-1.5708, 1.5708),
    "left_shoulder_pitch_joint": (-3.1416, 1.5708), "right_shoulder_pitch_joint": (-3.1416, 1.5708),
    "left_shoulder_roll_joint": (-.0873, 2.7925), "right_shoulder_roll_joint": (-2.7925, .0873),
    "left_shoulder_yaw_joint": (-1.5708, 1.5708), "right_shoulder_yaw_joint": (-1.5708, 1.5708),
    "left_elbow_joint": (-.8727, 1.6581), "right_elbow_joint": (-.8727, 1.6581),
}


def check_limits(names, positions, margin=0.):
    for name, position in zip(names, positions, strict=True):
        low, high = LIMITS[name]
        if not low - margin <= position <= high + margin:
            raise ValueError("joint_limit:" + name)


def _clamp_to_limits(names, positions):
    return tuple(max(LIMITS[name][0], min(LIMITS[name][1], value))
                 for name, value in zip(names, positions, strict=True))


def distance(a, b):
    return max(abs(x - y) for x, y in zip(a, b, strict=True))


def valid_clip_name(name):
    return (isinstance(name, str) and 1 <= len(name) <= 32 and name == name.strip()
            and name.isprintable() and name.casefold() != "unnamed"
            and name not in (".", "..") and "/" not in name and "\\" not in name
            and not name.lower().endswith((".csv", ".json"))
            and all(c.isalnum() or c in ("-", "_") for c in name))


def segment_caps(frames):
    """Local source-clock limits. Index i spans frames i-1 to i."""
    caps = [MAX_SCALE]
    if not frames:
        return caps
    velocities = JOINT_VELOCITIES if len(frames[0][1]) == len(UPPER) else JOINT_VELOCITIES[2:]
    for (ta, a), (tb, b) in zip(frames, frames[1:]):
        dt_s = (tb - ta) / NS
        limit = MAX_SCALE
        for x, y, vmax in zip(a, b, velocities, strict=True):
            span = abs(y - x)
            if span:
                limit = min(limit, vmax * dt_s / span)
        caps.append(limit)
    return caps


def _validate_frames(frames):
    if not isinstance(frames, list) or len(frames) < 2:
        raise ValueError("capture_too_short")
    normalized = []
    prev_t = None
    width = None
    for row in frames:
        if not isinstance(row, (list, tuple)) or len(row) != 2:
            raise ValueError("invalid_replay_clip")
        t_ns, q = row
        if type(t_ns) is not int or not isinstance(q, (list, tuple)) or len(q) not in (8, len(UPPER)):
            raise ValueError("invalid_replay_clip")
        if width is None:
            width = len(q)
        elif len(q) != width:
            raise ValueError("invalid_replay_clip")
        if any(type(v) not in (int, float) for v in q):
            raise ValueError("invalid_replay_clip")
        q_tuple = tuple(float(v) for v in q)
        if not all(map(math.isfinite, q_tuple)):
            raise ValueError("invalid_replay_clip")
        if prev_t is not None and t_ns <= prev_t:
            raise ValueError("invalid_replay_clip")
        check_limits(UPPER if width == len(UPPER) else UPPER[2:], q_tuple)
        normalized.append((t_ns, q_tuple))
        prev_t = t_ns
    duration_ns = normalized[-1][0] - normalized[0][0]
    if duration_ns < NS:
        raise ValueError("capture_too_short")
    if duration_ns > CAPTURE_SECONDS * NS:
        raise ValueError("capture_gap_or_timeout")
    base_t = normalized[0][0]
    rel_frames = [(t - base_t, q) for t, q in normalized]
    arm_frames = [(t, q[-8:]) for t, q in rel_frames]
    maximum = min(segment_caps(arm_frames))
    return rel_frames, maximum


class UpperReplay:
    def __init__(self, check, publish, clock=time.monotonic_ns, storage_dir=None):
        self.output_enabled = True
        self.check, self.publish, self.clock = check, publish, clock
        self.storage_dir = Path(storage_dir) if storage_dir else None
        self.sample = self.capture = None
        self.frames = []
        self.active_frames = []
        self.maximum = 2.
        self.clips = {}
        self.on_catalog = None
        self.current_clip = None
        self.pending_clip_name = None
        self.auto_finished = False
        self.state = "idle"
        self.failure = None
        # Owned here rather than by the ROS callback so a new capture/play can
        # start a fresh ordering epoch after a robot clock step backwards.
        self.last_source = None
        self.action_id = None
        self.last_velocity = (0.,) * len(UPPER)
        self.reset_stats()
        self._load_persisted_clips()

    def _clip_path(self, name):
        if self.storage_dir is None or not valid_clip_name(name):
            return None
        root = self.storage_dir.resolve()
        candidate = root / f"{name}.json"
        if candidate.is_symlink():
            raise ValueError("invalid_clip_path")
        return candidate

    def _load_persisted_clips(self):
        if self.storage_dir is None or not self.storage_dir.is_dir():
            return
        for path in sorted(self.storage_dir.glob("*.json")):
            name = path.stem
            if not valid_clip_name(name):
                continue
            try:
                if path.is_symlink() or path.stat().st_size > MAX_CLIP_FILE_BYTES:
                    continue
                doc = json.loads(path.read_text(encoding="utf-8"))
                frames, maximum = _validate_frames(doc.get("frames"))
                full = len(frames[0][1]) == len(UPPER)
                if (doc.get("version") != (2 if full else 1)
                        or doc.get("joints") != list(UPPER if full else UPPER[2:])):
                    continue
                self.clips[name] = {
                    "frames": frames,
                    "duration_s": frames[-1][0] / NS,
                    "max_speed_scale": maximum,
                    "persisted": True,
                }
            except Exception:
                continue

    def _persist_clip(self, name, frames, maximum):
        path = self._clip_path(name)
        if path is None:
            return False
        tmp = None
        try:
            self.storage_dir.mkdir(parents=True, exist_ok=True)
            tmp = path.with_suffix(f".{uuid4().hex}.tmp")
            full = len(frames[0][1]) == len(UPPER)
            payload = {
                "version": 2 if full else 1,
                "clip_name": name,
                "joints": list(UPPER if full else UPPER[2:]),
                "duration_s": frames[-1][0] / NS,
                "max_speed_scale": maximum,
                "frames": [[t, list(q)] for t, q in frames],
            }
            with tmp.open("x", encoding="utf-8") as stream:
                json.dump(payload, stream, ensure_ascii=False)
            os.replace(tmp, path)
            return True
        except OSError:
            if tmp is not None:
                try:
                    tmp.unlink(missing_ok=True)
                except OSError:
                    pass
            return False

    def _resolve_clip_name(self, args):
        raw = args.get("clip_name") if isinstance(args, dict) else None
        if raw is None or raw == "":
            return None
        if not isinstance(raw, str):
            raise ValueError("invalid_clip_name")
        name = raw.strip()
        if not valid_clip_name(name):
            raise ValueError("invalid_clip_name")
        return name

    def reset_stats(self):
        self.progress = {}
        self.history = deque(maxlen=100)
        self.hold_since = None
        self.hold_count = 0
        self.recovery_stamp = None
        self.gaps = [0] * 5
        self.max_gap_ms = self.max_tracking_rad = self.max_tick_ms = 0.
        self.rejected = self.consecutive_rejects = 0

    @property
    def playing(self):
        return self.state == "playing"

    def observe(self, stamp, pose, *, source_ns=None):
        if (len(pose) != 10 or not all(map(math.isfinite, pose)) or
                (self.sample and stamp <= self.sample[0])):
            if self.capture is not None:
                self.rejected += 1
                self.consecutive_rejects += 1
                # Only a read-only capture may skip one bad frame. Never
                # refresh the watchdog or append a synthetic sample.
                if self.consecutive_rejects == 1:
                    return
            self.sample = None
            if self.playing or self.capture is not None:
                self.abort("invalid_joint_feedback")
            return
        self.consecutive_rejects = 0
        if self.sample and (self.playing or self.capture is not None):
            gap_ms = (stamp - self.sample[0]) / 1_000_000
            self.max_gap_ms = max(self.max_gap_ms, gap_ms)
            self.gaps[sum(gap_ms > edge for edge in (10, 20, 40, 100))] += 1
            if gap_ms > FEEDBACK_TIMEOUT_MS:
                self.abort("stale_joint_feedback")
        self.sample = stamp, pose
        if self.capture is None:
            return
        # Keep receipt jitter out of path timing and peak-velocity estimates.
        stamp = stamp if source_ns is None else source_ns
        if self.capture:
            gap = stamp - self.capture[-1][0]
            if gap < 20_000_000:
                return
            if gap > CAPTURE_MAX_GAP_NS:
                self.abort("capture_gap_or_timeout")
                return
            elapsed = stamp - self.capture[0][0]
            if elapsed >= CAPTURE_SECONDS * NS:
                if elapsed == CAPTURE_SECONDS * NS:
                    self.capture.append((stamp, pose))
                try:
                    self.finish()
                    self.auto_finished = True
                except ValueError as exc:
                    self.abort(str(exc))
                return
        self.capture.append((stamp, pose))

    def abort(self, reason):
        self.capture = None
        self.pending_clip_name = None
        self.last_velocity = (0.,) * len(UPPER)
        self.state, self.failure = "error", reason

    def finish(self, clip_name=None):
        frames = self.capture
        rel_frames, maximum = _validate_frames(frames)
        name = clip_name or self.pending_clip_name
        if name:
            self._save_named(name, rel_frames, maximum)
        else:
            self.current_clip = None
        self.maximum = maximum
        self.frames = rel_frames
        self.capture = None
        self.pending_clip_name = None
        self.state = "ready"

    def _save_named(self, name, rel_frames, maximum):
        persisted = self._persist_clip(name, rel_frames, maximum)
        if self.storage_dir is not None and not persisted:
            # A failed overwrite must never shadow the previous file in the dropdown.
            raise ValueError("replay_save_failed")
        self.current_clip = name
        self.clips[name] = {
            "frames": rel_frames,
            "duration_s": rel_frames[-1][0] / NS,
            "max_speed_scale": maximum,
            "persisted": persisted,
        }

        self.publish_catalog()

    def publish_catalog(self):
        if self.on_catalog is not None:
            self.on_catalog(tuple(sorted(self.clips)))

    def list_clips(self):
        rows = [
            {
                "clip_name": name,
                "frames": len(entry["frames"]),
                "duration_s": entry["duration_s"],
                "max_speed_scale": entry["max_speed_scale"],
                "persisted": entry["persisted"],
            }
            for name, entry in sorted(self.clips.items())
        ]
        return {
            "state": "ready",
            "clips": rows,
            "count": len(rows),
            "current_clip": self.current_clip,
            "storage_dir": str(self.storage_dir) if self.storage_dir else None,
        }

    def delete_clip(self, name):
        if name not in self.clips:
            raise ValueError("replay_clip_not_found")
        path = self._clip_path(name)
        if path is not None and self.clips[name]["persisted"]:
            try:
                path.unlink(missing_ok=True)
            except OSError as exc:
                raise ValueError("replay_delete_failed") from exc
        self.clips.pop(name, None)
        self.publish_catalog()
        if self.current_clip == name:
            self.current_clip = None
            self.frames = []
            self.active_frames = []
            if self.state == "ready":
                self.state = "idle"
        return {
            "state": "deleted",
            "clip_name": name,
            "saved_clips": len(self.clips),
            "execution_confirmed": True,
        }

    def feedback(self, now):
        if not self.sample or not 0 <= now - self.sample[0] <= FEEDBACK_TIMEOUT_NS:
            raise ValueError("stale_joint_feedback")
        return self.sample[1]

    def info(self):
        result = {"state": self.state, "frames": len(self.frames), "execution_confirmed": False}
        if self.failure:
            result["error"] = self.failure
        result.update(self.progress)
        if self.progress:
            result["tracking_hold"] = self.playing and self.hold_since is not None
        if self.failure in ("tracking_error", "tracking_hold_timeout") and self.history:
            # Use the faulting joint throughout, even if another joint was worst earlier.
            joint = UPPER.index(self.progress["tracking_joint"])
            result["tracking_history"] = {
                "joint": UPPER[joint],
                "columns": ["elapsed_ms", "target_rad", "measured_rad", "abs_error_rad"],
                "rows": [[round((t - self.started_ns) / 1e6, 1), round(q[joint], 6),
                          round(y[joint], 6), round(abs(q[joint] - y[joint]), 6)]
                         for t, q, y in self.history],
            }
        result["output_enabled"] = self.output_enabled
        if not self.output_enabled:
            result["message"] = "硬件输出未启用，仅可采集和校验轨迹。ready 表示轨迹已通过校验，无法回放。"
        result["diagnostics"] = {
            "feedback_gap_bins_ms": list(self.gaps), "max_feedback_gap_ms": self.max_gap_ms,
            "max_tick_ms": self.max_tick_ms, "max_tracking_rad": self.max_tracking_rad,
            "rejected_capture_samples": self.rejected,
        }
        if self.capture is not None:
            elapsed = (self.capture[-1][0] - self.capture[0][0]) / NS if self.capture else 0.
            result.update(frames=len(self.capture), captured_frames=len(self.capture),
                          captured_s=elapsed, remaining_s=CAPTURE_SECONDS - elapsed)
            if self.pending_clip_name:
                result["clip_name"] = self.pending_clip_name
            result["saved_clips"] = len(self.clips)
            return result
        if self.auto_finished and self.state == "ready":
            result.update(auto_finished=True, remaining_s=0, captured_s=self.frames[-1][0] / NS,
                          captured_frames=len(self.frames))
        if self.current_clip:
            result["clip_name"] = self.current_clip
            if self.current_clip in self.clips:
                result["saved"] = True
                result["persisted"] = self.clips[self.current_clip]["persisted"]
        elif self.state == "ready" and self.frames:
            result["saved"] = False
            result["persisted"] = False
            result.setdefault(
                "message",
                "轨迹仅暂存在内存中，未落盘保存也不会出现在 Arm Gesture 下拉框；可再次调用 finish_and_save_replay 并填写 clip_name 保存。",
            )
        result["saved_clips"] = len(self.clips)
        if self.frames:
            result.update(duration_s=self.frames[-1][0] / NS, max_speed_scale=self.maximum)
        if self.playing:
            virtual = self._path_time(self.clock())
            result.update(requested_speed_scale=self.requested, cycle=self.cycle, cycles=self.cycles,
                          phase="approach" if virtual < self.start_ns else "trajectory",
                          position_s=self.cursor / NS, tracking_scale=self.pace)
            cap = self.caps[self.index]
            result["uniform_max_speed_scale"] = self.maximum
            result["segment_max_speed_scale"] = cap
            result["speed_scale"] = min(cap, self.rate)
            result["current_speed_scale"] = (result["speed_scale"] * self.pace
                                             if virtual >= self.start_ns else 0.)
            if self.action_id is not None:
                result["action_id"] = self.action_id
        return result

    def _path_time(self, now):
        # A fixed path rate never changes the alignment clock.
        # Watchdogs, feedback age and command timestamps always use real time.
        return self.path_anchor + round((now - self.last) * self.pace)

    def handle(self, action, args):
        try:
            now = self.clock()
            if action == "stop":
                if self.playing or self.capture is not None:
                    self.capture = None
                    self.pending_clip_name = None
                    self.last_velocity = (0.,) * len(UPPER)
                    self.state = "stopped"
            elif action == "info":
                return self.info()
            elif action == "list_clips":
                return self.list_clips()
            elif action == "finish":
                clip_name = self._resolve_clip_name(args)
                if self.capture is not None:
                    self.feedback(now)
                    self.finish(clip_name=clip_name)
                elif self.state == "ready" and self.frames:
                    if clip_name and not self.current_clip:
                        self._save_named(clip_name, self.frames, self.maximum)
                    elif clip_name and clip_name != self.current_clip:
                        raise ValueError("capture_already_saved")
                    elif not self.auto_finished:
                        raise ValueError("no_active_capture")
                elif self.playing:
                    raise ValueError("replay_busy")
                else:
                    raise ValueError(self.failure or "no_active_capture")
            elif self.playing or self.capture is not None:
                raise ValueError("replay_busy")
            elif action == "delete_clip":
                if not isinstance(args, dict) or args.get("confirm_delete") is not True:
                    raise ValueError("confirm_delete_required")
                clip_name = self._resolve_clip_name(args)
                if not clip_name:
                    raise ValueError("invalid_clip_name")
                return self.delete_clip(clip_name)
            elif action == "capture":
                clip_name = self._resolve_clip_name(args)
                self.feedback(now)
                self.capture, self.failure, self.state = [], None, "capturing"
                self.auto_finished = False
                self.pending_clip_name = clip_name
                self.reset_stats()
                self.last_source = None
            elif action == "play":
                if not isinstance(args, dict) or args.get("confirm") is not True:
                    raise ValueError("confirmed_recording_required")
                clip_name = self._resolve_clip_name(args)
                if clip_name is not None:
                    entry = self.clips.get(clip_name)
                    if entry is None:
                        raise ValueError("replay_clip_not_found")
                    frames, maximum = _validate_frames(entry["frames"])
                else:
                    frames, maximum, clip_name = self.frames, self.maximum, self.current_clip
                if not frames:
                    raise ValueError("no_local_clip")
                scale = validate_speed_scale(args.get("speed_scale", 1.))
                cycles = args.get("cycles", 1)
                if type(cycles) is not int or not 1 <= cycles <= 5:
                    raise ValueError("invalid_cycles")
                # Gesture playback uses one rate for every segment, including repeats.
                rate = min(scale, maximum) if args.get("_uniform") else scale
                self.check()
                pose = self.feedback(now)
                check_limits(UPPER, pose, FEEDBACK_LIMIT_MARGIN)
                initial = _clamp_to_limits(UPPER, pose)
                # Hold frame zero for ten-axis clips, or live waist for legacy arm-only clips.
                locked_waist = frames[0][1][:2] if len(frames[0][1]) == len(UPPER) else initial[:2]
                play_frames = [(t, locked_waist + q[-8:]) for t, q in frames]
                approach_ns = math.ceil(distance(initial, play_frames[0][1]) * NS / APPROACH_VELOCITY)
                caps = segment_caps(play_frames)
                return_ns = math.ceil(distance(play_frames[-1][1], play_frames[0][1]) * NS / APPROACH_VELOCITY)
                required_s = (approach_ns + (cycles - 1) * return_ns) / NS + cycles * sum(
                    (play_frames[i][0] - play_frames[i - 1][0]) / (NS * min(rate, caps[i]))
                    for i in range(1, len(play_frames)))
                if required_s > REPLAY_BUDGET_S:
                    return {"error": "replay_duration_exceeded", "accepted": False,
                            "required_s": required_s, "budget_s": REPLAY_BUDGET_S,
                            "max_speed_scale": maximum}
                self.frames, self.maximum, self.current_clip = frames, maximum, clip_name
                self.active_frames = play_frames
                self.reset_stats()
                self.action_id = args.get("_action_id")
                self.last, self.index = now, 1
                self.initial, self.approach_ns = initial, approach_ns
                self.last_target = initial
                self.last_velocity = (0.,) * len(UPPER)
                self.auto_finished = False
                self.requested, self.failure, self.state = scale, None, "playing"
                self.pace = 1.
                self.path_anchor = self.started_ns = now
                self.start_ns = now + self.approach_ns
                self.cursor = 0.
                self.rate = rate
                self.cycle, self.cycles, self.return_ns = 1, cycles, return_ns
                self.caps = caps
                self.last_source = None
            else:
                raise ValueError("invalid_replay_action")
            return self.info()
        except ValueError as exc:
            return {"error": str(exc), "accepted": False}

    def _advance_path(self, previous, pose):
        # Consume only this tick's virtual time. Never bank unused travel for
        # later catch-up. Split a tick at segment boundaries to respect both caps.
        remaining = self.path_anchor - max(previous, self.start_ns)
        if remaining <= 0:
            return
        rate = self.rate
        origin = self.active_frames[0][1] if previous < self.start_ns else self.last_target
        if distance(origin[1:], pose[1:]) >= HOLD_ENTER:
            return
        while remaining > 0:
            end, b = self.active_frames[self.index]
            speed = min(rate, self.caps[self.index])
            if speed <= 0:
                break
            start, a = self.active_frames[self.index - 1]
            # Intersect the segment with waist_yaw + arm tracking windows.
            # Gravity-loaded waist_roll keeps its own hard stop instead of stalling playback.
            fraction = 1.
            for x, y, measured in zip(a[1:], b[1:], pose[1:], strict=True):
                if y > measured + HOLD_ENTER and y > x:
                    fraction = min(fraction, (measured + HOLD_ENTER - x) / (y - x))
                elif y < measured - HOLD_ENTER and y < x:
                    fraction = min(fraction, (measured - HOLD_ENTER - x) / (y - x))
            if fraction < 1.:
                bound = max(self.cursor, start + fraction * (end - start))
                self.cursor = min(self.cursor + remaining * speed, bound)
                break
            cost = (end - self.cursor) / speed
            if cost > remaining + 1e-5:  # sub-nanosecond float roundoff
                self.cursor += remaining * speed
                break
            self.cursor = end
            if self.index == len(self.active_frames) - 1:
                break
            remaining -= cost
            c = self.active_frames[self.index + 1][1]
            self.index += 1
            # Emit the actual turning point, even when it falls between ticks.
            if any((y - x) * (z - y) < 0 for x, y, z in zip(a, b, c)):
                break

    def _track(self, now, dt, tracking):
        if tracking > TRACKING_LIMIT:
            raise ValueError("tracking_error")
        if self.hold_since is None and tracking >= HOLD_ENTER - 1e-9:
            self.hold_since = now
            self.hold_count += 1
            self.recovery_stamp = None
        if self.hold_since is not None:
            if now - self.hold_since >= HOLD_TIMEOUT_NS:
                raise ValueError("tracking_hold_timeout")
            # Require two different valid observations below the lower threshold.
            stamp = self.sample[0]
            if tracking > HOLD_RELEASE:
                self.recovery_stamp = None
            elif self.recovery_stamp is None:
                self.recovery_stamp = stamp
            elif stamp > self.recovery_stamp:
                self.hold_since = None
            if self.hold_since is not None:
                self.pace = 0.
                return
        lag = min(1., max(0., (tracking - SLOW_START) / (SLOW_FULL - SLOW_START)))
        self.pace = min(1. - .75 * lag, self.pace + 2. * dt)

    def tick(self):
        try:
            now = self.clock()
            if self.capture is not None:
                self.feedback(now)
            if not self.playing:
                return
            self.check()
            pose = self.feedback(now)
            self.max_tick_ms = max(self.max_tick_ms, (now - self.last) / 1_000_000)
            if not 0 < now - self.last <= TICK_TIMEOUT_NS:
                raise ValueError("command_timing_fault")
            if now - self.started_ns > REPLAY_BUDGET_S * NS:
                raise ValueError("replay_duration_exceeded")
            dt = (now - self.last) / NS
            previous = self.path_anchor
            check_limits(UPPER, pose, FEEDBACK_LIMIT_MARGIN)
            prior_error = distance(self.last_target[1:], pose[1:])
            self.path_anchor = self._path_time(now)
            if previous < self.start_ns:
                # Limit the alignment portion too. Do not advance into the
                # recorded path when the current alignment target is behind.
                room = max(0., HOLD_ENTER - prior_error)
                if (self.start_ns - previous) * APPROACH_VELOCITY / NS > room:
                    self.path_anchor = min(self.path_anchor, previous + int(room * NS / APPROACH_VELOCITY))
            self.last = now
            self._advance_path(previous, pose)
            pos = self.cursor
            approaching = self.path_anchor < self.start_ns
            if approaching:
                a, b = self.initial, self.active_frames[0][1]
                fraction = 1 - (self.start_ns - self.path_anchor) / self.approach_ns
            else:
                ta, a = self.active_frames[self.index - 1]
                tb, b = self.active_frames[self.index]
                fraction = (pos - ta) / (tb - ta)
            target = tuple(x + (y - x) * fraction for x, y in zip(a, b))
            check_limits(UPPER, target)
            errors = [abs(x - y) for x, y in zip(target, pose, strict=True)]
            waist_roll_err = errors[0]
            paced_worst = 1 + max(range(len(errors) - 1), key=lambda i: errors[i + 1])
            paced_tracking = errors[paced_worst]
            if waist_roll_err > WAIST_ROLL_TRACKING_LIMIT:
                worst, tracking, limit = 0, waist_roll_err, WAIST_ROLL_TRACKING_LIMIT
            else:
                worst, tracking, limit = paced_worst, paced_tracking, TRACKING_LIMIT
            self.max_tracking_rad = max(self.max_tracking_rad, tracking)
            self.progress = dict(phase="approach" if approaching else "trajectory",
                                 cycle=self.cycle, cycles=self.cycles, requested_speed_scale=self.requested,
                                 speed_scale=min(self.rate, self.caps[self.index]),
                                 position_s=pos / NS, elapsed_s=(now - self.started_ns) / NS,
                                 tracking_joint=UPPER[worst], tracking_rad=tracking,
                                 tracking_limit_rad=limit, waist_roll_error_rad=waist_roll_err,
                                 target_rad=target[worst], measured_rad=pose[worst],
                                 previous_target_rad=self.last_target[worst], prior_error_rad=prior_error,
                                 feedback_age_ms=(now - self.sample[0]) / 1e6)
            self.history.append((now, target, pose))
            try:
                if worst == 0:
                    raise ValueError("tracking_error")
                self._track(now, dt, tracking)
            finally:
                self.progress.update(tracking_scale=self.pace, hold_count=self.hold_count,
                                     hold_ms=0 if self.hold_since is None else (now - self.hold_since) / 1e6)
            # Keep sending the same validated target while path time is frozen.
            at_end = pos >= self.active_frames[-1][0]
            if self.hold_since is not None or at_end or dt <= 0:
                velocity = (0.,) * len(UPPER)
            else:
                velocity = tuple(
                    max(-vmax, min(vmax,
                        prev * (1. - VELOCITY_SMOOTH_ALPHA)
                        + VELOCITY_SMOOTH_ALPHA * VELOCITY_FEEDFORWARD_GAIN * ((cur - old) / dt)))
                    for cur, old, prev, vmax in zip(target, self.last_target, self.last_velocity,
                                                    JOINT_VELOCITIES, strict=True)
                )
                if not all(map(math.isfinite, velocity)):
                    velocity = (0.,) * len(UPPER)
            self.last_velocity = velocity
            self.publish(target)
            self.last_target = target
            if at_end and self.hold_since is None:
                if self.cycle == self.cycles:
                    # Intentionally leave the arms at the final frame when stopping publication:
                    # BIPED_CUSTOM_UPPER holds that target at waist.STIFFNESS/DAMPING so poses
                    # can stay held or chain directly. Switching back to walk_run hands the arms
                    # from this held pose to the walk controller.
                    self.state = "commands_sent"
                else:
                    self.cycle += 1
                    self.initial, self.approach_ns = target, self.return_ns
                    self.start_ns = self.path_anchor + self.return_ns
                    self.index, self.cursor = 1, 0.
        except Exception as exc:
            self.abort(str(exc))


def attach_replay(node, motion, enabled, storage_dir=DEFAULT_REPLAY_DIR, *, shared_publisher=None):
    from sensor_msgs.msg import JointState
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

    publisher = None
    if enabled:
        from aimdk_msgs.msg import JointCommand, McCustomJointCommand
        # Teleop already owns a Best Effort writer on this topic. A second
        # writer would violate the exclusive publisher check even when idle.
        publisher = shared_publisher
        if publisher is None:
            publisher = node.create_publisher(McCustomJointCommand, "/aima/mc/custom/joint/command",
                                              QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        command = McCustomJointCommand()
        command.joints = [JointCommand(name=name, velocity=0., stiffness=waist.STIFFNESS, damping=waist.DAMPING)
                          for name in UPPER]

    def check():
        if publisher is None:
            raise ValueError("upper_replay_disabled")
        if motion.standing_mode().action_desc != "BIPED_CUSTOM_UPPER":
            raise ValueError("custom_upper_required")
        if node.count_publishers("/aima/mc/custom/joint/command") != 1:
            raise ValueError("exclusive_publisher_required")
        if publisher.get_subscription_count() == 0:
            raise ValueError("no_mc_subscriber")

    def publish(target):
        stamp = node.get_clock().now().to_msg()
        previous = command.header.stamp
        if (stamp.sec, stamp.nanosec) <= (previous.sec, previous.nanosec):
            raise ValueError("command_clock_fault")
        command.header.stamp = stamp
        command.header.sequence += 1
        for joint, value, vel in zip(command.joints, target, replay.last_velocity, strict=True):
            joint.position = value
            joint.velocity = vel
        publisher.publish(command)

    replay = UpperReplay(check, publish, storage_dir=storage_dir)
    replay.output_enabled = publisher is not None

    def receive(msg):
        stamp = msg.header.stamp
        source = stamp.sec * NS + stamp.nanosec
        if len(msg.name) != len(msg.position):
            replay.observe(time.monotonic_ns(), ())
            return
        values = dict(zip(msg.name, msg.position, strict=True))
        if len(values) != len(msg.name):
            replay.observe(time.monotonic_ns(), ())
            return
        # A corrupt/stepped-forward header must not move the high-water mark
        # or replace a good sample. Ignore only samples beyond the same bound
        # the joints display uses; ordinary source-clock lead is tolerated.
        if source > node.get_clock().now().nanoseconds + MAX_SOURCE_FUTURE_NS:
            return
        valid = replay.last_source is None or source > replay.last_source
        pose = tuple(values.get(name, math.nan) for name in UPPER) if valid else ()
        if valid and all(map(math.isfinite, pose)):
            replay.last_source = source
        # The ROS header comes from the robot clock. Only use it to order
        # samples and time the path; freshness is measured on local receipt.
        replay.observe(time.monotonic_ns(), pose, source_ns=source)

    node.create_subscription(JointState, UPPER_TOPIC, receive, qos_profile_sensor_data)
    node.create_timer(.01, replay.tick)
    return replay
