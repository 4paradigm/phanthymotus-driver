"""Read the two optional S10 LIO streams for display and mileage."""
import json
import math
import os
import tempfile
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

# Observed on S10, not guaranteed by the public SDK. Never subscribe to the
# driver output or infer the frame from the name of an incoming topic.
LIO_TOPICS = ("/LIO_ODOM", "/LIO_ODOM_HIGH_FREQUENCY")
MIN_STEP_M = 0.02
MILEAGE_PATH = "/opt/phanthy-motus/data/s10_pro/lio_mileage.json"
MAX_AGE_S = 0.5
MAX_INTERVAL_SKEW_S = 0.20
STORAGE_UNAVAILABLE = "lio_mileage_storage_unavailable"
SAVE_FAILED = "lio_mileage_save_failed"


def attitude(q):
    """Return a normalized WXYZ quaternion and roll/pitch/yaw in radians."""
    if not all(type(v) in (int, float) and math.isfinite(v) for v in q):
        return None
    norm = math.hypot(*q)
    if not 0.9 <= norm <= 1.1:
        return None
    w, x, y, z = (v / norm for v in q)
    return [w, x, y, z], [
        math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
        math.asin(max(-1., min(1., 2*(w*y-z*x)))),
        math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)),
    ]


@dataclass(frozen=True)
class _Sample:
    frame: str
    child: str
    xyz: tuple
    rpy: tuple
    stamp_ns: int
    arrival: float
    wall_ms: int


def _lio_topics(graph):
    # Use the same allowlist for lazy startup and subsequent DDS discovery.
    return {topic for topic, types in graph if topic in LIO_TOPICS
            and set(types) == {"nav_msgs/msg/Odometry"}}


def _sample(msg, now, wall, robot_now):
    frame = msg.header.frame_id.lstrip("/")
    child = msg.child_frame_id.lstrip("/")
    # Both native LIO 1.0.19 streams use map with an empty child frame.
    native = frame == "map" and msg.child_frame_id == ""
    if not native and (frame not in ("odom", "lio_odom") or child != "base_link"):
        raise ValueError("unexpected_odometry_frame")
    sec, ns = msg.header.stamp.sec, msg.header.stamp.nanosec
    if type(sec) is not int or type(ns) is not int or not 0 <= ns < 1_000_000_000:
        raise ValueError("invalid_or_stale_odometry_stamp")
    stamp = sec * 1_000_000_000 + ns
    clock = robot_now if native and robot_now is not None else wall
    if stamp <= 0 or abs(stamp / 1e9 - clock) > MAX_AGE_S:
        raise ValueError("invalid_or_stale_odometry_stamp")
    pos = msg.pose.pose.position
    xyz = (pos.x, pos.y, pos.z)
    rot = msg.pose.pose.orientation
    angles = attitude((rot.w, rot.x, rot.y, rot.z))
    cov = msg.pose.covariance
    if (angles is None or not all(math.isfinite(v) for v in xyz)
            or len(cov) != 36 or any(not math.isfinite(v) or v < 0 for v in cov[::7])):
        raise ValueError("invalid_odometry_pose")
    return _Sample(frame, child, xyz, tuple(angles[1]), stamp, now, int(wall * 1000))


def _delta(current, origin):
    return tuple(c - o for c, o in zip(current.xyz, origin.xyz))


def _yaw(current, origin):
    angle = current.rpy[2] - origin.rpy[2]
    return math.atan2(math.sin(angle), math.cos(angle))


def _continuous_time(dt, elapsed):
    # Compare source and monotonic receipt intervals. A fixed robot clock
    # offset cancels out, while a gap or clock reset starts a new segment.
    return (0 < dt <= MAX_AGE_S and 0 <= elapsed <= MAX_AGE_S
            and abs(dt - elapsed) <= MAX_INTERVAL_SKEW_S)


def _continuous(old, sample):
    dt = (sample.stamp_ns - old.stamp_ns) / 1e9
    # Reject relocalizations and implausible leaps, without smoothing motion.
    return (old.frame == sample.frame and _continuous_time(dt, sample.arrival - old.arrival)
            and math.hypot(*_delta(sample, old)) <= 0.10 + 5 * dt
            and abs(_yaw(sample, old)) <= 0.15 + 6 * dt)


class _MileageFile:
    """One writer per persisted robot total. Never store a pose across restarts."""

    def __init__(self):
        self.path = Path(os.getenv("S10_LIO_MILEAGE_FILE", MILEAGE_PATH))
        self.lock = None
        self.saved = None
        self.ready = False

    def load(self):
        import fcntl
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.lock = open(str(self.path) + ".lock", "a")
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            data = json.loads(self.path.read_text())
        except FileNotFoundError:
            # The lock is held and there is no previous total to protect.
            self.ready = True
            return 0.
        value = data["length_m"]
        if (data["version"] != 1 or type(value) not in (int, float)
                or not math.isfinite(value) or value < 0):
            raise ValueError("invalid LIO mileage")
        self.saved = float(value)
        self.ready = True
        return self.saved

    def save(self, total):
        if not self.ready:
            raise RuntimeError("mileage store not initialized")
        if self.saved == total:
            return
        tmp = tempfile.NamedTemporaryFile(mode="w", dir=self.path.parent,
                                          prefix=".lio_mileage.", delete=False)
        try:
            with tmp:
                json.dump({"version": 1, "length_m": total}, tmp, allow_nan=False)
                tmp.flush()
                os.fsync(tmp.fileno())
            os.replace(tmp.name, self.path)
            self.saved = total
        finally:
            Path(tmp.name).unlink(missing_ok=True)

    def close(self):
        self.ready = False
        if self.lock is not None:
            self.lock.close()


class ControlPoseUnavailable(ValueError):
    """Keep the public error code while recording the locked source's failure."""
    def __init__(self, reason, *, briefly_stale=False):
        super().__init__('NO_CONTINUOUS_LIO')
        self.reason = reason
        self.briefly_stale = briefly_stale


class DisplayOdometry:
    """One bounded pair per source. Never join origins from different epochs."""

    def __init__(self):
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._last_warning = {}
        self._handles = {}
        self._publishers = {}
        self._last_rx = {}
        self._rejections = {}
        self._latest = {}
        self._recent = {key: deque(maxlen=64) for key in LIO_TOPICS}
        self._active = None
        self._origin = None
        self._reason = "waiting_for_odometry_frame_pose"
        self._motion_clock = None
        self._length = 0.
        self._meter_key = self._anchor = None
        self._counted_until = -math.inf
        self._storage_error = None

    @property
    def storage_error(self):
        with self._lock:
            return self._storage_error

    def observe(self, node, graph, qos):
        """Start lazily, and never put a 200 Hz LIO reader on the sensor executor."""
        if not _lio_topics(graph):
            return
        with self._lock:
            if self._stop.is_set() or (self._thread and self._thread.is_alive()):
                return
            try:
                self._thread = threading.Thread(target=self._run, args=(node.context, qos),
                                                daemon=True, name="s10-display-odometry")
                self._thread.start()
            except Exception:
                self._thread = None
                self._reason = "odometry_reader_unavailable"

    def close(self):
        with self._lock:
            self._stop.set()
            thread = self._thread
        if thread:
            thread.join(timeout=1.)

    def _warn_unavailable(self, component, exc):
        # This reader object survives worker restarts on graph scans.
        now = time.monotonic()
        if now - self._last_warning.get(component, -math.inf) >= 60.:
            self._last_warning[component] = now
            print(f"[s10] {component} unavailable ({type(exc).__name__})", flush=True)

    def _checkpoint(self, store, *, load=False):
        # Only the private reader writes the total. No filesystem operations
        # while holding the snapshot lock or on the shared sensor executor.
        try:
            if load:
                total = store.load()
                with self._lock:
                    # Keep unsaved progress if just the reader thread restarted.
                    if self._storage_error != SAVE_FAILED or total >= self._length:
                        self._length = total
                        self._storage_error = None
                return
            if not store.ready:
                return  # Never replace a corrupt file or another writer's total.
            with self._lock:
                total = self._length
            store.save(total)
            with self._lock:
                self._storage_error = None
        except Exception as exc:
            with self._lock:
                self._storage_error = STORAGE_UNAVAILABLE if load else SAVE_FAILED
            self._warn_unavailable(f"LIO mileage ({store.path})", exc)

    def _run(self, context, qos):
        node = executor = store = None
        next_save = 0.
        try:
            from rclpy.node import Node
            from rclpy.executors import SingleThreadedExecutor
            node = Node("s10_display_odometry", context=context, use_global_arguments=False,
                        enable_rosout=False, start_parameter_services=False)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            next_scan = 0.
            while not self._stop.is_set() and context.ok():
                now = time.monotonic()
                if now >= next_scan:
                    self.discover(node, node.get_topic_names_and_types(), qos)
                    if store is None and self._publishers:
                        store = _MileageFile()
                        self._checkpoint(store, load=True)
                    next_scan = now + (1. if self._publishers else .25)
                # KEEP_LAST depth 1 discards superseded samples in middleware.
                # Poll a bounded number even when a source is much faster.
                for _ in range(len(self._handles)):
                    executor.spin_once(timeout_sec=0.)
                if store and now >= next_save:
                    self._checkpoint(store)
                    next_save = now + 1.
                self._stop.wait(.024)
        except Exception as exc:
            if not self._stop.is_set():
                self._warn_unavailable("display odometry", exc)
        finally:
            if store:
                self._checkpoint(store)
                store.close()
            with self._lock:
                self._meter_key = self._anchor = None
                self._motion_clock = None
                self._handles.clear()
                self._publishers.clear()
                self._last_rx.clear()
                self._rejections.clear()
                self._latest.clear()
                for history in self._recent.values():
                    history.clear()
                self._active = self._origin = None
                self._reason = "odometry_reader_unavailable"
            if executor:
                executor.shutdown(timeout_sec=.5)
            if node:
                node.destroy_node()

    def discover(self, node, graph, qos):
        """Select one publisher per optional candidate on the private reader."""
        candidates = _lio_topics(graph)
        for key in LIO_TOPICS:
            if key not in candidates and key not in self._publishers:
                continue
            try:
                infos = node.get_publishers_info_by_topic(key) if key in candidates else []
                gid = bytes(infos[0].endpoint_gid) if len(infos) == 1 else None
                with self._lock:
                    if key in self._publishers and gid != self._publishers[key]:
                        self._invalidate(key, "odometry_publisher_changed")
                    if gid != self._publishers.get(key):
                        self._last_rx.pop(key, None)
                        if gid is not None:
                            self._rejections.pop(key, None)
                    if gid is None:
                        self._publishers.pop(key, None)
                        if len(infos) > 1:
                            self._invalidate(key, "multiple_odometry_publishers")
                        continue
                    self._publishers[key] = gid
                if key not in self._handles:
                    from nav_msgs.msg import Odometry
                    self._handles[key] = node.create_subscription(
                        Odometry, key, lambda msg, src=key: self.receive(src, msg),
                        qos)
            except Exception:
                # Optional graph/transport failures must not stop the shared executor.
                with self._lock:
                    self._publishers.pop(key, None)
                    self._invalidate(key, "odometry_subscription_unavailable")

    def _invalidate(self, key, reason):
        self._latest.pop(key, None)
        self._recent[key].clear()
        self._rejections[key] = reason
        if self._meter_key == key:
            self._meter_key = self._anchor = None
        if self._active == key:
            self._active = self._origin = None
        self._reason = reason

    def _accumulate(self, key, old, sample):
        if key != self._meter_key:
            if self._meter_key is not None:
                active = self._latest[self._meter_key][0]
                if sample.arrival - active.arrival <= MAX_AGE_S:
                    return
            self._meter_key = key
            # Ignore overlapping travel from a standby publisher. Never take
            # a difference between two frames from separate sources/segments.
            self._anchor = old if old.arrival > self._counted_until else sample
        self._counted_until = sample.arrival
        dx, dy, _ = _delta(sample, self._anchor)
        step = math.hypot(dx, dy)
        # Keep the last accepted point so slow, sub-threshold steps add up.
        if step >= MIN_STEP_M - 1e-9:
            self._length += step
            self._anchor = sample

    def _robot_now(self, now):
        # Anchor to the independently observed MotionInfo stamp, never to a
        # LIO frame itself. A repeated MotionInfo stamp cannot renew the clock.
        if self._motion_clock:
            stamp_ms, arrival = self._motion_clock
            elapsed = now - arrival
            if 0 <= elapsed <= MAX_AGE_S:
                return stamp_ms / 1000 + elapsed
        return None

    def _update_clock(self, now, robot_ms):
        if type(robot_ms) is not int or not 0 < robot_ms < 2**32 * 1000:
            return
        if self._motion_clock:
            previous, arrival = self._motion_clock
            if robot_ms == previous:
                return
            dt = (robot_ms - previous) / 1000
            if not _continuous_time(dt, now - arrival):
                for key in LIO_TOPICS:
                    pair = self._latest.get(key)
                    if pair and pair[0].frame == "map":
                        self._invalidate(key, "motion_clock_changed")
        self._motion_clock = robot_ms, now

    def receive(self, key, msg):
        with self._lock:
            if key not in self._publishers:
                return
            try:
                now = time.monotonic()
                self._last_rx[key] = now
                old, first = self._latest.get(key, (None, None))
                # The motion display is only 20 Hz. Bound conversion work on
                # the high-rate stream without throttling original callbacks.
                if key == "/LIO_ODOM_HIGH_FREQUENCY" and old and now - old.arrival < 0.02:
                    return
                sample = _sample(msg, now, time.time(), self._robot_now(now))
                if old is not None and old.stamp_ns == sample.stamp_ns:
                    return  # A repeated frame never renews freshness.
                if old is None or not _continuous(old, sample):
                    gap = old is not None and now - old.arrival > MAX_AGE_S
                    self._invalidate(key, "stale_odometry_pose" if gap else "waiting_for_continuous_odometry")
                    self._latest[key] = (sample, None)
                else:
                    self._rejections.pop(key, None)
                    self._latest[key] = (sample, first or old)
                    self._accumulate(key, old, sample)
                self._recent[key].append(sample)
            except ValueError as exc:
                self._invalidate(key, str(exc))
            except Exception:
                self._invalidate(key, "malformed_odometry_message")

    def control_diagnostics(self):
        """Raw arrivals never renew the controller's validated pose timestamps."""
        with self._lock:
            now = time.monotonic()
            streams = {}
            for key in LIO_TOPICS:
                rx = self._last_rx.get(key)
                sample, first = self._latest.get(key, (None, None))
                if key not in self._publishers:
                    reason = self._rejections.get(key, 'no_single_publisher')
                elif rx is None:
                    reason = self._rejections.get(key, 'no_frames')
                elif first is None:
                    reason = self._rejections.get(key, 'waiting_for_continuous_odometry')
                else:
                    reason = self._control_problem(sample, now)
                streams[key] = {'publisher_selected': key in self._publishers,
                                'last_rx_ms_ago': None if rx is None else int((now-rx)*1000),
                                'reason': reason}
            source = next((k for k in LIO_TOPICS if streams[k]['reason'] is None), None)
            return {'lio_ready': source is not None, 'source': source, 'streams': streams}

    def _control_problem(self, sample, now):
        clock = self._robot_now(now) if sample.frame == 'map' else time.time()
        if clock is None:
            return 'missing_motion_clock'
        if not 0 <= now - sample.arrival <= .25 or not abs(clock - sample.stamp_ns / 1e9) <= .25:
            return 'stale_control_pose'
        return None

    def stationary_pose(self, key, sample):
        """Corroborate an independently calibrated standing bias, never infer one."""
        with self._lock:
            history = tuple(self._recent[key])
        if not history or sample not in history:
            return False
        latest = history[-1]
        for count, pose in enumerate(reversed(history), 1):
            if (math.dist(latest.xyz[:2], pose.xyz[:2]) > .01
                    or abs(_yaw(latest, pose)) > math.radians(.5)):
                return False
            if (count >= 4 and latest.arrival-pose.arrival >= .4
                    and latest.stamp_ns-pose.stamp_ns >= 400_000_000):
                return True
        return False

    def control_sample(self, *, source=None):
        """Select at start; never switch a running controller to another origin."""
        with self._lock:
            now = time.monotonic()
            for key in LIO_TOPICS:
                if source is not None and key != source:
                    continue
                sample, first = self._latest.get(key, (None, None))
                if first is None or key not in self._publishers:
                    if source is not None:
                        raise ControlPoseUnavailable(self._rejections.get(key, 'no_continuous_pair'))
                    continue
                problem = self._control_problem(sample, now)
                if problem is None:
                    return key, sample, first
                if source is not None:
                    clock = self._robot_now(now) if sample.frame == 'map' else time.time()
                    late = (problem == 'stale_control_pose' and clock is not None
                            and 0 <= now-sample.arrival <= .30 and 0 <= clock-sample.stamp_ns/1e9 <= .30)
                    raise ControlPoseUnavailable(problem, briefly_stale=late)
        raise ControlPoseUnavailable('no_control_source')

    def read(self, now, robot_ms=None):
        with self._lock:
            self._update_clock(now, robot_ms)
            robot_now = self._robot_now(now)
            wall = time.time()
            ready = {}
            for key in LIO_TOPICS:
                sample, first = self._latest.get(key, (None, None))
                if sample is None:
                    continue
                clock = robot_now if sample.frame == "map" and robot_now is not None else wall
                if (now - sample.arrival > MAX_AGE_S
                        or abs(clock - sample.stamp_ns / 1e9) > MAX_AGE_S):
                    self._invalidate(key, "stale_odometry_pose")
                elif first is not None:
                    ready[key] = (sample, first)
            if not ready:
                return None, self._reason
            key = self._active if self._active in ready else next(iter(ready))
            if self._meter_key in ready:
                key = self._meter_key
            sample, first = ready[key]
            storage_error = self._storage_error
            trusted = key == self._meter_key and storage_error != STORAGE_UNAVAILABLE
            length = self._length if trusted else None
            if self._active != key:
                self._active = key
                self._origin = first if now - first.arrival <= MAX_AGE_S else sample
            origin = self._origin
        delta = _delta(sample, origin)
        return {
            "received_at": sample.arrival,
            "pose_source": key, "frame_id": sample.frame, "child_frame_id": sample.child,
            "length": length, "storage_error": storage_error,
            "position": list(sample.xyz), "rpy": list(sample.rpy),
            "displacement": {
                "stamp_ms": sample.wall_ms, "frame_id": sample.frame,
                "origin": {"stamp_ms": origin.wall_ms, "position": dict(zip("xyz", origin.xyz)),
                           "yaw": origin.rpy[2]},
                "translation": dict(zip("xyz", delta)),
                "distance": math.hypot(*delta), "yaw": _yaw(sample, origin),
            },
        }, None
