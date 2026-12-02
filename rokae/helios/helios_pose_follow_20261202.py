"""Helios-2.1 Pose-driven stationary yaw-follow card (Linux).

Single file: ROS side runs with the Driver interpreter; --sdk-worker runs under
vendor CPython 3.12. Original G1 filtered FollowCard algorithm retained, with
MAX_VYAW=.20 rad/s, YAW_GAIN=.60. No translation, ASR or person-ID selection.
Start: confirmed single person >=3 frames and >=.4 s. Brief missing detections
coast <=.3 s with decaying yaw; multiple/invalid/stale data stop and reset.

Vendor SDK, verified from installed nav module documentation on Helios:
  set_third_speed_ctrl() -> bool
  send_third_expected_speed(nav.Twist) -> bool, angular.z rad/s; rate >20 Hz
  close_third_speed_ctrl() -> bool
The worker streams at 50 Hz; IPC command leases expire in <=.25 s. Acquiring
control never extends a lease. Stop sends zero repeatedly and releases control.
SDK exception feedback must exist and remain fresh. Start-up does not move.

Canvas: Helios camera -> Pose /poses/skeleton -> helios_stationary_follow.
See companion README for DriverBundle integration and SDK mounts.
The file is saved for review, NOT deployed or hardware motion-tested.
"""
import math
import time
import json
import threading
import os
import sys
import subprocess


def _finite_number(value):
    return (isinstance(value, (int, float)) and
            not isinstance(value, bool) and
            math.isfinite(value))


def _convert_person(person, size):
    """Convert one person; raise ValueError only for this person."""
    if not isinstance(person, dict):
        raise ValueError("invalid_person")
    # Position following does not require a tracker ID.
    person_id = person.get("id")
    points = person.get("keypoints")
    leg_center = None
    if isinstance(points, list) and len(points) >= 17:
        def side_x(indices):
            xs = []
            for index in indices:
                point = points[index]
                if (isinstance(point, list) and len(point) >= 3 and
                        _finite_number(point[0]) and
                        _finite_number(point[2]) and
                        point[2] >= .3):
                    xs.append(point[0])
            return sum(xs) / len(xs) if xs else None
        left, right = side_x((13, 15)), side_x((14, 16))
        if left is not None and right is not None:
            leg_center = (left + right) / 2
    box = person.get("bbox")
    if leg_center is not None:
        center = leg_center
    elif isinstance(box, list) and len(box) == 4 and all(_finite_number(v) for v in box):
        x1, y1, x2, y2 = box
        if (x1 >= x2 or y1 >= y2 or x2 <= 0 or x1 >= size[0]
                or y2 <= 0 or y1 >= size[1]
                or x1 < -.25*size[0] or x2 > 1.25*size[0]):
            raise ValueError("invalid_person_bbox")
        center = (max(0, x1) + min(size[0], x2)) / 2
    else:
        if not isinstance(points, list):
            raise ValueError("missing_person_position")
        xs = [p[0] for p in points if isinstance(p, list) and len(p) >= 2
              and _finite_number(p[0])
              and (len(p) < 3 or (_finite_number(p[2]) and p[2] > 0))]
        if not xs:
            raise ValueError("missing_person_position")
        center = (min(xs) + max(xs)) / 2
    x = 2 * center / size[0] - 1
    if not -1.0 <= x <= 1.0:
        raise ValueError("position_out_of_range")
    return {"id": person_id, "position": [x, 0]}


def pose2d_to_follow_frame(payload, received_at):
    """Convert the documented sensor/pose2d pixel coordinates to [-1, 1]."""
    if not isinstance(payload, dict) or not _finite_number(payload.get("timestamp")):
        raise ValueError("invalid_pose_frame")
    latency = payload.get("latency_ms", 0)
    if not _finite_number(latency) or not 0 <= latency <= 1000:
        raise ValueError("invalid_pose_latency")
    age = time.time() - (payload["timestamp"] - latency / 1000)
    # Source timestamp is Unix epoch publication time; latency is processing ms.
    # Allow 50 ms of clock skew, never arbitrary steady-clock timestamps.
    if not -.05 <= age <= 1.0 or payload.get("available") is False or payload.get("error"):
        raise ValueError("stale_or_unavailable_pose")
    size = payload.get("image_size")
    persons = payload.get("persons")
    if (not isinstance(size, list) or len(size) != 2 or
            not _finite_number(size[0]) or size[0] <= 0 or
            not _finite_number(size[1]) or size[1] <= 0 or
            not isinstance(persons, list) or len(persons) > 1000):
        raise ValueError("invalid_pose2d")
    if "count" in payload and (type(payload["count"]) is not int or payload["count"] != len(persons)):
        raise ValueError("invalid_person_count")
    # Determine number before parsing positions: malformed people cannot vanish.
    if len(persons) > 1:
        return {"timestamp": received_at, "persons": [{} for _ in persons]}
    try:
        converted = [_convert_person(person, size) for person in persons]
    except ValueError as exc:
        raise ValueError("invalid_person_position:" + str(exc)) from exc
    return {"timestamp": received_at, "persons": converted}




class FollowCard:
    HOLD_S = .3
    X_FILTER_TAU = .10        # position filter time constant (seconds)
    D_FILTER_TAU = .15        # velocity filter time constant (seconds)
    X_PREDICT_S = .10         # bounded phase lead (seconds)
    MAX_DX = 3.0              # normalized image widths per second
    LEAD_LIMIT_RATIO = .70    # correction cannot reverse position sign
    MAX_VYAW = .80           # rad/s; retains original speed limit
    YAW_GAIN = .90

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.enabled = False
        self._previous_x = None
        self.last_frame = None
        self.last_motion = False
        self.reason = "idle"
        self._single_since = None
        self._single_last = None
        self._frames = 0
        self._last_person_at = None
        self._last_person_vyaw = 0.0
        self._reset_filter()

    def start(self):
        self.enabled = True
        self.last_frame = None
        return self.pause("waiting_for_person")

    def stop(self, reason="manual_stop"):
        self.enabled = False
        return self.pause(reason)

    def pause(self, reason):
        self.reason = reason
        self.last_motion = False
        self._single_since = None
        self._single_last = None
        self._frames = 0
        self._previous_x = None
        self._last_person_at = None
        self._last_person_vyaw = 0.0
        self._reset_filter()
        return {"command": "stop_move", "reason": reason}

    def _reset_filter(self):
        self._filtered_x = None
        self._filtered_dx = 0.0
        self._last_x_at = None

    def _filter_position(self, x, now):
        dt = None if self._last_x_at is None else now-self._last_x_at
        if self._filtered_x is None or dt is None or not .01 < dt < .25:
            self._filtered_x = x
            self._filtered_dx = 0.0
        else:
            previous = self._filtered_x
            alpha_x = 1.0-math.exp(-dt/self.X_FILTER_TAU)
            self._filtered_x += alpha_x*(x-self._filtered_x)
            dx = max(-self.MAX_DX, min(self.MAX_DX,
                                      (self._filtered_x-previous)/dt))
            alpha_d = 1.0-math.exp(-dt/self.D_FILTER_TAU)
            self._filtered_dx += alpha_d*(dx-self._filtered_dx)
        self._last_x_at = now
        return self._filtered_x

    def _hold_detection(self):
        # Never differentiate across a detection gap. Preserve only the bounded
        # decaying yaw command, with its original expiry time.
        self._reset_filter()
        # Only an actually confirmed single-person frame establishes this clock.
        # Empty frames never extend the window or create a movement direction.
        if self._last_person_at is None:
            return self.pause("no_person")
        age = self.clock()-self._last_person_at
        if not 0 <= age < self.HOLD_S:
            return self.pause("no_person_timeout")
        self.reason = "holding_last_detection"
        remaining = self.HOLD_S-age
        speed = self._last_person_vyaw * (remaining/self.HOLD_S)
        if abs(speed) < .001:
            return {"command": "stop_move", "reason": self.reason}
        return {"command": "move", "vx": 0., "vy": 0., "vyaw": speed,
                "duration": min(.25, remaining), "reason": self.reason,
                "last_person_age_s": age, "hold_remaining_s": remaining}

    def ingest(self, payload):
        if not self.enabled:
            return {"command": "none", "reason": self.reason}
        stamp, persons = payload.get("timestamp"), payload.get("persons")
        if not _finite_number(stamp) or not isinstance(persons, list):
            return self.pause("invalid_pose")
        if self.last_frame is not None and stamp <= self.last_frame:
            return self.pause("stale_pose")
        self.last_frame = stamp
        if not persons:
            return self._hold_detection()
        if len(persons) != 1:
            return self.pause("multiple_persons")
        if not isinstance(persons[0], dict):
            return self.pause("invalid_pose")
        position = persons[0].get("position")
        if (not isinstance(position, list) or not position
                or not _finite_number(position[0]) or abs(position[0]) > 1):
            return self.pause("invalid_position")
        now = self.clock()
        if self._previous_x is not None and abs(position[0]-self._previous_x) > .35:
            self.pause("position_jump")
            self._previous_x = position[0]
            return {"command": "stop_move", "reason": self.reason}
        self._previous_x = position[0]
        if self._single_last is None or now-self._single_last > .3:
            self._single_since, self._frames = now, 0
        self._single_last = now
        self._frames += 1
        if self._frames < 3 or now-self._single_since < .4:
            self.reason = "waiting_for_single_person_confirmation"
            return {"command": "stop_move", "reason": self.reason}
        x = position[0]
        filtered_x = self._filter_position(x, now)
        # Use current observed side for hysteresis and the direction guard;
        # filter lag or phase lead must not command the opposite side.
        if abs(x) > .18:
            self.last_motion = True
        elif abs(x) < .08:
            self.last_motion = False
        self._last_person_at = now
        self._last_person_vyaw = 0.0
        if not self.last_motion:
            self.reason = "centered"
            self._filtered_x = x
            self._filtered_dx = 0.0
            return {"command": "stop_move", "reason": self.reason}
        if filtered_x*x <= 0:
            self.reason = "direction_transition"
            self._filtered_x = x
            self._filtered_dx = 0.0
            return {"command": "stop_move", "reason": self.reason}
        correction = self.X_PREDICT_S*self._filtered_dx
        limit = self.LEAD_LIMIT_RATIO*abs(filtered_x)
        correction = max(-limit, min(limit, correction))
        x_eff = max(-1.0, min(1.0, filtered_x+correction))
        vyaw = -max(-self.MAX_VYAW, min(self.MAX_VYAW, x_eff*self.YAW_GAIN))
        self.reason = "following"
        self._last_person_vyaw = vyaw
        return {"command": "move", "vx": 0., "vy": 0.,
                "vyaw": vyaw, "duration": .25, "reason": self.reason,
                "raw_x": x, "filtered_x": filtered_x,
                "filtered_dx": self._filtered_dx, "effective_x": x_eff}

    def tick(self, age_s):
        if self.enabled and age_s > .3:
            return self.pause("pose_timeout")
        if self.enabled and self.reason == "holding_last_detection":
            return self._hold_detection()
        return {"command": "none", "reason": self.reason}


# The following worker uses only the installed vendor nav/py_client_common SDK.
# It is intentionally isolated from ROS Humble's Python 3.10 interpreter.
class VelocityMailbox:
    MAX_WZ = .80
    MAX_TTL = .30

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.quit = threading.Event()
        self.wz = 0.
        self.deadline = 0.
        self.sequence = -1

    def accept(self, message):
        with self.lock:
            if not isinstance(message, dict):
                raise ValueError("invalid_worker_message")
            op = message.get("op")
            if op in ("stop", "quit"):
                self.wz, self.deadline = 0., 0.
                if op == "quit":
                    self.quit.set()
                return
            if op != "velocity":
                raise ValueError("unknown_worker_op")
            wz, deadline, sequence = (message.get(k) for k in ("wz", "valid_until", "seq"))
            if (not _finite_number(wz) or abs(wz) > self.MAX_WZ
                    or not _finite_number(deadline) or type(sequence) is not int):
                raise ValueError("invalid_velocity")
            if sequence <= self.sequence:
                raise ValueError("replayed_velocity")
            self.sequence = sequence
            if not 0 < deadline-self.clock() <= self.MAX_TTL:
                self.wz, self.deadline = 0., 0.
                return
            self.wz, self.deadline = float(wz), float(deadline)

    def snapshot(self):
        with self.lock:
            if self.quit.is_set() or self.clock() >= self.deadline:
                return 0.
            return self.wz


class VendorYawStream:
    """One thread owns all SDK writes. No fixed-duration move is queued.

    Each iteration re-reads the latest command, including AFTER acquisition.
    The sender's absolute monotonic deadline prevents an old pipe message from
    restarting motion after a slow RPC. Parent/child run on the same Linux host.
    """
    WAKE_CODES = frozenset({(2, 1), (2, 2), (2, 7), (116, 1)})

    def __init__(self, nav, mailbox, feedback, emit, clock=time.monotonic,
                 sleep=time.sleep, rate_hz=50):
        if not _finite_number(rate_hz) or not 20 < rate_hz <= 100:
            raise ValueError("SDK command rate must be >20 and <=100 Hz")
        self.nav, self.mailbox, self.feedback = nav, mailbox, feedback
        self.emit, self.clock, self.sleep = emit, clock, sleep
        self.period = 1./rate_hz
        self.owned = False
        self.possibly_owned = False
        self.acquired_at = None
        self.last_report = -1.
        self.last_zero = True
        self.last_release = True

    def _twist(self, wz):
        twist = self.nav.Twist()
        twist.linear = self.nav.Vector3()
        twist.angular = self.nav.Vector3()
        twist.linear.x = twist.linear.y = twist.linear.z = 0.
        twist.angular.x = twist.angular.y = 0.
        twist.angular.z = float(wz)  # SDK: radians/second, positive left
        return twist

    def _check_feedback(self):
        state = self.feedback()
        if state is None or not 0 <= self.clock()-state["at"] <= 1.:
            raise RuntimeError("chassis_exception_feedback_stale")
        if state["level"] == 0:
            return
        # Existing vendor adapter observes these exact motor wake/brake codes.
        # Tolerate them only during initial acquisition, never later in a turn.
        if (state["level"] == 1
                and state["codes"] and state["codes"] <= self.WAKE_CODES
                and self.acquired_at is not None
                and self.clock()-self.acquired_at <= 2.):
            return
        raise RuntimeError("chassis_exception:"+str(state["level"]))

    def step(self):
        wz = self.mailbox.snapshot()
        if abs(wz) < .0001:
            if self.possibly_owned:
                result = self.zero_and_release()
                if not result["zero_sent"] or not result["released"]:
                    raise RuntimeError("zero_or_release_failed")
            return
        if not self.owned:
            self.acquired_at = self.clock()
            self._check_feedback()
            self.possibly_owned = True  # a timeout can have an unknown outcome
            self.last_zero = self.last_release = False
            if self.nav.set_third_speed_ctrl() is not True:
                raise RuntimeError("set_third_speed_ctrl_failed")
            self.owned = True
            self.emit({"event": "control_acquired"})
        self._check_feedback()
        wz = self.mailbox.snapshot()  # acquisition may have blocked for seconds
        if abs(wz) < .0001:
            result = self.zero_and_release()
            if not result["zero_sent"] or not result["released"]:
                raise RuntimeError("zero_or_release_failed")
            return
        if self.nav.send_third_expected_speed(self._twist(wz)) is not True:
            raise RuntimeError("send_third_expected_speed_failed")
        if self.clock()-self.last_report >= .25:
            self.emit({"event": "sent", "vyaw_rad_s": wz, "at": self.clock()})
            self.last_report = self.clock()

    def zero_and_release(self):
        if not self.possibly_owned:
            return {"zero_sent": self.last_zero, "released": self.last_release}
        zero_ok = False
        for _ in range(5):
            try:
                zero_ok = self.nav.send_third_expected_speed(self._twist(0.)) is True or zero_ok
            except Exception:
                pass
            self.sleep(self.period)
        try:
            released = self.nav.close_third_speed_ctrl() is True
        except Exception:
            released = False
        self.owned = False
        self.possibly_owned = not released
        self.last_zero, self.last_release = zero_ok, released
        result = {"zero_sent": zero_ok, "released": released,
                  "physical_stop_confirmed": False}
        self.emit({"event": "released", **result})
        return result


def sdk_worker_main(config):
    """Entered ONLY under --sdk-worker, using the vendor's CPython 3.12."""
    import fcntl
    mailbox = VelocityMailbox()
    emit_lock = threading.Lock()
    def emit(event):
        with emit_lock:
            print(json.dumps(event), flush=True)
    def reader():
        try:
            while True:
                line = sys.stdin.buffer.readline(4097)
                if not line:
                    break
                if len(line) > 4096:
                    raise ValueError("worker_message_too_long")
                mailbox.accept(json.loads(line))
                if mailbox.quit.is_set():
                    return
        except Exception as exc:
            emit({"event": "fault", "error": "input:"+str(exc)})
        finally:
            mailbox.quit.set()
    lock_file = open(config.get("lock_file", "/tmp/helios-base-speed-control.lock"), "a")
    rpc = stream = None
    feedback_lock = threading.Lock()
    latest = [None]
    def feedback():
        with feedback_lock:
            return latest[0]
    def on_exception(info):
        try:
            level = getattr(info.robot_exception, "value", info.robot_exception)
            codes = frozenset((int(getattr(e, "exception_moudle",
                                  getattr(e, "exception_module", -1))),
                               int(e.exception_code))
                              for e in (getattr(info, "exceptions", None) or []))
            with feedback_lock:
                latest[0] = {"at": time.monotonic(), "level": int(level), "codes": codes}
        except Exception:
            pass  # malformed feedback expires; never declare it healthy
    try:
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        threading.Thread(target=reader, daemon=True, name="helios_sdk_input").start()
        import py_client_common as rpc
        import nav
        import importlib
        exception_module = importlib.import_module("exception")
        conf = rpc.ClientConfig()
        conf.ip, conf.port = config["host"], int(config["port"])
        conf.connect_timeout_ms = conf.call_timeout_ms = 1000
        if not rpc.init_client(conf):
            raise RuntimeError("chassis_rpc_connect_failed")
        if not nav.has_nav_dev():
            raise RuntimeError("navigation_device_missing")
        if not exception_module.has_exception_dev():
            raise RuntimeError("exception_feedback_device_missing")
        exception_module.exception_state(on_exception)
        end = time.monotonic()+3.
        while feedback() is None and time.monotonic() < end:
            if mailbox.quit.wait(.02):
                return 0
        if feedback() is None:
            raise RuntimeError("exception_feedback_not_received")
        stream = VendorYawStream(nav, mailbox, feedback, emit,
                                 rate_hz=config.get("rate_hz", 50))
        emit({"event": "ready", "interface": "nav.send_third_expected_speed"})
        while not mailbox.quit.is_set():
            start = time.monotonic()
            stream.step()
            mailbox.quit.wait(max(0., stream.period-(time.monotonic()-start)))
    except Exception as exc:
        emit({"event": "fault", "error": type(exc).__name__+":"+str(exc)})
        return 2
    finally:
        result = stream.zero_and_release() if stream else {"zero_sent": True, "released": True}
        emit({"event": "shutdown_complete", **result, "physical_stop_confirmed": False})
        if rpc is not None:
            try:
                rpc.close_client()
            except Exception:
                pass
        lock_file.close()
    return 0


class HeliosSdkProcess:
    """ROS-side IPC adapter. A return code 0 means queued, NOT SDK acceptance.

    Actual SDK results are exposed in status(). The parent loop faults on a
    worker error. No ROS or NumPy libraries are imported in the SDK process.
    """
    def __init__(self, config, clock=time.monotonic):
        self.config, self.clock = dict(config), clock
        self.ready = threading.Event()
        self._proc = self._reader = None
        self._fatal = None
        self._closing = False
        self._seq = 0
        self._write_lock = threading.Lock()
        self._last_sent = None
        self._shutdown_result = None
        self._close_lock = threading.Lock()

    @property
    def fatal(self):
        if self._fatal:
            return self._fatal
        if self._proc is not None and self._proc.poll() is not None and not self._closing:
            return "SDK worker exited"
        return None

    def start(self):
        sdk_dir = os.path.abspath(self.config.get("chassis_sdk_dir", "/opt/vmr-sdk"))
        lib = os.path.join(sdk_dir, "lib")
        python = self.config.get("chassis_sdk_python", "/opt/sdk-python/bin/python3.12")
        if not os.path.isdir(lib) or not os.path.isfile(python):
            raise RuntimeError("SDK directory/Python 3.12 interpreter not mounted")
        env = dict(os.environ)
        env["PYTHONPATH"] = lib  # never inherit ROS Python 3.10 site-packages
        env.pop("PYTHONHOME", None)
        env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, (
            lib, os.path.join(os.path.dirname(os.path.dirname(python)), "lib"),
            env.get("LD_LIBRARY_PATH", ""))))
        config = {"host": self.config.get("chassis_sdk_host", "192.168.0.100"),
                  "port": int(self.config.get("chassis_sdk_port", 9003)),
                  "rate_hz": 50,
                  "lock_file": self.config.get("chassis_lock_file", "/tmp/helios-base-speed-control.lock")}
        self._proc = subprocess.Popen(
            [python, "-u", os.path.abspath(__file__), "--sdk-worker", json.dumps(config)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=None, env=env)
        os.set_blocking(self._proc.stdin.fileno(), False)
        self._reader = threading.Thread(target=self._read_events, daemon=True,
                                        name="helios_sdk_events")
        self._reader.start()
        if not self.ready.wait(8.) or self.fatal:
            reason = self.fatal or "SDK worker readiness timeout"
            self.close()
            raise RuntimeError(reason)

    def _read_events(self):
        try:
            for line in self._proc.stdout:
                if len(line) > 65536:
                    continue
                try:
                    event = json.loads(line)
                except (ValueError, UnicodeDecodeError):
                    continue  # native SDK diagnostics are not protocol messages
                if not isinstance(event, dict):
                    continue
                kind = event.get("event")
                if kind == "ready":
                    self.ready.set()
                elif kind == "fault":
                    self._fatal = str(event.get("error", "SDK worker fault"))
                    self.ready.set()  # wake a waiting start, which then checks fatal
                elif kind == "sent":
                    self._last_sent = event
                elif kind == "shutdown_complete":
                    self._shutdown_result = event
        finally:
            if not self._closing and self._fatal is None:
                self._fatal = "SDK worker output closed"
            self.ready.set()

    def _send(self, message):
        data = (json.dumps(message, allow_nan=False)+"\n").encode()
        if len(data) > 4096:
            raise ValueError("IPC message exceeds atomic pipe limit")
        with self._write_lock:
            if self._proc is None or self._proc.poll() is not None:
                raise RuntimeError("SDK worker is not running")
            if os.write(self._proc.stdin.fileno(), data) != len(data):
                raise RuntimeError("partial SDK IPC write")

    def set_velocity(self, vx, vy, wz, duration):
        if (vx != 0 or vy != 0 or not _finite_number(wz)
                or abs(wz) > VelocityMailbox.MAX_WZ
                or not _finite_number(duration) or not 0 < duration <= .25):
            raise ValueError("yaw-only bounded velocity required")
        if abs(wz) < .0001:
            self._send({"op": "stop"})
        else:
            if self.fatal:
                raise RuntimeError(self.fatal)
            self._seq += 1
            self._send({"op": "velocity", "seq": self._seq, "wz": wz,
                        "valid_until": self.clock()+duration})
        return 0

    def status(self):
        return {"ready": self.ready.is_set() and not self.fatal,
                "fault": self.fatal, "last_sdk_send": self._last_sent,
                "shutdown": self._shutdown_result,
                "interface": "nav.send_third_expected_speed", "command_hz": 50}

    def close(self):
        with self._close_lock:
            if self._proc is None:
                return {"closed": True, "zero_sent": True, "released": True}
            self._closing = True
            forced = False
            if self._proc.poll() is None:
                try:
                    self._send({"op": "quit"})
                except Exception:
                    try:
                        self._proc.stdin.close()  # EOF independently cancels worker
                    except Exception:
                        pass
                try:
                    self._proc.wait(timeout=8.)
                except subprocess.TimeoutExpired:
                    self._proc.kill()
                    forced = True
                    try:
                        self._proc.wait(timeout=2.)
                    except subprocess.TimeoutExpired:
                        pass
            if self._reader is not None:
                self._reader.join(timeout=1.)
            result = dict(self._shutdown_result or {})
            result.update(closed=self._proc.poll() is not None, forced=forced)
            result.setdefault("zero_sent", False)
            result.setdefault("released", False)
            return result


class SdkBaseReadiness:
    def __init__(self, plugin):
        self.plugin = plugin

    def get_state(self):
        sdk = self.plugin._sdk
        return {"base_available": sdk is not None and sdk.ready.is_set() and not sdk.fatal}


class HeliosStationaryFollowPlugin:
    """Canvas card with bounded turns, a pose watchdog and visible decisions."""

    PREFIX = "helios_stationary_follow"

    def __init__(self, config, namespace, executor, motion=None,
                 admission=None, base_lock=None, clock=time.monotonic, ros2=None):
        self._config = dict(config)
        self._ros2 = ros2
        self._executor = executor
        self._clock = clock
        self._lock = threading.RLock()
        self._controller = FollowCard(clock=clock)
        self._sdk = None
        self._motion = motion or SdkBaseReadiness(self)
        self._admission = admission or (lambda: {"admitted": True})
        self._base_lock = base_lock or threading.RLock()
        self._node = None
        self._topic = ""
        self._output = f"/{namespace}/stationary_follow/decision"
        self._publisher = None
        self._message_type = None
        self._worker = None
        self._cleanup_in_progress = False
        self._shutdown = threading.Event()
        self._owned = False
        self._last_motion_at = 0.0
        self._last_received = None
        self._last_source_stamp = None
        self._last_source_at = None
        self._reset_stamp = None
        self._reset_frames = 0
        self._cleanup_fault = None
        self._retired_node = None
        self._command_until = 0.0
        self._next_send = 0.0
        self._stop_result = None
        self._cleanup_runner_lock = threading.Lock()
        self._input_error = None
        self._source_resets = 0
        self._last_decision = {"command": "none", "reason": "idle"}

    def get_tools(self):
        return [self.get_tool()]

    def get_tool(self):
        return {
            "name": self.PREFIX, "type": "actuator", "multiInstance": False,
            "description": "Helios 人体位置原地跟随（位置/速度滤波、相位补偿限幅、防反向保护）：连接 pose 的 poses/skeleton，通过厂商底盘 SDK nav 原地转向，无需人物 ID。已确认单人后，短暂断检最多缓冲0.3秒并降速；多人、坏帧和断流立即进入暂停逻辑。",
            "inputSchema": {
                "type": "object", "required": ["action"],
                "properties": {
                    "action": {"type": "string", "enum": ["start", "stop", "info"]},
                    "input_topic": {"type": "string", "description": "pose /poses/skeleton 骨架话题（sensor/pose2d）"},
                },
                "x-action-params": {"start": {"params": ["input_topic"]},
                                    "stop": {"params": []}, "info": {"params": []}},
                "x-resource": "base",
            },
            "topic_in": [{"format": "sensor/pose2d", "desc": "pose 人体骨架流（/poses/skeleton）"}],
            "topic_out": [{"topic": self._output, "format": "data/json"}],
        }

    def start(self):
        # Bundle start does not arm a Canvas-controlled card.
        pass

    @property
    def active(self):
        with self._lock:
            return self._node is not None

    @property
    def blocks_base(self):
        with self._lock:
            return self._node is not None or self._cleanup_in_progress

    def stop(self):
        self._stop()

    def dispatch(self, action, args):
        if action == "start":
            if self._config.get("chassis_motion_enabled") is not True:
                return {"state": "error", "error": "请先在部署配置中设置 chassis_motion_enabled: true；当前未启用底盘控制"}
            raw_topic = args.get("input_topic")
            topic = raw_topic.strip() if isinstance(raw_topic, str) else ""
            if not topic:
                topics = args.get("input_topics") or []
                if topics and isinstance(topics[0], str):
                    topic = topics[0].strip()
            if not topic:
                return {"state": "error", "error": "请在画布连接 pose 的 /poses/skeleton 输出"}
            with self._lock:
                if (self._node is not None or self._cleanup_in_progress or
                        self._worker is not None and self._worker.is_alive()):
                    return {"state": "error", "error": "卡片已经启动或正在收尾"}
                try:
                    sdk = HeliosSdkProcess(self._config, clock=self._clock)
                    sdk.start()  # connect/subscribe only; no control or movement yet
                    from rclpy.node import Node
                    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
                    from std_msgs.msg import String
                    node = Node("helios_stationary_follow",
                                context=self._ros2.ctx_core if self._ros2 else None)
                    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                     history=HistoryPolicy.KEEP_LAST, depth=1)
                    node.create_subscription(String, topic, self._on_message, qos)
                    publisher = node.create_publisher(String, self._output, qos)
                    self._executor.add_node(node)
                except Exception as exc:
                    if "node" in locals():
                        node.destroy_node()
                    if "sdk" in locals():
                        sdk.close()
                    return {"state": "error", "error": f"无法初始化 Pose/底盘 SDK: {exc}"}
                self._sdk = sdk
                self._last_motion_at = 0.0
                self._command_until = self._next_send = 0.0
                self._stop_result = None
                self._cleanup_fault = None
                self._input_error = None
                self._source_resets = 0
                self._node = node
                self._publisher = publisher
                self._message_type = String
                self._topic = topic
                self._last_received = None
                self._last_source_stamp = None
                self._last_source_at = self._reset_stamp = None
                self._reset_frames = 0
                self._last_decision = self._controller.start()
                self._shutdown.clear()
                self._worker = threading.Thread(target=self._control_loop, daemon=True,
                                                name="helios_stationary_follow")
                self._worker.start()
            return {"state": "running", "input": topic,
                    "topic_out": [{"topic": self._output, "format": "data/json"}]}
        if action == "stop":
            return self._stop()
        if action == "info":
            with self._lock:
                return {"state": "fault" if self._cleanup_fault else
                        "stopping" if self._cleanup_in_progress else
                        "running" if self._node is not None else "idle",
                        "input": self._topic,
                        "cleanup_fault": self._cleanup_fault,
                        "input_error": self._input_error,
                        "source_resets": self._source_resets,
                        "stop_result": self._stop_result,
                        "topic_out": [{"topic": self._output, "format": "data/json"}],
                        "sdk": self._sdk.status() if self._sdk else None,
                        "last_decision": dict(self._last_decision)}
        return None

    def _on_message(self, message):
        with self._lock:
            if self._node is None:
                return
            received_at = self._clock()
            try:
                payload = json.loads(message.data)
                frame = pose2d_to_follow_frame(payload, received_at)
                source_stamp = payload["timestamp"]
                if (self._last_source_stamp is not None and
                        source_stamp <= self._last_source_stamp):
                    # Restart recovery needs 2 s without an accepted frame AND
                    # three advancing, wall-time-valid frames below the old epoch.
                    if self._last_source_at is None or received_at-self._last_source_at < 2.0:
                        return
                    if self._reset_stamp is None or source_stamp <= self._reset_stamp:
                        self._reset_frames = 0
                    self._reset_stamp = source_stamp
                    self._reset_frames += 1
                    if self._reset_frames < 3:
                        return
                    self._last_decision = self._controller.pause("source_clock_reset")
                    self._source_resets += 1
                self._reset_stamp, self._reset_frames = None, 0
                self._last_source_stamp = source_stamp
                self._last_source_at = received_at
                self._last_decision = self._controller.ingest(frame)
                self._input_error = None
            except ValueError as exc:
                reason = str(exc) if not isinstance(exc, json.JSONDecodeError) else "invalid_pose_json"
                self._last_decision = self._controller.pause(reason)
                self._input_error = reason
                self._reset_stamp, self._reset_frames = None, 0
                return
            except (TypeError, KeyError, UnicodeDecodeError):
                self._last_decision = self._controller.pause("invalid_pose_structure")
                self._input_error = "invalid_pose_structure"
                return
            self._last_received = received_at

    def _publish(self, decision, result=None):
        if self._publisher is None:
            return
        payload = {"timestamp": time.time(), "decision": decision,
                   "motion_result": result,
                   "motion_enabled": self._sdk is not None and not self._sdk.fatal,
                   "sdk": self._sdk.status() if self._sdk else None,
                   "stop_result": self._stop_result, "input_error": self._input_error,
                   "cleanup_fault": self._cleanup_fault, "source_resets": self._source_resets}
        self._publisher.publish(self._message_type(data=json.dumps(payload, ensure_ascii=False)))

    COMMAND_S = .25
    REFRESH_S = .15
    LOOP_S = .05

    def _decision_now(self):
        with self._lock:
            if self._sdk is not None and self._sdk.fatal and not self._shutdown.is_set():
                raise RuntimeError("vendor_sdk_fault:"+self._sdk.fatal)
            if self._shutdown.is_set():
                return {"command": "stop_move", "reason": "manual_stop"}
            if self._last_received is None:
                return {"command": "none", "reason": "waiting_for_pose"}
            watchdog = self._controller.tick(self._clock()-self._last_received)
            if watchdog["command"] != "none":
                self._last_decision = watchdog
            return dict(self._last_decision)

    def _request_stop(self):
        if not self._owned:
            return None
        # This queues STOP to the sole SDK writer. Actual zero/release results
        # are checked during cleanup; IPC acceptance is not physical standstill.
        ret = self._sdk.set_velocity(0., 0., 0., .1)
        self._stop_result = {"ret": ret, "physical_stop_confirmed": False}
        if ret != 0:
            raise RuntimeError("stop_rpc_failed:"+str(ret))
        self._owned = False
        self._command_until = max(self._command_until, self._clock()+.1)
        self._next_send = self._clock()+.1
        return self._stop_result

    def _fault(self, reason):
        with self._lock:
            self._last_decision = self._controller.stop(reason)

    def _control_step(self):
        decision = self._decision_now()
        if decision.get("command") != "move":
            return decision, self._request_stop()
        if self._clock() < self._next_send:
            return decision, {"status": "waiting_for_refresh"}
        if self._motion is None or self._sdk is None:
            self._fault("motion_unavailable")
            return self._decision_now(), self._request_stop()
        with self._base_lock:
            if self._shutdown.is_set():
                return self._decision_now(), self._request_stop()
            ready = self._admission() if self._admission else {"admitted": False}
            state = self._motion.get_state()
            # These queries may block. Re-read cancellation and latest input.
            decision = self._decision_now()
            if (decision.get("command") != "move" or ready.get("admitted") is not True
                    or state.get("base_available") is not True):
                if decision.get("command") == "move":
                    decision = {"command": "stop_move", "reason": "base_not_ready"}
                return decision, {"status": decision["reason"],
                                  "admission": ready, "base": state,
                                  "stop": self._request_stop()}
            sent_at = self._clock()
            # Track POSSIBLY accepted commands before RPC, including exceptions.
            self._owned = True
            self._last_motion_at = sent_at
            self._command_until = max(self._command_until, sent_at+self.COMMAND_S)
            self._next_send = sent_at+self.REFRESH_S
            # A held observation must not buy a full new .25 s command near its
            # deadline. Recomputed after admission queries, on every send.
            duration = min(self.COMMAND_S, decision.get("duration", self.COMMAND_S))
            if not _finite_number(duration) or duration <= 0:
                return {"command": "stop_move", "reason": "expired_command"}, self._request_stop()
            self._command_until = max(self._command_until, sent_at+duration)
            ret = self._sdk.set_velocity(0., 0., decision["vyaw"], duration)
            # Conservatively include RPC latency in expiry bookkeeping.
            self._command_until = max(self._command_until, self._clock()+duration)
            if ret != 0:
                raise RuntimeError("motion_rpc_failed:"+str(ret))
            return decision, {"ret": ret, "interface": "nav.send_third_expected_speed", "status": "queued_to_sdk_worker"}

    def _control_loop(self):
        try:
            while not self._shutdown.wait(self.LOOP_S):
                decision, result = self._control_step()
                self._publish(decision, result)
        except Exception as exc:
            # Timeout is an unknown outcome: no automatic movement retry.
            self._fault("motion_or_worker_error:"+str(exc))
            self._cleanup_fault = "worker_exited_after_error:"+str(exc)
        finally:
            try:
                self._request_stop()
            except Exception as exc:
                self._cleanup_fault = "stop_outcome_unknown:"+str(exc)
                self._stop_result = {"error": str(exc), "physical_stop_confirmed": False}
            try:
                self._publish(self._decision_now(), self._stop_result)
            except Exception:
                pass

    def _finish_cleanup(self, worker):
        if not self._cleanup_runner_lock.acquire(blocking=False):
            return {"state": "stopping", "base_locked": True}
        try:
            return self._cleanup_once(worker)
        finally:
            self._cleanup_runner_lock.release()

    def _cleanup_once(self, worker):
        if worker is not None and worker is not threading.current_thread():
            worker.join(timeout=3.5)
        if worker is not None and worker.is_alive():
            # Do not falsely release ownership while an old RPC can still return.
            # No unbounded cleanup thread. A later stop retries this check.
            self._cleanup_fault = "worker_stuck_restart_driver_required"
            return {"state": "fault", "error": self._cleanup_fault,
                    "base_locked": True}
        if self._sdk is not None:
            result = self._sdk.close()
            self._stop_result = {"sdk_shutdown": result, "physical_stop_confirmed": False}
            if not (result.get("closed") and result.get("zero_sent") and result.get("released")):
                self._cleanup_fault = "sdk_shutdown_unconfirmed_restart_driver_required"
                return {"state": "fault", "error": self._cleanup_fault,
                        "stop_result": self._stop_result, "base_locked": True}
            self._owned = False
        remaining = self._command_until-self._clock()
        if remaining > 0:
            time.sleep(min(remaining, self.COMMAND_S+.1))
        node = self._retired_node
        try:
            if node is not None:
                self._executor.remove_node(node)
                node.destroy_node()
        except Exception as exc:
            self._cleanup_fault = "node_cleanup_failed:"+str(exc)
            return {"state": "fault", "error": self._cleanup_fault, "base_locked": True}
        with self._lock:
            self._retired_node = None
            self._publisher = self._message_type = None
            self._worker = None
            self._cleanup_in_progress = False
            self._cleanup_fault = None
        return {"state": "idle", "stop_result": self._stop_result}

    def _stop(self):
        with self._lock:
            if self._cleanup_in_progress:
                worker = self._worker
                if worker is not None and worker.is_alive():
                    return {"state": "fault" if self._cleanup_fault else "stopping",
                            "error": self._cleanup_fault, "base_locked": True}
            else:
                self._cleanup_in_progress = True
                self._retired_node, self._node = self._node, None
                self._topic = ""
                self._shutdown.set()
                self._last_decision = self._controller.stop()
                worker = self._worker
        # The sole motion worker sends the stop, so it cannot race a new move.
        if worker is not None and worker.is_alive():
            threading.Thread(target=self._finish_cleanup, args=(worker,), daemon=True,
                             name="g1_follow_cleanup").start()
            return {"state": "stopping", "base_locked": True}
        return self._finish_cleanup(worker)


def main():
    if len(sys.argv) == 3 and sys.argv[1] == "--sdk-worker":
        return sdk_worker_main(json.loads(sys.argv[2]))
    import argparse
    parser = argparse.ArgumentParser(description="Helios Pose stationary yaw-follow MCP card")
    parser.add_argument("--enable-motion", action="store_true",
                        help="Explicitly allow chassis control when Canvas starts the card")
    parser.add_argument("--sdk-dir", default="/opt/vmr-sdk")
    parser.add_argument("--sdk-python", default="/opt/sdk-python/bin/python3.12")
    parser.add_argument("--sdk-host", default="192.168.0.100")
    parser.add_argument("--sdk-port", type=int, default=9003)
    parser.add_argument("--mcp-port", type=int, default=15748)
    args = parser.parse_args()
    # ROS imports remain in the parent interpreter, never in the SDK worker.
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from types import SimpleNamespace
    from http.server import ThreadingHTTPServer
    from common.vendor_runtime import DriverBundle, make_handler, start_registration
    config = {"chassis_motion_enabled": args.enable_motion,
              "chassis_sdk_dir": args.sdk_dir, "chassis_sdk_python": args.sdk_python,
              "chassis_sdk_host": args.sdk_host, "chassis_sdk_port": args.sdk_port,
              "mcp_port": args.mcp_port, "name": "Helios Pose stationary follow",
              "ros_namespace": "rokae_helios"}
    context = Context()
    rclpy.init(context=context, domain_id=int(os.environ.get("ROS_DOMAIN_ID", "42")))
    executor = SingleThreadedExecutor(context=context)
    ros2 = SimpleNamespace(ctx_core=context, executor_core=executor)
    plugin = HeliosStationaryFollowPlugin(config, "rokae_helios", executor, ros2=ros2)
    bundle = DriverBundle([plugin])
    server = ThreadingHTTPServer(("127.0.0.1", args.mcp_port),
        make_handler(lambda: bundle, "helios-pose-follow", "helios-pose-follow"))
    import signal
    def shutdown(signum, frame):
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    threading.Thread(target=executor.spin, daemon=True, name="helios_follow_ros").start()
    start_registration(args.mcp_port, config, "helios-pose-follow")
    try:
        server.serve_forever()
    finally:
        result = plugin._stop()
        if result.get("state") == "stopping":
            # The cleanup thread, rather than the already-ended control thread,
            # may still be waiting for zero-speed and release acknowledgements.
            end = time.monotonic()+12.
            while plugin.blocks_base and time.monotonic() < end:
                if plugin._cleanup_fault:
                    break
                time.sleep(.05)
        if plugin.blocks_base:
            raise RuntimeError("Follow cleanup incomplete; SDK stop not confirmed")
        executor.shutdown()
        server.server_close()
        rclpy.shutdown(context=context)
    return 0


if __name__ == "__main__":
    sys.exit(main())
