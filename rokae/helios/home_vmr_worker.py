"""CPython 3.12 worker for the VMR charging/navigation SDK."""

from __future__ import annotations

import asyncio
import json
import math
import os
import socket
import sys
import threading
import time
import types
import uuid

from common import logsafe


def _finite(*values):
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
               for v in values)


def _optional_module(name):
    try:
        return __import__(name)
    except Exception:
        return None


def _task_error(result, label):
    """Map an SDK task result to an error string, or None when it succeeded."""
    if result is None or result is True:
        return None
    if result is False:
        return f"{label} rejected"
    if isinstance(result, dict):
        err_code = result.get("err_code")
        err_message = result.get("err_message") or ""
        data = result.get("data")
        plain_result = result.get("result")
    else:
        err_code = getattr(result, "err_code", None)
        err_message = getattr(result, "err_message", "") or ""
        data = getattr(result, "data", None)
        plain_result = getattr(result, "result", None)
    try:
        code = int(err_code) if err_code is not None else 0
    except (TypeError, ValueError):
        code = -1
    if code != 0:
        return f"{label} failed: err_code={code} {err_message}".strip()
    if data is None:
        data = plain_result
    else:
        if isinstance(data, dict):
            plain_result = data.get("result")
        else:
            plain_result = getattr(data, "result", None)
    if plain_result is None:
        return None
    try:
        result_code = int(plain_result)
    except (TypeError, ValueError):
        result_code = -1
    if result_code != 0:
        return f"{label} failed: result={result_code}"
    return None


def _atomic_json(path, payload):
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(payload, fh)
    os.replace(tmp, path)


class _RunLog:
    """Per-run dock log on persistent storage (one JSON object per line).

    /tmp is a tmpfs that is lost on container recreation and the old trace was
    truncated per run, so failed on-robot runs left no evidence.  Each run gets
    its own file in ``trace_dir`` with every speed command, the localization
    pose and the dock features, on one monotonic time base; the newest
    ``keep`` files are kept.
    """

    def __init__(self, trace_dir, kind="dock", keep=40):
        self.fh = None
        self.path = None
        self.t0 = time.monotonic()
        if not trace_dir:
            return
        try:
            os.makedirs(trace_dir, exist_ok=True)
            stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime())
            self.path = os.path.join(trace_dir, f"{kind}-{stamp}.jsonl")
            self.fh = open(self.path, "a", buffering=1)
            old = sorted(f for f in os.listdir(trace_dir) if f.endswith(".jsonl"))
            for f in old[:-keep]:
                try:
                    os.remove(os.path.join(trace_dir, f))
                except OSError:
                    pass
        except OSError:
            self.fh = None

    def write(self, **record):
        if self.fh is None:
            return
        record = {"t": round(time.monotonic() - self.t0, 3), **record}
        try:
            self.fh.write(json.dumps(record, default=str) + "\n")
        except (OSError, ValueError):
            pass

    def close(self):
        if self.fh is not None:
            try:
                self.fh.close()
            except OSError:
                pass
            self.fh = None


def _round_pose(pose):
    if pose is None:
        return None
    return [round(pose[0], 4), round(pose[1], 4), round(math.degrees(pose[2]), 2)]


def _jsonable(value, depth=0):
    if depth > 4:
        return str(value)
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, (list, tuple)):
        return [_jsonable(v, depth + 1) for v in value]
    if isinstance(value, dict):
        return {str(k): _jsonable(v, depth + 1) for k, v in value.items()}
    if hasattr(value, "to_json"):
        try:
            return json.loads(value.to_json())
        except Exception:
            pass
    if hasattr(value, "data"):
        return {"data": _jsonable(value.data, depth + 1),
                "err_code": _jsonable(getattr(value, "err_code", None), depth + 1),
                "err_message": _jsonable(getattr(value, "err_message", None), depth + 1)}
    if hasattr(value, "result"):
        return {"result": _jsonable(value.result, depth + 1)}
    return str(value)


_TRACK_LOCK = threading.Lock()

_VSLOT_OPTS = (
    "max_distance", "fast_speed", "slow_speed", "slow_when_remaining", "align",
    "k_lat", "k_ang", "k_y", "y_ref", "angle_ref", "max_yaw_rate", "align_from_m",
    "max_lateral_speed", "fine_from_m", "coarse_lat_tol_m", "coarse_ang_tol_deg",
    "fine_lat_tol_m", "fine_ang_tol_deg", "lateral_sign", "yaw_sign",
    "max_attempts", "backoff_m", "abort_lat_tol_m", "abort_ang_tol_deg",
    "bad_duration_s", "commit_m", "seat_wait_s", "stall_s",
    "pre_align", "align_timeout_s", "align_hold_s", "align_min_lateral_speed",
    "align_min_yaw_rate", "diverge_lat_m", "diverge_ang_deg", "require_vision",
    "vision_wait_s", "seat_apex_x", "seat_overtravel_m", "cmd_cap_factor",
    "align_lat_tol_m", "align_ang_tol_deg", "decouple", "vision_max_distance",
    "align_response_s", "max_align_shift_m", "settle_s",
    "diverge_grace_s", "align_mode", "step_lateral_sign", "max_align_steps",
    "stall_start_s", "at_seat_m", "step_lat_tol", "step_ang_tol",
    "push_min_m", "push_max_m", "push_speed", "blind_max_m",
)
# Options used by _charge_async only (not passed to _vslot_dock).
_CHARGE_OPTS = ("charge_on_miss", "charge_task_when_docked", "nav_standoff",
                "dock_here_wait_s")
_VSLOT_BOOL = ("align", "pre_align", "require_vision", "decouple")
_VSLOT_STR = ("align_mode",)


def _vslot_kwargs(opts):
    """Whitelist + type-check dock options coming over the JSON channel."""
    out = {}
    for key in _VSLOT_OPTS:
        if key not in (opts or {}):
            continue
        value = opts[key]
        if key in _VSLOT_BOOL:
            out[key] = bool(value)
        elif key in _VSLOT_STR:
            out[key] = str(value)
        elif key == "max_attempts":
            out[key] = int(value)
        elif value is None:
            out[key] = None
        elif _finite(value):
            out[key] = float(value)
    return out


class Worker:
    def __init__(self, host, port, output):
        self.vision_state_path = os.environ.get(
            "HELIOS_DOCK_VISION_PATH", "/tmp/helios-dock-vision.json")
        import localization
        import map_manager
        import py_client_common as rpc
        import nav
        import robot_task

        self.localization = localization
        self.nav = nav
        self.map_manager = map_manager
        self.robot_task = robot_task
        self.rpc = rpc
        self.dock = _optional_module("dock")
        self.charge_point_service = _optional_module("charge_point_service")
        self.obstacle_avoidance = _optional_module("obstacle_avoidance")
        self.laser_2d = _optional_module("laser_2d")
        self.point_cloud = _optional_module("point_cloud")
        self.output = output
        self.write_lock = threading.Lock()
        self.latest = None
        self.latest_lock = threading.Lock()
        self.jobs = {}
        self.jobs_lock = threading.Lock()
        self.sensors = {"point_cloud": None, "obstacle": None,
                        "virtual_obstacle_count": None, "received_at": None}
        self.sensors_lock = threading.Lock()

        config = rpc.ClientConfig()
        config.ip = host
        config.port = int(port)
        config.connect_timeout_ms = 3000
        config.call_timeout_ms = 3000
        # The VMR RPC server can refuse a connection right after a chassis or
        # container restart (seen on-robot as repeated "could not connect"
        # worker crashes).  Retry briefly before failing startup.
        connected = False
        for attempt in range(3):
            try:
                connected = bool(rpc.init_client(config))
            except Exception:
                connected = False
            if connected:
                break
            if attempt < 2:
                time.sleep(1.0)
        if not connected:
            raise RuntimeError("VMR client could not connect")
        required = [
            ("localization", localization, "has_location_dev"),
            ("robot_task", robot_task, "has_robot_task_dev"),
            ("nav", nav, "has_nav_dev"),
            ("map_manager", map_manager, "has_map_manager"),
        ]
        missing = []
        for name, module, check in required:
            probe = getattr(module, check, None)
            try:
                if probe is None or not probe():
                    missing.append(name)
            except Exception:
                missing.append(name)
        if missing:
            raise RuntimeError("VMR required devices unavailable: " + ", ".join(missing))
        localization.loc_state(self._receive_location)
        # IMPORTANT: do NOT subscribe to point_cloud / obstacle_avoidance here.
        # On this VMR SDK those callbacks are delivered from C++ threads; even
        # an O(1) Python callback starves the worker's RPC thread and makes
        # every snapshot time out (reproduced on-robot: 0.3s -> 5s timeout).
        # Perception runs in its own process (dock_vision).

    def capabilities(self):
        """Report optional VMR modules so callers know what docking/avoidance exists."""
        result = {}
        probes = [
            ("dock", self.dock, "has_dock_dev"),
            ("charge_point_service", self.charge_point_service,
             "has_charge_point_service"),
            ("obstacle_avoidance", self.obstacle_avoidance,
             "has_obstacle_avoidance_dev"),
            ("point_cloud", self.point_cloud, "has_point_cloud_dev"),
        ]
        for name, module, check in probes:
            probe = getattr(module, check, None) if module is not None else None
            try:
                result[name] = bool(probe()) if probe else False
            except Exception:
                result[name] = False
        if self.laser_2d is not None:
            try:
                ids = self.laser_2d.get_all_laser2_d_dev()
                result["laser_2d"] = bool(ids) and all(i >= 0 for i in ids)
            except Exception:
                result["laser_2d"] = False
        else:
            result["laser_2d"] = False
        if self.obstacle_avoidance is not None:
            try:
                obs = self.obstacle_avoidance.query_virtual_obstacle()
                items = getattr(obs, "virtual_obstacle_list", None)
                result["virtual_obstacle_count"] = len(items) if items is not None else 0
            except Exception:
                result["virtual_obstacle_count"] = 0
        else:
            result["virtual_obstacle_count"] = 0
        return result

    def _receive_location(self, info):
        try:
            values = (info.x, info.y, info.theta)
            stamp = getattr(info, "timestamp_ns", 0) or 0
            # Hard gate: SDK timestamp must be present and all values finite.
            if not _finite(*values) or not _finite(stamp) or stamp <= 0:
                return
            conf = getattr(info, "confidence", None)
            if not _finite(conf):
                return
            reading = {
                "x": float(info.x),
                "y": float(info.y),
                "yaw": float(info.theta),
                "confidence": _jsonable(getattr(info, "confidence", None)),
                "status": _jsonable(getattr(info, "status", None)),
                "source_stamp_ns": _jsonable(getattr(info, "timestamp_ns", None)),
                "received_at": time.monotonic(),
            }
        except Exception:
            return
        with self.latest_lock:
            self.latest = reading
            hist = getattr(self, "pose_hist", None)
            if hist is None:
                hist = self.pose_hist = []
            hist.append((reading["received_at"], reading["x"], reading["y"],
                         reading["yaw"]))
            if len(hist) > 400:
                del hist[:len(hist) - 400]
            # Same poses keyed by the SDK stamp.  The rear point cloud carries
            # a stamp on the same VMR clock, so a detection is matched to the
            # pose of its capture instant no matter how long the frame queued.
            shist = getattr(self, "pose_hist_sdk", None)
            if shist is None:
                shist = self.pose_hist_sdk = []
            sdk_s = float(stamp) / 1e9
            if not shist or sdk_s > shist[-1][0]:
                shist.append((sdk_s, reading["x"], reading["y"], reading["yaw"]))
            if len(shist) > 400:
                del shist[:len(shist) - 400]

    @staticmethod
    def _interp_pose(hist, t, max_extrapolate_s):
        if not hist or t < hist[0][0]:
            return None
        if t >= hist[-1][0]:
            if t - hist[-1][0] > max_extrapolate_s:
                return None
            return tuple(hist[-1][1:4])
        lo, hi = 0, len(hist) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if hist[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        a, b = hist[lo], hist[hi]
        if b[0] - a[0] > 0.5:          # gap in the pose stream: do not guess
            return None
        w = (t - a[0]) / max(b[0] - a[0], 1e-9)
        dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        return (a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]), a[3] + w * dyaw)

    def _pose_at_sdk(self, sdk_s, max_extrapolate_s=0.15):
        """Localization pose at SDK-clock time ``sdk_s`` (interpolated)."""
        lock = getattr(self, "latest_lock", None)
        if lock is None:
            return None
        with lock:
            hist = list(getattr(self, "pose_hist_sdk", None) or ())
        return self._interp_pose(hist, sdk_s, max_extrapolate_s)

    def _pose_at(self, t, max_extrapolate_s=0.15):
        """Localization pose at monotonic time ``t`` (interpolated)."""
        lock = getattr(self, "latest_lock", None)
        if lock is None:
            return None
        with lock:
            hist = list(getattr(self, "pose_hist", None) or ())
        return self._interp_pose(hist, t, max_extrapolate_s)

    def snapshot(self):
        deadline = time.monotonic() + 2
        while True:
            with self.latest_lock:
                reading = self.latest
            if reading is not None:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError("no fresh VMR localization sample")
            time.sleep(0.02)
        try:
            map_name = self.map_manager.get_current_map_name()
        except Exception as exc:
            raise RuntimeError(f"cannot read current map: {exc}") from exc
        pose = {key: reading[key] for key in ("x", "y", "yaw")}
        return {
            "map_name": map_name,
            "pose": pose,
            "confidence": reading["confidence"],
            "status": reading["status"],
            "source_stamp_ns": reading["source_stamp_ns"],
            "age_ms": round((time.monotonic() - reading["received_at"]) * 1000, 1),
            "capabilities": self.capabilities(),
            "sensors": self._sensor_snapshot(),
            "dock_vision": self._vision_snapshot(),
        }

    def _sensor_snapshot(self):
        with self.sensors_lock:
            sensors = dict(self.sensors)
        now = time.monotonic()
        for key in ("point_cloud", "obstacle"):
            value = sensors.get(key)
            if isinstance(value, dict):
                # Never serialize the opaque SDK frame reference.
                value = dict(value)
                value.pop("_frame", None)
                sensors[key] = value
                if value.get("received_at") is not None:
                    value["age_ms"] = round((now - value["received_at"]) * 1000, 1)
        sensors["received_at"] = (
            round((now - sensors["received_at"]) * 1000, 1)
            if sensors.get("received_at") is not None else None)
        return sensors

    def _emit(self, message):
        line = json.dumps(message, ensure_ascii=False, allow_nan=False) + "\n"
        with self.write_lock:
            self.output.write(line)
            self.output.flush()

    def _set_dock_type(self, value):
        if type(value) is not int or value not in (0, 1, 2):
            raise ValueError("dock_type must be 0, 1 or 2")
        enum = self.robot_task.ChargeDockType(value)
        if self.robot_task.set_charge_docktype(enum) is not True:
            raise RuntimeError("VMR rejected the charge dock type")

    def _configure_avoidance(self, stop_dist, slow_dist):
        """Apply runtime obstacle-avoidance distances before any motion."""
        applied = {}
        # Stopping/slowdown distances are safety controls: an SDK rejection
        # must abort before any motion, never proceed with avoidance disabled.
        if stop_dist is not None:
            if not _finite(stop_dist) or stop_dist < 0.01:
                raise ValueError("stop_dist must be >= 0.01 m")
            if not self.nav.set_stop_dist(float(stop_dist)):
                raise RuntimeError("VMR rejected stop_dist; aborting charge")
            applied["stop_dist"] = True
        if slow_dist is not None:
            if not _finite(slow_dist) or (slow_dist != -1 and slow_dist < 0):
                raise ValueError("slow_dist must be -1 or >= 0")
            if not self.nav.set_slow_dist(float(slow_dist)):
                raise RuntimeError("VMR rejected slow_dist; aborting charge")
            applied["slow_dist"] = True
        return applied

    def charge(self, args):
        if str(args.get("dock_method", "vslot")) != "vslot":
            raise ValueError("dock_method must be 'vslot' (the legacy cloud dock was removed)")
        x, y, theta = args.get("x"), args.get("y"), args.get("theta")
        if not _finite(x, y, theta):
            raise ValueError("charge pose must contain finite x, y and theta")
        dock_type = args.get("dock_type")
        if dock_type is not None:
            self._set_dock_type(dock_type)
        avoidance = self._configure_avoidance(args.get("stop_dist"), args.get("slow_dist"))
        pose = self.robot_task.RobotPose()
        pose.x, pose.y, pose.theta = float(x), float(y), float(theta)
        job_id = uuid.uuid4().hex
        timeout = float(args.get("timeout", 900))
        approach = bool(args.get("approach", True))
        coarse_dock = bool(args.get("coarse_dock", True))
        dock_method = str(args.get("dock_method", "vslot"))
        dock_opts = args.get("dock_opts") or {}
        if not isinstance(dock_opts, dict):
            dock_opts = {}
        navigate = bool(args.get("navigate", True))
        standoff = args.get("nav_standoff", 0.0)
        if not _finite(standoff) or not 0.0 <= float(standoff) <= 1.0:
            raise ValueError("nav_standoff must be between 0 and 1 m")
        if dock_method == "vslot" and coarse_dock and float(standoff) > 0:
            dock_opts = dict(dock_opts, nav_standoff=float(standoff))
        with self.jobs_lock:
            self.jobs[job_id] = {"handle": None, "loop": None,
                                 "cancel": threading.Event(),
                                 "done": threading.Event()}
        threading.Thread(target=self._run_charge,
                         args=(job_id, pose, timeout, approach, avoidance, coarse_dock,
                               dock_method, dock_opts, navigate),
                         name="helios-home-charge", daemon=True).start()
        return {"job_id": job_id, "accepted": True, "avoidance": avoidance,
                "dock_method": dock_method, "navigate": navigate}

    async def _navigate_async(self, job, pose, timeout):
        """Explicit free-space leg: auto-plan a path that avoids obstacles."""
        params = self.nav.NavigateParams()
        params.target_position.x = pose.x
        params.target_position.y = pose.y
        params.target_position.theta = pose.theta
        handle = self.nav.async_NavigateTo(params)
        with self.jobs_lock:
            if job is None:
                handle.cancel()
                raise RuntimeError("charge job disappeared")
            job["handle"] = handle
            job["loop"] = asyncio.get_running_loop()
        if job["cancel"].is_set():
            handle.cancel()
        try:
            result = await asyncio.wait_for(handle.future, timeout)
        except asyncio.TimeoutError:
            handle.cancel()
            raise TimeoutError("free-space approach did not finish within timeout")
        error = _task_error(result, "VMR free-space approach")
        if error:
            raise RuntimeError(error)
        return result

    def _on_dock(self):
        """True when VMR reports charge-arrive (best-effort stop signal)."""
        sensor = getattr(self, "_sensor_module", None)
        if sensor is None:
            try:
                import sensor as sensor_module
                sensor = self._sensor_module = sensor_module
            except Exception:
                return False
        try:
            return bool(sensor.get_charge_arrive())
        except Exception:
            return False

    def _dock_vision_raw(self):
        path = getattr(self, "vision_state_path", "/tmp/helios-dock-vision.json")
        try:
            with open(path, "r") as fh:
                d = json.load(fh)
        except (OSError, ValueError):
            return None
        return d if isinstance(d, dict) else None

    def _fused_dock_features(self, raw):
        """Map-frame fused dock (dock_track) re-projected into the base frame.

        Returns features plus confidence, or None when the track is not
        confident (too few agreeing frames, no pose, held too long).
        """
        with _TRACK_LOCK:
            return self._fused_dock_features_locked(raw)

    def _fused_dock_features_locked(self, raw):
        from .dock_track import DockTracker, base_to_map, map_to_base
        tracker = getattr(self, "_dock_tracker", None)
        if tracker is None:
            tracker = self._dock_tracker = DockTracker()
        for det in (raw or {}).get("dets") or ():
            try:
                t = float(det["t"])
                ax, ay, bis = float(det["ax"]), float(det["ay"]), float(det["bis"])
            except (KeyError, TypeError, ValueError):
                continue
            # Tracker time = when the detection reached us (``rx``): the dock
            # is static in the map, so a frame that queued in the SDK is still
            # valid evidence; hold/expiry must not count its queue delay
            # (on-robot the delay grows past the 3 s hold).  The pose is
            # matched by the SDK capture stamp (same clock as pose stamps).
            rx = det.get("rx")
            t_track = float(rx) if _finite(rx) else t
            ns = det.get("ns")
            min_sdk = getattr(self, "_fuse_min_sdk", None)
            if min_sdk is not None and (not (_finite(ns) and ns)
                                        or float(ns) / 1e9 < min_sdk):
                continue
            if _finite(ns) and ns:
                pose = self._pose_at_sdk(float(ns) / 1e9)
            else:
                pose = self._pose_at(t)
            if t_track <= tracker.last_mono or not _finite(t_track, ax, ay, bis):
                continue
            if pose is None:
                continue
            tracker.add(t_track, *base_to_map(pose, ax, ay, bis))
        now = time.monotonic()
        est = tracker.estimate(now)
        self._log_fusion(raw, tracker, est, now)
        if est is None:
            return None
        cur = self._odom_pose()
        if cur is None:
            return None
        ax, ay, bis = map_to_base(cur, est["x"], est["y"], est["phi"])
        return {"apex_x": ax, "apex_y": ay, "bis": bis, "fused": True,
                "n": est["n"], "std_m": est["std_m"], "age_s": est["age_s"]}

    def _log_fusion(self, raw, tracker, est, now):
        """During a dock run, log what the fusion saw (~5 Hz): newest raw
        detection with its stamps and pose match, tracker state and why the
        estimate is missing.  Used to quantify stamp/pose misalignment while
        the base moves (on-robot the fused fit dropped out while reversing)."""
        runlog = getattr(self, "_runlog", None)
        if runlog is None or now - getattr(self, "_fusion_logged", 0.0) < 0.2:
            return
        self._fusion_logged = now
        dets = (raw or {}).get("dets") or []
        last = dets[-1] if dets else None
        rec = {"ev": "fusion", "n_raw": len(dets), "n_track": len(tracker.dets),
               "rejected": len(tracker.rejected), "resets": tracker.resets,
               "lag_s": (raw or {}).get("lag_s"), "stale": (raw or {}).get("stale"),
               "est": None if est is None else [round(est["x"], 4), round(est["y"], 4),
                                                round(math.degrees(est["phi"]), 2),
                                                est["n"], round(est["std_m"], 4),
                                                round(est["age_s"], 2)]}
        if last is not None:
            ns = last.get("ns")
            pose = self._pose_at_sdk(float(ns) / 1e9) if _finite(ns) and ns else None
            rec["last"] = {"ax": last.get("ax"), "ay": last.get("ay"), "bis": last.get("bis"),
                           "rx_age": None if not _finite(last.get("rx")) else
                           round(now - float(last["rx"]), 3),
                           "pose": _round_pose(pose)}
            if pose is not None:
                from .dock_track import base_to_map
                mx, my, phi = base_to_map(pose, float(last["ax"]), float(last["ay"]),
                                          float(last["bis"]))
                rec["last"]["map"] = [round(mx, 4), round(my, 4),
                                      round(math.degrees(phi), 2)]
            lock = getattr(self, "latest_lock", None)
            if lock is not None:
                with lock:
                    sh = list(getattr(self, "pose_hist_sdk", None) or ())[-1:]
                if sh and _finite(ns) and ns:
                    rec["last"]["pose_lead_s"] = round(sh[-1][0] - float(ns) / 1e9, 3)
        runlog.write(**rec)

    def _dock_vision_features(self, max_age_s=0.4):
        """Dock features for the controller: fused track first, then direct.

        The map-frame fused track (many frames, no motion lag, held through
        short occlusions, immune to pushes) is preferred.  If it is not
        confident, fall back to the direct stable 5-frame fit.
        """
        raw = self._dock_vision_raw()
        if getattr(self, "fuse_dock", True):
            try:
                fused = self._fused_dock_features(raw)
            except Exception:
                fused = None
            if fused is not None:
                return {k: fused[k] for k in ("apex_x", "apex_y", "bis", "age_s")}
        return self._direct_dock_features(raw, max_age_s)

    def _direct_dock_features(self, d, max_age_s=0.4, max_lag_s=0.5):
        """Read latest V-guide fit from the standalone vision process.

        Returns {'apex_x', 'apex_y', 'bis'} or None if stale/missing/unstable.
        The file is written atomically by dock_vision, so a read is a snapshot.
        Only geometry-validated, temporally consistent output is returned
        (``stable``); the controller never steers on a doubtful detection.
        """
        if d is None or d.get("stale") or d.get("error"):
            return None
        if "stable" in d and not d.get("stable"):
            return None
        lag = d.get("lag_s")
        if _finite(lag) and float(lag) > max_lag_s:
            # Base-frame values from a queued frame describe where the dock
            # WAS relative to the base; only the map-frame track may use them.
            return None
        ts = d.get("ts")
        if not _finite(ts) or (time.monotonic() - float(ts)) > max_age_s:
            return None
        ax, ay, bis = d.get("apex_x"), d.get("apex_y"), d.get("bis")
        if not (_finite(ax) and _finite(ay) and _finite(bis)):
            return None
        return {"apex_x": float(ax), "apex_y": float(ay), "bis": float(bis)}

    def _vision_snapshot(self):
        """Compact read-only view of the dock perception for status/calibration."""
        d = self._dock_vision_raw()
        if d is None:
            return {"available": False}
        out = {k: d.get(k) for k in ("apex_x", "apex_y", "bis", "inc", "stable",
                                     "valid_frames", "y_spread", "bis_spread",
                                     "frame_valid", "reject", "count", "stale",
                                     "error")
               if k in d}
        ts = d.get("ts")
        if _finite(ts):
            out["age_ms"] = round((time.monotonic() - float(ts)) * 1000, 1)
        out["available"] = not d.get("error")
        try:
            self._fused_dock_features(d)      # keep the track fed for status
        except Exception:
            pass
        tracker = getattr(self, "_dock_tracker", None)
        if tracker is not None:
            with _TRACK_LOCK:
                est = tracker.estimate(time.monotonic())
            out["fused"] = None if est is None else {
                "n": est["n"], "std_mm": round(est["std_m"] * 1000, 1),
                "age_s": round(est["age_s"], 2), "resets": tracker.resets}
        return out

    def _odom_pose(self, max_age_s=0.3):
        """Latest VMR localization pose (map frame) if fresh, else None."""
        lock = getattr(self, "latest_lock", None)
        if lock is None:
            return None
        with lock:
            reading = getattr(self, "latest", None)
        if not reading:
            return None
        if time.monotonic() - reading.get("received_at", 0) > max_age_s:
            return None
        return reading["x"], reading["y"], reading["yaw"]

    async def _vslot_dock(self, job, timeout, max_distance=0.6,
                          fast_speed=0.15, slow_speed=0.05,
                          slow_when_remaining=0.2, tick=0.05,
                          align=True, k_lat=0.0, k_ang=0.02, k_y=0.8,
                          y_ref=-0.0388, angle_ref=92.1,
                          max_yaw_rate=0.20, align_from_m=0.50,
                          max_lateral_speed=0.05, fine_from_m=0.15,
                          coarse_lat_tol_m=0.015, coarse_ang_tol_deg=1.5,
                          fine_lat_tol_m=0.008, fine_ang_tol_deg=0.8,
                          lateral_sign=1.0, yaw_sign=1.0,
                          max_attempts=3, backoff_m=0.20,
                          abort_lat_tol_m=0.03, abort_ang_tol_deg=3.0,
                          bad_duration_s=0.5, commit_m=0.06,
                          seat_wait_s=1.5, stall_s=2.0, stall_min_progress_m=0.01,
                          pre_align=True, align_timeout_s=60.0, align_hold_s=0.3,
                          align_min_lateral_speed=0.01, align_min_yaw_rate=0.02,
                          diverge_lat_m=0.015, diverge_ang_deg=3.0,
                          require_vision=False, vision_wait_s=1.5,
                          seat_apex_x=None, seat_overtravel_m=0.015,
                          odom_disagree_m=0.10, cmd_cap_factor=1.5,
                          align_lat_tol_m=0.008, align_ang_tol_deg=1.0,
                          decouple=True, vision_max_distance=1.5,
                          align_response_s=3.0, max_align_shift_m=0.6,
                          settle_s=2.5, settle_still_m=0.004, diverge_grace_s=1.5,
                          align_mode="step", step_lateral_sign=1.0, max_align_steps=8,
                          stall_start_s=3.0, at_seat_m=0.03,
                          step_lat_tol=0.015, step_ang_tol=1.5,
                          push_min_m=0.012, push_max_m=0.035, push_speed=0.03,
                          blind_max_m=0.35):
        """Final-metre dock into the V block: align, insert, seat, retry.

        Position is tracked ABSOLUTELY along the docking axis for the whole
        manoeuvre (all attempts), as ``s`` = net reverse progress from where
        the dock started.  The safety cap ``max_distance`` bounds ``s``, so
        backing off and retrying can never buy extra reverse distance, and the
        slow tier / alignment window are positions, not per-attempt budgets.
        ``s`` comes from VMR localization when it is fresh and agrees with
        the commanded motion; otherwise from integrated commands.  Each insert
        segment is additionally bounded by its own commanded distance, so a
        frozen or jumping pose can never extend the cap.  If ``seat_apex_x``
        (the apex_x read while seated) is configured, the measured range to
        the block also governs speed and hard-stops overtravel.

        Per attempt:
          1. approach: straight reverse until inside ``align_from_m``;
          2. align (omni, x=0): strafe + rotate until the fit is within the
             coarse tolerance for ``align_hold_s`` -- the base is put on the
             axis BEFORE it enters the guide instead of being dragged in;
             if the error grows the sign is wrong: stop, never retry;
          3. insert: slow reverse with 3-DOF servo; a sustained deviation
             beyond abort tolerance (outside the last ``commit_m``) or a
             stall (person/obstacle, base not moving) ends the attempt;
          4. seat: at the cap, wait ``seat_wait_s`` for charge_arrive before
             calling it a miss (slow contact signal must not cause re-ramming);
          5. miss: drive straight out ``backoff_m`` and start again.
        Live charge_arrive stops the base the instant contacts close; cancel
        and the deadline are checked every tick; zero speed is commanded and
        CONFIRMED before SDK control is released.  ``docked`` in the result is
        the only success signal; ``state`` is "docked" or "not_docked".
        """
        nav = self.nav
        if nav is None or not getattr(nav, "has_nav_dev", lambda: True)():
            return {"state": "skipped", "reason": "nav device unavailable"}
        bound = _task_error(await nav.async_set_third_speed_ctrl(),
                            "VMR speed-control bind")
        if bound:
            return {"state": "skipped", "reason": bound}

        started = time.monotonic()
        deadline = started + max(0.1, float(timeout))
        stop_confirmed = False
        release_confirmed = False
        align_trace = []
        runlog = _RunLog(os.environ.get("HELIOS_DOCK_TRACE_DIR"))
        self._runlog = runlog
        runlog.write(ev="start", max_distance=max_distance, align=align,
                     seat_apex_x=seat_apex_x, y_ref=y_ref, angle_ref=angle_ref,
                     pose=_round_pose(self._odom_pose()))
        trace_path = str(getattr(self, "vision_state_path",
                                 "/tmp/helios-dock-vision.json")) + ".trace"
        if align:
            try:
                open(trace_path, "w").close()
            except OSError:
                pass
        try:
            os.remove(trace_path + ".last")
        except OSError:
            pass

        # Sanity-clamp safety params.
        max_distance = max(0.05, min(float(max_distance), 1.0))
        fast_speed = min(abs(float(fast_speed)), 0.3)
        slow_speed = min(abs(float(slow_speed)), fast_speed or 0.3)
        tick = max(0.01, float(tick))
        align_from_m = abs(float(align_from_m))
        fine_from_m = abs(float(fine_from_m))
        max_lateral_speed = min(abs(float(max_lateral_speed)), 0.1)
        max_yaw_rate = min(abs(float(max_yaw_rate)), 0.5)
        lateral_sign = -1.0 if float(lateral_sign) < 0 else 1.0
        yaw_sign = -1.0 if float(yaw_sign) < 0 else 1.0
        max_attempts = max(1, min(int(max_attempts), 5))
        backoff_m = max(0.0, min(float(backoff_m), 0.4))
        commit_m = max(0.0, float(commit_m))
        cmd_cap_factor = max(1.0, min(float(cmd_cap_factor), 2.0))
        seat_apex_x = float(seat_apex_x) if _finite(seat_apex_x) else None
        vision_max_distance = (max(max_distance, min(float(vision_max_distance), 1.5))
                               if _finite(vision_max_distance) else max_distance)
        # Vision decides how far to reverse only when the seated range is
        # calibrated and vision is on; otherwise the blind cap applies.
        vision_range = bool(align and seat_apex_x is not None)
        blind_max_m = max(0.05, float(blind_max_m))
        fresh_det_s = 0.4   # same freshness as the direct fit (max_age_s)
        # A still base may legitimately report a bit-identical pose until the
        # chassis starts (up to ~2 s): only call the pose frozen after the
        # stall detector would have fired.
        # Bit-identical poses for up to 3.7 s were logged on a still base that
        # had been commanded to move (chassis dead time); a frozen pose is
        # bounded by the commanded distance instead, so it cannot run away.
        frozen_cmd_m = 0.32
        step_capable = all(hasattr(nav, n) for n in (
            "async_moveRelative", "async_RotateInPlace", "MoveRelativeInfo"))

        # ---- absolute position along the docking axis --------------------
        track = {"s_cmd": 0.0, "vx_rev": 0.0, "last": time.monotonic(),
                 "odom0": self._odom_pose(), "odom_ok": None, "s": 0.0,
                 "odom_last": None, "odom_changed": time.monotonic(),
                 "s_goal": None, "s_fix": None, "ph": "approach", "f": None}
        track["odom_ok"] = track["odom0"] is not None

        def s_odom():
            o0 = track["odom0"]
            if o0 is None or not track["odom_ok"]:
                return None
            cur = self._odom_pose()
            if cur is None:
                return None
            now = time.monotonic()
            if cur != track["odom_last"]:
                track["odom_last"], track["odom_changed"] = cur, now
                track["cmd_at_change"] = track["s_cmd"]
            elif track["vx_rev"] != 0.0 and (
                    abs(track["s_cmd"] - track.get("cmd_at_change", 0.0)) > frozen_cmd_m):
                # Bit-identical pose while more than ``frozen_cmd_m`` of
                # reverse was commanded: the localization is frozen, not the
                # base.  Stop trusting it.  (A time rule misfired on the
                # robot: the chassis may sit still for 3 s after a command
                # while the pose stream is alive, which then cut a dock short
                # on the commanded bound.)
                track["odom_ok"] = False
                return None
            dx, dy = cur[0] - o0[0], cur[1] - o0[1]
            # Reverse = along -heading at start.
            return -(dx * math.cos(o0[2]) + dy * math.sin(o0[2]))

        def update_position():
            now = time.monotonic()
            # The last command was held from its send time until now.
            track["s_cmd"] += track["vx_rev"] * max(0.0, now - track["last"])
            track["last"] = now
            so = s_odom()
            # Localization claiming MORE progress toward the post than was
            # commanded is a jump, not motion: stop trusting it.  Claiming
            # less is normal lag or a stall; the commanded bound covers it.
            if so is not None and so - track["s_cmd"] > odom_disagree_m:
                track["odom_ok"] = False
                so = None
            track["s"] = so if so is not None else track["s_cmd"]
            return track["s"]

        async def send(x=0.0, y=0.0, z=0.0):
            update_position()
            twist = nav.Twist()
            twist.linear.x = float(x)
            twist.linear.y = float(y)
            twist.angular.z = float(z)
            err = _task_error(await nav.async_send_third_expected_speed(twist),
                              "VMR speed command")
            track["vx_rev"] = -float(x) if not err else 0.0
            track["last"] = time.monotonic()
            runlog.write(ev="cmd", ph=track["ph"], x=round(float(x), 4),
                         y=round(float(y), 4), z=round(float(z), 4),
                         ok=err is None, pose=_round_pose(self._odom_pose()),
                         s=round(track["s"], 4), s_cmd=round(track["s_cmd"], 4),
                         f=track["f"])
            return err is None

        async def settle(reason):
            """Command zero and wait until the base is actually still.

            On-robot the chassis kept reversing ~0.12 m for up to ~1 s after
            the command switched from reverse to the stationary alignment, so
            alignment started from a moving base and its first errors were
            meaningless.  Returns the time it took and the drift, logged.
            """
            prev_ph = track["ph"]
            track["ph"] = "settle"
            t_start = time.monotonic()
            p_start = self._odom_pose()
            ref, ref_t = p_start, t_start
            still = False
            while time.monotonic() - t_start < settle_s:
                if job["cancel"].is_set() or time.monotonic() >= deadline:
                    break
                if not await send():
                    break
                await asyncio.sleep(tick)
                cur = self._odom_pose()
                now = time.monotonic()
                if cur is None or ref is None:
                    ref, ref_t = cur, now
                    continue
                moved = (math.hypot(cur[0] - ref[0], cur[1] - ref[1]) > settle_still_m
                         or abs(math.atan2(math.sin(cur[2] - ref[2]),
                                           math.cos(cur[2] - ref[2]))) > math.radians(0.3))
                if moved:
                    ref, ref_t = cur, now
                elif now - ref_t >= 0.3:
                    still = True
                    break
            p_end = self._odom_pose()
            drift = None
            if p_start is not None and p_end is not None:
                drift = round(math.hypot(p_end[0] - p_start[0], p_end[1] - p_start[1]), 4)
            update_position()
            runlog.write(ev="settle", reason=reason, still=still,
                         took_s=round(time.monotonic() - t_start, 3), drift_m=drift,
                         pose=_round_pose(p_end))
            track["ph"] = prev_ph
            return still

        def errors(feats):
            """(lateral, heading) errors, decoupled for an omni base.

            The raw vertex offset apex_y - y_ref mixes heading into lateral:
            a pure 1 deg rotation moves the vertex ~1.3 cm sideways at 0.75 m,
            so a lateral servo on it fights the heading servo and settles
            off-axis.  Use instead the signed distance of the base origin from
            the dock axis (line through the vertex along the dock direction),
            which is zero for any heading when the base is on the axis.
            """
            e_ang = feats["bis"] - angle_ref
            a = math.radians(e_ang)
            dy = feats["apex_y"] - y_ref
            if decouple and _finite(feats.get("apex_x")):
                e_lat = -feats["apex_x"] * math.sin(a) + dy * math.cos(a)
            else:
                e_lat = dy
            return e_lat, e_ang

        last_trace = [0.0]

        def trace(phase, feats, e_lat, e_ang, y, z, remaining, attempt):
            now = time.monotonic()
            track["ph"] = phase
            if feats is not None:
                track["f"] = [round(feats["apex_x"], 4), round(feats["apex_y"], 4),
                              round(feats["bis"], 2), round(e_lat, 4), round(e_ang, 2)]
            if feats is None or now - last_trace[0] < 0.2:   # ~5 Hz
                return
            last_trace[0] = now
            sample = {"at": attempt, "ph": phase,
                      "ay": round(feats["apex_y"], 3), "ax": round(feats["apex_x"], 3),
                      "bis": round(feats["bis"], 1),
                      "e_lat": round(e_lat, 3), "e_ang": round(e_ang, 1),
                      "y": round(y, 3), "z": round(z, 3),
                      "s": round(track["s"], 3), "rem": round(remaining, 3)}
            align_trace.append(sample)
            try:
                with open(trace_path, "a") as tf:
                    tf.write(json.dumps(sample) + "\n")
            except (OSError, ValueError):
                pass

        def trace_blind(remaining, attempt):
            """Record WHY vision was not used (the first on-robot failure
            left no trace at all because only usable frames were logged)."""
            now = time.monotonic()
            track["ph"], track["f"] = "blind", None
            if now - last_trace[0] < 0.2:
                return
            last_trace[0] = now
            raw = self._dock_vision_raw() or {}
            sample = {"at": attempt, "ph": "blind",
                      "stable": raw.get("stable"), "stale": raw.get("stale"),
                      "reject": raw.get("reject"), "vf": raw.get("valid_frames"),
                      "y_mad": raw.get("y_mad"), "ay": raw.get("apex_y"),
                      "err": raw.get("error"),
                      "s": round(track["s"], 3), "rem": round(remaining, 3)}
            align_trace.append(sample)
            try:
                with open(trace_path, "a") as tf:
                    tf.write(json.dumps(sample) + "\n")
            except (OSError, ValueError):
                pass

        def remaining_now(feats):
            """Distance still allowed toward the post (hard cap), and the
            distance used for speed/alignment decisions.

            Bounded by BOTH the measured position and the net commanded
            reverse (reverse minus back-off) over the whole manoeuvre, so
            neither a frozen/jumping pose nor a retry can extend the cap.
            """
            # The chassis does not execute the full commanded reverse speed
            # near the dock (its own obstacle slow-down treats the pile as an
            # obstacle): on-robot the base moved 0.23 m for 0.46 m commanded,
            # so a 1:1 command bound stopped it ~30 cm short.  Localization is
            # the primary measure; the command bound only catches a frozen or
            # lost pose, scaled by ``cmd_cap_factor``.
            limit = travel_limit()
            if track["odom_ok"]:
                cmd_cap = limit * cmd_cap_factor
            else:
                cmd_cap = limit + 0.03
            rem = min(limit - track["s"], cmd_cap - track["s_cmd"])
            gov = rem
            if seat_apex_x is not None and feats is not None:
                vis = seat_apex_x - feats["apex_x"]
                gov = min(gov, max(vis, 0.0))
                if vis < -abs(seat_overtravel_m):
                    rem = min(rem, 0.0)
            elif track["s_goal"] is not None:
                # Block occluded in the last centimetres: keep the measured
                # seat position, now tracked by odometry/commands.
                gov = min(gov, max(track["s_goal"] - track["s"], 0.0))
            return rem, gov

        def update_goal(feats):
            """Where the seat is along the docking axis, from vision.

            ``s_goal`` = current position + measured range to the seat.  A
            dock moved away by hand needs MORE reverse than the blind
            ``max_distance``; one moved closer needs less.  The vision cap
            ``vision_max_distance`` bounds it absolutely.
            """
            if not vision_range or feats is None:
                return
            track["s_goal"] = track["s"] + (seat_apex_x - feats["apex_x"])
            # The blind cap counts from the last FRESH detection: a fused
            # track held through an occlusion (up to hold_s) is not "seen".
            age = feats.get("age_s")
            if age is None or age <= fresh_det_s or track["s_fix"] is None:
                # A held (stale) estimate as the very first reading still
                # anchors the blind cap here, so travel_limit() never sees None.
                track["s_fix"] = track["s"]

        def travel_limit():
            if vision_range and track["s_goal"] is not None:
                # Past the last live fit only ``blind_max_m`` more: a stale
                # range can never buy the full vision cap without vision.
                return max(0.0, min(track["s_goal"] + abs(seat_overtravel_m),
                                    vision_max_distance, track["s_fix"] + blind_max_m))
            return max_distance

        def stop_reason():
            if job["cancel"].is_set():
                return "cancelled"
            if time.monotonic() >= deadline:
                return "timeout"
            return None

        docked = False
        reason = "not_docked"
        attempts = 0
        history = []
        fatal = False

        try:
            for attempts in range(1, max_attempts + 1):
                outcome = None
                aligned_once = not (align and pre_align)
                vision_missing_since = None
                bad_since = None
                stall_ref = None        # (time, s) for stall detection
                hyst = {"lat": False, "ang": False}
                settled = False
                degraded = False

                # ---------------- approach / align / insert ---------------
                while True:
                    r = stop_reason()
                    if r:
                        outcome, fatal = r, True
                        break
                    if self._on_dock():
                        outcome, docked = "on_dock", True
                        break
                    update_position()
                    feats = self._dock_vision_features() if align else None
                    update_goal(feats)
                    rem, gov = remaining_now(feats)
                    if rem <= 0:
                        outcome = "seat_check"
                        break
                    in_window = gov <= align_from_m

                    if align and in_window and feats is None:
                        trace_blind(gov, attempts)
                        if vision_missing_since is None:
                            vision_missing_since = time.monotonic()
                        waited = time.monotonic() - vision_missing_since
                        if require_vision or not (aligned_once or degraded):
                            # Do not enter the guide blind: hold and wait for a
                            # stable fit; give up the attempt if it never comes.
                            if waited >= vision_wait_s:
                                if require_vision:
                                    outcome, fatal = "vision_unavailable", True
                                    break
                                # Degrade to the mechanical guide, but still
                                # align if the block is recognised later
                                # (on-robot the fit came back 2 s later and
                                # the base entered the guide 8 cm off-axis).
                                degraded = True
                            else:
                                stall_ref = None
                                if not await send():
                                    outcome, fatal = "speed_command_rejected", True
                                    break
                                await asyncio.sleep(tick)
                                continue
                    else:
                        vision_missing_since = None

                    # ---- stationary alignment before entering the guide ----
                    if align and in_window and feats is not None and not aligned_once:
                        if not settled:
                            # Stop for real first, then re-read the fit: the
                            # base may coast several cm after the reverse.
                            settled = True
                            stall_ref = None
                            await settle("pre_align")
                            continue
                        if align_mode == "step" and step_capable:
                            res = await self._vslot_step_align(
                                job, deadline, send, settle, errors, trace, attempts,
                                gov, runlog, track,
                                lat_tol=step_lat_tol, ang_tol=step_ang_tol,
                                timeout_s=align_timeout_s, max_steps=max_align_steps,
                                max_shift=max_align_shift_m,
                                lateral_sign=step_lateral_sign, yaw_sign=yaw_sign,
                                vision_wait_s=vision_wait_s,
                                accept_lat=abort_lat_tol_m, accept_ang=abort_ang_tol_deg)
                        else:
                            res = await self._vslot_align_phase(
                                job, deadline, send, errors, trace, attempts, gov,
                                k_lat=k_lat, k_ang=k_ang, k_y=k_y,
                                lateral_sign=lateral_sign, yaw_sign=yaw_sign,
                                max_lateral_speed=max_lateral_speed,
                                max_yaw_rate=max_yaw_rate,
                                lat_tol=(coarse_lat_tol_m if align_lat_tol_m is None
                                         else abs(float(align_lat_tol_m))),
                                ang_tol=(coarse_ang_tol_deg if align_ang_tol_deg is None
                                         else abs(float(align_ang_tol_deg))),
                                timeout_s=align_timeout_s, hold_s=align_hold_s,
                                min_lat=align_min_lateral_speed,
                                min_yaw=align_min_yaw_rate,
                                diverge_lat=diverge_lat_m, diverge_ang=diverge_ang_deg,
                                tick=tick, vision_wait_s=vision_wait_s,
                                response_s=align_response_s,
                                max_shift=max_align_shift_m,
                                diverge_grace_s=diverge_grace_s)
                        if res == "aligned":
                            aligned_once = True
                            bad_since = None
                            stall_ref = None
                            continue
                        if res in ("cancelled", "timeout", "speed_command_rejected",
                                   "align_diverging", "on_dock", "align_no_response",
                                   "align_too_far", "align_step_failed"):
                            outcome = res
                            docked = res == "on_dock"
                            fatal = res != "on_dock"
                            break
                        outcome = res            # align_timeout -> retry
                        break

                    # ---- reverse (approach or insert with servo) ----
                    speed = slow_speed if gov <= slow_when_remaining else fast_speed
                    step = min(speed, rem / tick)
                    y = z = 0.0
                    if not (align and in_window and feats is not None):
                        track["ph"] = "approach"
                        if feats is not None:
                            el, ea = errors(feats)
                            track["f"] = [round(feats["apex_x"], 4), round(feats["apex_y"], 4),
                                          round(feats["bis"], 2), round(el, 4), round(ea, 2)]
                    if align and in_window and feats is not None:
                        e_lat, e_ang = errors(feats)
                        fine = gov <= fine_from_m
                        lat_tol = fine_lat_tol_m if fine else coarse_lat_tol_m
                        ang_tol = fine_ang_tol_deg if fine else coarse_ang_tol_deg
                        # Deadzone with hysteresis: start correcting outside
                        # the tolerance, keep going until well inside it, so a
                        # smooth (fused) estimate does not park at the edge.
                        if abs(e_lat) > lat_tol:
                            hyst["lat"] = True
                        elif abs(e_lat) < lat_tol * 0.4:
                            hyst["lat"] = False
                        if abs(e_ang) > ang_tol:
                            hyst["ang"] = True
                        elif abs(e_ang) < ang_tol * 0.4:
                            hyst["ang"] = False
                        if hyst["lat"] or hyst["ang"]:
                            z = yaw_sign * max(-max_yaw_rate, min(
                                max_yaw_rate, -k_lat * e_lat + k_ang * e_ang))
                        if hyst["lat"]:
                            y = lateral_sign * max(-max_lateral_speed, min(
                                max_lateral_speed, k_y * e_lat))
                        trace("insert", feats, e_lat, e_ang, y, z, gov, attempts)
                        # Sustained gross deviation before the commit zone:
                        # this attempt will not seat cleanly -> back out.
                        bad = abs(e_lat) > abort_lat_tol_m or abs(e_ang) > abort_ang_tol_deg
                        now = time.monotonic()
                        if bad and gov > commit_m:
                            bad_since = bad_since or now
                            if now - bad_since >= bad_duration_s:
                                outcome = "misaligned"
                                break
                        else:
                            bad_since = None

                    # Stall: commanding reverse but the pose does not move
                    # (person/obstacle behind, chassis obstacle stop).
                    if track["odom_ok"] and step > 0:
                        # From standstill the chassis needs up to ~2 s before
                        # it moves at all (chassis probe), so the first
                        # window of a reverse segment gets ``stall_start_s``.
                        now = time.monotonic()
                        if stall_ref is None:
                            stall_ref = (now, track["s"], True)
                        elif track["s"] - stall_ref[1] >= stall_min_progress_m:
                            stall_ref = (now, track["s"], False)
                        elif now - stall_ref[0] >= (stall_s + stall_start_s
                                                    if stall_ref[2] else stall_s):
                            outcome = "seat_check" if gov <= commit_m else "stalled"
                            break
                    else:
                        stall_ref = None

                    if not await send(-step, y, z):
                        outcome, fatal = "speed_command_rejected", True
                        break
                    await asyncio.sleep(tick)

                # ---------------- seat check ------------------------------
                if outcome == "seat_check" and not docked:
                    if not await send():
                        outcome, fatal = "speed_command_rejected", True
                    else:
                        wait_until = min(deadline, time.monotonic() + max(0.0, seat_wait_s))
                        outcome = "cap_reached"
                        while time.monotonic() < wait_until:
                            r = stop_reason()
                            if r:
                                outcome, fatal = r, True
                                break
                            if self._on_dock():
                                outcome, docked = "on_dock", True
                                break
                            await asyncio.sleep(min(0.05, tick))
                        else:
                            if self._on_dock():
                                outcome, docked = "on_dock", True
                    if outcome == "cap_reached":
                        at_seat = (vision_range and track["s_goal"] is not None
                                   and track["s_goal"] - track["s"] <= abs(at_seat_m))
                        # At the measured seat (or the hard cap) with no
                        # charge_arrive: the pile is likely unpowered or the
                        # contacts do not close.  Pushing again cannot help and
                        # could damage the pile: stop for good.
                        if vision_range:
                            outcome = "at_seat_no_contact" if at_seat else "cap_reached"
                            fatal = True

                if docked and outcome == "on_dock" and track["s_cmd"] > 0.05:
                    # (Already seated before any reverse: nothing to push.)
                    push = await self._vslot_push_in(
                        job, deadline, send, update_position, track, runlog,
                        seat_overtravel_m=seat_overtravel_m, push_min_m=push_min_m,
                        push_max_m=push_max_m, push_speed=push_speed, tick=tick)
                    if push in ("cancelled", "timeout", "speed_command_rejected"):
                        # Seated (charge_arrive) but the contacts were not
                        # pressed home: do not report a clean dock.
                        outcome, fatal = push, True
                        if push == "speed_command_rejected":
                            docked = False

                history.append({"attempt": attempts, "outcome": outcome,
                                "s": round(track["s"], 3)})
                runlog.write(ev="attempt", attempt=attempts, outcome=outcome,
                             s=round(track["s"], 4), s_goal=track["s_goal"],
                             pose=_round_pose(self._odom_pose()), f=track["f"])
                reason = outcome
                if docked or fatal or attempts >= max_attempts:
                    break

                # ---------------- back off straight, then retry -----------
                await settle("pre_backoff")
                track["ph"] = "backoff"
                r = await self._vslot_backoff(job, deadline, send, update_position,
                                              track, backoff_m, slow_speed, tick)
                if r:
                    reason, fatal = r, True
                    history.append({"attempt": attempts, "outcome": r})
                    break
                await settle("post_backoff")
        finally:
            # CRITICAL: command + CONFIRM zero before releasing SDK control.
            try:
                zero = nav.Twist()
                for _ in range(3):
                    if not _task_error(await nav.async_send_third_expected_speed(zero),
                                       "VMR zero-speed"):
                        stop_confirmed = True
                        break
                    await asyncio.sleep(0.05)
            except Exception:
                stop_confirmed = False
            try:
                closed = await nav.async_close_third_speed_ctrl()
                release_confirmed = not _task_error(closed, "VMR release speed ctrl")
            except Exception:
                release_confirmed = False
        if not (stop_confirmed and release_confirmed):
            # Keep the evidence of the failure that matters most.
            error = ("VMR V-slot reverse stop not confirmed "
                     f"(zero={stop_confirmed}, release={release_confirmed})")
            runlog.write(ev="end", state="stop_unconfirmed", reason=error,
                         attempts=attempts, distance_m=round(track["s"], 3),
                         commanded_m=round(track["s_cmd"], 3), history=history)
            runlog.close()
            self._runlog = None
            try:
                _atomic_json(trace_path + ".last", {
                    "state": "stop_unconfirmed", "reason": error, "attempts": attempts,
                    "distance_m": round(track["s"], 3), "trace_file": runlog.path,
                    "history": history})
            except (OSError, ValueError):
                pass
            raise RuntimeError(error)
        update_position()
        result = {"state": "docked" if docked else "not_docked",
                  "docked": docked,
                  "distance_m": round(track["s"], 3),
                  "commanded_m": round(track["s_cmd"], 3),
                  "position_source": "localization" if track["odom_ok"] else "commanded",
                  # True when the measured range to the block (not the blind
                  # cap) decided the reverse distance.
                  "vision_range": track["s_goal"] is not None,
                  "reason": reason,
                  "attempts": attempts,
                  "history": history,
                  "duration_s": round(time.monotonic() - started, 2)}
        if align_trace:
            result["align_trace"] = align_trace[-150:]
        if runlog.path:
            result["trace_file"] = runlog.path
        runlog.write(ev="end", **{k: result[k] for k in (
            "state", "reason", "attempts", "distance_m", "commanded_m",
            "position_source", "vision_range", "history")})
        runlog.close()
        self._runlog = None
        summary = {k: result.get(k) for k in ("state", "reason", "attempts", "distance_m",
                                          "commanded_m", "position_source", "vision_range",
                                          "trace_file",
                                          "duration_s", "history")}
        try:
            _atomic_json(trace_path + ".last", summary)
        except (OSError, ValueError):
            pass
        return result

    async def _nav_step(self, job, deadline, kind, value, timeout_s=15.0):
        """Run one VMR step; report a re-bind failure only if the step was ok."""
        self._rebind_error = None
        try:
            err = await self._nav_step_once(job, deadline, kind, value, timeout_s)
        except Exception as exc:          # SDK raised: report it, not the re-bind
            err = f"VMR {kind} step raised {type(exc).__name__}: {exc}"
        return err or self._rebind_error

    async def _nav_step_once(self, job, deadline, kind, value, timeout_s=15.0):
        """One bounded VMR closed-loop motion (rotate or relative move).

        The chassis answers raw speed commands with 0.4-2 s dead time, ~1 s
        of coasting and ignores small/short commands in some directions
        (chassis probe 2026-12-23), so a 20 Hz servo on top of it overshoots
        or stalls.  VMR's own motion tasks close the loop on the chassis.
        Third-party speed control is released for the task and re-bound
        after it.  Returns None on success or an error string.
        """
        nav = self.nav
        await nav.async_close_third_speed_ctrl()
        try:
            if kind == "rotate":
                handle = nav.async_RotateInPlace(float(value))
            else:
                dist, angle = value
                move = nav.MoveRelativeInfo()
                move.move_dist = float(dist)
                move.move_angle = float(angle)
                handle = nav.async_moveRelative(move)
            with self.jobs_lock:
                job["handle"] = handle
                job["loop"] = asyncio.get_running_loop()
            if job["cancel"].is_set():
                handle.cancel()
            wait = max(0.1, min(timeout_s, deadline - time.monotonic()))
            try:
                result = await asyncio.wait_for(handle.future, wait)
            except asyncio.TimeoutError:
                handle.cancel()
                return f"{kind} step timed out"
            finally:
                with self.jobs_lock:
                    job["handle"] = None
            if job["cancel"].is_set():
                return "cancelled"
            return _task_error(result, f"VMR {kind} step")
        finally:
            # Re-bind always; its error is reported by the caller only if the
            # step itself succeeded (never mask the step's own failure).
            self._rebind_error = _task_error(await nav.async_set_third_speed_ctrl(),
                                             "VMR speed-control re-bind")

    def _fresh_measurement_start(self):
        """Drop the fused track and accept only frames captured from now on.

        Measurements between alignment steps must come from the still base
        after the step: old frames re-projected with the new pose would
        report the odometry, not the dock (the two disagreed by 2-5 cm after
        strafes on the robot), and mixing them made the track disagree and
        drop out.
        """
        lock = getattr(self, "latest_lock", None)
        sdk_now = None
        if lock is not None:
            with lock:
                hist = getattr(self, "pose_hist_sdk", None) or ()
                if hist:
                    sdk_now = hist[-1][0]
        with _TRACK_LOCK:
            tracker = getattr(self, "_dock_tracker", None)
            if tracker is not None:
                tracker.reset()
            self._fuse_min_sdk = sdk_now

    async def _measure_still(self, job, send, timeout_s, min_n=3):
        """Fused dock features from >= ``min_n`` frames captured while still."""
        self._fresh_measurement_start()
        t_end = time.monotonic() + timeout_s
        try:
            while time.monotonic() < t_end:
                if job["cancel"].is_set():
                    return None
                if not await send():
                    return None
                await asyncio.sleep(0.1)
                raw = self._dock_vision_raw()
                if raw is None or not raw.get("dets") and "stale" not in raw:
                    # No raw detection stream (fusion unavailable): use the
                    # controller's feature source directly.
                    feats = self._dock_vision_features()
                    if feats is not None:
                        return feats
                    continue
                try:
                    fused = self._fused_dock_features(raw)
                except Exception:
                    fused = None
                if fused is not None and fused.get("n", 0) >= min_n:
                    return {k: fused[k] for k in ("apex_x", "apex_y", "bis")}
            return None
        finally:
            self._fuse_min_sdk = None

    async def _vslot_step_align(self, job, deadline, send, settle, errors, trace,
                                attempt, gov, runlog, track, *, lat_tol, ang_tol,
                                timeout_s, max_steps, max_shift, lateral_sign,
                                yaw_sign, vision_wait_s, max_rotate_deg=25.0,
                                accept_lat=0.03, accept_ang=3.0,
                                lat_bias=0.015, rot_bias=0.7, min_rot_cmd=2.5,
                                min_lat_cmd=0.005, max_first_lat=0.15):
        """Measure -> rotate -> strafe -> stop -> measure, until aligned.

        Each step is a VMR closed-loop motion sized from a dock measurement
        taken on the still base.  Rotation goes first: the lateral error is
        the base's distance from the dock axis, which a rotation in place
        does not change.

        Calibrated on the robot (2026-12-23, 26 steps): moveRelative moves
        ~1.5 cm (up to 5) MORE than commanded, RotateInPlace turns ~0.7 deg
        more, and rotations below ~2.4 deg are ignored or overshoot to ~3.7
        deg.  Sizing steps 1:1 against an 8 mm / 1 deg target therefore
        overshot past zero on every small correction and the old
        "error grew -> diverging" check stopped 9 of 11 runs.  Now: the
        bias is subtracted (and re-estimated from the localization after
        each strafe), small rotations use a minimum command, overshoot is
        expected, and only a move in the WRONG direction stops the dock.
        When the step budget is used up, errors within the insert abort
        tolerance (``accept_*``) go on to the insert, where the V guide and
        the insert servo take out the rest.
        """
        t0 = time.monotonic()
        pose0 = self._odom_pose()
        best = None
        no_gain = 0
        wait = max(float(vision_wait_s), 4.0)
        for step in range(1, max(1, int(max_steps)) + 1):
            if job["cancel"].is_set():
                return "cancelled"
            if time.monotonic() >= deadline:
                return "timeout"
            if self._on_dock():
                return "on_dock"
            feats = await self._measure_still(job, send, wait)
            if feats is None:
                return "cancelled" if job["cancel"].is_set() else "align_timeout"
            e_lat, e_ang = errors(feats)
            pose = self._odom_pose()
            trace("align", feats, e_lat, e_ang, 0.0, 0.0, gov, attempt)
            runlog.write(ev="align_step", step=step, e_lat=round(e_lat, 4),
                         e_ang=round(e_ang, 2), pose=_round_pose(pose), f=track["f"],
                         lat_bias=round(lat_bias, 4))
            if abs(e_lat) <= lat_tol and abs(e_ang) <= ang_tol:
                return "aligned"
            cost = abs(e_lat) / max(lat_tol, 1e-3) + abs(e_ang) / max(ang_tol, 1e-3)
            if best is None or cost < best - 0.2:
                best, no_gain = cost, 0
            else:
                no_gain += 1
            out_of_time = (time.monotonic() - t0 >= timeout_s or step == max_steps
                           or no_gain >= 3)
            if out_of_time:
                if abs(e_lat) <= accept_lat and abs(e_ang) <= accept_ang:
                    runlog.write(ev="align_accept", e_lat=round(e_lat, 4),
                                 e_ang=round(e_ang, 2))
                    return "aligned"
                return "align_timeout"
            if pose0 is not None and pose is not None and \
                    math.hypot(pose[0] - pose0[0], pose[1] - pose0[1]) > max_shift:
                return "align_too_far"
            if abs(e_ang) > ang_tol:
                mag = max(min_rot_cmd, abs(e_ang) - rot_bias)
                mag = min(mag, max_rotate_deg)
                # +z (CCW, positive RotateInPlace angle) reduces e_ang > 0.
                angle = yaw_sign * math.copysign(mag, e_ang)
                track["ph"] = "align_rot"
                err = await self._nav_step(job, deadline, "rotate", angle)
                runlog.write(ev="nav_step", kind="rotate", value=round(angle, 2), err=err)
                if err:
                    return "cancelled" if err == "cancelled" else "align_step_failed"
                await settle("align_rot")
            if abs(e_lat) > lat_tol:
                dist = max(min_lat_cmd, abs(e_lat) - lat_bias)
                dist = min(dist, max_shift, max_first_lat if step == 1 else max_shift)
                # e_lat > 0 -> move toward +y (left); move_angle +90 = left
                # (verified on the robot: +90 deg moved the base +0.18 m left).
                left = e_lat * lateral_sign > 0
                direction = 90.0 if left else -90.0
                p_before = self._odom_pose()
                track["ph"] = "align_lat"
                err = await self._nav_step(job, deadline, "move", (dist, direction))
                runlog.write(ev="nav_step", kind="move", value=[round(dist, 4), direction],
                             err=err)
                if err:
                    return "cancelled" if err == "cancelled" else "align_step_failed"
                await settle("align_lat")
                p_after = self._odom_pose()
                if p_before is not None and p_after is not None:
                    th = p_before[2]
                    dx, dy = p_after[0] - p_before[0], p_after[1] - p_before[1]
                    moved_left = -math.sin(th) * dx + math.cos(th) * dy
                    # Judge against the direction the ERROR needs (e_lat > 0
                    # -> left), so a wrong ``lateral_sign`` is caught too.
                    signed = moved_left if e_lat > 0 else -moved_left
                    if signed < -0.01:
                        # The base moved away from the dock axis: stop.
                        runlog.write(ev="align_wrong_way", moved_left=round(moved_left, 4))
                        return "align_diverging"
                    if signed > 0.005:
                        lat_bias = max(0.0, min(0.04,
                                                0.5 * lat_bias + 0.5 * (signed - dist)))
            track["ph"] = "align"
        return "align_timeout"

    async def _vslot_align_phase(self, job, deadline, send, errors, trace, attempt,
                                 gov, *, k_lat, k_ang, k_y, lateral_sign, yaw_sign,
                                 max_lateral_speed, max_yaw_rate, lat_tol, ang_tol,
                                 timeout_s, hold_s, min_lat, min_yaw,
                                 diverge_lat, diverge_ang, tick, vision_wait_s,
                                 response_s=3.0, max_shift=0.5, diverge_grace_s=1.5):
        """Hold x=0 and strafe/rotate onto the dock axis (omni chassis).

        Returns "aligned", "align_timeout", "align_diverging", "on_dock",
        "align_no_response", "align_too_far", "cancelled", "timeout" or
        "speed_command_rejected".

        "align_no_response": motion was commanded for ``response_s`` but the
        measured error did not change -- the chassis is not executing or the
        vision is frozen (on-robot: 3 x 8 s of strafe commands with a constant
        10.7 cm error, from a perception backlog); retrying cannot help.
        "align_too_far": the base moved more than ``max_shift`` sideways in
        this phase, far beyond any plausible dock displacement.
        """
        t0 = time.monotonic()
        best_lat = best_ang = None
        ok_since = None
        lost_since = None
        pose0 = self._odom_pose()
        responding = False
        moving_since = None
        ref_err = None
        while True:
            if job["cancel"].is_set():
                return "cancelled"
            now = time.monotonic()
            if now >= deadline:
                return "timeout"
            if now - t0 >= timeout_s:
                return "align_timeout"
            if self._on_dock():
                return "on_dock"
            pose = self._odom_pose()
            if pose0 is not None and pose is not None and \
                    math.hypot(pose[0] - pose0[0], pose[1] - pose0[1]) > max_shift:
                await send()
                return "align_too_far"
            feats = self._dock_vision_features()
            if feats is None:
                lost_since = lost_since or now
                moving_since = None
                if now - lost_since >= vision_wait_s:
                    return "align_timeout"
                if not await send():
                    return "speed_command_rejected"
                await asyncio.sleep(tick)
                continue
            lost_since = None
            e_lat, e_ang = errors(feats)
            a_lat, a_ang = abs(e_lat), abs(e_ang)
            # Wrong sign / wrong frame shows up as growing error: stop for
            # good rather than drive the base away from the dock.  Judged once
            # the base has started answering the alignment commands (pose
            # moved), or after ``diverge_grace_s``: the chassis answers a new
            # command with up to ~1 s delay, and errors before that do not
            # reflect the alignment at all.
            if not responding and pose0 is not None and pose is not None and (
                    math.hypot(pose[0] - pose0[0], pose[1] - pose0[1]) > 0.005
                    or abs(math.atan2(math.sin(pose[2] - pose0[2]),
                                      math.cos(pose[2] - pose0[2]))) > math.radians(0.5)):
                responding = True
            if responding or now - t0 >= diverge_grace_s:
                best_lat = a_lat if best_lat is None else min(best_lat, a_lat)
                best_ang = a_ang if best_ang is None else min(best_ang, a_ang)
                if a_lat > best_lat + diverge_lat or a_ang > best_ang + diverge_ang:
                    await send()
                    return "align_diverging"
            if a_lat <= lat_tol and a_ang <= ang_tol:
                ok_since = ok_since or now
                moving_since = None
                if not await send():
                    return "speed_command_rejected"
                trace("align", feats, e_lat, e_ang, 0.0, 0.0, gov, attempt)
                if now - ok_since >= hold_s:
                    return "aligned"
                await asyncio.sleep(tick)
                continue
            ok_since = None
            y = z = 0.0
            if a_lat > lat_tol:
                y = max(-max_lateral_speed, min(max_lateral_speed, k_y * e_lat))
                if abs(y) < min_lat:
                    y = math.copysign(min_lat, e_lat)
                y *= lateral_sign
            if a_ang > ang_tol:
                z = max(-max_yaw_rate, min(max_yaw_rate, k_ang * e_ang - k_lat * e_lat))
                if abs(z) < min_yaw:
                    z = math.copysign(min_yaw, z or e_ang)
                z *= yaw_sign
            # Response check: commanded motion must change the MEASURED error
            # within ``response_s`` (even the minimum nudge moves >= 3 cm or
            # 3 deg in 3 s).  A moving pose with a constant error means the
            # vision is frozen, so pose motion alone does not count.
            if moving_since is None:
                moving_since, ref_err = now, (e_lat, e_ang)
            elif (abs(e_lat - ref_err[0]) > 0.006
                  or abs(e_ang - ref_err[1]) > 0.6):
                moving_since, ref_err = now, (e_lat, e_ang)
            elif now - moving_since >= response_s:
                await send()
                return "align_no_response"
            trace("align", feats, e_lat, e_ang, y, z, gov, attempt)
            if not await send(0.0, y, z):
                return "speed_command_rejected"
            await asyncio.sleep(tick)

    async def _vslot_push_in(self, job, deadline, send, update_position, track, runlog,
                             *, seat_overtravel_m, push_min_m, push_max_m, push_speed,
                             tick):
        """Seat the contacts after ``charge_arrive``, then stop.

        On the robot charge_arrive closed 1.2-2.4 cm BEFORE the calibrated
        seat (spring contacts) and stopping right there left the contacts
        barely touching: in 8 of 8 seated runs on 2026-12-23 no charging
        current followed.  Keep reversing slowly to the measured seat
        (``s_goal + seat_overtravel_m``), at least ``push_min_m``; the target
        is capped at ``push_max_m`` past the first contact and zero speed is
        commanded when the measured position reaches it (the stop point can
        pass the target by one localization update, ~0.5 cm at 3 cm/s).
        Stop early when the base no longer moves (fully home against the
        block).
        """
        s0 = update_position()
        goal = track.get("s_goal")
        target = s0 + push_min_m
        if goal is not None:
            target = max(target, goal + seat_overtravel_m)
        target = min(target, s0 + push_max_m)
        speed = max(0.01, min(float(push_speed), 0.05))
        t_end = time.monotonic() + (target - s0) / speed * 2.0 + 2.5
        track["ph"] = "push_in"
        runlog.write(ev="push_in_start", s=round(s0, 4), target=round(target, 4),
                     s_goal=goal)
        still_ref = (time.monotonic(), s0)
        reason = "target"
        while True:
            if job["cancel"].is_set():
                reason = "cancelled"
                break
            now = time.monotonic()
            if now >= deadline:
                reason = "timeout"
                break
            s = update_position()
            if s >= target:
                break
            if now >= t_end:
                reason = "time"
                break
            if s - still_ref[1] >= 0.003:
                still_ref = (now, s)
            elif now - still_ref[0] >= 1.5:
                reason = "blocked"      # pressed fully against the block
                break
            if not await send(-min(speed, (target - s) / tick)):
                reason = "speed_command_rejected"
                break
            await asyncio.sleep(tick)
        await send()
        runlog.write(ev="push_in_end", reason=reason, s=round(track["s"], 4),
                     pushed=round(track["s"] - s0, 4), on_dock=self._on_dock())
        return reason

    async def _vslot_backoff(self, job, deadline, send, update_position, track,
                             backoff_m, speed, tick):
        """Drive straight forward (away from the post) by ``backoff_m``.

        Distance is measured by the same absolute tracker as the insert, so
        the next attempt starts from a known position.  Bounded by commanded
        distance and time as well, so a frozen pose cannot run it away.
        """
        if backoff_m <= 0:
            return None
        s_start = update_position()
        cmd_start = track["s_cmd"]
        t_end = time.monotonic() + backoff_m / max(speed, 0.01) * 2.0 + 1.0
        speed = max(speed, 0.02)
        while True:
            if job["cancel"].is_set():
                return "cancelled"
            now = time.monotonic()
            if now >= deadline:
                return "timeout"
            s = update_position()
            if s_start - s >= backoff_m or cmd_start - track["s_cmd"] >= backoff_m + 0.05:
                return None
            if now >= t_end:
                return None
            if not await send(min(speed, (backoff_m - (s_start - s)) / tick), 0.0, 0.0):
                return "speed_command_rejected"
            await asyncio.sleep(tick)

    async def _wait_dock_visible(self, job, timeout):
        """Wait for a usable dock fit; on failure return why it was not usable.

        On the robot the rear camera delivers a validated V fit only every
        ~0.3-1 s at dock_here range, the perception child restarts every
        ~3.7 s to flush the SDK queue, and the fused track needs 3 agreeing
        frames: a 5 s window right after undock missed the dock in 5 of 7
        dock_here calls (2026-12-28) while go_home, which waits through
        alignment, docked.  The window now spans several restart cycles, and
        the failure names what the perception reported.
        """
        end = time.monotonic() + max(0.1, timeout)
        seen = {}
        while time.monotonic() < end and not job["cancel"].is_set():
            if self._dock_vision_features() is not None:
                return None
            raw = self._dock_vision_raw()
            if raw is None:
                why = "no perception output"
            elif raw.get("error"):
                why = str(raw["error"])
            elif raw.get("stale"):
                why = "no point cloud frames"
            elif raw.get("reject"):
                why = f"V block rejected ({raw['reject']})"
            elif not raw.get("stable"):
                why = "V block fit not stable"
            else:
                why = "fused track not confident"
            seen[why] = seen.get(why, 0) + 1
            await asyncio.sleep(0.1)
        if not seen:
            return "cancelled"
        return ", ".join(f"{k} x{v}" for k, v in
                         sorted(seen.items(), key=lambda kv: -kv[1])[:3])

    async def _charge_async(self, job_id, pose, timeout, approach=True,
                            avoidance=None, coarse_dock=True,
                            dock_method="vslot", dock_opts=None, navigate=True):
        with self.jobs_lock:
            job = self.jobs.get(job_id)
        if job is None:
            raise RuntimeError("charge job disappeared")
        # A single wall-clock budget shared by all legs: navigation, coarse
        # reverse and charge.  Each leg uses only the time still remaining, so
        # a valid action can never exceed `timeout` overall (the ACP completion
        # deadline in card.py is sized for exactly this one budget).
        deadline = time.monotonic() + timeout
        coarse = None
        if not navigate and dock_method == "vslot" and (dock_opts or {}).get("align"):
            # dock_here: the base was put near the dock by hand.  Only
            # proceed when the dock is actually recognised behind it
            # (independent of navigate_approach).
            wait_s = (dock_opts or {}).get("dock_here_wait_s", 15.0)
            wait_s = float(wait_s) if _finite(wait_s) else 15.0
            why = await self._wait_dock_visible(
                job, min(max(1.0, min(wait_s, 60.0)), timeout))
            if job["cancel"].is_set():
                raise RuntimeError("charge task cancelled")
            if why is not None:
                raise RuntimeError(
                    "dock not recognised behind the base (" + why + "); place the "
                    "base 0.3-0.9 m in front of the dock, rear facing it, keep the "
                    "area behind it clear, and retry")
        if approach and self.nav is not None:
            if navigate:
                # Stage in front of the dock (the base faces away from it), so
                # a dock moved by hand is approached head-on, kept in view and
                # never driven into sideways; the vision-ranged final dock
                # covers the rest.
                standoff = float((dock_opts or {}).get("nav_standoff") or 0.0)
                target = pose
                if standoff > 0:
                    target = types.SimpleNamespace(
                        x=pose.x + standoff * math.cos(pose.theta),
                        y=pose.y + standoff * math.sin(pose.theta),
                        theta=pose.theta)
                await self._navigate_async(job, target,
                                           max(0.1, deadline - time.monotonic()))
            if job["cancel"].is_set():
                raise RuntimeError("charge task cancelled")
            coarse_budget = deadline - time.monotonic()
            opts = dock_opts or {}
            if coarse_dock and coarse_budget > 0 and dock_method == "vslot":
                # V-block dock with vision alignment; perception lives in
                # the dock_vision process, so the RPC thread stays free.
                coarse = await self._vslot_dock(job, coarse_budget, **_vslot_kwargs(opts))
                if job["cancel"].is_set():
                    raise RuntimeError("charge task cancelled")
                if (dock_method == "vslot" and isinstance(coarse, dict)
                        and coarse.get("state") == "not_docked"
                        and not opts.get("charge_on_miss")):
                    # Do not start the VMR charge task off the dock: it only
                    # fails with "charger has no voltage" and hides the real
                    # reason of the miss.
                    raise RuntimeError(
                        f"V-slot dock failed: {coarse.get('reason')} after "
                        f"{coarse.get('attempts')} attempt(s), moved "
                        f"{coarse.get('distance_m')} m; trace {coarse.get('trace_file')}")
        if dock_method == "vslot" and isinstance(coarse, dict) and coarse.get("docked"):
            # Seated (charge_arrive).  Charging still has to be switched on:
            # with the VMR charge task skipped, none of 8 seated runs drew
            # current; with it (07:10) the pile charged although the task
            # answered result=1.  So: relay on, then the charge task as a
            # best-effort trigger whose result code does not decide success
            # -- the card confirms charging from the measured current.
            extras = {"coarse_dock": coarse}
            if avoidance is not None:
                extras["avoidance"] = avoidance
            try:
                extras["relay"] = bool(self.robot_task.charge_relay(True))
            except Exception as exc:
                extras["relay"] = f"error: {exc}"
            if not (dock_opts or {}).get("charge_task_when_docked", True):
                extras["charge_task"] = "skipped_on_dock"
                return extras
            budget = min(deadline - time.monotonic(), 30.0)
            if budget <= 0:
                extras["charge_task"] = "no_time"
                return extras
            # Target = where the base is seated now (not the stored dock
            # pose, which may be stale after the dock was moved), so the task
            # has nowhere to drive to.
            here = self._odom_pose()
            charge_pose = pose
            if here is not None:
                charge_pose = self.robot_task.RobotPose()
                charge_pose.x, charge_pose.y, charge_pose.theta = here
            handle = self.robot_task.async_charge_task(charge_pose)
            with self.jobs_lock:
                job["handle"] = handle
                job["loop"] = asyncio.get_running_loop()
            if job["cancel"].is_set():
                handle.cancel()
            try:
                res = await asyncio.wait_for(handle.future, budget)
                extras["charge_task"] = _task_error(res, "VMR charge task") or "ok"
            except asyncio.TimeoutError:
                handle.cancel()
                extras["charge_task"] = "timeout"
            if job["cancel"].is_set():
                raise RuntimeError("charge task cancelled")
            return extras
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f"charge task exceeded total {timeout:g}s budget")
        handle = self.robot_task.async_charge_task(pose)
        with self.jobs_lock:
            job = self.jobs.get(job_id)
            if job is None:
                handle.cancel()
                raise RuntimeError("charge job disappeared")
            job["handle"] = handle
            job["loop"] = asyncio.get_running_loop()
        if job["cancel"].is_set():
            handle.cancel()
        future = handle.future
        try:
            result = await asyncio.wait_for(future, remaining)
        except asyncio.TimeoutError:
            handle.cancel()
            raise TimeoutError(f"charge task did not finish within total {timeout:g}s budget")
        if job["cancel"].is_set():
            raise RuntimeError("charge task cancelled")
        error = _task_error(result, "VMR charge task")
        if error:
            raise RuntimeError(error)
        extras = {}
        if avoidance is not None:
            extras["avoidance"] = avoidance
        if coarse is not None:
            extras["coarse_dock"] = coarse
        if extras:
            if isinstance(result, dict):
                result = dict(result)
                result.update(extras)
            else:
                result = {"result": _jsonable(result), **extras}
        return result

    def _run_charge(self, job_id, pose, timeout, approach=True, avoidance=None,
                    coarse_dock=True,
                    dock_method="vslot", dock_opts=None, navigate=True):
        try:
            result = asyncio.run(self._charge_async(job_id, pose, timeout,
                                                    approach, avoidance, coarse_dock,
                                                    dock_method, dock_opts, navigate))
            self._emit({"event": "charge_done", "job_id": job_id,
                        "ok": True, "result": _jsonable(result)})
        except Exception as exc:
            self._emit({"event": "charge_done", "job_id": job_id,
                        "ok": False, "error": str(exc) or type(exc).__name__})
        finally:
            with self.jobs_lock:
                job = self.jobs.pop(job_id, None)
            if job is not None:
                job["done"].set()

    def cancel(self, args):
        job_id = str(args.get("job_id", ""))
        with self.jobs_lock:
            job = self.jobs.get(job_id)
        if job is None:
            raise ValueError("unknown charge job")
        job["cancel"].set()
        handle, loop = job.get("handle"), job.get("loop")
        if handle is not None and loop is not None:
            loop.call_soon_threadsafe(handle.cancel)
        stopped = job["done"].wait(5.0)
        return {"job_id": job_id, "cancelled": True, "stopped": stopped}

    def relay(self, args):
        state = args.get("state")
        if type(state) is not bool:
            raise ValueError("relay state must be boolean")
        accepted = self.robot_task.charge_relay(state)
        if accepted is not True:
            raise RuntimeError("VMR rejected charge relay change")
        return {"accepted": True, "relay": state}

    async def _undock_async(self, job_id, distance, angle):
        with self.jobs_lock:
            job = self.jobs.get(job_id)
        if job is None:
            return None
        if self.robot_task.charge_relay(False) is not True:
            raise RuntimeError("VMR rejected charge relay open; undock aborted")
        move = self.nav.MoveRelativeInfo()
        move.move_dist = float(distance)
        move.move_angle = float(angle)
        handle = self.nav.async_moveRelative(move)
        with self.jobs_lock:
            job["handle"] = handle
            job["loop"] = asyncio.get_running_loop()
        if job["cancel"].is_set():
            handle.cancel()
        try:
            result = await asyncio.wait_for(handle.future, 45)
        except asyncio.TimeoutError:
            handle.cancel()
            raise TimeoutError("undock did not finish within 45s")
        if job["cancel"].is_set():
            raise RuntimeError("undock cancelled")
        error = _task_error(result, "VMR undock")
        if error:
            raise RuntimeError(error)
        return result

    def undock(self, args):
        distance = args.get("distance_m", 0.4)
        angle = args.get("angle_deg", 180)
        if (not _finite(distance, angle) or not 0.1 <= distance <= 1.5
                or not -180.0 <= angle <= 180.0):
            raise ValueError("undock requires distance 0.1..1.5 m and angle -180..180 deg")
        job_id = uuid.uuid4().hex
        with self.jobs_lock:
            self.jobs[job_id] = {"handle": None, "loop": None,
                                 "cancel": threading.Event(),
                                 "done": threading.Event()}

        def run():
            try:
                result = asyncio.run(self._undock_async(job_id, distance, angle))
                self._emit({"event": "undock_done", "job_id": job_id,
                            "ok": True, "result": _jsonable(result)})
            except Exception as exc:
                self._emit({"event": "undock_done", "job_id": job_id,
                            "ok": False, "error": str(exc) or type(exc).__name__})
            finally:
                with self.jobs_lock:
                    job = self.jobs.pop(job_id, None)
                if job is not None:
                    job["done"].set()

        threading.Thread(target=run, name="helios-home-undock", daemon=True).start()
        return {"job_id": job_id, "accepted": True}

    def dispatch(self, action, args):
        if action == "snapshot":
            return self.snapshot()
        if action == "charge":
            return self.charge(args)
        if action == "cancel":
            return self.cancel(args)
        if action == "relay":
            return self.relay(args)
        if action == "undock":
            return self.undock(args)
        if action == "dock_type":
            self._set_dock_type(args.get("dock_type"))
            return {"dock_type": args["dock_type"]}
        raise ValueError(f"unknown VMR action: {action}")


def _serve(worker, channel):
    with channel.makefile("r", encoding="utf-8") as requests, \
            channel.makefile("w", encoding="utf-8") as output:
        worker.output = output
        worker._emit({"ready": True})
        for line in requests:
            request = None
            try:
                request = json.loads(line)
                request_id = request.get("id")
                action = request.get("action")
                args = request.get("args") or {}
                if action is None:
                    raise ValueError("missing action")
                result = worker.dispatch(action, args)
                worker._emit({"id": request_id, "result": result})
            except Exception as exc:
                worker._emit({"id": request.get("id") if isinstance(request, dict) else None,
                              "error": str(exc) or type(exc).__name__})


def main():
    logsafe.install()
    host, port, channel_fd = sys.argv[1:]
    with socket.socket(fileno=int(channel_fd)) as channel:
        worker = Worker(host, port, None)
        _serve(worker, channel)
    return 0


if __name__ == "__main__":
    os._exit(main())
