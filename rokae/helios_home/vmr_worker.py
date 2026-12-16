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
    if result is None:
        return None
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
        if not rpc.init_client(config):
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
        # Coarse point-cloud docking is therefore disabled; the VMR
        # async_charge_task V-block performs the final dock itself.

    def _receive_point_cloud(self, cloud):
        """Zero-copy SDK callback: never touch per-point attributes here.

        The SDK calls this at frame rate from a C++ thread while holding the
        GIL.  Any per-point Python work (list comprehension, attribute access,
        fitting) steals GIL from the HTTP/RPC threads and makes the whole
        driver unresponsive.  Store only the opaque frame reference + scalars;
        all sampling/fitting happens lazily in _latest_alignment, on demand,
        off the SDK callback thread and throttled to ~10 Hz.
        """
        try:
            points = getattr(cloud, "points", None)
            reading = {
                "_frame": cloud,  # opaque; consumed synchronously by alignment
                "points": len(points) if points is not None else 0,
                "timestamp_ns": _jsonable(getattr(cloud, "timestamp_ns", None)),
                "received_at": time.monotonic(),
                "rear": getattr(cloud, "location", None) in (None, -1),
            }
        except Exception:
            return
        with self.sensors_lock:
            self.sensors["point_cloud"] = reading
            self.sensors["received_at"] = time.monotonic()

    def _latest_alignment(self, max_age_s=0.5, min_interval_s=0.1):
        from . import dock_align
        with self.sensors_lock:
            value = dict(self.sensors.get("point_cloud") or {})
        age = (time.monotonic() - value.get("received_at", 0)
               if value.get("received_at") else 999)
        if age > max_age_s:
            return None
        now = time.monotonic()
        # Throttle fitting to ~10 Hz and cache per frame.
        cached = getattr(self, "_align_cache", None)
        stamp = value.get("timestamp_ns")
        if cached and cached[0] == stamp and now - cached[2] < min_interval_s:
            return cached[1]
        cloud = value.get("_frame")
        points = getattr(cloud, "points", None) if cloud is not None else None
        if not value.get("rear") or not points:
            return None
        try:
            stride = max(1, len(points) // 1500)
            sample = [(p.x, p.y, p.z) for p in points[::stride]
                      if _finite(p.x, p.y, p.z)]
        except Exception:
            return None
        if not sample:
            return None
        alignment = dock_align.estimate_alignment(sample)
        self._align_cache = (stamp, alignment, now)
        return alignment

    def _receive_obstacle(self, info):
        try:
            reading = {
                "is_blocked": bool(getattr(info, "is_blocked", False)),
                "is_slowed_down": bool(getattr(info, "is_slowed_down", False)),
                "nearest_obstacle": [
                    _jsonable(getattr(info, "nearest_obstacle_x", None)),
                    _jsonable(getattr(info, "nearest_obstacle_y", None)),
                ],
                "blocked_reason": _jsonable(getattr(info, "blocked_reason", None)),
                "received_at": time.monotonic(),
            }
        except Exception:
            return
        with self.sensors_lock:
            self.sensors["obstacle"] = reading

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
        x, y, theta = args.get("x"), args.get("y"), args.get("theta")
        coarse_max_distance = float(args.get("coarse_max_distance", 0.3))
        if not _finite(coarse_max_distance) or not 0.01 <= coarse_max_distance <= 1.0:
            raise ValueError("coarse_max_distance must be between 0.01 and 1.0 m")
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
        with self.jobs_lock:
            self.jobs[job_id] = {"handle": None, "loop": None,
                                 "cancel": threading.Event(),
                                 "done": threading.Event()}
        threading.Thread(target=self._run_charge,
                         args=(job_id, pose, timeout, approach, avoidance, coarse_dock,
                               coarse_max_distance, dock_method, dock_opts),
                         name="helios-home-charge", daemon=True).start()
        return {"job_id": job_id, "accepted": True, "avoidance": avoidance,
                "dock_method": dock_method}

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

    async def _reverse_align(self, job, timeout, reverse_speed=0.12,
                             max_distance=0.3, max_duration=20.0, tick=0.05):
        # `timeout` is the remaining share of the caller's total budget; never
        # run longer than it even if the caller passes a large max_duration.
        max_duration = max(0.0, min(max_duration, timeout))
        """Last-N-cm closed-loop reverse, correcting from the rear point cloud.

        Uses SDK third-party speed control (~20 Hz) so the chassis keeps its own
        obstacle stopping active.  Hard-bounded by travelled distance so the
        base can never reverse past the dock; on_dock/charge confirmation also
        stops it.  The chassis then performs the final V-block dock.
        """
        from . import dock_align
        nav = self.nav
        if not getattr(nav, "has_nav_dev", lambda: True)():
            return {"state": "skipped", "reason": "nav device unavailable"}
        bound = await nav.async_set_third_speed_ctrl()
        result = _task_error(bound, "VMR speed-control bind")
        if result:
            return {"state": "skipped", "reason": result}
        started = time.monotonic()
        last = started
        travelled = 0.0
        corrections = 0
        reason = "corridor_lost"
        stop_confirmed = False
        release_confirmed = False
        try:
            while time.monotonic() - started < max_duration:
                if job["cancel"].is_set():
                    reason = "cancelled"
                    break
                # Hard distance bound: integrate commanded speed over elapsed
                # time so we never reverse further than max_distance.
                if travelled >= max_distance:
                    reason = "distance_reached"
                    break
                if self._on_dock():
                    reason = "on_dock"
                    break
                alignment = self._latest_alignment()
                if alignment is None:
                    reason = "corridor_lost"
                    break
                # Predict this tick's travel before commanding it, so the hard
                # cap is never exceeded (not even by one tick of overshoot).
                if travelled + abs(reverse_speed) * tick > max_distance:
                    reason = "distance_reached"
                    break
                omega = dock_align.reverse_correction(alignment)
                twist = nav.Twist()
                twist.linear.x = -abs(reverse_speed)
                twist.angular.z = omega
                sent = await nav.async_send_third_expected_speed(twist)
                if _task_error(sent, "VMR speed command"):
                    reason = "speed_command_rejected"
                    break
                corrections += 1
                await asyncio.sleep(tick)
                now = time.monotonic()
                travelled += abs(reverse_speed) * (now - last)
                last = now
        finally:
            # Order matters: command zero speed and confirm before releasing SDK
            # control.  Otherwise the chassis may keep executing the last
            # reverse velocity after we hand control back (safety issue).
            try:
                zero = nav.Twist()
                zero.linear.x = 0.0
                zero.linear.y = 0.0
                zero.angular.z = 0.0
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
            raise RuntimeError(
                "VMR coarse reverse stop not confirmed "
                f"(zero={stop_confirmed}, release={release_confirmed})")
        return {"state": "completed", "corrections": corrections,
                "distance_m": round(travelled, 3), "reason": reason,
                "duration_s": round(time.monotonic() - started, 2)}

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

    def _dock_vision_features(self, max_age_s=0.4):
        """Read latest V-guide fit from the standalone vision process.

        Returns {'apex_x', 'apex_y', 'bis', 'inc'} or None if stale/missing.
        The file is written atomically by dock_vision, so a read is a snapshot.
        """
        path = getattr(self, "vision_state_path", "/tmp/helios-dock-vision.json")
        try:
            with open(path, "r") as fh:
                d = json.load(fh)
        except (OSError, ValueError):
            return None
        if not isinstance(d, dict) or d.get("stale") or d.get("error"):
            return None
        ts = d.get("ts")
        if not _finite(ts) or (time.monotonic() - float(ts)) > max_age_s:
            return None
        ax, ay, bis = d.get("apex_x"), d.get("apex_y"), d.get("bis")
        if not (_finite(ax) and _finite(ay) and _finite(bis)):
            return None
        return {"apex_x": float(ax), "apex_y": float(ay), "bis": float(bis)}

    async def _vslot_dock(self, job, timeout, max_distance=0.6,
                          fast_speed=0.15, slow_speed=0.05,
                          slow_when_remaining=0.2, tick=0.05,
                          align=False, k_lat=0.8, k_ang=0.02,
                          y_ref=-0.046, angle_ref=92.8,
                          max_yaw_rate=0.20, align_from_m=0.35,
                          max_attempts=3, backoff_m=0.25,
                          lat_tol_m=0.03, ang_tol_deg=3.0,
                          bad_duration_s=0.6):
        """Low-speed reverse into the V-block dock, with retry-on-misalignment.

        Each attempt reverses with point-cloud steering. If the fit deviation
        (|apex_y-ref| or |bis-ref|) stays beyond tolerance while close in, or
        the cap is reached with no dock signal, that attempt is a miss: back
        straight out ``backoff_m`` and re-dock, up to ``max_attempts`` times.
        All safety (speed tiers, distance cap, live charge_arrive stop, zero
        speed confirmation, cancel) is unchanged and checked every tick.
        Returns distance, attempts, stop reason and the alignment trace.

        Safety design (no hard reverse into the post):
          - Third-party speed control at >20 Hz; chassis obstacle stopping stays
            active.  Speed is a *command*, re-evaluated every tick, not a fixed
            move that runs to completion.
          - Live stop signal read every tick: VMR-native `charge_arrive`
            (`_on_dock`), which asserts when the V-block is seated and the
            charging contacts close.  It stops the reverse immediately.
          - Distance is a SAFETY CAP only (default 0.6 m), never the target:
            the base stops on the live signal well before it.  The cap is
            pre-checked before each command so not even one tick overshoots.
          - Two speed tiers: fast while far, slow for the last stretch, then
            zero the instant a stop signal appears.
          - On exit, zero speed is commanded and CONFIRMED before releasing SDK
            control, so the base cannot keep the last reverse velocity after
            control is handed back.  Cancel is checked every tick.

        Returns a dict describing how far it went and why it stopped.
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
        travelled = 0.0
        reason = "cap_reached"
        attempts = 0
        stop_confirmed = False
        release_confirmed = False
        # Sampled alignment trace for verification / retry diagnostics.
        align_trace = []
        last_trace_at = 0.0
        if align:
            try:
                open(str(getattr(self, "vision_state_path",
                                 "/tmp/helios-dock-vision.json")) + ".trace", "w").close()
            except OSError:
                pass

        # Safety cap must exceed nothing weird, and speed tiers must be sane.
        max_distance = max(0.05, min(float(max_distance), 1.0))
        fast_speed = abs(float(fast_speed))
        slow_speed = abs(float(slow_speed))
        max_attempts = max(1, int(max_attempts))
        backoff_m = max(0.0, min(float(backoff_m), 0.5))
        lat_tol_m = abs(float(lat_tol_m))
        ang_tol_deg = abs(float(ang_tol_deg))
        bad_duration_s = max(0.0, float(bad_duration_s))
        docked = False

        try:
            for attempts in range(1, max_attempts + 1):
                # ---- one dock attempt: reverse in with point-cloud steering ----
                attempt_travelled = 0.0
                last = time.monotonic()
                bad_since = None
                if time.monotonic() >= deadline:
                    reason = "timeout"
                    break
                while time.monotonic() < deadline:
                    if job["cancel"].is_set():
                        reason = "cancelled"
                        break
                    if self._on_dock():       # live charge_arrive: seated
                        reason = "on_dock"
                        docked = True
                        break
                    now = time.monotonic()
                    elapsed = max(0.0, now - last)
                    last = now
                    remaining = max_distance - attempt_travelled
                    if remaining <= 0:
                        reason = "cap_reached"
                        break
                    speed = slow_speed if remaining <= slow_when_remaining else fast_speed
                    step = min(speed, remaining / max(tick, 0.01))
                    twist = nav.Twist()
                    twist.linear.x = -step
                    twist.linear.y = 0.0
                    twist.angular.z = 0.0

                    # Rear depth-camera point-cloud steering (dock_vision fit).
                    bad_now = False
                    if align and remaining <= align_from_m:
                        feats = self._dock_vision_features()
                        if feats is not None:
                            e_lat = feats["apex_y"] - y_ref
                            e_ang = feats["bis"] - angle_ref
                            twist.angular.z = max(
                                -max_yaw_rate,
                                min(max_yaw_rate, -k_lat * e_lat + k_ang * e_ang))
                            bad_now = (abs(e_lat) > lat_tol_m or abs(e_ang) > ang_tol_deg)
                            if now - last_trace_at >= 0.2:
                                sample = {"at": attempts,
                                          "ay": round(feats["apex_y"], 3),
                                          "ax": round(feats["apex_x"], 3),
                                          "bis": round(feats["bis"], 1),
                                          "e_lat": round(e_lat, 3),
                                          "e_ang": round(e_ang, 1),
                                          "z": round(twist.angular.z, 3)}
                                align_trace.append(sample)
                                last_trace_at = now
                                try:
                                    tp = str(getattr(
                                        self, "vision_state_path",
                                        "/tmp/helios-dock-vision.json")) + ".trace"
                                    with open(tp, "a") as tf:
                                        tf.write(json.dumps(sample) + "\n")
                                except (OSError, ValueError):
                                    pass
                    # Deviation sustained while close in => this attempt is a
                    # miss; back off and re-dock instead of giving up.
                    if bad_now:
                        if bad_since is None:
                            bad_since = now
                        elif now - bad_since >= bad_duration_s:
                            reason = "misaligned"
                            break
                    else:
                        bad_since = None

                    if _task_error(await nav.async_send_third_expected_speed(twist),
                                   "VMR speed command"):
                        reason = "speed_command_rejected"
                        break
                    # Integrate distance by the ACTUAL commanded speed, not the
                    # fixed fast_speed (which over-counted steering-only ticks).
                    attempt_travelled += step * elapsed
                    travelled += step * elapsed
                    await asyncio.sleep(tick)

                if docked or job["cancel"].is_set() or reason in (
                        "speed_command_rejected", "timeout"):
                    break
                if attempts >= max_attempts:
                    reason = reason if reason in ("misaligned", "cap_reached") else "not_docked"
                    break

                # ---- miss: back straight out backoff_m, then re-dock ----
                reason = "redock"
                backed = 0.0
                back_last = time.monotonic()
                while backed < backoff_m and time.monotonic() < deadline:
                    if job["cancel"].is_set():
                        reason = "cancelled"
                        break
                    bstep = min(slow_speed, backoff_m - backed)
                    back_twist = nav.Twist()
                    back_twist.linear.x = bstep   # +x = forward, away from post
                    back_twist.linear.y = 0.0
                    back_twist.angular.z = 0.0
                    if _task_error(await nav.async_send_third_expected_speed(back_twist),
                                   "VMR backoff command"):
                        reason = "speed_command_rejected"
                        break
                    await asyncio.sleep(tick)
                    bnow = time.monotonic()
                    backed += bstep * max(0.0, bnow - back_last)
                    back_last = bnow
                if job["cancel"].is_set() or reason == "speed_command_rejected":
                    break
                # Let the point-cloud fit settle at the new distance.
                await asyncio.sleep(0.2)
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
            raise RuntimeError(
                "VMR V-slot reverse stop not confirmed "
                f"(zero={stop_confirmed}, release={release_confirmed})")
        result = {"state": "completed",
                  "docked": docked,
                  "distance_m": round(travelled, 3),
                  "reason": reason, "attempts": attempts,
                  "duration_s": round(time.monotonic() - started, 2)}
        if align_trace:
            result["align_trace"] = align_trace
        return result

    async def _charge_async(self, job_id, pose, timeout, approach=True,
                            avoidance=None, coarse_dock=True, coarse_max_distance=0.3,
                            dock_method="vslot", dock_opts=None):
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
        if approach and self.nav is not None:
            await self._navigate_async(job, pose, max(0.1, deadline - time.monotonic()))
            if job["cancel"].is_set():
                raise RuntimeError("charge task cancelled")
            coarse_budget = deadline - time.monotonic()
            opts = dock_opts or {}
            if coarse_dock and coarse_budget > 0:
                if dock_method == "vslot":
                    # V-block mechanical guide: slow straight reverse, stop on
                    # live arrival/current signal.  No point-cloud subscription
                    # needed, so the worker RPC thread stays responsive.
                    coarse = await self._vslot_dock(
                        job, coarse_budget,
                        max_distance=opts.get("max_distance", 0.6),
                        fast_speed=opts.get("fast_speed", 0.15),
                        slow_speed=opts.get("slow_speed", 0.05),
                        slow_when_remaining=opts.get("slow_when_remaining", 0.2),
                        align=bool(opts.get("align", False)),
                        k_lat=opts.get("k_lat", 0.8),
                        k_ang=opts.get("k_ang", 0.02),
                        y_ref=opts.get("y_ref", -0.046),
                        angle_ref=opts.get("angle_ref", 92.8),
                        max_yaw_rate=opts.get("max_yaw_rate", 0.20),
                        align_from_m=opts.get("align_from_m", 0.35),
                        max_attempts=opts.get("max_attempts", 3),
                        backoff_m=opts.get("backoff_m", 0.25),
                        lat_tol_m=opts.get("lat_tol_m", 0.03),
                        ang_tol_deg=opts.get("ang_tol_deg", 3.0),
                        bad_duration_s=opts.get("bad_duration_s", 0.6))
                else:
                    # Legacy point-cloud corridor alignment (kept for opt-in).
                    has_cloud = (self.point_cloud is not None
                                 and (self.sensors.get("point_cloud") or {}).get("points", 0) > 0)
                    if has_cloud:
                        coarse = await self._reverse_align(
                            job, coarse_budget, max_distance=coarse_max_distance)
                if job["cancel"].is_set():
                    raise RuntimeError("charge task cancelled")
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
                    coarse_dock=True, coarse_max_distance=0.3,
                    dock_method="vslot", dock_opts=None):
        try:
            result = asyncio.run(self._charge_async(job_id, pose, timeout,
                                                    approach, avoidance, coarse_dock,
                                                    coarse_max_distance, dock_method,
                                                    dock_opts))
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
