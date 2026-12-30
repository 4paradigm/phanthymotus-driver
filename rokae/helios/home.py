"""Home / auto-charge actuator card for the Helios base."""

from __future__ import annotations

import concurrent.futures
import json
import math
import os
import threading
import time
from uuid import uuid4

from common.snapshot_archive import acp_notify
from common.vendor_runtime import action_schema, tool

from .home_store import DockStore
from .home_vmr_client import VmrClient, VmrUnavailable
from .relative_move import HeliosRelativeMove, base_taken

_MAX_GO_HOME_TIMEOUT = 1800


def _dock_type(value):
    if value is None:
        return None
    if isinstance(value, str):
        value = value.strip()
        if not value:
            return None
        if value in ("0", "1", "2"):
            return int(value)
        raise ValueError("dock_type must be 0, 1 or 2")
    if isinstance(value, bool):
        raise ValueError("dock_type must be 0, 1 or 2")
    if isinstance(value, int) and value in (0, 1, 2):
        return value
    if isinstance(value, float) and value.is_integer() and int(value) in (0, 1, 2):
        return int(value)
    raise ValueError("dock_type must be 0, 1 or 2")


class _MarkedActionId(str):
    response_mark = True


# V-slot dock options: worker option -> (type, default, config key).  The key
# defaults to ``vslot_<option>``; units follow the key suffix (_m, _mps, ...).
# Meanings and measured bases are documented next to each key in config.yaml;
# the defaults here equal those calibrated values (test-enforced), so a key
# dropped from config.yaml never falls back to an uncalibrated number.
_DOCK_OPTS = {
    "max_distance": (float, 0.6, "vslot_max_distance_m"),
    "fast_speed": (float, 0.15, "vslot_fast_speed_mps"),
    "slow_speed": (float, 0.05, "vslot_slow_speed_mps"),
    "slow_when_remaining": (float, 0.2, "vslot_slow_when_remaining_m"),
    "align": (bool, True),
    "k_lat": (float, 0.0),
    "k_ang": (float, 0.02),
    "k_y": (float, 0.8),
    "y_ref": (float, -0.0388),
    "angle_ref": (float, 92.1),
    "max_yaw_rate": (float, 0.20, "vslot_max_yaw_rate_rps"),
    "align_from_m": (float, 0.50),
    "max_lateral_speed": (float, 0.05, "vslot_max_lateral_speed_mps"),
    "fine_from_m": (float, 0.15),
    "coarse_lat_tol_m": (float, 0.015),
    "coarse_ang_tol_deg": (float, 1.5),
    "fine_lat_tol_m": (float, 0.008),
    "fine_ang_tol_deg": (float, 0.8),
    "lateral_sign": (float, 1.0),
    "yaw_sign": (float, 1.0),
    "pre_align": (bool, True),
    "align_timeout_s": (float, 60.0),
    "align_hold_s": (float, 0.3),
    "align_min_lateral_speed": (float, 0.01, "vslot_align_min_lateral_mps"),
    "align_min_yaw_rate": (float, 0.02, "vslot_align_min_yaw_rps"),
    "diverge_lat_m": (float, 0.015),
    "diverge_ang_deg": (float, 3.0),
    "max_attempts": (int, 3),
    "backoff_m": (float, 0.20),
    "abort_lat_tol_m": (float, 0.03),
    "abort_ang_tol_deg": (float, 3.0),
    "bad_duration_s": (float, 0.5),
    "commit_m": (float, 0.06),
    "seat_wait_s": (float, 1.5),
    "stall_s": (float, 2.0),
    "require_vision": (bool, False),
    "vision_wait_s": (float, 1.5),
    "seat_overtravel_m": (float, 0.015),
    "cmd_cap_factor": (float, 1.5),
    "align_lat_tol_m": (float, 0.008),
    "align_ang_tol_deg": (float, 1.0),
    "decouple": (bool, True),
    "vision_max_distance": (float, 1.5, "vslot_vision_max_distance_m"),
    "blind_max_m": (float, 0.35),
    "align_response_s": (float, 3.0),
    "max_align_shift_m": (float, 0.6),
    "settle_s": (float, 2.5),
    "diverge_grace_s": (float, 1.5),
    "charge_on_miss": (bool, False),
    "charge_task_when_docked": (bool, True),
    "dock_here_wait_s": (float, 15.0),
    "push_min_m": (float, 0.012),
    "push_max_m": (float, 0.035),
    "push_speed": (float, 0.03, "vslot_push_speed_mps"),
    "align_mode": (str, "step"),
    "step_lateral_sign": (float, 1.0),
    "max_align_steps": (int, 8),
    "stall_start_s": (float, 3.0),
    "at_seat_m": (float, 0.03),
    "step_lat_tol": (float, 0.015, "vslot_step_lat_tol_m"),
    "step_ang_tol": (float, 1.5, "vslot_step_ang_tol_deg"),
}


class HomeCard:
    PREFIX = "home"

    def __init__(self, config, notify=None, charger=None):
        self.config = config
        self.charger = charger
        self.store = DockStore(config.get("db_path", "/var/lib/helios-home/docks.db"))
        self.client = VmrClient(config)
        self.notify = notify
        self.default_dock = str(config.get("default_dock", "home"))
        self.charge_timeout = float(config.get("charge_timeout_s", 900))
        self.charge_confirm_timeout = float(config.get("charge_confirm_timeout_s", 30))
        self.require_charge_confirmation = bool(config.get("require_charge_confirmation", True))
        self.min_confidence = float(config.get("min_localization_confidence", 0.5))
        self.max_age_ms = float(config.get("max_localization_age_ms", 2000))
        self.localization_statuses = set(config.get("localization_ok_statuses", [0]))
        self.stop_dist = config.get("nav_stop_dist_m")
        self.slow_dist = config.get("nav_slow_dist_m")
        self.approach_first = bool(config.get("navigate_approach", True))
        self.coarse_dock = bool(config.get("coarse_dock", True))
        self.dock_method = str(config.get("dock_method", "vslot"))
        # V-slot reverse: safety-capped, frame-by-frame, stop on live signal.
        self.dock_opts = {name: kind(config.get(key[0] if key else f"vslot_{name}", default))
                          for name, (kind, default, *key) in _DOCK_OPTS.items()}
        apex = config.get("vslot_seat_apex_x")
        self.dock_opts["seat_apex_x"] = float(apex) if apex is not None else None
        # Auto re-dock after the base is knocked / pushed off a dock it had
        # successfully docked on.  Opt-in: it starts motion without a new
        # command, so it is off unless enabled in config or via set_auto_redock.
        # After a vision-ranged dock, store the seated pose as the dock.
        self.dock_relearn = bool(config.get("dock_relearn", True))
        self.dock_relearn_max_m = float(config.get("dock_relearn_max_m", 0.8))
        # Navigate to a staging pose this far in front of the stored dock so a
        # dock moved by hand is approached from the front and seen by vision.
        self.nav_standoff = float(config.get("nav_standoff_m", 0.45))
        self.auto_redock = bool(config.get("auto_redock", False))
        self.redock_grace_s = float(config.get("auto_redock_grace_s", 20))
        self.redock_max_offset_m = float(config.get("auto_redock_max_offset_m", 1.0))
        self.redock_still_m = float(config.get("auto_redock_still_m", 0.05))
        self.redock_max_per_hour = int(config.get("auto_redock_max_per_hour", 3))
        self._redock = {"armed": False, "map_name": None, "dock": None,
                        "lost_since": None, "lost_pose": None, "history": [],
                        "last": None}
        self._redock_stop = threading.Event()
        self._redock_thread = None
        self._lock = threading.RLock()
        self._pool = None
        self._job = None
        self._accepting = True
        self._available = False
        self._start_error = None
        # Base ownership shared with loco_relative_move/base_drive
        # (HeliosRelativeMove.share_base): one card drives the chassis.
        self._peers = ()
        self._stop_fault = None
        self._base_lock = HeliosRelativeMove._base_lock

    def busy(self):
        """True while a go_home/dock_here/undock job holds the base."""
        with self._lock:
            self._clear_stale_job_locked()
            return self._job is not None

    def _claim_base_locked(self):
        """Under the base lock: refuse when another linked base card is moving."""
        taken = base_taken(self)
        if taken:
            raise RuntimeError(taken.get("error") or "another card is moving the base")

    def get_tool(self):
        schema = action_schema(
            {
                "info": ([], "查看 home 卡功能和安全说明"),
                "status": ([], "只读查看地图、当前位姿、定位和当前充电点"),
                "list_docks": ([], "列出当前地图上的充电点"),
                "register_dock": (["name"], "把机器人当前定位位姿保存为充电点并设为默认"),
                "set_dock": (["name"], "切换当前地图的默认充电点"),
                "delete_dock": (["name"], "删除当前地图的充电点，不移动机器人"),
                "get_dock": ([], "读取当前地图选中的充电点"),
                "go_home": (["name", "timeout", "dock_type", "confirm_move"],
                            "导航到充电点，深度相机识别 V 型块对准后倒车入桩并确认充电"),
                "dock_here": (["name", "timeout", "dock_type", "confirm_move"],
                              "机器人已被放到桩前 0.3-0.9 米（尾部朝桩）时，不导航，识别到桩后对准入桩充电（最多等 15 秒识别）"),
                "set_auto_redock": (["enabled", "confirm_move"],
                                    "开关掉桩自动回充：成功充电后被推离桩且静止一段时间，自动重新回桩"),
                "cancel": ([], "取消当前回桩充电任务"),
                "start": ([], "启动 home 卡，不发运动指令"),
                "stop": ([], "停止 home 卡并取消正在进行的回桩任务"),
                "set_dock_type": (["dock_type"], "设置 VMR 充电桩对接类型 0/1/2"),
                "relay": (["state", "confirm_move"], "控制 VMR 充电继电器"),
                "undock": (["distance_m", "angle_deg", "confirm_move"], "退出充电桩"),
            },
            {
                "name": {"type": "string", "description": "充电点名称，默认 home"},
                "timeout": {"type": "number", "minimum": 30, "maximum": 1800,
                            "default": int(self.charge_timeout),
                            "description": "充电任务超时（秒）"},
                "dock_type": {"type": "integer", "enum": [0, 1, 2],
                              "description": "VMR ChargeDockType；不确定时不要填写"},
                "confirm_move": {"type": "boolean",
                                 "description": "回桩/退桩/继电器会改变状态，必须手动输入 true"},
                "state": {"type": "boolean", "description": "继电器 true=开，false=关"},
                "enabled": {"type": "boolean", "description": "掉桩自动回充 true=开，false=关"},
                "distance_m": {"type": "number", "minimum": 0.1, "maximum": 1.5,
                               "default": float(self.config.get("undock_distance_m", 0.4)),
                               "description": "退桩距离（米）"},
                "angle_deg": {"type": "number", "default": float(self.config.get("undock_angle_deg", 180)),
                              "description": "退桩方向角（度），180 通常表示后退"},
            },
        )
        schema["x-resource"] = "base"
        schema["x-is-dangerous"] = True
        # go_home uses ONE shared wall-clock budget (timeout) for navigation +
        # charge in the worker, then adds charge-confirmation telemetry.  The
        # completion deadline must cover that total plus the ACP delivery margin.
        schema["x-completion"] = {
            "actions": ["go_home", "dock_here", "undock"],
            # go_home shares one <=1800 s budget + confirm; undock is bounded
            # by the worker at 45 s.  Cover both with a generous single value.
            "timeout": int(_MAX_GO_HOME_TIMEOUT + self.charge_confirm_timeout + 30),
        }
        schema["x-hooks"] = {"on_interrupt_motion": {"action": "cancel", "params": {}}}
        return tool(
            "home",
            "actuator",
            "Helios 充电桩管理：保存/选择充电点，自动回桩充电，只读地图与定位状态。"
            "末端由后深度相机识别 V 型块，先原地对准再低速倒车入桩，失败自动退出重试；"
            "可选掉桩自动回充（默认关）。",
            schema,
        )

    def start(self):
        with self._lock:
            old_job = self._job
            self._job = None
            if old_job is not None:
                old_job["cancel"].set()
            old_pool, self._pool = self._pool, None
            self._accepting = True
            self._pool = concurrent.futures.ThreadPoolExecutor(
                max_workers=1, thread_name_prefix="helios-home")
        if old_job is not None and old_job.get("job_id"):
            try:
                self.client.cancel(old_job["job_id"])
            except Exception:
                pass
        if old_pool is not None:
            old_pool.shutdown(wait=False, cancel_futures=True)
        self.client.close()
        try:
            self.store.open()
            self.client.start()
            self._available = True
            self._start_error = None
            self._start_redock_monitor()
        except (VmrUnavailable, OSError, RuntimeError) as exc:
            self._available = False
            self._start_error = str(exc) or type(exc).__name__
            print(f"[home] VMR unavailable: {self._start_error}", flush=True)
        return {"state": "ready" if self._available else "unavailable"}

    def stop(self):
        self._stop_redock_monitor()
        with self._lock:
            self._accepting = False
            self._redock_disarm_locked()
            job = self._job
            if job is not None:
                job["cancel"].set()
        if job is not None:
            job_id = job.get("job_id")
            if not job_id:
                with self._lock:
                    job["stop_error"] = "charge task has no VMR job id"
                return {"state": "error", "error": job["stop_error"],
                        "active_job": True}
            if not self._available:
                with self._lock:
                    job["stop_error"] = "VMR backend is unavailable"
                return {"state": "error", "error": job["stop_error"],
                        "active_job": True}
            try:
                self.client.cancel(job_id)
            except Exception as exc:
                error = str(exc) or type(exc).__name__
                with self._lock:
                    job["stop_error"] = error
                return {"state": "error", "error": error, "active_job": True}
        with self._lock:
            if self._job is job:
                self._job = None
            pool, self._pool = self._pool, None
        if pool is not None:
            pool.shutdown(wait=False, cancel_futures=True)
        self.client.close()
        self.store.close()
        self._available = False
        self._start_error = None
        return {"state": "idle"}

    def dispatch(self, action, args):
        if action == "info":
            return {"name": "home", "type": "actuator",
                    "purpose": "充电点管理与自动回桩充电：register_dock 保存充电点，"
                               "go_home 导航回桩，dock_here 在桩前直接入桩，undock 退桩，"
                               "status 只读查看定位、充电点和充电状态。",
                    "safety": "go_home/dock_here/undock/relay/set_auto_redock 需要 "
                              "confirm_move=true；一次只运行一个运动任务，可用 cancel 取消；"
                              "同一时间只能有一张卡驱动底盘。"}
        if action == "status":
            return self._status()
        if action == "start":
            return self.start()
        if action == "stop":
            return self.stop()
        if action == "list_docks":
            return self._list_docks()
        if action == "register_dock":
            return self._register_dock(args)
        if action == "set_dock":
            return self._set_dock(args)
        if action == "delete_dock":
            return self._delete_dock(args)
        if action == "get_dock":
            return self._get_dock()
        if action == "set_dock_type":
            return self._set_dock_type(args)
        if action == "go_home":
            return self._go_home(args)
        if action == "dock_here":
            return self._go_home(args, navigate=False)
        if action == "set_auto_redock":
            return self._set_auto_redock(args)
        if action == "cancel":
            return self._cancel()
        if action == "relay":
            return self._relay(args)
        if action == "undock":
            return self._undock(args)
        return None

    def _require_available(self):
        if not self._accepting:
            raise RuntimeError("home card is stopped")
        if not self._available:
            raise RuntimeError(self._start_error or "VMR home backend is unavailable")
        # A dead VMR worker must not leave the card permanently unavailable.
        ensure_alive = getattr(self.client, "ensure_alive", None)
        if callable(ensure_alive):
            try:
                ensure_alive()
            except Exception as exc:
                self._available = False
                self._start_error = str(exc) or type(exc).__name__
                print(f"[home] VMR worker restart failed: {self._start_error}", flush=True)
                raise RuntimeError(self._start_error) from exc

    def _clear_stale_job_locked(self):
        """Drop a job whose VMR future already settled but whose worker thread lagged."""
        job = self._job
        if job is None:
            return
        charge_job = job.get("charge_job")
        if charge_job is None:
            return
        event = getattr(charge_job, "event", None)
        if event is not None and event.is_set() and self._job is job:
            self._job = None

    def _snapshot(self):
        self._require_available()
        return self.client.snapshot()

    def _charger_snapshot(self):
        return self.charger.snapshot() if self.charger is not None else None

    def _status(self):
        if not self._accepting:
            return {"state": "stopped", "accepted": False,
                    "active_job": self._job is not None,
                    "charger": self._charger_snapshot()}
        try:
            snapshot = self._snapshot()
        except Exception as exc:
            return {"state": "unavailable", "error": str(exc) or type(exc).__name__,
                    "accepted": self._accepting, "active_job": self._job is not None,
                    "charger": self._charger_snapshot()}
        map_name = snapshot.get("map_name") or ""
        dock = self.store.get(map_name) if map_name else None
        return {
            "state": "ready" if self._accepting else "stopped",
            "map_name": map_name,
            "pose": snapshot.get("pose"),
            "confidence": snapshot.get("confidence"),
            "loc_status": snapshot.get("status"),
            "age_ms": snapshot.get("age_ms"),
            "dock": dock,
            "charger": self._charger_snapshot(),
            "active_job": self._job is not None,
            "capabilities": snapshot.get("capabilities"),
            "dock_vision": snapshot.get("dock_vision"),
            "auto_redock": self._redock_status(),
        }

    def _map_and_snapshot(self):
        snapshot = self._snapshot()
        map_name = snapshot.get("map_name")
        if not isinstance(map_name, str) or not map_name:
            raise RuntimeError("VMR has no current map; load a map before using home")
        return map_name, snapshot

    def _list_docks(self):
        map_name, _ = self._map_and_snapshot()
        return {"map_name": map_name, "docks": self.store.list(map_name)}

    def _register_dock(self, args):
        name = args.get("name", self.default_dock)
        map_name, snapshot = self._map_and_snapshot()
        self._require_localization(snapshot)
        pose = snapshot.get("pose")
        if not isinstance(pose, dict):
            raise RuntimeError("no current VMR pose")
        dock = self.store.upsert(map_name, name, pose["x"], pose["y"], pose["yaw"])
        return {"state": "saved", "map_name": map_name, "dock": dock}

    def _set_dock(self, args):
        name = args.get("name", self.default_dock)
        map_name, _ = self._map_and_snapshot()
        return {"state": "selected", "map_name": map_name,
                "dock": self.store.select(map_name, name)}

    def _delete_dock(self, args):
        name = args.get("name", self.default_dock)
        map_name, _ = self._map_and_snapshot()
        deleted = self.store.delete(map_name, name)
        return {"state": "deleted" if deleted else "not_found",
                "map_name": map_name, "name": name}

    def _get_dock(self):
        map_name, _ = self._map_and_snapshot()
        return {"map_name": map_name, "dock": self.store.get(map_name)}

    def _set_dock_type(self, args):
        self._require_available()
        dock_type = _dock_type(args.get("dock_type"))
        if dock_type is None:
            raise ValueError("dock_type must be 0, 1 or 2")
        return {"state": "set", "result": self.client.set_dock_type(dock_type)}

    def _require_no_active_job(self, action):
        with self._lock:
            self._clear_stale_job_locked()
            if self._job is not None:
                raise RuntimeError(
                    f"{action} rejected while a go_home task is active; cancel first")

    def _require_localization(self, snapshot):
        status = snapshot.get("status")
        try:
            status = int(status)
        except (TypeError, ValueError):
            raise RuntimeError("VMR localization status is unavailable") from None
        if status not in self.localization_statuses:
            raise RuntimeError(
                f"VMR localization status {status} is not healthy; relocalize before go_home")
        confidence = snapshot.get("confidence")
        try:
            confidence = float(confidence)
        except (TypeError, ValueError):
            raise RuntimeError("VMR localization confidence is unavailable") from None
        if not math.isfinite(confidence) or confidence < self.min_confidence:
            raise RuntimeError(
                f"VMR localization confidence {confidence:.3f} is below "
                f"{self.min_confidence:.3f}; relocalize before go_home")
        age_ms = snapshot.get("age_ms")
        try:
            age_ms = float(age_ms)
        except (TypeError, ValueError):
            raise RuntimeError("VMR localization age is unavailable") from None
        if not math.isfinite(age_ms) or age_ms > self.max_age_ms:
            raise RuntimeError(
                f"VMR localization sample is stale ({age_ms:.1f} ms > "
                f"{self.max_age_ms:.1f} ms); retry after localization updates")

    def _go_home(self, args, navigate=True, internal=False):
        label_action = "go_home" if navigate else "dock_here"
        if args.get("confirm_move") is not True:
            raise ValueError(f"confirm_move=true is required for {label_action}")
        if not navigate and not (self.coarse_dock and self.dock_method == "vslot"
                                 and self.dock_opts.get("align")):
            raise RuntimeError("dock_here needs coarse_dock, dock_method=vslot and vslot_align")
        requested_name = args.get("name")
        timeout = args.get("timeout", self.charge_timeout)
        if (not isinstance(timeout, (int, float)) or isinstance(timeout, bool)
                or not 30 <= timeout <= _MAX_GO_HOME_TIMEOUT):
            raise ValueError("timeout must be between 30 and 1800 seconds")
        dock_type = _dock_type(args.get("dock_type"))
        # No motor_enable gate here: the chassis reports motor_enable=0 even in
        # auto mode (idle-guard auto-disable), so it is not an auto-mode flag.
        # VMR's async_NavigateTo / async_charge_task own motor enablement and
        # report a real error if the base cannot move.
        map_name, snapshot = self._map_and_snapshot()
        self._require_localization(snapshot)
        dock = (self.store.get(map_name, requested_name) if requested_name is not None
                else self.store.get(map_name))
        if dock is None:
            label = requested_name if requested_name is not None else self.default_dock
            raise RuntimeError(f"no charging point {label!r} on map {map_name!r}")
        with self._base_lock, self._lock:
            if not self._accepting:
                raise RuntimeError("home card is stopped")
            self._clear_stale_job_locked()
            if self._job is not None:
                raise RuntimeError("another go_home action is active")
            self._claim_base_locked()
            job = {
                "action_id": (f"rokae_home_auto_{uuid4().hex}" if internal
                              else f"rokae_home_{uuid4().hex}"),
                "cancel": threading.Event(),
                "job_id": None,
                "response_sent": threading.Event(),
                "map_name": map_name,
                "dock": dock,
                "charge_job": None,
                "internal": internal,
            }
            self._job = job
            if not internal:
                # A new explicit dock supersedes any auto re-dock state.
                self._redock_disarm_locked()
        try:
            charge_job = self.client.charge(
                dock["x"], dock["y"], dock["theta"],
                dock_type=dock_type, timeout=int(timeout),
                stop_dist=self.stop_dist, slow_dist=self.slow_dist,
                approach=self.approach_first, coarse_dock=self.coarse_dock,
                dock_method=self.dock_method, dock_opts=self.dock_opts,
                navigate=navigate, nav_standoff=self.nav_standoff,
            )
            with self._lock:
                job["job_id"] = charge_job.job_id
                job["charge_job"] = charge_job
                cancelled = job["cancel"].is_set()
            if cancelled:
                # A cancel that arrived before the job id was assigned must be
                # confirmed against VMR.  If the immediate cancel fails, hand
                # the job to _run_job which retries cancellation with backoff
                # and only clears the action once VMR confirms stop.  Never
                # leave the task running untracked or drop the action_id.
                try:
                    self.client.cancel(job["job_id"])
                    confirmed = True
                except Exception:
                    confirmed = False
                    job["cancel_retry"] = True
                # A confirmed cancel is the terminal reply: no ACP completion.
                job["reply_terminal"] = confirmed
                self._submit_locked_job(job, self._run_job, job, charge_job, int(timeout))
                if confirmed:
                    with self._lock:
                        if self._job is job:
                            self._job = None
                    return {"state": "cancelled", "action_id": job["action_id"], "dock": dock}
                return {"state": "cancelling", "action_id": _MarkedActionId(job["action_id"]),
                        "dock": dock}
            self._submit_locked_job(job, self._run_job, job, charge_job, int(timeout))
        except Exception:
            with self._lock:
                if self._job is job:
                    self._job = None
            raise
        return {"state": "running", "action_id": _MarkedActionId(job["action_id"]), "dock": dock}

    def _submit_locked_job(self, job, fn, *args):
        # Submit under the lock that owns the job slot: a stop()/start() racing
        # this call either already took the job (and cancelled it) or must wait
        # until the runner is queued on the live pool.
        with self._lock:
            if self._job is job and self._pool is not None:
                self._pool.submit(fn, *args)
                return
        # The slot was taken by stop()/start(): never leave the accepted VMR
        # task running untracked.
        if job.get("job_id"):
            self.client.cancel(job["job_id"])
        raise RuntimeError("home card stopped while the task was starting")

    def response_sent(self, action_id):
        with self._lock:
            job = self._job
        if job is not None and job["action_id"] == action_id:
            job["response_sent"].set()

    def _confirm_cancel(self, job_id, *, attempts=5, delay=0.2):
        """Retry VMR cancel until the stop is confirmed (bounded)."""
        last = None
        for attempt in range(attempts):
            try:
                self.client.cancel(job_id)
                return True
            except Exception as exc:
                last = exc
                if attempt < attempts - 1:
                    time.sleep(delay)
        print(f"[home] failed to confirm VMR cancel for {job_id}: {last}", flush=True)
        return False

    def _run_job(self, job, charge_job, timeout):
        status, result = "error", {}
        try:
            if job.get("cancel_retry") and job.get("job_id"):
                # Cancel raced ahead of job-id assignment and the immediate
                # stop failed.  Retry until confirmed; if VMR never confirms,
                # fail closed and keep the job addressable rather than posting
                # a bogus "cancelled" while the base may still be moving.
                if not self._confirm_cancel(job["job_id"]):
                    # Keep this job addressable: further cancel/stop calls must
                    # still be able to reach the moving VMR task.
                    job["stop_pending"] = True
                    raise RuntimeError("VMR did not confirm charge stop")
            result = charge_job.wait(timeout + 15)
            # A cancel arriving in any blocking phase must win over completion.
            if job["cancel"].is_set():
                raise RuntimeError("charge task cancelled")
            if self.require_charge_confirmation:
                if self.charger is None:
                    # Fail closed: success requires a measured charging current.
                    raise RuntimeError("charge confirmation required but no charger telemetry")
                charger_state = self.charger.wait_charging(self.charge_confirm_timeout)
                if job["cancel"].is_set():
                    raise RuntimeError("charge task cancelled during charging confirmation")
                result = dict(result or {})
                result["charger"] = charger_state
                if not charger_state.get("charge_confirmed"):
                    coarse = result.get("coarse_dock") if isinstance(result, dict) else None
                    seated = isinstance(coarse, dict) and coarse.get("docked")
                    if charger_state.get("on_dock") or seated:
                        raise RuntimeError(
                            "seated on the dock (charge_arrive) but no charging current; "
                            "check that the charging pile is powered on")
                    raise RuntimeError(
                        "VMR charge task finished but no charging current was confirmed")
            status = "completed"
        except Exception as exc:
            status = "cancelled" if job["cancel"].is_set() else "error"
            result = {"error": str(exc) or type(exc).__name__,
                      "charger": self._charger_snapshot()}
        if job.get("stop_pending"):
            # Stop never confirmed: keep the job slot for further cancel/stop
            # and do not post a terminal completion that would hide motion.
            print(f"[home] {job['action_id']} stop pending; job kept for retry", flush=True)
            return
        self._log_dock_result(job, status, result)
        if status == "completed":
            self._relearn_dock(job, result)
        if job.get("internal"):
            with self._lock:
                if self._job is job:
                    self._job = None
                self._redock["last"] = {"status": status, "ts": time.time(),
                                        "error": result.get("error")
                                        if isinstance(result, dict) else None}
                if status == "completed":
                    self._redock_arm_locked(job)
                else:
                    self._redock_disarm_locked()
            print(f"[home] auto re-dock {status}", flush=True)
            return
        self._finish(job, status, result, arm=status == "completed")

    def _relay(self, args):
        self._require_no_active_job("relay")
        with self._lock:
            self._redock_disarm_locked()
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for relay changes")
        state = args.get("state")
        if type(state) is not bool:
            raise ValueError("state must be boolean")
        self._require_available()
        return {"state": "completed", "result": self.client.relay(state)}

    def _undock(self, args):
        self._require_no_active_job("undock")
        with self._lock:
            # Leaving the dock on purpose must never trigger an auto re-dock.
            self._redock_disarm_locked()
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for undock")
        distance = args.get("distance_m", self.config.get("undock_distance_m", 0.4))
        angle = args.get("angle_deg", self.config.get("undock_angle_deg", 180))
        if (not isinstance(distance, (int, float)) or isinstance(distance, bool)
                or not 0.1 <= distance <= 1.5):
            raise ValueError("distance_m must be between 0.1 and 1.5")
        if (not isinstance(angle, (int, float)) or isinstance(angle, bool)
                or not math.isfinite(angle) or not -180.0 <= angle <= 180.0):
            raise ValueError("angle_deg must be finite and between -180 and 180")
        self._require_available()
        _, snapshot = self._map_and_snapshot()
        self._require_localization(snapshot)
        # undock is a cancellable motion action: use the same job slot as
        # go_home so cancel/stop/interrupt reach the VMR handle.
        with self._base_lock, self._lock:
            if not self._accepting or self._pool is None:
                raise RuntimeError("home card is not started")
            self._clear_stale_job_locked()
            if self._job is not None:
                raise RuntimeError("another motion task is active")
            self._claim_base_locked()
            job = {
                "action_id": f"rokae_undock_{uuid4().hex}",
                "kind": "undock",
                "cancel": threading.Event(),
                "job_id": None,
                "charge_job": None,
                "response_sent": threading.Event(),
            }
            self._job = job
        try:
            undock_job = self.client.undock(distance, angle)
            with self._lock:
                job["job_id"] = undock_job.job_id
                job["charge_job"] = undock_job
                cancelled = job["cancel"].is_set()
            if cancelled:
                # Same race as go_home: the stop must be confirmed before the
                # job slot is released.  On failure keep the slot and let
                # _run_undock retry cancellation until VMR confirms.
                confirmed = self._confirm_cancel(undock_job.job_id)
                if not confirmed:
                    job["cancel_retry"] = True
                job["reply_terminal"] = confirmed
                self._submit_locked_job(job, self._run_undock, job, undock_job)
                if confirmed:
                    with self._lock:
                        if self._job is job:
                            self._job = None
                    return {"state": "cancelled", "action_id": job["action_id"]}
                return {"state": "cancelling",
                        "action_id": _MarkedActionId(job["action_id"])}
            self._submit_locked_job(job, self._run_undock, job, undock_job)
        except Exception:
            with self._lock:
                if self._job is job:
                    self._job = None
            raise
        return {"state": "running", "action_id": _MarkedActionId(job["action_id"])}

    def _run_undock(self, job, undock_job):
        status, result = "error", {}
        try:
            if job.get("cancel_retry") and job.get("job_id"):
                if not self._confirm_cancel(job["job_id"]):
                    job["stop_pending"] = True
                    raise RuntimeError("VMR did not confirm undock stop")
            result = {"result": undock_job.wait(50)}
            status = "cancelled" if job["cancel"].is_set() else "completed"
        except Exception as exc:
            status = "cancelled" if job["cancel"].is_set() else "error"
            result = {"error": str(exc) or type(exc).__name__}
        if job.get("stop_pending"):
            print(f"[home] {job['action_id']} undock stop pending; job kept for retry",
                  flush=True)
            return
        self._finish(job, status, result)

    def _finish(self, job, status, result, arm=False):
        """Release the job slot and post the ACP completion, unless the
        dispatch reply was already terminal (synchronously confirmed cancel)."""
        terminal = job.get("reply_terminal")
        if self.notify is None and not terminal:
            job["response_sent"].wait(10)
        with self._lock:
            if self._job is job:
                self._job = None
            if arm:
                self._redock_arm_locked(job)
        if not terminal:
            self._deliver(job["action_id"], status, result)

    def _cancel(self):
        with self._lock:
            self._redock_disarm_locked()
            job = self._job
            if job is None:
                return {"state": "idle", "reason": "no_active_job"}
            job["cancel"].set()
            job_id = job["job_id"]
        if job_id:
            try:
                self.client.cancel(job_id)
            except Exception as exc:
                return {"state": "cancelling", "error": str(exc) or type(exc).__name__}
        return {"state": "cancelling", "action_id": job["action_id"]}

    def _relearn_dock(self, job, result):
        """Move the stored dock to where the base actually seated.

        A hand-moved dock is found by vision, but navigation still targets the
        stored pose.  After a vision-ranged, confirmed dock the seated pose IS
        the dock, so store it: the next go_home stages in front of the real
        dock and repeated small moves never accumulate.  Bounded by
        ``dock_relearn_max_m`` so a localization error cannot drag it away.
        """
        if not self.dock_relearn:
            return
        try:
            coarse = result.get("coarse_dock") if isinstance(result, dict) else None
            if not (isinstance(coarse, dict) and coarse.get("docked")
                    and coarse.get("vision_range")):
                return
            dock = job.get("dock") or {}
            # Direct snapshot: no worker restart from the job thread.
            snapshot = self.client.snapshot()
            map_name = snapshot.get("map_name")
            if map_name != job.get("map_name"):
                return
            self._require_localization(snapshot)
            pose = snapshot.get("pose") or {}
            shift = math.hypot(pose["x"] - dock["x"], pose["y"] - dock["y"])
            if shift < 0.02:
                return
            if shift > self.dock_relearn_max_m:
                print(f"[home] dock {dock.get('name')!r} not relearned: seated "
                      f"{shift:.2f} m from stored pose", flush=True)
                return
            self.store.upsert(map_name, dock["name"], pose["x"], pose["y"], pose["yaw"],
                              select=False)
            print(f"[home] dock {dock['name']!r} relearned: moved {shift:.3f} m", flush=True)
        except Exception as exc:
            print(f"[home] dock relearn skipped: {exc}", flush=True)

    def _log_dock_result(self, job, status, result):
        """One container-log line per dock so on-robot failures are diagnosable."""
        try:
            coarse = (result or {}).get("coarse_dock") if isinstance(result, dict) else None
            if coarse is None and job.get("kind") != "undock":
                # A failed charge task drops the dock result; the worker also
                # leaves its summary next to the trace file.
                path = str(getattr(self.client, "vision_state_path",
                                   "/tmp/helios-dock-vision.json")) + ".trace.last"
                try:
                    with open(path) as fh:
                        coarse = json.load(fh)
                except (OSError, ValueError):
                    coarse = None
            brief = {"status": status, "error": (result or {}).get("error")
                     if isinstance(result, dict) else None}
            if isinstance(coarse, dict):
                brief.update({k: coarse.get(k) for k in (
                    "state", "reason", "attempts", "distance_m", "commanded_m",
                    "position_source", "history")})
            print(f"[home] dock {job.get('action_id')} " + json.dumps(
                brief, ensure_ascii=False, default=str), flush=True)
        except Exception:
            pass

    # ---- auto re-dock after human intervention --------------------------
    def _redock_arm_locked(self, job):
        if job.get("kind") == "undock" or not job.get("dock"):
            return
        self._redock.update({"armed": True, "map_name": job.get("map_name"),
                             "dock": job.get("dock"), "lost_since": None,
                             "lost_pose": None})

    def _redock_disarm_locked(self):
        self._redock.update({"armed": False, "lost_since": None, "lost_pose": None})

    def _redock_status(self):
        with self._lock:
            r = self._redock
            return {"enabled": self.auto_redock, "armed": r["armed"],
                    "off_dock_s": (round(time.monotonic() - r["lost_since"], 1)
                                   if r["lost_since"] else None),
                    "recent": len([t for t in r["history"]
                                   if time.monotonic() - t < 3600]),
                    "last": r["last"]}

    def _set_auto_redock(self, args):
        if args.get("confirm_move") is not True:
            raise ValueError("confirm_move=true is required for set_auto_redock")
        enabled = args.get("enabled")
        if type(enabled) is not bool:
            raise ValueError("enabled must be boolean")
        with self._lock:
            self.auto_redock = enabled
            if not enabled:
                self._redock["lost_since"] = None
        return {"state": "set", "auto_redock": self._redock_status()}

    def _start_redock_monitor(self):
        if self._redock_thread is not None and self._redock_thread.is_alive():
            return
        self._redock_stop.clear()
        self._redock_thread = threading.Thread(
            target=self._redock_loop, name="helios-home-redock", daemon=True)
        self._redock_thread.start()

    def _stop_redock_monitor(self):
        self._redock_stop.set()
        thread = self._redock_thread
        self._redock_thread = None
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2)

    def _redock_loop(self):
        while not self._redock_stop.wait(1.0):
            try:
                self._redock_tick()
            except Exception as exc:   # never let the monitor die silently
                print(f"[home] auto re-dock check failed: {exc}", flush=True)

    def _redock_tick(self, now=None):
        """One watchdog step.  Returns a short decision string (for tests)."""
        now = time.monotonic() if now is None else now
        with self._lock:
            r = self._redock
            if not (self.auto_redock and r["armed"] and self._accepting
                    and self._available and self._job is None):
                r["lost_since"] = None
                return "idle"
        if self.charger is None:
            return "no_charger"
        charger = self.charger.snapshot()
        if not charger.get("available"):
            return "charger_unavailable"     # never act on missing telemetry
        if charger.get("on_dock") or charger.get("charge_confirmed"):
            with self._lock:
                r["lost_since"] = None
                r["lost_pose"] = None
            return "on_dock"
        try:
            map_name, snapshot = self._map_and_snapshot()
            self._require_localization(snapshot)
        except Exception:
            return "no_localization"
        pose = snapshot.get("pose") or {}
        with self._lock:
            dock = r["dock"]
            if map_name != r["map_name"] or not dock:
                self._redock_disarm_locked()
                return "map_changed"
            offset = math.hypot(pose["x"] - dock["x"], pose["y"] - dock["y"])
            if offset > self.redock_max_offset_m:
                # Taken away on purpose (or driven off by another card).
                self._redock_disarm_locked()
                print(f"[home] auto re-dock disarmed: base {offset:.2f} m from dock",
                      flush=True)
                return "too_far"
            if r["lost_since"] is None or r["lost_pose"] is None:
                r["lost_since"], r["lost_pose"] = now, (pose["x"], pose["y"])
                return "lost"
            moved = math.hypot(pose["x"] - r["lost_pose"][0],
                               pose["y"] - r["lost_pose"][1])
            if moved > self.redock_still_m:
                # Still being pushed/driven: restart the grace period.
                r["lost_since"], r["lost_pose"] = now, (pose["x"], pose["y"])
                return "moving"
            if now - r["lost_since"] < self.redock_grace_s:
                return "waiting"
            r["history"] = [t for t in r["history"] if now - t < 3600]
            if len(r["history"]) >= self.redock_max_per_hour:
                self._redock_disarm_locked()
                print("[home] auto re-dock disarmed: hourly limit reached", flush=True)
                return "rate_limited"
            r["lost_since"] = None
            dock_name = dock.get("name")
        print(f"[home] base off dock {offset:.2f} m and still; auto re-docking", flush=True)
        try:
            self._go_home({"name": dock_name, "confirm_move": True,
                           "timeout": int(self.charge_timeout)}, internal=True)
        except Exception as exc:
            # Refused before any motion (base held, localization dropout, a
            # job in between): retry after the grace period, no hourly slot.
            print(f"[home] auto re-dock not started: {exc}", flush=True)
            return "not_started"
        with self._lock:
            r["history"].append(now)
        return "redocking"

    def _deliver(self, action_id, status, result):
        if self.notify is not None:
            self.notify(action_id, status, result)
            return
        ca = os.environ.get("AGENT_CORE_CA_CERT")
        if not ca:
            print(f"[home] AGENT_CORE_CA_CERT missing; {action_id} not reported", flush=True)
            return
        # Shared helper, CA-verified: checks the Core certificate against
        # AGENT_CORE_CA_CERT and refuses http:// URLs.
        acp_notify(action_id, status, result, "home", retries=2, require_ca_cert=True)
