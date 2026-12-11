"""Pure-Python wrapper for Elite Robots CS series SDK (Dashboard, RTSI, EliteDriver)."""

from __future__ import annotations

import concurrent.futures
import math
import os
import threading
import time
from pathlib import Path
from typing import Any

if __package__:
    from .model import DEFAULT_MODEL_NAME, JOINT_NAMES
else:
    from model import DEFAULT_MODEL_NAME, JOINT_NAMES

ESTOP_SAFETY_MODES = {
    "SYSTEM_EMERGENCY_STOP",
    "ROBOT_EMERGENCY_STOP",
}

PROTECTIVE_SAFETY_MODES = {
    "PROTECTIVE_STOP",
    "SAFEGUARD_STOP",
    "AUTOMATIC_MODE_SAFEGUARD_STOP",
    "SYSTEM_THREE_POSITION_ENABLING_STOP",
    "TP_THREE_POSITION_ENABLING_STOP",
}


class ArmPowerRequiredError(RuntimeError):
    """Raised when arm motion is requested before motor_power has enabled and released brakes."""


class ArmNotConfiguredError(RuntimeError):
    """Raised when an arm action is called while arm.controller_ip is empty."""


def _enum_name(val: Any) -> str:
    if val is None:
        return "UNKNOWN"
    if hasattr(val, "name"):
        return str(val.name)
    return str(val)


def _load_sdk() -> Any:
    try:
        import elite_cs_sdk  # type: ignore
        return elite_cs_sdk
    except ImportError as exc:
        raise RuntimeError(
            "elite_cs_sdk is not installed; build and install the wheel from "
            "Elite_Robots_CS_SDK + Elite_Robots_CS_SDK_Python"
        ) from exc


class ArmClient:
    """Manages Dashboard (29999), RTSI (30004), and EliteDriver trajectory/freedrive sessions."""

    def __init__(self, config: dict[str, Any] | None = None, *, sdk: Any = None):
        cfg = (config or {}).get("arm", config or {})
        self._lock = threading.RLock()
        self._connect_lock = threading.Lock()
        self._config_epoch = 0
        self._sdk = sdk

        self.controller_ip = (os.environ.get("ELITE_CONTROLLER_IP") or str(cfg.get("controller_ip", ""))).strip()
        self.local_ip = (os.environ.get("ELITE_LOCAL_IP") or str(cfg.get("local_ip", ""))).strip()
        self.dashboard_port = int(cfg.get("dashboard_port", 29999) or 29999)
        self.rtsi_frequency_hz = float(cfg.get("rtsi_frequency_hz", 50.0) or 50.0)
        self.model_name = (os.environ.get("ELITE_MODEL_NAME") or str(cfg.get("model_name", DEFAULT_MODEL_NAME))).strip()
        self.headless_mode = bool(cfg.get("headless_mode", True))
        self.connect_timeout_s = float(cfg.get("connect_timeout_s", 3.0) or 3.0)
        self.motion_timeout_s = float(cfg.get("motion_timeout_s", 120.0) or 120.0)

        res_dir = Path(__file__).with_name("resource")
        self.output_recipe_path = str(res_dir / "output_recipe.txt")
        self.input_recipe_path = str(res_dir / "input_recipe.txt")

        self._dashboard: Any = None
        self._rtsi: Any = None
        self._driver: Any = None
        self._connected = False
        self._detected_robot_type: str | None = None
        self._last_error: str | None = None

    @property
    def configured(self) -> bool:
        with self._lock:
            return bool(self.controller_ip)

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connected

    @property
    def detected_robot_type(self) -> str | None:
        with self._lock:
            return self._detected_robot_type

    def _get_sdk(self) -> Any:
        with self._lock:
            if self._sdk is None:
                self._sdk = _load_sdk()
            return self._sdk

    def reconfigure(
        self,
        *,
        controller_ip: str | None = None,
        local_ip: str | None = None,
        dashboard_port: int | None = None,
        model_name: str | None = None,
        headless_mode: bool | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            changed = False
            if controller_ip is not None and str(controller_ip).strip() != self.controller_ip:
                self.controller_ip = str(controller_ip).strip()
                changed = True
            if local_ip is not None:
                self.local_ip = str(local_ip).strip()
                changed = True
            if dashboard_port is not None:
                self.dashboard_port = int(dashboard_port)
                changed = True
            if model_name is not None and str(model_name).strip():
                self.model_name = str(model_name).strip()
            if headless_mode is not None:
                self.headless_mode = bool(headless_mode)
        if changed:
            self.disconnect()
        return self.config_summary()

    def config_summary(self) -> dict[str, Any]:
        with self._lock:
            return {
                "controller_ip_configured": bool(self.controller_ip),
                "local_ip_configured": bool(self.local_ip),
                "dashboard_port": self.dashboard_port,
                "model_name": self.model_name,
                "detected_robot_type": self._detected_robot_type,
                "headless_mode": self.headless_mode,
                "configured": bool(self.controller_ip),
                "connected": self._connected,
                "has_error": bool(self._last_error),
            }

    @staticmethod
    def _safe_close(handle: Any, method: str) -> None:
        if handle is None:
            return
        try:
            getattr(handle, method)()
        except Exception:
            pass

    def connect(self) -> bool:
        with self._connect_lock:
            with self._lock:
                if not self.controller_ip:
                    self._connected = False
                    return False
                epoch = self._config_epoch
                controller_ip = self.controller_ip
                dashboard_port = self.dashboard_port
                rtsi_freq = self.rtsi_frequency_hz
                output_recipe = self.output_recipe_path
                input_recipe = self.input_recipe_path
                need_dash = self._dashboard is None
                need_rtsi = self._rtsi is None
            sdk = self._get_sdk()

            if need_dash:
                dash = sdk.DashboardClientInterface()
                if not dash.connect(controller_ip, dashboard_port):
                    err = f"Dashboard connect failed (port {dashboard_port})"
                    with self._lock:
                        self._last_error = err
                    raise RuntimeError(err)
                try:
                    detected = str(dash.robotType())
                except Exception:
                    detected = None
                with self._lock:
                    if self._config_epoch != epoch:
                        stale = dash
                        dash = None
                    else:
                        stale = None
                        self._dashboard = dash
                        self._detected_robot_type = detected
                if stale is not None:
                    self._safe_close(stale, "disconnect")
                    return False

            if need_rtsi:
                rtsi = sdk.RtsiIOInterface(output_recipe, input_recipe, rtsi_freq)
                if not rtsi.connect(controller_ip):
                    err = "RTSI connect failed (port 30004)"
                    with self._lock:
                        self._last_error = err
                    raise RuntimeError(err)
                with self._lock:
                    if self._config_epoch != epoch:
                        stale_rtsi = rtsi
                    else:
                        stale_rtsi = None
                        self._rtsi = rtsi
                if stale_rtsi is not None:
                    self._safe_close(stale_rtsi, "disconnect")
                    return False

            with self._lock:
                if self._config_epoch != epoch:
                    return False
                self._connected = True
                self._last_error = None
                return True

    def disconnect(self) -> None:
        with self._lock:
            self._config_epoch += 1
            driver = self._driver
            rtsi = self._rtsi
            dash = self._dashboard
            self._driver = None
            self._rtsi = None
            self._dashboard = None
            self._connected = False
        self._safe_close(driver, "stopControl")
        self._safe_close(rtsi, "disconnect")
        self._safe_close(dash, "disconnect")

    def _ensure_dashboard(self) -> Any:
        with self._lock:
            if not self.controller_ip:
                raise ArmNotConfiguredError("arm.controller_ip is not configured")
            if self._dashboard is not None:
                return self._dashboard
        self.connect()
        with self._lock:
            if self._dashboard is None:
                raise RuntimeError("Dashboard client is not connected")
            return self._dashboard

    def _ensure_driver(self) -> Any:
        with self._lock:
            if not self.controller_ip:
                raise ArmNotConfiguredError("arm.controller_ip is not configured")
            existing = self._driver
        if existing is not None and existing.isRobotConnected():
            return existing

        with self._connect_lock:
            with self._lock:
                if not self.controller_ip:
                    raise ArmNotConfiguredError("arm.controller_ip is not configured")
                epoch = self._config_epoch
                controller_ip = self.controller_ip
                local_ip = self.local_ip
                headless_mode = self.headless_mode
                timeout_s = self.connect_timeout_s
                driver = self._driver
            sdk = self._get_sdk()
            if driver is None:
                cfg = sdk.EliteDriverConfig()
                cfg.robot_ip = controller_ip
                cfg.local_ip = local_ip
                cfg.headless_mode = headless_mode
                pkg_dir = Path(getattr(sdk, "__file__", "")).parent if getattr(sdk, "__file__", None) else None
                if pkg_dir is not None and (pkg_dir / "external_control.script").exists():
                    cfg.script_file_path = str(pkg_dir / "external_control.script")
                driver = sdk.EliteDriver(cfg)
                with self._lock:
                    if self._config_epoch != epoch:
                        stale_driver = driver
                        driver = None
                    else:
                        stale_driver = None
                        self._driver = driver
                if stale_driver is not None:
                    self._safe_close(stale_driver, "stopControl")
                    raise RuntimeError("ArmClient disconnected during driver initialization")
            if headless_mode and not driver.isRobotConnected():
                driver.sendExternalControlScript()
                deadline = time.time() + timeout_s
                while not driver.isRobotConnected() and time.time() < deadline:
                    with self._lock:
                        if self._config_epoch != epoch:
                            raise RuntimeError("ArmClient disconnected while waiting for external control")
                    time.sleep(0.05)
            if not driver.isRobotConnected():
                raise RuntimeError("EliteDriver external control script is not connected")
            return driver

    def read_snapshot(self) -> dict[str, Any]:
        """Read joint telemetry, robot/safety state and estop flags from RTSI/Dashboard."""
        now = time.time()
        with self._lock:
            if not self.controller_ip:
                return {
                    "configured": False,
                    "connected": False,
                    "timestamp": now,
                    "joint_names": list(JOINT_NAMES),
                    "q_actual_rad": [0.0] * 6,
                    "q_actual_deg": [0.0] * 6,
                    "qd_actual_rad_s": [0.0] * 6,
                    "torque_actual": [0.0] * 6,
                    "current_actual": [0.0] * 6,
                    "temperature_c": [0.0] * 6,
                    "robot_mode": "DISCONNECTED",
                    "safety_status": "UNKNOWN",
                    "runtime_state": "STOPPED",
                    "speed_scaling": 0.0,
                    "tcp_pose": [0.0] * 6,
                    "tcp_speed": [0.0] * 6,
                    "tcp_force": [0.0] * 6,
                    "payload_mass": 0.0,
                    "robot_voltage": 0.0,
                    "robot_current": 0.0,
                    "estop_active": False,
                    "protective_stop": False,
                    "detected_robot_type": self._detected_robot_type,
                }
            connected = self._connected
            rtsi = self._rtsi
            dash = self._dashboard
            detected_type = self._detected_robot_type
        if not connected:
            self.connect()
            with self._lock:
                rtsi = self._rtsi
                dash = self._dashboard
                detected_type = self._detected_robot_type

        q_rad = list(rtsi.getActualJointPositions()) if rtsi is not None else [0.0] * 6
        qd_rad = list(rtsi.getActualJointVelocity()) if rtsi is not None else [0.0] * 6
        torques = list(rtsi.getActualJointTorques()) if rtsi is not None else [0.0] * 6
        currents = list(rtsi.getActualJointCurrent()) if rtsi is not None else [0.0] * 6
        temps = list(rtsi.getJointTemperatures()) if (rtsi is not None and hasattr(rtsi, "getJointTemperatures")) else [0.0] * 6
        tcp_pose = list(rtsi.getActualTCPPose()) if (rtsi is not None and hasattr(rtsi, "getActualTCPPose")) else [0.0] * 6
        tcp_speed = list(rtsi.getActualTCPSpeed()) if (rtsi is not None and hasattr(rtsi, "getActualTCPSpeed")) else [0.0] * 6
        tcp_force = list(rtsi.getActualTCPForce()) if (rtsi is not None and hasattr(rtsi, "getActualTCPForce")) else [0.0] * 6
        payload_mass = float(rtsi.getPayloadMass()) if (rtsi is not None and hasattr(rtsi, "getPayloadMass")) else 0.0
        voltage = float(rtsi.getActualRobotVoltage()) if (rtsi is not None and hasattr(rtsi, "getActualRobotVoltage")) else 0.0
        robot_current = float(rtsi.getActualRobotCurrent()) if (rtsi is not None and hasattr(rtsi, "getActualRobotCurrent")) else 0.0

        robot_mode = _enum_name(dash.robotMode()) if dash is not None else "UNKNOWN"
        safety_status = _enum_name(dash.safetyMode()) if dash is not None else "UNKNOWN"
        runtime_state = _enum_name(dash.runningStatus()) if (dash is not None and hasattr(dash, "runningStatus")) else "UNKNOWN"
        speed_scaling = float(dash.speedScaling()) if (dash is not None and hasattr(dash, "speedScaling")) else 0.0

        return {
            "configured": True,
            "connected": True,
            "timestamp": now,
            "joint_names": list(JOINT_NAMES),
            "q_actual_rad": [float(v) for v in q_rad[:6]],
            "q_actual_deg": [round(math.degrees(float(v)), 4) for v in q_rad[:6]],
            "qd_actual_rad_s": [float(v) for v in qd_rad[:6]],
            "torque_actual": [float(v) for v in torques[:6]],
            "current_actual": [float(v) for v in currents[:6]],
            "temperature_c": [float(v) for v in temps[:6]],
            "robot_mode": robot_mode,
            "safety_status": safety_status,
            "runtime_state": runtime_state,
            "speed_scaling": speed_scaling,
            "tcp_pose": [float(v) for v in tcp_pose[:6]],
            "tcp_speed": [float(v) for v in tcp_speed[:6]],
            "tcp_force": [float(v) for v in tcp_force[:6]],
            "payload_mass": payload_mass,
            "robot_voltage": voltage,
            "robot_current": robot_current,
            "estop_active": safety_status in ESTOP_SAFETY_MODES,
            "protective_stop": safety_status in PROTECTIVE_SAFETY_MODES,
            "detected_robot_type": detected_type,
        }

    def require_powered_and_released(self) -> dict[str, Any]:
        """Verify arm is powered on and brakes released; otherwise instruct caller to use motor_power."""
        snap = self.read_snapshot()
        mode = str(snap.get("robot_mode", "UNKNOWN")).upper()
        safety = str(snap.get("safety_status", "UNKNOWN")).upper()
        if safety in ESTOP_SAFETY_MODES:
            raise RuntimeError(f"arm is in emergency stop ({safety}); clear E-stop physically before motion")
        if safety in PROTECTIVE_SAFETY_MODES:
            raise RuntimeError(f"arm is in protective stop ({safety}); call arm_control unlock_protective_stop first")
        if mode != "RUNNING":
            raise ArmPowerRequiredError(
                f"arm is not powered on or brakes are not released (robot_mode={mode}); "
                f"please call motor_power (enable, or power_on followed by brake_release) first"
            )
        return snap

    # -- motor_power operations -------------------------------------------------

    def power_on(self) -> dict[str, Any]:
        dash = self._ensure_dashboard()
        if not bool(dash.powerOn()):
            raise RuntimeError("Dashboard powerOn() returned False")
        return {"ok": True, "robot_mode": _enum_name(dash.robotMode()), "safety_status": _enum_name(dash.safetyMode())}

    def brake_release(self) -> dict[str, Any]:
        dash = self._ensure_dashboard()
        if not bool(dash.brakeRelease()):
            raise RuntimeError("Dashboard brakeRelease() returned False")
        return {"ok": True, "robot_mode": _enum_name(dash.robotMode()), "safety_status": _enum_name(dash.safetyMode())}

    def enable(self) -> dict[str, Any]:
        dash = self._ensure_dashboard()
        if not dash.powerOn():
            raise RuntimeError("Dashboard powerOn() returned False")
        if not dash.brakeRelease():
            raise RuntimeError("Dashboard brakeRelease() returned False")
        return {"ok": True, "robot_mode": _enum_name(dash.robotMode()), "safety_status": _enum_name(dash.safetyMode())}

    def power_off(self) -> dict[str, Any]:
        dash = self._ensure_dashboard()
        if not bool(dash.powerOff()):
            raise RuntimeError("Dashboard powerOff() returned False")
        return {"ok": True, "robot_mode": _enum_name(dash.robotMode()), "safety_status": _enum_name(dash.safetyMode())}

    # -- arm_control operations -------------------------------------------------

    def set_speed_scaling(self, scaling_pct: float) -> dict[str, Any]:
        if scaling_pct is None or not (1.0 <= float(scaling_pct) <= 100.0):
            raise ValueError("speed_scaling must be within [1, 100]")
        dash = self._ensure_dashboard()
        if not bool(dash.setSpeedScaling(int(round(float(scaling_pct))))):
            raise RuntimeError("Dashboard setSpeedScaling() returned False")
        return {"ok": True, "speed_scaling": float(dash.speedScaling())}

    def unlock_protective_stop(self) -> dict[str, Any]:
        dash = self._ensure_dashboard()
        ok = bool(dash.unlockProtectiveStop())
        try:
            dash.closeSafetyDialog()
        except Exception:
            pass
        if not ok:
            raise RuntimeError("Dashboard unlockProtectiveStop() returned False")
        return {"ok": True, "safety_status": _enum_name(dash.safetyMode())}

    def load_task(self, path: str) -> dict[str, Any]:
        dash = self._ensure_dashboard()
        if not dash.loadTask(path):
            raise RuntimeError(f"Dashboard loadTask({path!r}) returned False")
        return {"ok": True, "task_path": path, "task_status": _enum_name(dash.getTaskStatus())}

    def play_task(self) -> dict[str, Any]:
        self.require_powered_and_released()
        dash = self._ensure_dashboard()
        if not dash.playProgram():
            raise RuntimeError("Dashboard playProgram() returned False")
        return {"ok": True, "task_status": _enum_name(dash.getTaskStatus())}

    def pause_task(self) -> dict[str, Any]:
        dash = self._ensure_dashboard()
        if not dash.pauseProgram():
            raise RuntimeError("Dashboard pauseProgram() returned False")
        return {"ok": True, "task_status": _enum_name(dash.getTaskStatus())}

    def stop_task(self) -> dict[str, Any]:
        dash = self._ensure_dashboard()
        if not dash.stopProgram():
            raise RuntimeError("Dashboard stopProgram() returned False")
        return {"ok": True, "task_status": _enum_name(dash.getTaskStatus())}

    def _cancel_trajectory(self, driver: Any, sdk: Any | None = None) -> None:
        sdk = sdk or self._get_sdk()
        driver.writeTrajectoryControlAction(sdk.TrajectoryControlAction.CANCEL, 0, 200)
        driver.writeIdle(0)

    def stop_motion(self, *, require_task_stop: bool = False) -> dict[str, Any]:
        sdk = self._get_sdk()
        with self._lock:
            driver = self._driver
            dash = self._dashboard
        if driver is not None:
            try:
                self._cancel_trajectory(driver, sdk)
            except Exception:
                pass
        if require_task_stop and dash is None:
            dash = self._ensure_dashboard()
        if dash is not None:
            if not dash.stopProgram():
                raise RuntimeError("Dashboard stopProgram() returned False")
        return {"ok": True}

    def execute_trajectory(
        self,
        points: list[list[float]],
        point_time_s: float,
        *,
        blend_radius: float = 0.0,
        is_cartesian: bool = False,
        cancel_event: threading.Event | None = None,
    ) -> dict[str, Any]:
        self.require_powered_and_released()
        sdk = self._get_sdk()
        driver = self._ensure_driver()
        done_future: concurrent.futures.Future[Any] = concurrent.futures.Future()

        def _on_result(res: Any) -> None:
            if not done_future.done():
                done_future.set_result(res)

        driver.setTrajectoryResultCallback(_on_result)
        if not driver.writeTrajectoryControlAction(sdk.TrajectoryControlAction.START, len(points), 200):
            raise RuntimeError("failed to start trajectory motion")

        for pt in points:
            if cancel_event is not None and cancel_event.is_set():
                self._cancel_trajectory(driver, sdk)
                return {"ok": False, "cancelled": True, "result": "CANCELED"}
            if not driver.writeTrajectoryPoint(pt, float(point_time_s), float(blend_radius), bool(is_cartesian)):
                raise RuntimeError("failed to write trajectory point")
            driver.writeTrajectoryControlAction(sdk.TrajectoryControlAction.NOOP, 0, 200)

        deadline = time.time() + max(self.motion_timeout_s, float(point_time_s) * len(points) + 10.0)
        while not done_future.done():
            if cancel_event is not None and cancel_event.is_set():
                self._cancel_trajectory(driver, sdk)
                return {"ok": False, "cancelled": True, "result": "CANCELED"}
            if time.time() >= deadline:
                self._cancel_trajectory(driver, sdk)
                raise TimeoutError("trajectory execution timed out")
            driver.writeTrajectoryControlAction(sdk.TrajectoryControlAction.NOOP, 0, 200)
            time.sleep(0.01)

        res = done_future.result()
        driver.writeIdle(0)
        res_name = _enum_name(res)
        ok = res == sdk.TrajectoryMotionResult.SUCCESS or res_name == "SUCCESS"
        return {"ok": ok, "cancelled": res_name == "CANCELED", "result": res_name}

    # -- teach / freedrive operations -------------------------------------------

    def start_freedrive(self) -> None:
        self.require_powered_and_released()
        sdk = self._get_sdk()
        driver = self._ensure_driver()
        driver.writeFreedrive(sdk.FreedriveAction.FREEDRIVE_START, 100)

    def keepalive_freedrive(self) -> None:
        sdk = self._get_sdk()
        with self._lock:
            driver = self._driver
        if driver is not None:
            driver.writeFreedrive(sdk.FreedriveAction.FREEDRIVE_NOOP, 100)

    def stop_freedrive(self) -> None:
        sdk = self._get_sdk()
        with self._lock:
            driver = self._driver
        if driver is not None:
            driver.writeFreedrive(sdk.FreedriveAction.FREEDRIVE_END, 100)
            driver.writeIdle(0)
