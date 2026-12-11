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
    from .model import DEFAULT_MODEL_NAME, JOINT_LIMITS_DEG, JOINT_NAMES
else:
    from model import DEFAULT_MODEL_NAME, JOINT_LIMITS_DEG, JOINT_NAMES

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
        self._sdk = sdk

        self.controller_ip = (os.environ.get("ELITE_CONTROLLER_IP") or str(cfg.get("controller_ip", ""))).strip()
        self.local_ip = (os.environ.get("ELITE_LOCAL_IP") or str(cfg.get("local_ip", ""))).strip()
        self.dashboard_port = int(cfg.get("dashboard_port", 29999) or 29999)
        self.rtsi_port = int(cfg.get("rtsi_port", 30004) or 30004)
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
        if self._sdk is None:
            self._sdk = _load_sdk()
        return self._sdk

    def reconfigure(
        self,
        *,
        controller_ip: str | None = None,
        local_ip: str | None = None,
        dashboard_port: int | None = None,
        rtsi_port: int | None = None,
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
            if rtsi_port is not None:
                self.rtsi_port = int(rtsi_port)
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
                "controller_ip": self.controller_ip,
                "local_ip": self.local_ip,
                "dashboard_port": self.dashboard_port,
                "rtsi_port": self.rtsi_port,
                "model_name": self.model_name,
                "detected_robot_type": self._detected_robot_type,
                "headless_mode": self.headless_mode,
                "configured": bool(self.controller_ip),
                "connected": self._connected,
                "last_error": self._last_error,
            }

    def connect(self) -> bool:
        with self._lock:
            if not self.controller_ip:
                self._connected = False
                return False
            sdk = self._get_sdk()
            if self._dashboard is None:
                dash = sdk.DashboardClientInterface()
                if not dash.connect(self.controller_ip, self.dashboard_port):
                    self._last_error = f"Dashboard connect failed ({self.controller_ip}:{self.dashboard_port})"
                    raise RuntimeError(self._last_error)
                self._dashboard = dash
                try:
                    self._detected_robot_type = str(dash.robotType())
                except Exception:
                    self._detected_robot_type = None
            if self._rtsi is None:
                rtsi = sdk.RtsiIOInterface(
                    self.output_recipe_path,
                    self.input_recipe_path,
                    self.rtsi_frequency_hz,
                )
                if not rtsi.connect(self.controller_ip):
                    self._last_error = f"RTSI connect failed ({self.controller_ip}:{self.rtsi_port})"
                    raise RuntimeError(self._last_error)
                self._rtsi = rtsi
            self._connected = True
            self._last_error = None
            return True

    def disconnect(self) -> None:
        with self._lock:
            if self._driver is not None:
                try:
                    self._driver.stopControl()
                except Exception:
                    pass
                self._driver = None
            if self._rtsi is not None:
                try:
                    self._rtsi.disconnect()
                except Exception:
                    pass
                self._rtsi = None
            if self._dashboard is not None:
                try:
                    self._dashboard.disconnect()
                except Exception:
                    pass
                self._dashboard = None
            self._connected = False

    def _ensure_dashboard(self) -> Any:
        with self._lock:
            if not self.controller_ip:
                raise ArmNotConfiguredError("arm.controller_ip is not configured")
            if self._dashboard is None:
                self.connect()
            return self._dashboard

    def _ensure_driver(self) -> Any:
        with self._lock:
            if not self.controller_ip:
                raise ArmNotConfiguredError("arm.controller_ip is not configured")
            sdk = self._get_sdk()
            if self._driver is None:
                cfg = sdk.EliteDriverConfig()
                cfg.robot_ip = self.controller_ip
                cfg.local_ip = self.local_ip
                cfg.headless_mode = self.headless_mode
                pkg_dir = Path(getattr(sdk, "__file__", "")).parent if getattr(sdk, "__file__", None) else None
                if pkg_dir is not None and (pkg_dir / "external_control.script").exists():
                    cfg.script_file_path = str(pkg_dir / "external_control.script")
                self._driver = sdk.EliteDriver(cfg)
            if self.headless_mode and not self._driver.isRobotConnected():
                self._driver.sendExternalControlScript()
                deadline = time.time() + self.connect_timeout_s
                while not self._driver.isRobotConnected() and time.time() < deadline:
                    time.sleep(0.05)
            if not self._driver.isRobotConnected():
                raise RuntimeError("EliteDriver external control script is not connected")
            return self._driver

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
            if not self._connected:
                self.connect()
            rtsi = self._rtsi
            dash = self._dashboard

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
            "detected_robot_type": self._detected_robot_type,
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
        ok = bool(dash.powerOn())
        if not ok:
            raise RuntimeError("Dashboard powerOn() returned False")
        return {"ok": True, "robot_mode": _enum_name(dash.robotMode()), "safety_status": _enum_name(dash.safetyMode())}

    def brake_release(self) -> dict[str, Any]:
        dash = self._ensure_dashboard()
        ok = bool(dash.brakeRelease())
        if not ok:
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
        ok = bool(dash.powerOff())
        if not ok:
            raise RuntimeError("Dashboard powerOff() returned False")
        return {"ok": True, "robot_mode": _enum_name(dash.robotMode()), "safety_status": _enum_name(dash.safetyMode())}

    # -- arm_control operations -------------------------------------------------

    def set_speed_scaling(self, scaling_pct: float) -> dict[str, Any]:
        if not (1.0 <= float(scaling_pct) <= 100.0):
            raise ValueError("speed_scaling must be within [1, 100]")
        dash = self._ensure_dashboard()
        ok = bool(dash.setSpeedScaling(int(round(float(scaling_pct)))))
        if not ok:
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

    def stop_motion(self) -> dict[str, Any]:
        sdk = self._get_sdk()
        if self._driver is not None:
            try:
                self._driver.writeTrajectoryControlAction(sdk.TrajectoryControlAction.CANCEL, 0, 200)
                self._driver.writeIdle(0)
            except Exception:
                pass
        if self._dashboard is not None:
            try:
                self._dashboard.stopProgram()
            except Exception:
                pass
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
                driver.writeTrajectoryControlAction(sdk.TrajectoryControlAction.CANCEL, 0, 200)
                driver.writeIdle(0)
                return {"ok": False, "cancelled": True, "result": "CANCELED"}
            if not driver.writeTrajectoryPoint(pt, float(point_time_s), float(blend_radius), bool(is_cartesian)):
                raise RuntimeError("failed to write trajectory point")
            driver.writeTrajectoryControlAction(sdk.TrajectoryControlAction.NOOP, 0, 200)

        deadline = time.time() + max(self.motion_timeout_s, float(point_time_s) * len(points) + 10.0)
        while not done_future.done():
            if cancel_event is not None and cancel_event.is_set():
                driver.writeTrajectoryControlAction(sdk.TrajectoryControlAction.CANCEL, 0, 200)
                driver.writeIdle(0)
                return {"ok": False, "cancelled": True, "result": "CANCELED"}
            if time.time() >= deadline:
                driver.writeTrajectoryControlAction(sdk.TrajectoryControlAction.CANCEL, 0, 200)
                driver.writeIdle(0)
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
        if self._driver is not None:
            self._driver.writeFreedrive(sdk.FreedriveAction.FREEDRIVE_NOOP, 100)

    def stop_freedrive(self) -> None:
        sdk = self._get_sdk()
        if self._driver is not None:
            self._driver.writeFreedrive(sdk.FreedriveAction.FREEDRIVE_END, 100)
            self._driver.writeIdle(0)
