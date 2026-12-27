"""SocketCAN lifecycle and guarded Bunker Mini base commands."""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from pathlib import Path

import protocol

STATUS_TIMEOUT_S = 0.5
COMMAND_HZ = 50.0

# Only these static safety diagnostics may be exposed through servo info.
TX_FAULT = "CAN servo transmission or safety fault"
TARGET_EXPIRED = "Navi frame expired before CAN target update"
STALE_FEEDBACK = "CAN system-state feedback is missing or stale"
ABNORMAL_STATE = "底盘状态异常或急停；拒绝运动指令"
CRITICAL_FAULT = "底盘故障位指示遥控器失联、电机通讯故障或急停；拒绝运动"
NOT_IN_CAN_MODE = "底盘不在 CAN 控制模式；请先通过物理遥控器切换控制权"
SERVO_GUARD_REASONS = frozenset((
    TX_FAULT, TARGET_EXPIRED, STALE_FEEDBACK, ABNORMAL_STATE, CRITICAL_FAULT, NOT_IN_CAN_MODE,
))

MOTION_STOPPED = "motion stopped"
LEASE_EXPIRED = "motion lease expired"

# Bound the shortest signed delta between consecutive motor position frames.
ODOMETRY_PULSE_JUMP_LIMIT = 100_000


def servo_tx_fault(last_tx_error, cancel_reason) -> bool:
    """Only normal expiry and an explicit stop allow another servo target."""
    return bool(last_tx_error) or cancel_reason not in (None, MOTION_STOPPED, LEASE_EXPIRED)


def find_gs_usb_interface(sys_class_net: str = "/sys/class/net") -> str:
    matches = []
    for entry in Path(sys_class_net).glob("*"):
        try:
            driver = (entry / "device" / "driver").resolve().name
        except OSError:
            continue
        if driver == "gs_usb":
            matches.append(entry.name)
    if len(matches) != 1:
        raise RuntimeError(
            "expected exactly one SocketCAN interface bound to gs_usb; "
            f"found {matches or 'none'}"
        )
    return matches[0]


class BunkerCAN:
    def __init__(self, config: dict, interface: str):
        self.config = config
        self.interface = interface
        self._bus = None
        self._lock = threading.RLock()
        self._send_lock = threading.Lock()
        # Serializes "decide what to send" + "send it" in the TX loop with
        # stop_motion(), so a stale velocity frame can never follow the zero.
        # Lock order: _motion_tx_lock -> _lock / _send_lock.
        self._motion_tx_lock = threading.Lock()
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._system_state: dict | None = None
        self._system_state_at = 0.0
        self._motion_state: dict | None = None
        self._motion_state_at = 0.0
        self._wheel_odometry: dict | None = None
        # Receive time + sample counter let consumers tell "stationary" (seq
        # advances, counts unchanged) from "feed lost" (seq frozen, age grows).
        self._wheel_odometry_at = 0.0
        self._wheel_odometry_seq = 0
        # Wheel travel can come from two places. The 0x311 track counters are
        # the documented source, but some Mini 2.0 firmware builds never
        # advance them (they stay at a constant value while the robot drives),
        # so "pulse" derives left/right travel from the motor position pulses
        # in 0x252/0x253 instead. Both paths fill the same dict, which is what
        # the odom card and loco_relative_move consume.
        self._odometry_source = str(config.get("odometry_source", "can311")).lower()
        if self._odometry_source not in ("can311", "pulse"):
            raise ValueError(
                f"odometry_source must be 'can311' or 'pulse', got "
                f"{self._odometry_source!r}")
        self._pulses_per_meter = float(config.get("wheel_pulses_per_meter", 0.0) or 0.0)
        # The motor whose pulses DECREASE while driving forward is the left
        # one on this chassis (mirrored gearboxes); see README "Wheel odometry".
        self._left_motor = int(config.get("left_wheel_motor", 3))
        self._right_motor = int(config.get("right_wheel_motor", 2))
        self._wheel_pulse_last: dict[int, int] = {}
        self._wheel_pulse_travel: dict[int, int] = {self._left_motor: 0, self._right_motor: 0}
        self._wheel_pulse_pending: dict[int, float] = {}
        self._wheel_pulse_at: dict[int, float] = {}
        self._wheel_pulse_rebases = 0
        self._wheel_odometry_can311: dict | None = None
        self._motor_state = {2: {}, 3: {}}
        self._motor_state_at = {2: 0.0, 3: 0.0}
        self._battery_state: dict | None = None
        self._battery_alarm: dict | None = None
        self._battery_state_at = 0.0
        self._battery_alarm_at = 0.0
        self._remote_controller: dict | None = None
        self._remote_controller_at = 0.0
        self._odom_samples = deque()
        self._target: tuple[float, float] | None = None
        self._target_deadline = 0.0
        self._target_cancel_reason = None
        self._tx_active = False
        self._frame_count = 0
        self._last_rx_at = 0.0
        self._last_error = ""
        self._last_tx_at = 0.0
        self._last_tx_error = ""
        self._requested_mode = None

    def start(self) -> None:
        if self._odometry_source == "pulse" and not (
                math.isfinite(self._pulses_per_meter) and self._pulses_per_meter > 0):
            raise RuntimeError(
                "odometry_source is 'pulse' but wheel_pulses_per_meter is not "
                "a positive finite number")
        import can

        self._bus = can.Bus(interface="socketcan", channel=self.interface,
                            receive_own_messages=False)
        self._stop.clear()
        self._threads = [
            threading.Thread(target=self._receive_loop, daemon=True, name="bunker-can-rx"),
            threading.Thread(target=self._transmit_loop, daemon=True, name="bunker-can-tx"),
        ]
        for thread in self._threads:
            thread.start()

    def stop(self) -> None:
        self.stop_motion()
        self._stop.set()
        for thread in self._threads:
            thread.join(timeout=2.0)
        self._threads.clear()
        if self._bus is not None:
            self._bus.shutdown()
            self._bus = None

    def _receive_loop(self) -> None:
        while not self._stop.is_set():
            try:
                frame = self._bus.recv(timeout=0.1)
                if frame is None or frame.is_extended_id or frame.is_remote_frame:
                    continue
                now = time.monotonic()
                received_wall_ms = int(time.time() * 1000)
                with self._lock:
                    self._frame_count += 1
                    self._last_rx_at = now
                if frame.arbitration_id == protocol.SYSTEM_STATE_ID:
                    value = protocol.decode_system_state(bytes(frame.data))
                    with self._lock:
                        self._system_state = value
                        self._system_state_at = now
                elif frame.arbitration_id == protocol.MOTION_STATE_ID:
                    value = protocol.decode_motion_state(bytes(frame.data))
                    with self._lock:
                        self._motion_state = value
                        self._motion_state_at = now
                        self._odom_samples.append((
                            now,
                            received_wall_ms,
                            [value["linear_velocity_m_s"], None, None, None, None, None],
                        ))
                elif frame.arbitration_id == protocol.ODOMETRY_ID:
                    value = protocol.decode_odometry(bytes(frame.data))
                    with self._lock:
                        self._wheel_odometry_can311 = value
                        if self._odometry_source == "can311":
                            self._wheel_odometry = value
                            self._wheel_odometry_at = now
                            self._wheel_odometry_seq += 1
                elif frame.arbitration_id in protocol.MOTOR_HIGH_STATE_IDS:
                    motor = frame.arbitration_id - 0x250
                    decoded = protocol.decode_motor_high_state(bytes(frame.data))
                    with self._lock:
                        self._motor_state[motor].update(decoded)
                        self._motor_state_at[motor] = now
                        if self._odometry_source == "pulse":
                            self._update_pulse_odometry(motor, decoded, now)
                elif frame.arbitration_id in protocol.MOTOR_LOW_STATE_IDS:
                    motor = frame.arbitration_id - 0x260
                    with self._lock:
                        self._motor_state[motor].update(
                            protocol.decode_motor_low_state(bytes(frame.data)))
                        self._motor_state_at[motor] = now
                elif frame.arbitration_id == protocol.BATTERY_STATE_ID:
                    value = protocol.decode_battery_state(bytes(frame.data))
                    with self._lock:
                        self._battery_state = value
                        self._battery_state_at = now
                elif frame.arbitration_id == protocol.BATTERY_ALARM_ID:
                    with self._lock:
                        self._battery_alarm = protocol.decode_battery_alarms(bytes(frame.data))
                        self._battery_alarm_at = now
                elif frame.arbitration_id == protocol.REMOTE_CONTROLLER_ID:
                    value = protocol.decode_remote_controller(bytes(frame.data))
                    with self._lock:
                        self._remote_controller = value
                        self._remote_controller_at = now
            except Exception as exc:  # transport failure must be visible in info()
                if not self._stop.is_set():
                    with self._lock:
                        self._last_error = f"{type(exc).__name__}: {exc}"
                    time.sleep(0.05)

    def _transmit_loop(self) -> None:
        period = 1.0 / COMMAND_HZ
        while not self._stop.wait(period):
            with self._motion_tx_lock:
                self._transmit_tick()

    def _transmit_tick(self) -> None:
        """One TX decision + send. Caller holds _motion_tx_lock."""
        now = time.monotonic()
        with self._lock:
            target = self._target
            active = target is not None and now < self._target_deadline
            system = self._system_state
            status_fresh = now - self._system_state_at <= STATUS_TIMEOUT_S
            no_critical_faults = system is not None and not (system.get("error_flags", 0) & 0xB5)
            was_active = self._tx_active
            if not active:
                if target is not None and now >= self._target_deadline:
                    self._target_cancel_reason = LEASE_EXPIRED
                self._target = None
                self._tx_active = False
            elif status_fresh and system and no_critical_faults \
                    and system["vehicle_state"] == protocol.VEHICLE_NORMAL \
                    and system["control_mode"] == protocol.CONTROL_CAN:
                self._tx_active = True
            else:
                if target is not None:
                    if not status_fresh:
                        self._target_cancel_reason = "chassis feedback became stale"
                    elif system and system.get("error_flags", 0) & 0xB5:
                        self._target_cancel_reason = "critical chassis fault appeared"
                    elif system and system.get("vehicle_state") != protocol.VEHICLE_NORMAL:
                        self._target_cancel_reason = "chassis entered abnormal or e-stop state"
                    elif system and system.get("control_mode") != protocol.CONTROL_CAN:
                        self._target_cancel_reason = "chassis left CAN control mode"
                self._target = None
                self._tx_active = False
                active = False
        if active and target is not None:
            self._send_motion(*target)
        elif was_active:
            # One explicit zero on stop/lease expiry; silence then lets the
            # chassis' own 500 ms communication watchdog remain a backup.
            self._send_motion(0.0, 0.0)

    def _send_frame(self, arbitration_id: int, data: bytes) -> None:
        import can

        if self._bus is None:
            raise RuntimeError("CAN bus is not open")
        frame = can.Message(arbitration_id=arbitration_id, data=data,
                            is_extended_id=False)
        with self._send_lock:
            self._bus.send(frame, timeout=0.05)
        with self._lock:
            self._last_tx_at = time.monotonic()
            self._last_tx_error = ""

    def _send_motion(self, linear: float, angular: float) -> bool:
        try:
            data = protocol.encode_motion_command(linear, angular)
            self._send_frame(protocol.MOTION_COMMAND_ID, data)
            return True
        except Exception as exc:
            with self._lock:
                self._last_tx_error = f"{type(exc).__name__}: {exc}"
                self._target_cancel_reason = "CAN command transmission failed"
                self._target = None
                self._tx_active = False
            return False

    def _fresh_system_state(self) -> dict:
        with self._lock:
            state = dict(self._system_state or {})
            age = time.monotonic() - self._system_state_at
        if not state or age > STATUS_TIMEOUT_S:
            raise RuntimeError(STALE_FEEDBACK)
        return state

    def validate_target(self, linear: float, angular: float) -> tuple[float, float]:
        state = self._fresh_system_state()
        if state["vehicle_state"] != protocol.VEHICLE_NORMAL:
            raise RuntimeError(ABNORMAL_STATE)
        if state.get("error_flags", 0) & 0xB5:
            raise RuntimeError(CRITICAL_FAULT)
        if state["control_mode"] != protocol.CONTROL_CAN:
            raise RuntimeError(NOT_IN_CAN_MODE)
        linear = self._limit(linear, float(self.config.get("max_linear_m_s", 1.0)), "linear")
        angular_limit = math.radians(float(self.config.get("max_angular_deg_s", 60.0)))
        angular = self._limit(angular, angular_limit, "angular")
        return linear, angular

    def request_control_mode(self, mode: int | None = protocol.CONTROL_CAN,
                             timeout_s: float = 2.0) -> dict:
        """None checks existing CAN ownership without requesting a switch."""
        state = self._fresh_system_state()
        if state["vehicle_state"] != protocol.VEHICLE_NORMAL:
            raise RuntimeError("底盘状态异常或急停；拒绝切换控制模式")
        if state.get("error_flags", 0) & 0xB5:
            raise RuntimeError("底盘故障位指示遥控器失联、电机通讯故障或急停；拒绝切换模式")
        if mode is None:
            if state["control_mode"] != protocol.CONTROL_CAN:
                raise RuntimeError("底盘不在 CAN 控制模式，导航伺服不会切换控制权")
            return {"changed": False, "control_mode": protocol.CONTROL_CAN}
        if state["control_mode"] == mode:
            return {"changed": False, "control_mode": mode}
        result = self.stop_motion()
        if (result["zero_command_required"] and not result["zero_command_sent"]
                or self.target_status()["last_tx_error"]):
            raise RuntimeError("base stop unconfirmed before CAN mode switch")
        self._send_frame(protocol.CONTROL_MODE_CONFIG_ID,
                         protocol.encode_control_mode(mode))
        self._requested_mode = mode
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            try:
                state = self._fresh_system_state()
            except RuntimeError:
                break
            if state["vehicle_state"] != protocol.VEHICLE_NORMAL:
                raise RuntimeError("切换模式期间底盘报告异常或急停")
            if state["control_mode"] == mode:
                return {"changed": True, "control_mode": mode}
            time.sleep(0.02)
        raise RuntimeError("未收到 CAN 控制模式反馈；检查遥控器控制权后重试")

    def set_target(self, linear: float, angular: float, lease_s: float = 0.35,
                   *, servo_deadline_ms: float | None = None) -> None:
        if servo_deadline_ms is not None:
            # Final check after any in-flight TX. Do not overwrite an async
            # cancellation with the following Navi frame.
            with self._motion_tx_lock:
                with self._lock:
                    if servo_tx_fault(self._last_tx_error, self._target_cancel_reason):
                        raise RuntimeError(TX_FAULT)
                    remaining = (servo_deadline_ms - time.time() * 1000) / 1000
                    if remaining <= 0:
                        raise RuntimeError(TARGET_EXPIRED)
                    self._set_target(linear, angular, min(lease_s, remaining))
            return
        self._set_target(linear, angular, lease_s)

    def _set_target(self, linear: float, angular: float, lease_s: float) -> None:
        linear, angular = self.validate_target(linear, angular)
        with self._lock:
            self._target = (linear, angular)
            self._target_deadline = time.monotonic() + lease_s
            self._target_cancel_reason = None

    def target_status(self) -> dict:
        with self._lock:
            active = self._target is not None and time.monotonic() < self._target_deadline
            return {"active": active, "cancel_reason": self._target_cancel_reason,
                    "last_tx_error": self._last_tx_error}

    @staticmethod
    def _limit(value, limit, name):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"{name} velocity must be finite")
        if abs(value) > limit:
            raise ValueError(f"{name} velocity exceeds configured limit {limit}")
        return float(value)

    def stop_motion(self) -> dict:
        # Holding _motion_tx_lock waits out an in-flight TX tick, so the zero
        # below is the last motion frame on the bus.
        with self._motion_tx_lock:
            with self._lock:
                was_active = self._tx_active or self._target is not None
                self._target = None
                self._target_deadline = 0.0
                self._target_cancel_reason = MOTION_STOPPED
                self._tx_active = False
                state = dict(self._system_state or {})
                fresh = time.monotonic() - self._system_state_at <= STATUS_TIMEOUT_S
            sent = False
            if was_active and fresh and state.get("control_mode") == protocol.CONTROL_CAN:
                sent = self._send_motion(0.0, 0.0)
        result = {"state": "stopped", "zero_command_sent": sent,
                  "zero_command_required": was_active}
        if was_active and (not fresh or state.get("control_mode") != protocol.CONTROL_CAN):
            result["zero_skipped"] = "feedback stale" if not fresh else "not in CAN mode"
        return result

    def move_for(self, linear: float, angular: float, duration_s: float) -> dict:
        if isinstance(duration_s, bool) or not isinstance(duration_s, (int, float)) \
                or not math.isfinite(duration_s) or not 0.05 <= duration_s <= 10.0:
            raise ValueError("duration_s must be between 0.05 and 10 seconds")
        self.stop_motion()
        self.set_target(linear, angular, lease_s=float(duration_s))
        deadline = time.monotonic() + float(duration_s)
        while time.monotonic() < deadline:
            with self._lock:
                error = self._last_tx_error
                target = self._target
            if error:
                self.stop_motion()
                raise RuntimeError(f"CAN command transmission failed: {error}")
            if target is None:
                raise RuntimeError("CAN motion target was cancelled by the safety watchdog")
            time.sleep(min(0.02, max(0.0, deadline - time.monotonic())))
        return self.stop_motion()

    def _update_pulse_odometry(self, motor: int, decoded: dict, now: float) -> None:
        """Integrate one motor frame, but publish only a new bilateral sample.

        Called with self._lock held. Low-speed motor telemetry never updates
        these timestamps. The pair is as old as its older constituent frame.
        """
        if motor not in self._wheel_pulse_travel:
            return
        position = decoded.get("position_pulses")
        if not isinstance(position, int):
            return
        previous = self._wheel_pulse_last.get(motor)
        self._wheel_pulse_last[motor] = position
        self._wheel_pulse_at[motor] = now
        if previous is not None:
            # Adjacent samples across int32 wrap still have a small delta.
            delta = (position - previous + (1 << 31)) % (1 << 32) - (1 << 31)
            if abs(delta) > ODOMETRY_PULSE_JUMP_LIMIT:
                self._wheel_pulse_rebases += 1
                self._wheel_odometry = None
                self._wheel_odometry_at = 0.0
                self._wheel_pulse_pending.clear()
                return
            self._wheel_pulse_travel[motor] += delta
        self._wheel_pulse_pending[motor] = now
        if len(self._wheel_pulse_pending) == 2:
            self._wheel_odometry = self._pulse_odometry()
            self._wheel_odometry_at = min(self._wheel_pulse_pending.values())
            self._wheel_odometry_seq += 1
            self._wheel_pulse_pending.clear()

    def _pulse_odometry(self) -> dict | None:
        """Left/right wheel travel in mm, forward-positive, from pulses.

        Both motors must have reported once so the baseline exists. Left is
        the motor that counts down when driving forward, hence the negation.
        """
        if self._pulses_per_meter <= 0:
            return None
        if self._left_motor not in self._wheel_pulse_last \
                or self._right_motor not in self._wheel_pulse_last:
            return None
        mm_per_pulse = 1000.0 / self._pulses_per_meter
        left_mm = -self._wheel_pulse_travel[self._left_motor] * mm_per_pulse
        right_mm = self._wheel_pulse_travel[self._right_motor] * mm_per_pulse
        return {"left_wheel_mm": int(round(left_mm)),
                "right_wheel_mm": int(round(right_mm))}

    def odometry_window(self, now: float | None = None) -> tuple[list, dict | None]:
        now = time.monotonic() if now is None else now
        with self._lock:
            rows = [(wall_stamp_ms, values)
                    for monotonic_stamp, wall_stamp_ms, values in self._odom_samples
                    if monotonic_stamp <= now]
            self._odom_samples.clear()
            motion = dict(self._motion_state) if self._motion_state else None
            motion_fresh = now - self._motion_state_at <= STATUS_TIMEOUT_S
        return rows, motion if motion_fresh else None

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            system = dict(self._system_state) if self._system_state else None
            system_age = now - self._system_state_at if system else None
            motion = dict(self._motion_state) if self._motion_state else None
            motion_age = now - self._motion_state_at if motion else None
            return {
                "can_interface": self.interface,
                "connected": self._bus is not None,
                "rx_frames": self._frame_count,
                "last_rx_age_ms": None if self._last_rx_at == 0 else int((now - self._last_rx_at) * 1000),
                "system_state": system,
                "system_state_age_ms": None if system_age is None else int(system_age * 1000),
                "motion_state": motion,
                "motion_state_age_ms": None if motion_age is None else int(motion_age * 1000),
                "wheel_odometry_raw": dict(self._wheel_odometry) if self._wheel_odometry else None,
                "wheel_odometry_age_ms": None if self._wheel_odometry_at == 0 else int(
                    (now - self._wheel_odometry_at) * 1000),
                "wheel_odometry_seq": self._wheel_odometry_seq,
                "odometry_source": self._odometry_source,
                "wheel_odometry_can311": dict(self._wheel_odometry_can311) if self._wheel_odometry_can311 else None,
                "wheel_pulse_rebases": self._wheel_pulse_rebases,
                "wheel_pulse_age_ms": {
                    side: int((now - self._wheel_pulse_at[motor]) * 1000)
                    if motor in self._wheel_pulse_at else None
                    for side, motor in (("left", self._left_motor), ("right", self._right_motor))
                },
                "motor_state": {motor: dict(value) for motor, value in self._motor_state.items()},
                "motor_state_age_ms": {
                    motor: None if stamp == 0 else int((now - stamp) * 1000)
                    for motor, stamp in self._motor_state_at.items()},
                "battery_state": dict(self._battery_state) if self._battery_state else None,
                "battery_alarm": dict(self._battery_alarm) if self._battery_alarm else None,
                "battery_state_age_ms": None if self._battery_state_at == 0 else int((now - self._battery_state_at) * 1000),
                "battery_alarm_age_ms": None if self._battery_alarm_at == 0 else int((now - self._battery_alarm_at) * 1000),
                "remote_controller": dict(self._remote_controller) if self._remote_controller else None,
                "remote_controller_age_ms": None if self._remote_controller_at == 0 else int((now - self._remote_controller_at) * 1000),
                "last_error": self._last_error,
                "last_tx_error": self._last_tx_error,
                "requested_mode": self._requested_mode,
            }
