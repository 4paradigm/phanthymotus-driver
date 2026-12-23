"""PiPER SDK connection, ownership of the send lock, feedback and limits."""

from dataclasses import dataclass
import math
from pathlib import Path
import threading
import time


def adapter_serial(interface):
    try:
        device = (Path('/sys/class/net') / interface / 'device').resolve(strict=True)
        for parent in (device, *device.parents):
            serial = parent / 'serial'
            if serial.is_file():
                return serial.read_text().strip()
    except OSError:
        pass
    return None


@dataclass(frozen=True)
class ArmState:
    joints_deg: tuple[float, ...]
    enabled: tuple[bool, ...]
    control_mode: str
    arm_status: str
    teach_status: str
    error_code: int
    feedback_time: float = 0.0
    motor_faults: tuple[str, ...] = ()


@dataclass(frozen=True)
class GripperState:
    width_mm: float
    effort_nm: float
    enabled: bool
    error_code: int
    feedback_time: float


class PiperConnection:
    _sdk_type = None

    def __init__(self, can_name="can0"):
        self.can_name = can_name
        self.arm = None
        self.cancelled = threading.Event()
        self._send_lock = threading.RLock()
        self.joint_limits_deg = None
        self.gripper_limits_mm = (0., 70.)
        self.can_transport = "socketcan"
        self.usb_index = 0
        self.last_transport_diagnostics = {}

    def connect(self):
        from piper_sdk import C_PiperInterface_V2

        class ObservedInterface(C_PiperInterface_V2):
            # SDK aggregate timestamps can hide one stale joint/motor frame.
            def __init__(self, *args, **kwargs):
                if not hasattr(self, "frame_times"):
                    self.frame_times = {}
                    self.frame_counts = {}
                    self.frame_lock = threading.Lock()
                super().__init__(*args, **kwargs)

            def ParseCANFrame(self, frame):
                result = super().ParseCANFrame(frame)
                if frame is not None:
                    with self.frame_lock:
                        self.frame_times[frame.arbitration_id] = time.time()
                        self.frame_counts[frame.arbitration_id] = self.frame_counts.get(frame.arbitration_id,0)+1
                return result

        if PiperConnection._sdk_type is None:
            PiperConnection._sdk_type = ObservedInterface
        self.arm = PiperConnection._sdk_type(self.can_name, judge_flag=False,can_auto_init=self.can_transport == "socketcan")
        receiver = getattr(self.arm, "_can_deal_th", None)
        if receiver is not None and receiver.is_alive():
            self.arm = None
            raise RuntimeError("CAN 接收线程仍在运行，请先关闭现有连接")
        if self.can_transport == "gs_usb":
            from .mac_can import port
            self.arm._arm_can = port(self.arm.ParseCANFrame,self.usb_index)
        elif self.can_transport != "socketcan":
            raise ValueError("can_transport 必须为 socketcan 或 gs_usb")
        with self.arm.frame_lock:
            self.arm.frame_times.clear()
            self.arm.frame_counts.clear()
        self.arm.ConnectPort(can_init=True, piper_init=False)
        try:
            deadline = time.monotonic() + 2
            while True:
                try:
                    self.get_state()
                    break
                except RuntimeError:
                    if time.monotonic() >= deadline:
                        raise
                    time.sleep(.05)
        except Exception:
            self.close()
            raise
        return self

    def _raw_state(self):
        if self.arm is None:
            raise RuntimeError("请先 connect()")
        joints = self.arm.GetArmJointMsgs()
        status = self.arm.GetArmStatus()
        motors = self.arm.GetArmLowSpdInfoMsgs()
        now = time.time()
        required = (0x2A1, 0x2A5, 0x2A6, 0x2A7, *range(0x261, 0x267))
        frame_times = None
        if hasattr(self.arm, "frame_times"):
            with self.arm.frame_lock:
                frame_times = [self.arm.frame_times.get(i, 0.) for i in required]
            if any(abs(now-stamp) > .5 for stamp in frame_times):
                raise RuntimeError("某个关节或电机 CAN 帧超过 0.5 秒未更新")
        if any(abs(now - stamp) > 0.5 for stamp in (joints.time_stamp, status.time_stamp, motors.time_stamp)):
            raise RuntimeError("CAN 关节、状态或电机反馈超过 0.5 秒未更新")
        msg = status.arm_status
        raw = tuple(getattr(joints.joint_state, f"joint_{i}") for i in range(1, 7))
        if any(getattr(motors, f"motor_{i}").can_id == 0 for i in range(1, 7)):
            raise RuntimeError("尚未收到全部六个电机的状态反馈")
        enabled = tuple(self.arm.GetArmEnableStatus())
        faults = tuple(f"J{i}:{flag}" for i in range(1,7) for flag in
                       ("voltage_too_low", "motor_overheating", "driver_overcurrent", "driver_overheating",
                        "collision_status", "driver_error_status", "stall_status")
                       if getattr(getattr(motors,f"motor_{i}").foc_status,flag))
        state = ArmState(
            tuple(value / 1000 for value in raw), enabled,
            str(msg._ctrl_mode), str(msg._arm_status),
            str(msg._teach_status), int(msg._err_code),
            min(frame_times) if frame_times else min(joints.time_stamp, status.time_stamp, motors.time_stamp), faults
        )
        return raw, state, int(msg._arm_status)

    def get_state(self):
        """Return fresh feedback, without sending a movement command."""
        return self._raw_state()[1]

    def get_gripper(self):
        msg = self.arm.GetArmGripperMsgs()
        if abs(time.time() - msg.time_stamp) > .5:
            raise RuntimeError("夹爪反馈超过 0.5 秒未更新")
        state = msg.gripper_state
        return GripperState(state.grippers_angle / 1000, state.grippers_effort / 1000,
                            bool(state.foc_status.driver_enable_status),
                            int(state.status_code) & 0x3f, msg.time_stamp)

    def cancel_motion(self):
        """Prevent further trajectory commands; caller waits for best-effort hold."""
        with self._send_lock:
            self.cancelled.set()

    def close(self):
        """Close CAN threads without changing motor enable state."""
        if self.arm is not None:
            if hasattr(self.arm,"frame_times"):
                with self.arm.frame_lock:
                    self.last_transport_diagnostics = {"receive_counts":{hex(k):v for k,v in self.arm.frame_counts.items()},
                        "tx_frames":list(getattr(self.arm._arm_can,"tx_frames",[]))}
            # The pinned SDK's DisconnectPort does not stop its monitor thread.
            monitor_stop = getattr(self.arm,"_can_monitor_stop_event",None)
            if monitor_stop is not None:
                monitor_stop.set()
            read_stop = getattr(self.arm,"_read_can_stop_event",None)
            if read_stop is not None:
                read_stop.set()
            receive_thread = getattr(self.arm,"_can_deal_th",None)
            # SDK 1.0.0 checks 'can_deal_th' without its leading underscore,
            # so its own DisconnectPort skips the join. Stop the reader before
            # shutting down the USB handle it is using.
            if receive_thread is not None:
                receive_thread.join(timeout=1)
            self.arm.DisconnectPort(thread_timeout=1)
            if receive_thread is not None and receive_thread.is_alive():
                receive_thread.join(timeout=1)
            monitor_thread = getattr(self.arm,"_can_monitor_th",None)
            if monitor_thread is not None:
                monitor_thread.join(timeout=1)
            if receive_thread is not None and receive_thread.is_alive():
                raise RuntimeError("CAN 接收线程尚未退出，拒绝创建第二个连接")
            self.arm = None

    def _check_cancelled(self):
        if self.cancelled.is_set():
            raise RuntimeError("Motion cancelled; motor torque is not released")

    def joint_bounds_deg(self):
        """Read the effective SDK/deployment intersection; no CAN command."""
        bounds = []
        for i in range(1, 7):
            low, high = self.arm.GetSDKJointLimitParam(f"j{i}")
            low, high = round(math.degrees(low) * 1000), round(math.degrees(high) * 1000)
            if self.joint_limits_deg is not None:
                deployed_low, deployed_high = self.joint_limits_deg[i-1]
                low, high = max(low, round(deployed_low * 1000)), min(high, round(deployed_high * 1000))
            if low >= high:
                raise RuntimeError(f"J{i} 的 SDK 限位无效")
            bounds.append((low / 1000, high / 1000))
        return tuple(bounds)

    def _bounded_target(self, raw):
        """Apply the same effective limits returned to the monitor."""
        target = []
        for value, (low_deg, high_deg) in zip(raw, self.joint_bounds_deg()):
            low, high = round(low_deg * 1000), round(high_deg * 1000)
            target.append(max(low, min(value, high)))
        return tuple(target)
