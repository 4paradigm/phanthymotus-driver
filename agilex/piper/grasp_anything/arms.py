"""Select a feedback source without retargeting the driver's motion runtime."""

import time
from dataclasses import asdict


class ArmInputs:
    def __init__(self, runtime, config):
        self.runtime = runtime
        self.config = config
        self.shared = runtime.config.get("can_interface", "can0")
        self.interfaces = config.get("arm_interfaces") or {
            "right": "can_a" if self.shared == "can_b" else self.shared,
            "left": "can_b",
        }
        if (
            set(self.interfaces) != {"left", "right"}
            or not all(isinstance(v, str) and v for v in self.interfaces.values())
            or self.interfaces["left"] == self.interfaces["right"]
        ):
            raise ValueError("Invalid grasp arm interfaces")
        self.default = config.get(
            "default_arm", "left" if self.shared == self.interfaces["left"] else "right"
        )
        self.receiver = None
        self.select(self.default)

    @property
    def interface(self):
        return self.interfaces[self.side]

    def select(self, side):
        if side not in ("right", "left"):
            raise ValueError("INVALID_ARM")
        self.close()
        # Switching the startup side must never move calibration between bases.
        if side == self.config.get(
            "calibration_arm", "left" if self.shared == self.interfaces["left"] else "right"
        ):
            profile = self.config
        else:
            profile = {
                k: self.config[k]
                for k in (
                    "serial",
                    "rgb_instance",
                    "depth_instance",
                    "live_rgb_K",
                    "live_rgb_size",
                    "live_rgb_device",
                    "color_from_depth",
                    "crop_xywh",
                )
                if k in self.config
            }
            profile.update((self.config.get("arm_calibrations") or {}).get(side) or {})
        self.side, self.profile = side, profile

    def close(self):
        if self.receiver is not None:
            self.receiver.close()
            self.receiver = None

    def snapshot(self):
        if self.interface == self.shared:
            data = self.runtime.read_monitor_snapshot()
            if data.get("can_interface", self.shared) != self.interface:
                raise ValueError("ARM_INTERFACE_MISMATCH")
            return data
        # A second SocketCAN reader is created only on an explicit feedback
        # request. PiperDriver.connect uses piper_init=False. No control calls.
        if self.runtime.config.get("can_transport", "socketcan") != "socketcan":
            raise ValueError("SECONDARY_REQUIRES_SOCKETCAN")
        try:
            if self.receiver is None:
                driver = self.runtime.factory(self.interface)
                driver.joint_limits_deg = self.runtime.config.get("joint_limits_deg")
                self.receiver = driver
                driver.connect()
            state = self.receiver.get_state()
            grip = self.receiver.get_gripper()
            return {
                "connected": True,
                "fresh": 0 <= time.time() - state.feedback_time <= 0.5,
                "busy": self.runtime.gate.locked(),
                "joints_deg": state.joints_deg,
                "feedback_time": state.feedback_time,
                "control_mode": state.control_mode,
                "enabled": state.enabled,
                "joint_limits_deg": self.receiver.joint_bounds_deg(),
                "gripper": asdict(grip),
                "faults": {
                    "error_code": state.error_code,
                    "motor_faults": state.motor_faults,
                    "arm_status": state.arm_status,
                },
            }
        except Exception as exc:
            self.close()
            raise ValueError("ARM_FEEDBACK_UNAVAILABLE") from exc
