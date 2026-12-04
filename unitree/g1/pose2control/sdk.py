"""G1 Driver backend using the bundle's LowState reader and existing arm SDK channel."""

from time import monotonic, monotonic_ns
from xml.etree import ElementTree

import numpy as np

from .joints import G1_MOTORS, JOINTS


class SdkG1:
    source = "g1_lowstate"

    def __init__(self, low_state, channel, model_path):
        self.low_state = low_state
        self.channel = channel
        model = ElementTree.parse(model_path)
        self.limits = np.array([
            [float(model.find(f".//joint[@name='{name}']/limit").attrib[key])
             for key in ("lower", "upper")] for name in JOINTS
        ])
        self.engaged_at = None

    def feedback(self):
        sample = self.low_state.snapshot()
        if sample is None or not 0 <= monotonic_ns() - sample.sampled_ns <= 200_000_000:
            raise ValueError("feedback_stale")
        motors = [sample.message.motor_state[i] for i in G1_MOTORS]
        if any(m.mode == 0 for m in motors):
            raise ValueError("joint_disabled")
        q, dq = np.array([[getattr(m, key) for m in motors] for key in ("q", "dq")])
        if not np.isfinite(q).all() or not np.isfinite(dq).all():
            raise ValueError("invalid_feedback")
        return q, dq

    def claim(self):
        try:
            self.channel.open()
            self.feedback()
            self.engaged_at = monotonic()
        except Exception:
            self.channel.close()
            raise

    def write(self, command):
        fraction = min(1.0, (monotonic() - self.engaged_at) / 2.0)
        ok = self.channel.publish_servo_position(command[1:].tolist(), weight=float(fraction**2),
                                                 waist_yaw=float(command[0]))
        if not ok:
            raise RuntimeError("sdk_write_failed")

    def release(self):
        self.channel.ramp(self.channel.weight, 0., 2.0, require_receipt=True)
        self.channel.close()
        self.engaged_at = None


def build_device_card(low_state, executor, namespace, model_path):
    from arm_sdk import ArmSdkChannel
    from .card import PoseControlCard

    channel = ArmSdkChannel(grippers=False, waist=True, driven_arm_ids=G1_MOTORS[1:],
                            driven_waist_names=("yaw",), low_state=low_state)
    return PoseControlCard(SdkG1(low_state, channel, model_path), executor,
                           f"/{namespace}/pose2control/state/joints")
