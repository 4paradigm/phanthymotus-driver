"""PNDbotics SDK 1.0.1 adapter for the site's reviewed right arm workflow."""

from hashlib import sha256
from importlib.metadata import version
import json
import os
from pathlib import Path
import secrets
import stat
import time

from arm_jog_controller import MotionInterlocks, MotionPolicy
from arm_jog_feedback import DOF, complete_positions, finite_number
from arm_jog_motion import arm_indices


OFFICIAL_CONFIG_SHA256 = "4c6807cfeda39ef0ded62d47c63cfb8ca3f691522a44b308312c40829f0e6b6f"
# arm_control_example.py:132–138
RELEASE_RAMP_S = 1.5
REQUIRED_CHECKS = ("device_health", "developer_mode", "exclusive_control",
                   "full_body_hold", "feedback_timing", "loss_of_stream_safety")


def _official_profile(path, joint_order):
    data = Path(path).read_bytes()
    if sha256(data).hexdigest() != OFFICIAL_CONFIG_SHA256:
        raise ValueError("official Adam arm configuration differs from the reviewed site copy")
    profile = json.loads(data)
    if tuple(profile["robots"]["adam_pro"]) != tuple(joint_order):
        raise ValueError("SDK Adam Pro joint order differs from the driver")
    return profile


def _create_sdk_publisher():
    if version("pndbotics_sdk_py") != "1.0.1":
        raise ValueError("real jog requires the reviewed PNDbotics SDK 1.0.1")
    from pndbotics_sdk_py.core.channel import ChannelPublisher
    from pndbotics_sdk_py.idl.default import pnd_adam_msg_dds__LowCmd_
    from pndbotics_sdk_py.idl.pnd_adam.msg.dds_ import LowCmd_

    return ChannelPublisher("rt/lowcmd", LowCmd_), pnd_adam_msg_dds__LowCmd_


class OfficialArmJogBackend:
    """Use the SDK publisher after separate site and browser authorization."""

    def __init__(self, config, joint_order, *, clock=time.monotonic, wall_clock=time.time):
        self._clock, self._wall_clock = clock, wall_clock
        self._right = frozenset(index for name, index in arm_indices(joint_order).items()
                                if name.endswith("_Right"))
        profile = _official_profile(config["official_config"], joint_order)
        pd = profile["pd"]
        self._gains = tuple((pd[name.split("_")[0]]["kp"], pd[name.split("_")[0]]["kd"])
                            for name in joint_order)
        self.period_s = profile["control_dt"]
        self.lease_s = config["lease_s"]
        policy = dict(config["motion_policy"])
        if "command_speed_rad_s" in policy:
            raise ValueError("SDK command speed comes from the reviewed official configuration")
        policy["limits_rad"] = tuple(tuple(bounds) for bounds in policy["limits_rad"])
        self.motion_policy = MotionPolicy(command_speed_rad_s=profile["max_joint_velocity"], **policy)
        if self.motion_policy.release_timeout_s <= RELEASE_RAMP_S + self.period_s:
            raise ValueError("site release window must accommodate the official gain ramp")
        self._approval_path = Path(config["approval_file"])
        if not self._approval_path.is_absolute():
            raise ValueError("site approval must use an absolute host-mounted path")
        self.approval_instance = secrets.token_hex(16)
        self._publisher = self._message_factory = None
        self._owner = self._sample = self._snapshot = self._last = None
        self._raw_mode = None
        self._consumed = self._stream_stopped = self._released = self._close_failed = False
        self._release_started = self._last_sent_at = None
        self.handoff_state = None

    def _decision(self):
        try:
            fd = os.open(self._approval_path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
            with os.fdopen(fd, "rb") as stream:
                info = os.fstat(stream.fileno())
                if not stat.S_ISREG(info.st_mode) or info.st_mode & 0o022:
                    return None
                data = stream.read(4097)
            if len(data) > 4096:
                return None
            grant = json.loads(data)
            if not isinstance(grant, dict) or grant.get("instance") != self.approval_instance:
                return None
            expiry = grant.get("expires_unix")
            if not finite_number(expiry) or self._wall_clock() >= expiry:
                return None
            checks = grant.get("checks")
            if not isinstance(checks, dict) or any(checks.get(key) is not True for key in REQUIRED_CHECKS):
                return None
            return grant.get("decision")
        except (OSError, ValueError, TypeError):
            return None

    @staticmethod
    def _modes(sample):
        return sample.mode_pr, sample.motor_modes, sample.motor_states

    def interlocks(self, sample):
        self._sample = sample
        if sample is None or not self.authorized:
            return None
        healthy = self._raw_mode is None or self._modes(sample) == self._raw_mode
        expiry = sample.received_at + self.motion_policy.feedback_age_s
        return MotionInterlocks(sample.sequence, expiry, healthy, True, healthy)

    @property
    def authorized(self):
        return self._decision() == "authorized" and (self._owner is not None or not self._consumed)

    @property
    def publisher_initialized(self):
        return self._publisher is not None

    def acquire(self, owner):
        sample = self._sample
        if (self._owner is not None or self._consumed or self._decision() != "authorized"
                or not self._fresh(sample)):
            return False
        self._consumed = True
        publisher, factory = _create_sdk_publisher()
        try:
            publisher.Init()
            if self._decision() != "authorized":
                publisher.Close()
                return False
        except Exception:
            try:
                publisher.Close()
            except Exception:
                pass
            raise
        self._publisher, self._message_factory = publisher, factory
        self._owner, self._snapshot = owner, sample.q
        self._raw_mode = self._modes(sample)
        return True

    def _fresh(self, sample):
        return sample is not None and 0 <= self._clock() - sample.received_at <= self.motion_policy.feedback_age_s

    def owns(self, owner):
        # SDK matching is a delivery prerequisite. Site approval is a separate check.
        return (self._owner == owner and self._publisher is not None and self._release_started is None
                and self._decision() == "authorized")

    def _publish(self, positions, right_kp_scale):
        if not self._publisher.IsMatched():
            return False
        command = self._message_factory(DOF)
        for index, motor in enumerate(command.motor_cmd):
            kp, kd = self._gains[index]
            motor.mode = 1
            motor.q = float(positions[index])
            motor.dq = motor.tau = 0.0
            motor.kp = float(kp * right_kp_scale if index in self._right else kp)
            motor.kd = float(kd)
        if self._publisher.Write(command) is not True:
            return False
        self._last_sent_at = self._clock()
        return True

    def write(self, owner, positions):
        if not self.owns(owner) or not self._fresh(self._sample) or self._modes(self._sample) != self._raw_mode:
            return False
        if not complete_positions(positions) or any(
            q != self._snapshot[index] for index, q in enumerate(positions) if index not in self._right
        ):
            return False
        if any(not lo <= q <= hi for q, (lo, hi) in zip(positions, self.motion_policy.limits_rad)):
            return False
        if not self._publish(positions, 1.0):
            return False
        self._last = positions
        return True

    def _close_writer(self):
        publisher, self._publisher = self._publisher, None
        if publisher is not None:
            try:
                publisher.Close()
            except Exception:
                self._close_failed = True
                raise

    def release(self, owner, *, fault=None):
        if self._owner != owner:
            return
        self._release_started = self._clock()
        # Fault paths rely on the site's reviewed loss-of-stream protection.
        if fault or self._last is None:
            self._close_writer()
            self.handoff_state = "stream_closed"
        else:
            self.handoff_state = "ramping"

    def _safe_release_frame(self):
        sample = self._sample
        policy = self.motion_policy
        if not 0 <= self._clock() - self._last_sent_at <= policy.max_cycle_s:
            return False
        if not self._fresh(sample) or self._modes(sample) != self._raw_mode:
            return False
        return all(
            lo <= q <= hi and abs(q - sent) <= (
                policy.target_tracking_rad if index in self._right else policy.hold_position_rad
            ) and (index in self._right or abs(sample.dq[index]) <= policy.hold_speed_rad_s)
            for index, (q, sent, (lo, hi)) in enumerate(zip(sample.q, self._last, policy.limits_rad))
        )

    def release_confirmed(self, owner):
        if self._owner != owner:
            return False
        decision = self._decision()
        now = self._clock()
        if self._publisher is not None:
            elapsed = now - self._release_started
            if decision != "authorized" or elapsed >= self.motion_policy.release_timeout_s:
                early_stop = decision == "stop_stream" and self.handoff_state != "damping"
                self._close_writer()
                self.handoff_state = "stream_closed"
                if early_stop:
                    raise RuntimeError("site stopped the stream before damping")
            elif not self._safe_release_frame():
                self._close_writer()
                self.handoff_state = "stream_closed"
                raise RuntimeError("feedback no longer supports the approved hold")
            else:
                try:
                    written = self._publish(self._last, max(0.0, 1.0 - elapsed / RELEASE_RAMP_S))
                except Exception:
                    written = False
                if not written:
                    self._close_writer()
                    self.handoff_state = "stream_closed"
                    raise RuntimeError("SDK release frame failed")
                self.handoff_state = "damping" if elapsed >= RELEASE_RAMP_S else "ramping"
        if self._publisher is None:
            if decision == "stop_stream":
                self._stream_stopped = True
            if decision == "released" and self._stream_stopped and not self._close_failed:
                self._released = True
                self._owner = None
                self.handoff_state = "operator_confirmed"
        return self._released

    def shutdown(self):
        try:
            self._close_writer()
        except Exception:
            return False
        return not self._close_failed
