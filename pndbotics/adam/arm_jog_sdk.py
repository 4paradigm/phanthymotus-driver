"""Reviewed PNDbotics settings and site permission. No DDS I/O."""

from hashlib import sha256
from importlib.metadata import version
import json
import os
from pathlib import Path
import secrets
import stat
import time

from arm_jog_controller import MotionPolicy
from arm_jog_feedback import finite_number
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


class JogSitePolicy:
    """Supply the existing site constraints to the shared arm controller."""

    def __init__(self, config, joint_order, *, wall_clock=time.time):
        self._wall_clock = wall_clock
        self.right = frozenset(i for name, i in arm_indices(joint_order).items()
                               if name.endswith("_Right"))
        profile = _official_profile(config["official_config"], joint_order)
        pd = profile["pd"]
        self.gains = tuple((pd[name.split("_")[0]]["kp"], pd[name.split("_")[0]]["kd"])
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
        policy = self.motion_policy
        if (not finite_number(self.period_s) or not 0 < self.period_s <= policy.max_cycle_s
                or not finite_number(self.lease_s) or self.lease_s <= self.period_s):
            raise ValueError("invalid site jog timing")

    @staticmethod
    def check_sdk():
        if version("pndbotics_sdk_py") != "1.0.1":
            raise ValueError("real jog requires the reviewed PNDbotics SDK 1.0.1")

    def decision(self):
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
