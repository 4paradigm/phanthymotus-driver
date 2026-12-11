"""Adapt existing /ODOM to motus.odom/1 without claiming unknown axes."""
import time

from common.odom import build_interface, build_sample
from telemetry_sample import RecentSample, clean


def odom_interface():
    # /ODOM historically had map frame and empty child_frame_id; the required
    # body-frame declaration describes the empty canonical axis set, not raw data.
    return build_interface(provides=[], frame="body", pose_drift="none",
                           timing={"stamp_source": "received"})


def project_odometry(raw, received_at_ms):
    raw = clean(raw) if isinstance(raw, dict) else {}
    # Do not convert unknown raw coordinates into standard pose or body twist.
    return build_sample(stamp_ms=received_at_ms, twist=[None]*6, frame="body", pose=None,
                        vendor={"ros_odometry": raw, "source": "/ODOM",
                                "control_usable": False, "body_frame_verified": False,
                                "pose_verified": False})


def _has_structure(sample):
    raw = sample["vendor"]["ros_odometry"]
    return (isinstance(raw.get("header"), dict) and
            isinstance(raw.get("pose"), dict) and isinstance(raw.get("twist"), dict))


class OdometryStatus(RecentSample):
    def __init__(self, clock=time.monotonic):
        super().__init__(project_odometry, _has_structure, 1., clock)
