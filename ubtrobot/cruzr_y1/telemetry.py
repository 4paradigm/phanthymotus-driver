"""Source/receipt timing kept separate, following PR519's producer contracts.

A ROS header is numeric source time, not proof it shares the Jetson wall clock.
Unknown vendor timestamp units never become nanoseconds by guessing magnitude.
"""
from __future__ import annotations

import math
import time

from common.odom import MAX_CLOCK_SKEW_MS


def header_stamp_ns(header):
    stamp = (header or {}).get('stamp') or {}
    sec, nano = stamp.get('sec'), stamp.get('nanosec')
    if (type(sec) is int and type(nano) is int and sec >= 0 and 0 <= nano < 1_000_000_000
            and sec * 1_000_000_000 + nano > 0):
        return sec * 1_000_000_000 + nano
    return None


def source_timing(value, receipt_ns=None, *, receipt_monotonic_s=None):
    existing = value.get('timing')
    if isinstance(existing, dict):
        # RPC responses may already be cached. Never re-stamp them at poll time.
        return _clock_status(dict(existing))
    source = header_stamp_ns(value.get('header'))
    explicit = value.get('source_stamp_ns')
    if source is None and type(explicit) is int and explicit > 0:
        source = explicit
    receipt = time.time_ns() if receipt_ns is None else receipt_ns
    timing = {
        'stamp_ns': source if source is not None else receipt,
        'source_stamp_ns': source, 'receipt_stamp_ns': receipt,
        'stamp_source': 'robot' if source is not None else 'read_completion',
        'clock_id': 'robot_ros_header' if source is not None else 'host_wall_read_completion',
        'clock_mapping': {'verified': False, 'method': 'unverified_source_clock' if source is not None
                          else 'host_receipt_only'},
        'frame_id': (value.get('header') or {}).get('frame_id') or value.get('frame_id'),
    }
    if receipt_monotonic_s is not None:
        timing['receipt_monotonic_s'] = receipt_monotonic_s
    return _clock_status(timing)


def _clock_status(timing):
    """Offset includes transport delay. It is neither a calibrated clock nor frame age."""
    source, receipt = timing.get('source_stamp_ns'), timing.get('receipt_stamp_ns')
    if type(receipt) is int and receipt > 0:
        if type(source) is int and source > 0:
            skew = receipt // 1_000_000 - source // 1_000_000
            timing['stamp_skew_ms'] = skew
            timing['clock_status'] = ('source_offset_large' if abs(skew) > MAX_CLOCK_SKEW_MS
                                      else 'source_unverified')
        else:
            timing['clock_status'] = 'receipt_only'
    return timing


def check_receipt_age(timing, *, max_age_s):
    """Use the reader's original host receipt, even across robot/host clock offsets."""
    first = timing.get('receipt_monotonic_s')
    if first is not None:
        if type(first) not in (int, float) or not math.isfinite(first):
            raise ValueError('sensor_receipt_invalid')
        age = time.monotonic() - first
    else:
        receipt = timing.get('receipt_stamp_ns')
        if receipt is None:
            return  # Older sources may only have a robot header.
        if type(receipt) is not int or receipt <= 0:
            raise ValueError('sensor_receipt_invalid')
        age = (time.time_ns() - receipt) / 1e9
    if not 0. <= age <= max_age_s:
        raise ValueError('sensor_receipt_stale_or_future')


def planar_yaw(q):
    """Heading of a finite, approximately unit ROS quaternion, when observable."""
    if not isinstance(q, dict):
        return None
    components = [q.get(k) for k in ("x", "y", "z", "w")]
    if any(type(v) not in (float, int) or not math.isfinite(v) for v in components):
        return None
    x, y, z, w = components
    norm2 = x*x + y*y + z*z + w*w
    if abs(norm2 - 1.) > .05:
        return None
    sin_yaw, cos_yaw = 2*(w*z + x*y), norm2 - 2*(y*y + z*z)
    if math.hypot(sin_yaw, cos_yaw) < 1e-6:
        return None
    return math.atan2(sin_yaw, cos_yaw)


def camera_timing(frame):
    timing = source_timing(frame)
    # Display receipt time is explicitly labelled; it is not a calibrated RGB-D
    # capture clock. Do not advertise matching geometry or invented lever arms.
    return timing, {'available': False,
                    'reason': 'registered_rgbd_geometry_and_capture_clock_not_verified',
                    'source_capture_available': timing.get('source_stamp_ns') is not None}


def set_message_stamp(header, timing):
    stamp = int(timing['stamp_ns'])
    header.stamp.sec, header.stamp.nanosec = divmod(stamp, 1_000_000_000)


def display_fields(value, prefix=''):
    """Flat preview fields; keep all-zero covariance arrays as compact placeholders."""
    out = {}
    if isinstance(value, dict):
        for key,item in value.items():
            name = prefix+'_'+str(key) if prefix else str(key)
            out.update(display_fields(item,name))
    elif isinstance(value, (list,tuple)):
        if value and all(type(v) in (int,float) and v == 0 for v in value):
            out[prefix] = list(value)
        else:
            for i,item in enumerate(value):
                out.update(display_fields(item,prefix+'_'+str(i)))
    else:out[prefix] = value
    return out
