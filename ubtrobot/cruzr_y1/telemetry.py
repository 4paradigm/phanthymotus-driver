"""Source/receipt timing kept separate, following PR519's producer contracts.

A ROS header is numeric source time, not proof it shares the Jetson wall clock.
Unknown vendor timestamp units never become nanoseconds by guessing magnitude.
"""
from __future__ import annotations

import time


class ReaderSessionLost(RuntimeError):
    """The originating reader cannot attest to this chassis session anymore."""


def header_stamp_ns(header):
    stamp = (header or {}).get('stamp') or {}
    sec, nano = stamp.get('sec'), stamp.get('nanosec')
    if (type(sec) is int and type(nano) is int and sec >= 0 and 0 <= nano < 1_000_000_000
            and sec * 1_000_000_000 + nano > 0):
        return sec * 1_000_000_000 + nano
    return None


def odom_motion(sample):
    """Extract exactly the body frame and three axes used for Y1 servo checks."""
    def field(obj, name):
        return obj.get(name) if isinstance(obj, dict) else None
    twist = field(sample.get('twist'), 'twist')
    linear = field(twist, 'linear')
    return {'frame':sample.get('child_frame_id'), 'vx':field(linear,'x'), 'vy':field(linear,'y'),
            'wz':field(field(twist,'angular'),'z')}


def source_timing(value, receipt_ns=None):
    existing = value.get('timing')
    if isinstance(existing, dict):
        return dict(existing)
    source = header_stamp_ns(value.get('header'))
    explicit = value.get('source_stamp_ns')
    if source is None and type(explicit) is int and explicit > 0:
        source = explicit
    receipt = time.time_ns() if receipt_ns is None else receipt_ns
    return {'stamp_ns': source if source is not None else receipt,
            'source_stamp_ns': source, 'receipt_stamp_ns': receipt,
            'stamp_source': 'robot' if source is not None else 'read_completion',
            'clock_id': 'robot_ros_header' if source is not None else 'host_wall_read_completion',
            'clock_mapping': {'verified': False, 'method': 'unverified_source_clock' if source is not None
                              else 'host_receipt_only'},
            'frame_id': (value.get('header') or {}).get('frame_id') or value.get('frame_id')}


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
