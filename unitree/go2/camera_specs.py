"""motus.camera/1 declarations for Go2 ext_camera outputs.

RealSense factory intrinsics come from the SDK (`get_intrinsics()` on a stream
profile; no stream is opened). Depth is published on the left-infrared pixel
grid and is not registered to color, so depth and infrared share one camera id
and color has another: measure refuses to combine detections and depth whose
ids differ, which is exactly the color+depth pairing that would measure wrong;
navi refuses the same pairing at start.
A plain USB camera has no calibration and is declared `unknown`.
"""
from __future__ import annotations

import math

from common.camera_info import build

STEREO_ID = 'unitree/go2/realsense_stereo'
COLOR_ID = 'unitree/go2/realsense_color'
USB_ID = 'unitree/go2/usb_camera'
STAGE = 'unitree/go2/ext_camera'


def intrinsics(profile) -> dict:
    """K, D and distortion model of one SDK video stream profile."""
    intr = profile.get_intrinsics()
    coeffs = [float(c) for c in intr.coeffs]
    values = (intr.fx, intr.fy, intr.ppx, intr.ppy, *coeffs)
    if intr.fx <= 0 or intr.fy <= 0 or not all(map(math.isfinite, values)):
        raise ValueError('RealSense reported invalid intrinsics')
    model = str(intr.model).rsplit('.', 1)[-1]
    return {'width': int(intr.width), 'height': int(intr.height),
            'K': [intr.fx, 0., intr.ppx, 0., intr.fy, intr.ppy, 0., 0., 1.], 'D': coeffs,
            'distortion_model': 'pinhole' if model == 'none' or not any(coeffs) else 'unknown',
            'realsense_distortion_model': model}


def read(rs, device, width: int, height: int) -> dict:
    """Factory intrinsics of the published depth/infrared grid and each color size.

    Returns `{'depth': ..., 'infrared': ..., 'rgb': {'WxH': ...}}`. Intrinsics do
    not depend on frame rate or pixel format, so the first profile of a size wins.
    A stream whose intrinsics are unreadable is left out rather than guessed.
    """
    out = {'rgb': {}}
    for sensor in device.query_sensors():
        for profile in sensor.get_stream_profiles():
            # Filter by stream type first: the D435i IMU's gyro/accel profiles
            # are not video profiles and must never reach the video cast.
            kind, index = profile.stream_type(), profile.stream_index()
            if kind not in (rs.stream.depth, rs.stream.color) and not (
                    kind == rs.stream.infrared and index == 1):
                continue
            video = profile.as_video_stream_profile()
            size = (video.width(), video.height())
            if kind == rs.stream.color:
                key, table = f'{size[0]}x{size[1]}', out['rgb']
            elif size == (width, height):
                key, table = ('depth' if kind == rs.stream.depth else 'infrared'), out
            else:
                continue
            if key not in table:
                try:
                    table[key] = intrinsics(video)
                except ValueError:
                    continue
    return out


def declaration(*, topic: str, format: str, channel: str, namespace: str, width=None, height=None,
                realsense: bool = False, factory: dict = None) -> dict:
    """One `camera_info` entry for an ext_camera instance's current output."""
    if channel in ('depth', 'infrared'):
        ident = STEREO_ID
        # No `registration_to_color`: navi treats `unknown` as BLIND, yet depth is
        # already on the infrared grid. The distinct color id is the guard.
        vendor = {'frame_id': f'{namespace}_{channel}_optical'}
    else:
        ident = COLOR_ID if realsense else USB_ID
        vendor = {}
    pipeline = [STAGE, 'native_depth'] if channel == 'depth' else [STAGE]
    geometry = {}
    if factory and (factory['width'], factory['height']) == (width, height):
        geometry = dict(K=factory['K'], D=factory['D'],
                        distortion_model=factory['distortion_model'],
                        source='derived-from-K')
        vendor['realsense_distortion_model'] = factory['realsense_distortion_model']
    return build(topic=topic, id=ident, format=format, width=width, height=height,
                 pipeline=pipeline, vendor=vendor, **geometry)
