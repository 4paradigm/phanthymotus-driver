"""PiPER's RealSense depth stream, read beside the V4L2 color stream."""
from contextlib import ExitStack
from functools import partial
import math
import os
import re
import time
import zlib

from common.camera_info import build
from agilex.piper.camera_live import PiperCameraLive, camera_settings
from agilex.piper.camera_worker import CameraSession, capture_frames


WIDTH, HEIGHT, FPS = 640, 480, 15


def depth_settings(config):
    camera = config.get('camera', {})
    serial = camera.get('depth', {}).get('serial', '')
    if not isinstance(serial, str) or serial and not re.fullmatch(r'[A-Za-z0-9]{1,32}', serial):
        raise ValueError('camera.depth.serial 必须是 RealSense 序列号，或留空自动选择唯一一台')
    # Depth needs the depth.compose.yml device access on top of camera consent.
    return dict(enabled=os.environ.get('PIPER_DEPTH_ENABLED', '0') == '1', serial=serial,
                width=WIDTH, height=HEIGHT, fps=FPS,
                warmup_seconds=camera_settings(config)['warmup_seconds'])


def encode_depth(frame, scale):
    """Renderer contract: zlib of 640x480 little-endian uint16 millimetres."""
    import numpy as np

    if frame.shape != (HEIGHT, WIDTH) or frame.dtype != np.uint16:
        raise ValueError('RealSense depth requires a 640x480 Z16 frame')
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError('RealSense reported an invalid depth scale')
    if scale != .001:
        frame = np.rint(frame.astype(np.float64) * scale * 1000)
        # Zero means invalid; never wrap an out-of-range reading into a near one.
        frame[(frame < 1) | (frame > 65535)] = 0
    return zlib.compress(frame.astype('<u2', copy=False).tobytes(), 1)


def intrinsics(profile):
    intr = profile.get_intrinsics()
    coefficients = list(intr.coeffs)
    if intr.fx <= 0 or intr.fy <= 0 or not all(map(math.isfinite, (intr.fx, intr.fy, intr.ppx, intr.ppy, *coefficients))):
        raise ValueError('RealSense reported invalid depth intrinsics')
    model = str(intr.model).rsplit('.', 1)[-1]
    return dict(K=[intr.fx, 0, intr.ppx, 0, intr.fy, intr.ppy, 0, 0, 1], D=coefficients,
                distortion_model='pinhole' if model == 'none' else 'unknown',
                vendor={'realsense_distortion_model': model})


def select_device(rs, serial):
    devices = [device for device in rs.context().query_devices()
               if device.supports(rs.camera_info.serial_number)]
    if serial:
        devices = [device for device in devices if device.get_info(rs.camera_info.serial_number) == serial]
    if len(devices) != 1:
        raise RuntimeError(f'找到 {len(devices)} 台匹配的 RealSense；请核对 camera.depth.serial（SDK 序列号）')
    return devices[0]


def depth_worker(settings, mailbox, stop):
    from common import logsafe
    logsafe.install(check_fd=False)
    try:
        import numpy as np
        import pyrealsense2 as rs

        device = select_device(rs, settings['serial'])
        usb = device.get_info(rs.camera_info.usb_type_descriptor) \
            if device.supports(rs.camera_info.usb_type_descriptor) else ''
        limit = FPS if usb.startswith('3') else 6  # USB 2 must leave bandwidth for color.
        # Open the depth sensor alone: the color interface stays free for V4L2.
        sensor = device.first_depth_sensor()
        profiles = [profile.as_video_stream_profile() for profile in sensor.get_stream_profiles()
                    if profile.stream_type() == rs.stream.depth and profile.format() == rs.format.z16
                    and 0 < profile.fps() <= limit]
        profiles = [p for p in profiles if (p.width(), p.height()) == (WIDTH, HEIGHT)]
        if not profiles:
            raise RuntimeError(f'RealSense 没有 {limit} FPS 以内的 640x480 Z16 深度模式')
        profile = max(profiles, key=lambda p: p.fps())
        frames = rs.frame_queue(1)
        with ExitStack() as cleanup:
            sensor.open(profile)
            cleanup.callback(sensor.close)
            scale = sensor.get_depth_scale()
            mailbox.set_metadata(intrinsics(profile))
            sensor.start(frames)
            cleanup.callback(sensor.stop)
            last_number = received_at = None

            def read():
                nonlocal last_number, received_at
                ok, frame = frames.try_wait_for_frame(200)
                if not ok:
                    return None
                number = frame.get_frame_number()
                if last_number is not None and number <= last_number:
                    return None
                last_number, received_at = number, time.time()
                return np.asanyarray(frame.get_data()).copy()

            capture_frames(settings, mailbox, stop, read, lambda frame, _: encode_depth(frame, scale),
                           frame_time=lambda: received_at, source_paced=True)
    except Exception as exc:
        mailbox.fail(exc)


class PiperCameraDepth(PiperCameraLive):
    NAME = 'piper_camera_depth'
    TITLE = 'Depth camera'
    DESCRIPTION = 'Live RealSense depth in millimetres. Independent of Arm control and Joints; no robot commands.'
    TOPIC_SUFFIX = '/camera/depth'
    FORMAT = 'image/depth-zlib'
    ENCODING = '16UC1; compressedDepth zlib'
    FRAME_ID = 'piper_camera_depth_optical_frame'
    sensor_card = True
    settings_from_config = staticmethod(depth_settings)
    offline_frame = None

    def __init__(self, runtime, ros2=None, *,
                 session_factory=partial(CameraSession, worker_target=depth_worker, name='piper-depth-camera'),
                 **kwargs):
        super().__init__(runtime, ros2, session_factory=session_factory, **kwargs)

    def _acquire_source(self):
        # librealsense selects the camera by serial and opens only the depth
        # interface, so there is no V4L2 path to check or share with photo capture.
        return None

    def info(self):
        with self._lock:
            result = super().info()
            metadata = self._metadata or {}
            result['camera_info'] = [build(
                topic=self.topic, id='intel/realsense/depth', format=self.FORMAT,
                width=WIDTH, height=HEIGHT, source='derived-from-K' if metadata.get('K') else 'unknown',
                **metadata)]
            return result
