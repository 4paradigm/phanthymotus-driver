"""Go2 RealSense factory intrinsics -> motus.camera/1, with a fake SDK."""
import importlib.util
import math
from pathlib import Path
import queue
import sys
import types
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from common.camera_info import parse, resolve_half_fov  # noqa: E402


def _load_go2_module(name, extra_modules=None):
    spec = importlib.util.spec_from_file_location(f'go2_camera_specs_test_{name}', ROOT / f'unitree/go2/{name}.py')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    extra = extra_modules or {}
    saved = {k: sys.modules.get(k) for k in extra}
    sys.modules.update(extra)
    try:
        spec.loader.exec_module(module)
    finally:
        for k, prev in saved.items():
            if prev is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = prev
    return module


_body_mount = _load_go2_module('body_mount')
camera_specs = _load_go2_module('camera_specs', {'body_mount': _body_mount})
realsense = _load_go2_module('realsense')

# D435i values reported by librealsense for the 640x480 depth grid.
DEPTH_K = dict(fx=383.2, fy=383.2, ppx=320.4, ppy=238.9)

rs = types.SimpleNamespace(stream=types.SimpleNamespace(depth='depth', infrared='infrared', color='color',
                                                     gyro='gyro', accel='accel'))


def profile(kind, index, width, height, fx, fy, ppx, ppy, model='distortion.brown_conrady', coeffs=(0.,) * 5):
    intr = types.SimpleNamespace(width=width, height=height, fx=fx, fy=fy, ppx=ppx, ppy=ppy,
                                 model=model, coeffs=list(coeffs))
    video = types.SimpleNamespace(width=lambda: width, height=lambda: height, get_intrinsics=lambda: intr)
    return types.SimpleNamespace(stream_type=lambda: kind, stream_index=lambda: index,
                                 as_video_stream_profile=lambda: video)


def motion(kind):
    """A D435i IMU profile: casting it to a video profile raises in the SDK."""
    def not_video():
        raise RuntimeError('not a video stream profile')
    return types.SimpleNamespace(stream_type=lambda: kind, stream_index=lambda: 0,
                                 as_video_stream_profile=not_video)


def device(*profiles):
    sensor = types.SimpleNamespace(get_stream_profiles=lambda: list(profiles))
    return types.SimpleNamespace(query_sensors=lambda: [sensor])


class ReadTests(unittest.TestCase):
    def test_reads_depth_left_infrared_and_every_color_size(self):
        color = dict(fx=912.1, fy=911.8, ppx=641.0, ppy=365.2)
        out = camera_specs.read(rs, device(
            profile('depth', 0, 1280, 720, 640., 640., 640., 360.),  # not the published grid
            profile('depth', 0, 640, 480, **DEPTH_K),
            profile('infrared', 2, 640, 480, 1., 1., 1., 1.),       # right imager
            profile('infrared', 1, 640, 480, **DEPTH_K),
            profile('color', 0, 1280, 720, model='distortion.inverse_brown_conrady',
                    coeffs=(.1, -.2, 0., 0., .05), **color),
            profile('color', 0, 1280, 720, 1., 1., 1., 1.),           # another fps, same size
            motion('gyro'), motion('accel'),                          # D435i motion module
        ), 640, 480)
        self.assertEqual(out['depth']['K'], [383.2, 0., 320.4, 0., 383.2, 238.9, 0., 0., 1.])
        self.assertEqual(out['infrared']['K'], out['depth']['K'])
        self.assertEqual(out['depth']['distortion_model'], 'pinhole')
        self.assertEqual(list(out['rgb']), ['1280x720'])
        self.assertEqual(out['rgb']['1280x720']['K'][0], 912.1)
        self.assertEqual(out['rgb']['1280x720']['distortion_model'], 'unknown')
        self.assertEqual(out['rgb']['1280x720']['realsense_distortion_model'], 'inverse_brown_conrady')

    def test_invalid_intrinsics_are_left_out_not_guessed(self):
        for bad in (dict(DEPTH_K, fx=0.), dict(DEPTH_K, ppx=math.nan)):
            with self.subTest(bad=bad):
                out = camera_specs.read(rs, device(profile('depth', 0, 640, 480, **bad)), 640, 480)
                self.assertNotIn('depth', out)


class DeclarationTests(unittest.TestCase):
    def test_depth_half_fov_is_derived_from_k(self):
        factory = camera_specs.read(rs, device(profile('depth', 0, 640, 480, **DEPTH_K)), 640, 480)['depth']
        decl = camera_specs.declaration(topic='/r/ext_camera/a/depth', format='image/depth-zlib',
                                        channel='depth', namespace='r',
                                        width=640, height=480, realsense=True, factory=factory)
        half, source = resolve_half_fov(parse(decl))
        self.assertEqual(source, 'derived-from-K')
        self.assertAlmostEqual(math.degrees(2 * half), 79.7, delta=0.1)

    def test_size_mismatch_does_not_borrow_another_resolutions_k(self):
        factory = {'width': 1280, 'height': 720, 'K': [1.] * 9, 'D': [], 'distortion_model': 'pinhole',
                   'realsense_distortion_model': 'none'}
        decl = camera_specs.declaration(topic='/t', format='image/jpeg', channel='rgb', namespace='r',
                                        width=640, height=480,
                                        realsense=True, factory=factory)
        self.assertEqual((decl['K'], decl['source']), (None, 'unknown'))

    def test_mount_declares_the_capture_clock_for_depth_and_infrared_only_when_configured(self):
        for channel in ('depth', 'infrared'):
            with self.subTest(channel=channel):
                plain = camera_specs.declaration(
                    topic=f'/r/{channel}', format='image/jpeg', channel=channel,
                    namespace='r', width=640, height=480, realsense=True)
                self.assertFalse(set(('clock_id', 'clock_reference', 'timestamp_semantics'))
                                 & set(plain['vendor']))
                mounted = camera_specs.declaration(
                    topic=f'/r/{channel}', format='image/jpeg', channel=channel,
                    namespace='r', width=640, height=480, realsense=True,
                    mount_epoch='epoch')
                parse(mounted)
                vendor = mounted['vendor']
                self.assertEqual(vendor['clock_id'], camera_specs.body_mount.CLOCK_ID)
                self.assertEqual(vendor['clock_reference']['clock_id'], 'host_realtime')
                self.assertEqual(vendor['timestamp_semantics'], 'source_capture_mapped')
                self.assertEqual(vendor['timestamp_source'], 'realsense_global_time')
                self.assertEqual({key for key in vendor if key.startswith('timestamp_')},
                                 {'timestamp_semantics', 'timestamp_source'})
                if channel == 'infrared':
                    self.assertNotIn('body_mount', vendor)


class ProbeTests(unittest.TestCase):
    def test_probe_reports_intrinsics_or_error_through_the_queue(self):
        usb = '/sys/devices/usb2/2-1'
        dev = device(profile('depth', 0, 640, 480, **DEPTH_K))
        dev.supports = lambda key: True
        dev.get_info = lambda key: usb + '/2-1:1.0/video4linux/video0'
        sdk = types.SimpleNamespace(stream=rs.stream, camera_info=types.SimpleNamespace(physical_port='p'),
                                    context=lambda: types.SimpleNamespace(query_devices=lambda: [dev]))
        logsafe = types.SimpleNamespace(install=mock.Mock())
        modules = {'pyrealsense2': sdk, 'common': types.SimpleNamespace(logsafe=logsafe),
                   'camera_specs': camera_specs}
        for path, key in ((usb, 'intrinsics'), ('/sys/devices/usb2/2-2', 'error')):
            with self.subTest(path=path), mock.patch.dict(sys.modules, modules):
                out = queue.Queue()
                realsense._probe(path, out)
                self.assertIn(key, out.get_nowait())



class CaptureStampTests(unittest.TestCase):
    """Depth headers carry capture time on host_realtime only when the SDK maps it."""
    sdk = types.SimpleNamespace(timestamp_domain=types.SimpleNamespace(
        global_time='global', system_time='system', hardware_clock='hw'))

    def frame(self, domain, stamp_ms):
        return types.SimpleNamespace(get_frame_timestamp_domain=lambda: domain,
                                     get_timestamp=lambda: stamp_ms)

    def test_global_time_is_mapped_to_nanoseconds(self):
        # A float ms stamp near 1.8e12 resolves to ~0.25 us; the header and the
        # mount reuse the same integer, so pairing is exact regardless.
        stamp = realsense.capture_ns(self.sdk, self.frame('global', 1797500643261.5))
        self.assertIsInstance(stamp, int)
        self.assertLess(abs(stamp - 1797500643261500000), 1000)

    def test_device_clock_is_not_a_host_stamp(self):
        self.assertIsNone(realsense.capture_ns(self.sdk, self.frame('hw', 123456.0)))
        self.assertIsNone(realsense.capture_ns(self.sdk, self.frame('global', float('nan'))))

    def test_system_time_is_not_proof_of_mapped_capture_time(self):
        self.assertIsNone(realsense.capture_ns(self.sdk, self.frame('system', 1797500643261.5)))


if __name__ == '__main__':
    unittest.main()
