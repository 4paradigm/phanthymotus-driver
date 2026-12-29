"""Camera discovery regression tests using V4L2 output from the Go2 host."""
import importlib.util
import itertools
import sys
import tempfile
from contextlib import nullcontext
import threading
import time
import types
import unittest
import numpy as np  # Load before patching sys.modules so NumPy is not reimported.
from pathlib import Path
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from common.camera_info import parse  # noqa: E402

FACTORY = {'width': 640, 'height': 480, 'K': [383.2, 0, 320.4, 0, 383.2, 238.9, 0, 0, 1],
           'D': [0.] * 5, 'distortion_model': 'pinhole', 'realsense_distortion_model': 'brown_conrady'}
COLOR = {**FACTORY, 'width': 1280, 'height': 720, 'K': [912.1, 0, 641.0, 0, 911.8, 365.2, 0, 0, 1]}
INTRINSICS = {'depth': FACTORY, 'infrared': FACTORY, 'rgb': {'1280x720': COLOR}}


def load_ext_devices():
    stubs = {name: types.ModuleType(name) for name in (
        'cv2', 'rclpy', 'rclpy.node', 'rclpy.qos', 'std_msgs.msg',
        'sensor_msgs.msg', 'audio_msgs.msg',
    )}
    stubs['rclpy.node'].Node = object
    qos = stubs['rclpy.qos']
    qos.QoSProfile = lambda **kwargs: None
    qos.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1)
    qos.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
    qos.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1)
    stubs['std_msgs.msg'].Header = object
    stubs['sensor_msgs.msg'].CompressedImage = object
    stubs['audio_msgs.msg'].AudioChunk = object
    def _load_sibling(name, extra=None):
        spec = importlib.util.spec_from_file_location(f'go2_ext_camera_test_{name}', ROOT / f'unitree/go2/{name}.py')
        mod = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = mod
        extra = extra or {}
        saved = {k: sys.modules.get(k) for k in extra}
        sys.modules.update(extra)
        try:
            spec.loader.exec_module(mod)
        finally:
            for k, prev in saved.items():
                if prev is None:
                    sys.modules.pop(k, None)
                else:
                    sys.modules[k] = prev
        return mod

    stubs['body_mount'] = _load_sibling('body_mount')
    stubs['camera_specs'] = _load_sibling('camera_specs', {'body_mount': stubs['body_mount']})
    path = Path(__file__).resolve().parents[1] / 'unitree/go2/ext_devices.py'
    module = types.ModuleType('go2_ext_camera_test')
    with mock.patch.dict(sys.modules, stubs):
        exec(compile('from __future__ import annotations\n' + path.read_text(),
                     str(path), 'exec'), module.__dict__)
    return module


ext = load_ext_devices()


class CameraDiscoveryTest(unittest.TestCase):
    def enumerate(self, devices, probe_usb=False):
        def output(args, **kwargs):
            name, caps, formats = devices[args[2]]
            if args[3] == '--info':
                return (f'Card type : {name}\nCapabilities : 0x84a00001\n'
                        f'\tVideo Capture\n\tMetadata Capture\n'
                        f'Device Caps : 0x04200001\n\t{caps}\n\tStreaming\n')
            if formats is None:
                raise ext.subprocess.CalledProcessError(1, args)
            return '\n'.join(f"[{i}]: '{fmt}'\n\tSize: Discrete 1280x720"
                             for i, fmt in enumerate(formats))
        usb = (nullcontext() if probe_usb else mock.patch.object(
            ext, '_realsense_usb_path', return_value='/sys/devices/test-usb'))
        with usb, mock.patch.object(ext.glob, 'glob', return_value=list(devices)), \
             mock.patch.object(ext.subprocess, 'check_output', side_effect=output):
            return ext._enumerate_ext_cameras()

    def test_realsense_exposes_only_color_among_six_nodes(self):
        name = 'Intel(R) RealSense(TM) Depth Ca'
        formats = [['Z16 '], [], ['GREY', 'UYVY', 'Y8I '], [], ['YUYV'], []]
        devices = {f'/dev/video{i}': (name, 'Metadata Capture' if i % 2 else 'Video Capture', f)
                   for i, f in enumerate(formats)}
        result = self.enumerate(devices)
        self.assertEqual([d['path'] for d in result], ['/dev/video4'])
        self.assertEqual(result[0]['formats'], ['YUYV'])
        self.assertEqual(result[0]['resolutions'], ['1280x720'])

    def test_metadata_is_not_capture_even_when_format_probe_fails(self):
        self.assertEqual(self.enumerate({
            '/dev/video1': ('USB Webcam', 'Metadata Capture', None),
        }), [])

    def test_unprobed_realsense_is_not_assumed_to_be_color(self):
        self.assertEqual(self.enumerate({
            '/dev/video0': ('Intel RealSense', 'Video Capture', None),
        }), [])

    def test_regular_usb_webcam_is_preserved(self):
        result = self.enumerate({
            '/dev/video6': ('USB Webcam', 'Video Capture', ('MJPG', 'YUYV')),
            '/dev/video7': ('USB Webcam', 'Metadata Capture', ()),
        })
        self.assertEqual([d['path'] for d in result], ['/dev/video6'])
        self.assertEqual(result[0]['formats'], ['MJPG', 'YUYV'])

    def test_real_v4l2_device_caps_layout(self):
        # Captured D435i layout (serial omitted); Device Caps is followed by media info.
        info = """Driver Info:
\tDriver name      : uvcvideo
\tCard type        : Intel(R) RealSense(TM) Depth Ca
\tBus info         : usb-3610000.xhci-1
\tDriver version   : 5.10.104
\tCapabilities     : 0x84a00001
\t\tVideo Capture
\t\tMetadata Capture
\t\tStreaming
\t\tExtended Pix Format
\t\tDevice Capabilities
\tDevice Caps      : 0x04200001
\t\tVideo Capture
\t\tStreaming
\t\tExtended Pix Format
Media Driver Info:
\tDriver name      : uvcvideo
\tModel            : Intel(R) RealSense(TM) Depth Ca
"""
        formats = "ioctl: VIDIOC_ENUM_FMT\n\tType: Video Capture\n\n\t[0]: 'YUYV' (YUYV 4:2:2)\n\t\tSize: Discrete 1280x720\n"
        with mock.patch.object(ext.glob, 'glob', return_value=['/dev/video4']), \
             mock.patch.object(ext.subprocess, 'check_output', side_effect=[info, formats]), \
             mock.patch.object(ext, '_realsense_usb_path', return_value='/sys/devices/test-usb'):
            result = ext._enumerate_ext_cameras()
        self.assertEqual(result[0]['formats'], ['YUYV'])
        self.assertEqual(result[0]['usb_path'], '/sys/devices/test-usb')

    def test_realsense_unknown_format_is_not_exposed_as_rgb(self):
        self.assertEqual(self.enumerate({
            '/dev/video4': ('Intel RealSense', 'Video Capture', ['ABCD']),
        }), [])

    def test_sysfs_failure_does_not_hide_an_unrelated_webcam(self):
        devices = {
            '/dev/video4': ('Intel RealSense', 'Video Capture', ['YUYV']),
            '/dev/video6': ('USB Webcam', 'Video Capture', ['MJPG']),
        }
        for error in (FileNotFoundError('unplugged'), OSError('sysfs unavailable')):
            with self.subTest(error=error), \
                 mock.patch.object(ext.Path, 'resolve', side_effect=error):
                result = self.enumerate(devices, probe_usb=True)
                self.assertEqual([d['path'] for d in result], ['/dev/video6'])

    def test_disappearing_usb_ancestor_does_not_abort_enumeration(self):
        with mock.patch.object(ext.Path, 'resolve', return_value=Path('/sys/devices/usb1/1-1/video4')), \
             mock.patch.object(ext.Path, 'is_file', side_effect=OSError('unplugged')):
            self.assertEqual(ext._realsense_usb_path('/dev/video4'), '')

    def test_usb_identity_comes_from_the_physical_ancestor(self):
        with mock.patch.object(ext.Path, 'resolve', return_value=Path('/sys/devices/usb1/1-1/video4')), \
             mock.patch.object(ext.Path, 'is_file', autospec=True,
                               side_effect=lambda p: p == Path('/sys/devices/usb1/1-1/idVendor')):
            self.assertEqual(ext._realsense_usb_path('/dev/video4'), '/sys/devices/usb1/1-1')


class FakeRGB:
    def __init__(self, *args, **kwargs):
        self.state = 'idle'
        self.starts = 0

    def start(self):
        self.starts += 1
        self.state = 'running'
        return self._status_dict()

    def stop(self):
        self.state = 'idle'
        return self._status_dict()

    def _status_dict(self):
        return {'state': self.state}


class FakeStereo:
    def __init__(self, namespace, usb_path, mount=None, network_iface=''):
        self.usb_path = usb_path
        self.mount, self.network_iface = mount, network_iface
        self.routes = {}
        self.drop_calls = 0

    def drop_mount(self):
        if self.mount is not None:
            self.drop_calls += 1
            self.mount = None

    def start(self, instance_id, channel):
        self.routes[instance_id] = channel
        return self.info(instance_id, channel)

    def stop(self, instance_id):
        self.routes.pop(instance_id, None)

    def info(self, instance_id, channel):
        return {'state': 'running' if instance_id in self.routes else 'idle', 'channel': channel}


class CameraChannelTests(unittest.TestCase):
    def setUp(self):
        self.devices = [dict(path='/dev/video4', name='D435i', formats=['YUYV'],
                             resolutions=['1280x720', '640x480'], realsense=True, usb_path='test-a'),
                        dict(path='/dev/video8', name='Webcam', formats=['MJPG'],
                             resolutions=['1280x720'], realsense=False, usb_path='')]
        self.enumeration = mock.patch.object(ext, '_enumerate_ext_cameras', return_value=self.devices)
        self.enumeration.start()
        self.addCleanup(self.enumeration.stop)
        self.serial = mock.patch.object(ext, '_usb_serial', return_value='camera-1')
        self.serial.start()
        self.addCleanup(self.serial.stop)
        self.rgb = mock.patch.object(ext, '_ExtCameraNode', FakeRGB)
        self.rgb.start()
        self.addCleanup(self.rgb.stop)
        self.probe = mock.Mock(return_value=INTRINSICS)
        self.sdk = mock.patch.dict(sys.modules, {'realsense': types.SimpleNamespace(
            RealSenseSession=FakeStereo, WIDTH=640, HEIGHT=480, read_intrinsics=self.probe)})
        self.sdk.start()
        self.addCleanup(self.sdk.stop)
        self.plugin = ext.ExtCameraPlugin({}, 'robot_a', None)

    def test_one_pure_sensor_with_channel_configuration(self):
        tools = self.plugin.get_tools()
        self.assertEqual([t['name'] for t in tools], ['ext_camera'])
        self.assertTrue(tools[0]['multiInstance'])
        self.assertEqual(tools[0]['inputSchema'], {'type': 'object', 'properties': {}})
        channel = tools[0]['configSchema']['properties']['channel']
        self.assertEqual(channel['enum'], ['rgb', 'depth', 'infrared'])
        self.assertEqual(channel['default'], 'rgb')
        self.assertEqual(channel['scope'], 'instance')

    def test_running_card_switches_all_modalities_and_topics(self):
        args = {'instance_id': 'card-a'}
        self.assertEqual(self.plugin.dispatch('start', args)['channel'], 'rgb')
        original = self.plugin._nodes['card-a']
        for channel in ('depth', 'infrared', 'rgb'):
            result = self.plugin.dispatch('config', {**args, 'channel': channel})
            self.assertEqual(result['state'], 'running')
            expected_format = 'image/depth-zlib' if channel == 'depth' else 'image/jpeg'
            self.assertEqual(result['topic_out'], [{'topic': f'/robot_a/ext_camera/card_a/{channel}', 'format': expected_format}])
        self.assertEqual(original.state, 'idle')

    def test_idle_config_infers_selected_topic_without_starting(self):
        result = self.plugin.dispatch('config', {'instance_id':'card-a', 'channel':'depth'})
        self.assertEqual(result['state'], 'idle')
        self.assertEqual(result['topic_out'][0]['format'], 'image/depth-zlib')
        self.assertEqual(self.plugin._nodes, {})

    def test_regular_camera_cannot_switch_to_depth_or_lose_working_rgb(self):
        args = {'instance_id':'card-a', 'device_path':'/dev/video8'}
        self.plugin.dispatch('start', args)
        node = self.plugin._nodes['card-a']
        with self.assertRaisesRegex(ValueError, 'RealSense'):
            self.plugin.dispatch('config', {**args, 'channel':'depth'})
        self.assertEqual(node.state, 'running')
        self.assertEqual(self.plugin.dispatch('info', args)['channel'], 'rgb')

    def test_instances_share_stereo_owner_and_stopping_one_preserves_other(self):
        self.plugin.dispatch('start', {'instance_id':'card-a', 'channel':'depth'})
        self.plugin.dispatch('start', {'instance_id':'card-b', 'channel':'infrared'})
        session = self.plugin._sessions['test-a']
        self.assertEqual(session.routes, {'card-a':'depth', 'card-b':'infrared'})
        self.plugin.dispatch('stop', {'instance_id':'card-a'})
        self.assertEqual(session.routes, {'card-b':'infrared'})

    def test_saved_channel_configs_are_isolated_when_project_starts_each_card(self):
        channels = {'card-a': 'rgb', 'card-b': 'depth', 'card-c': 'infrared'}
        for ident, channel in channels.items():
            self.plugin.dispatch('config', {'instance_id': ident, 'channel': channel})
        outputs = []
        for ident, channel in channels.items():
            result = self.plugin.dispatch('start', {'instance_id': ident})
            self.assertEqual(result['state'], 'running')
            self.assertEqual(result['channel'], channel)
            outputs.append(result['topic_out'][0]['topic'])
        self.assertEqual(len(set(outputs)), 3)
        self.assertEqual(set(self.plugin._nodes), set(channels))

    def test_start_reports_activation_but_info_keeps_pending_frame_readiness(self):
        with mock.patch.object(FakeStereo, 'info', return_value={'state': 'starting', 'fresh': False}):
            result = self.plugin.dispatch('start', {'instance_id': 'card-a', 'channel': 'depth'})
            self.assertEqual(result['state'], 'running')
            self.assertEqual(result['readiness'], 'starting')
            self.assertFalse(result['fresh'])
            self.assertEqual(self.plugin.dispatch('info', {'instance_id': 'card-a'})['state'], 'starting')

    def test_start_does_not_mask_a_known_capture_error(self):
        with mock.patch.object(FakeStereo, 'info', return_value={
                'state': 'error', 'fresh': False, 'error': 'Device disconnected'}):
            result = self.plugin.dispatch('start', {'instance_id': 'card-a', 'channel': 'depth'})
            self.assertEqual(result['state'], 'error')
            self.assertEqual(result['error'], 'Device disconnected')

    def test_selected_device_usb_path_is_used(self):
        self.devices.append({**self.devices[0], 'path':'/dev/video10', 'usb_path':'test-b'})
        self.plugin.dispatch('start', {'instance_id':'card-a', 'channel':'infrared', 'device_path':'/dev/video10'})
        self.assertEqual(list(self.plugin._sessions), ['test-b'])

    def test_repeated_config_does_not_restart_and_ids_do_not_collide(self):
        args = {'instance_id':'card-a'}
        self.plugin.dispatch('start', args)
        node = self.plugin._nodes['card-a']
        self.plugin.dispatch('config', {**args, 'channel':'rgb'})
        self.assertIs(node, self.plugin._nodes['card-a'])
        self.assertEqual(node.starts, 1)
        with self.assertRaisesRegex(ValueError, 'collides'):
            self.plugin.dispatch('start', {'instance_id':'card_a'})



class CameraInfoTests(unittest.TestCase):
    """ext_camera declares the optics of whatever it currently publishes."""
    setUp = CameraChannelTests.setUp

    def declaration(self, instance_id='card-a'):
        result = self.plugin.dispatch('info', {'instance_id': instance_id})
        self.assertEqual(len(result['camera_info']), 1)
        decl = result['camera_info'][0]
        parse(decl)
        self.assertEqual(decl['topic'], result['topic_out'][0]['topic'])
        self.assertEqual(decl['format'], result['topic_out'][0]['format'])
        return decl, result

    def test_each_channel_declares_factory_k_and_follows_switches(self):
        self.plugin.dispatch('start', {'instance_id': 'card-a', 'resolution': '1280x720'})
        expected = {'rgb': ('unitree/go2/realsense_color', COLOR, 1280),
                    'depth': ('unitree/go2/realsense_stereo', FACTORY, 640),
                    'infrared': ('unitree/go2/realsense_stereo', FACTORY, 640)}
        for channel, (ident, factory, width) in expected.items():
            with self.subTest(channel=channel):
                self.plugin.dispatch('config', {'instance_id': 'card-a', 'channel': channel})
                decl, _ = self.declaration()
                self.assertEqual((decl['id'], decl['K'], decl['width']), (ident, factory['K'], width))
                self.assertEqual(decl['source'], 'derived-from-K')
        self.probe.assert_called_once_with('test-a')

    def test_depth_and_infrared_share_a_grid_and_id(self):
        self.plugin.dispatch('config', {'instance_id': 'card-a', 'channel': 'depth'})
        depth, _ = self.declaration()
        # As s10_pro: say what depth is registered to instead of declaring
        # registration_to_color, whose 'unknown' navi reads as BLIND.
        self.assertNotIn('registration_to_color', depth['vendor'])
        self.assertEqual((depth['vendor']['registered_view'], depth['vendor']['depth_aligned_to_rgb']),
                         ('infrared_left', False))
        self.assertEqual(depth['vendor']['frame_id'], 'robot_a_depth_optical')
        # No invented stages: the driver is the only one that touched it.
        self.assertEqual(depth['pipeline'], ['unitree/go2/ext_camera'])
        # Without a measured mount there is no body_mount and no clock claim.
        self.assertNotIn('body_mount', depth['vendor'])
        self.assertNotIn('timestamp_semantics', depth['vendor'])
        self.plugin.dispatch('config', {'instance_id': 'card-b', 'channel': 'infrared'})
        infrared, _ = self.declaration('card-b')
        self.assertEqual(infrared['pipeline'], ['unitree/go2/ext_camera'])
        self.assertEqual(infrared['id'], depth['id'])

    def test_declared_before_start(self):
        self.plugin.dispatch('config', {'instance_id': 'card-a', 'channel': 'infrared'})
        decl, result = self.declaration()
        self.assertEqual(result['state'], 'idle')
        self.assertEqual(decl['source'], 'derived-from-K')

    def test_regular_usb_camera_is_unknown_and_not_probed(self):
        self.plugin.dispatch('start', {'instance_id': 'card-a', 'device_path': '/dev/video8'})
        decl, _ = self.declaration()
        self.assertEqual((decl['id'], decl['K'], decl['half_fov_rad'], decl['source']),
                         ('unitree/go2/usb_camera', None, None, 'unknown'))
        self.assertEqual((decl['width'], decl['height']), (1280, 720))
        self.probe.assert_not_called()

    def test_info_uses_validated_dimensions_even_if_stored_resolution_is_malformed(self):
        self.plugin.dispatch('config', {'instance_id': 'card-a', 'resolution': '640x480'})
        self.plugin._instance_configs['card-a']['resolution'] = 'malformed'
        decl, _ = self.declaration()
        self.assertEqual((decl['width'], decl['height']), (640, 480))

    def test_color_size_without_factory_entry_is_unknown(self):
        self.plugin.dispatch('start', {'instance_id': 'card-a', 'resolution': '640x480'})
        decl, _ = self.declaration()
        self.assertEqual((decl['K'], decl['source']), (None, 'unknown'))

    @mock.patch.object(ext.time, 'monotonic', return_value=100.)
    def test_probe_failure_is_reported_retried_and_does_not_stop_streaming(self, clock):
        self.probe.side_effect = [RuntimeError('probe timed out'), INTRINSICS]
        self.plugin.dispatch('config', {'instance_id': 'card-a', 'channel': 'depth'})
        result = self.plugin.dispatch('start', {'instance_id': 'card-a'})
        self.assertEqual(result['state'], 'running')
        self.assertIn('probe timed out', result['camera_info_error'])
        self.assertEqual(result['camera_info'][0]['source'], 'unknown')
        self.assertEqual(self.probe.call_count, 1)
        clock.return_value += 5
        self.plugin.dispatch('start', {'instance_id': 'card-a'})
        self.assertEqual(self.probe.call_count, 2)
        decl, result = self.declaration()
        self.assertEqual(decl['source'], 'derived-from-K')
        self.assertNotIn('camera_info_error', result)

    def test_no_instance_has_no_declaration(self):
        self.assertEqual(self.plugin.dispatch('info', {})['camera_info'], [])

    def test_unconfigured_instance_declares_nothing(self):
        # e.g. a card whose start failed validation: no camera was selected.
        result = self.plugin.dispatch('info', {'instance_id': 'never-configured'})
        self.assertEqual(result['camera_info'], [])
        self.assertNotIn('camera_info_error', result)

    def test_probe_runs_outside_the_lock_so_other_instances_stay_responsive(self):
        self.plugin.dispatch('start', {'instance_id': 'card-b', 'device_path': '/dev/video8'})
        seen = []

        def probe(usb_path):
            done = threading.Event()
            worker = threading.Thread(target=lambda: (
                seen.append(self.plugin.dispatch('info', {'instance_id': 'card-b'})), done.set()))
            worker.start()
            self.assertTrue(done.wait(2), 'info blocked while the probe was running')
            return INTRINSICS

        self.probe.side_effect = probe
        self.plugin.dispatch('start', {'instance_id': 'card-a', 'channel': 'depth'})
        self.assertEqual(seen[0]['state'], 'running')


    def test_rgb_identity_survives_another_instances_partial_enumeration(self):
        self.plugin.dispatch('config', {'instance_id': 'card-a', 'device_path': '/dev/video4'})
        original, _ = self.declaration()
        self.assertEqual(original['id'], 'unitree/go2/realsense_color')
        ext._enumerate_ext_cameras.return_value = [self.devices[1]]
        self.plugin.dispatch('config', {'instance_id': 'card-b', 'device_path': '/dev/video8'})
        self.assertEqual(self.declaration()[0]['id'], original['id'])
        self.plugin.dispatch('config', {'instance_id': 'card-a', 'device_path': '/dev/video8'})
        self.assertEqual(self.declaration()[0]['id'], 'unitree/go2/usb_camera')

    def test_replacement_at_same_usb_port_never_inherits_calibration(self):
        self.serial.stop()  # use real sysfs-style files in this test
        with tempfile.TemporaryDirectory() as port:
            self.devices[0]['usb_path'] = port
            serial = Path(port) / 'serial'
            serial.write_text('first\n')
            args = {'instance_id': 'card-a', 'channel': 'depth'}
            self.plugin.dispatch('config', args)
            self.assertEqual(self.declaration()[0]['K'], FACTORY['K'])
            serial.unlink()
            decl, info = self.declaration()
            self.assertIsNone(decl['K'])
            self.assertIn('serial unavailable', info['camera_info_error'])
            serial.write_text('second\n')
            decl, info = self.declaration()
            self.assertIsNone(decl['K'])
            self.assertIn('config/start', info['camera_info_error'])
            replacement = {**FACTORY, 'K': [400., *FACTORY['K'][1:]]}
            self.probe.return_value = {**INTRINSICS, 'depth': replacement}
            self.plugin.dispatch('start', args)
            decl, info = self.declaration()
            self.assertEqual(decl['K'], replacement['K'])
            self.assertNotIn('camera_info_error', info)
            self.assertEqual(self.probe.call_count, 2)

    def test_replacement_during_probe_discards_result(self):
        def swap_camera(usb_path):
            ext._usb_serial.return_value = 'camera-2'
            return INTRINSICS

        self.probe.side_effect = swap_camera
        self.plugin.dispatch('config', {'instance_id': 'card-a', 'channel': 'depth'})
        self.assertIsNone(self.declaration()[0]['K'])
        ext._usb_serial.return_value = 'camera-1'
        self.assertIsNone(self.declaration()[0]['K'])

    def test_concurrent_probes_run_once_and_reuse_the_result(self):
        gate, entered = threading.Event(), threading.Event()
        results = {}

        def slow_probe(usb_path):
            entered.set()
            self.assertTrue(gate.wait(2))
            return INTRINSICS

        self.probe.side_effect = slow_probe
        first = threading.Thread(
            target=lambda: results.__setitem__(
                'a', self.plugin.dispatch('config', {'instance_id': 'card-a', 'channel': 'depth'})))
        second = threading.Thread(
            target=lambda: results.__setitem__(
                'b', self.plugin.dispatch('config', {'instance_id': 'card-b', 'channel': 'infrared'})))
        first.start()
        self.assertTrue(entered.wait(2))
        # A second instance on the same RealSense while the probe is in flight
        # waits for the first probe instead of returning K: null.
        second.start()
        time.sleep(0.05)
        self.assertTrue(second.is_alive(), 'second config should wait for in-flight probe')
        gate.set()
        first.join(2)
        second.join(2)
        self.assertFalse(first.is_alive())
        self.assertFalse(second.is_alive())
        for key in ('a', 'b'):
            self.assertNotIn('camera_info_error', results[key])
            self.assertEqual(results[key]['camera_info'][0]['source'], 'derived-from-K')
            self.assertEqual(results[key]['camera_info'][0]['K'], FACTORY['K'])
        self.assertEqual(self.probe.call_count, 1)
        self.plugin.dispatch('config', {'instance_id': 'card-a'})
        self.assertEqual(self.probe.call_count, 1)
        decl, result = self.declaration()
        self.assertEqual(decl['source'], 'derived-from-K')
        self.assertNotIn('camera_info_error', result)

    def test_info_waits_for_in_flight_probe_on_same_realsense(self):
        # First configure fails so card-a is configured but intrinsics are expired/retryable.
        self.probe.side_effect = RuntimeError('busy')
        self.plugin.dispatch('config', {'instance_id': 'card-a', 'channel': 'depth'})
        self.plugin._intrinsics.clear()

        gate, entered = threading.Event(), threading.Event()
        seen = []

        def slow_probe(usb_path):
            entered.set()
            self.assertTrue(gate.wait(2))
            return INTRINSICS

        self.probe.side_effect = slow_probe
        prober = threading.Thread(
            target=self.plugin.dispatch,
            args=('start', {'instance_id': 'card-b', 'channel': 'infrared'}))
        reader = threading.Thread(
            target=lambda: seen.append(self.plugin.dispatch('info', {'instance_id': 'card-a'})))
        prober.start()
        self.assertTrue(entered.wait(2))
        reader.start()
        time.sleep(0.05)
        self.assertTrue(reader.is_alive(), 'info on same RealSense should wait for probe')
        gate.set()
        prober.join(2)
        reader.join(2)
        self.assertEqual(len(seen), 1)
        self.assertNotIn('camera_info_error', seen[0])
        self.assertEqual(seen[0]['camera_info'][0]['source'], 'derived-from-K')
        self.assertEqual(seen[0]['camera_info'][0]['K'], FACTORY['K'])

    def test_probe_wait_is_bounded_and_falls_back_to_in_progress(self):
        gate, entered = threading.Event(), threading.Event()

        def slow_probe(usb_path):
            entered.set()
            gate.wait(2)
            return INTRINSICS

        self.probe.side_effect = slow_probe
        with mock.patch.object(self.plugin, '_PROBE_WAIT_S', 0.05):
            first = threading.Thread(
                target=self.plugin.dispatch,
                args=('config', {'instance_id': 'card-a', 'channel': 'depth'}))
            first.start()
            self.assertTrue(entered.wait(2))
            try:
                pending = self.plugin.dispatch('config', {'instance_id': 'card-b', 'channel': 'infrared'})
            finally:
                gate.set()
                first.join(2)
        self.assertIn('in progress', pending['camera_info_error'])
        self.assertIsNone(pending['camera_info'][0]['K'])

    def test_probe_import_failure_does_not_wedge_probing_latch(self):
        with mock.patch.dict(sys.modules, {'realsense': None}):
            result = self.plugin.dispatch('config', {'instance_id': 'card-a', 'device_path': '/dev/video4',
                                                     'channel': 'rgb'})
        self.assertEqual(self.plugin._probing, {})
        self.assertIsNone(result['camera_info'][0]['K'])
        self.assertIn('intrinsics unavailable', result['camera_info_error'])

    def test_camera_plugged_in_after_start_is_probed_on_its_first_start(self):
        # Nothing at driver start; the RealSense appears before the first start.
        ext._enumerate_ext_cameras.side_effect = itertools.chain([[]], itertools.repeat(self.devices))
        plugin = ext.ExtCameraPlugin({}, 'robot_a', None)
        self.assertEqual(plugin._available_devices, [])
        ext._enumerate_ext_cameras.reset_mock()
        plugin.dispatch('start', {'instance_id': 'card-a', 'device_path': '/dev/video4', 'channel': 'depth'})
        ext._enumerate_ext_cameras.assert_called_once_with()
        self.probe.assert_called_once_with('test-a')
        decl = plugin.dispatch('info', {'instance_id': 'card-a'})['camera_info'][0]
        self.assertEqual(decl['source'], 'derived-from-K')

MOUNT = {'forward_m': 0.30, 'left_m': 0.0, 'up_m': 0.10, 'pitch_down_deg': 15, 'measured_on': '2026-12-18'}


class BodyMountDeclarationTests(unittest.TestCase):
    """A measured mount turns on the dynamic depth body_mount, as on s10_pro."""
    setUp = CameraChannelTests.setUp

    def depth(self, plugin):
        plugin.dispatch('config', {'instance_id': 'card-a', 'channel': 'depth'})
        result = plugin.dispatch('info', {'instance_id': 'card-a'})
        decl = result['camera_info'][0]
        parse(decl)
        return decl, result

    def test_declaration_satisfies_navis_mount_contract(self):
        plugin = ext.ExtCameraPlugin({'realsense_mount': MOUNT}, 'robot_a', None, network_iface='eth0')
        decl, result = self.depth(plugin)
        vendor = decl['vendor']
        mount = vendor['body_mount']
        # The checks navi's camera.mount_topic() applies before using a mount.
        self.assertEqual(vendor['clock_reference']['clock_id'], 'host_realtime')
        self.assertEqual(vendor['clock_reference']['timestamp_basis'], 'host_realtime')
        self.assertEqual(vendor['clock_reference']['domain_id'], 'robot_a')
        self.assertEqual(vendor['timestamp_semantics'], 'source_capture_mapped')
        self.assertEqual((mount['schema'], mount['mode'], mount['length_unit']),
                         ('motus.camera_mount/1', 'dynamic', 'm'))
        self.assertEqual((mount['parent_frame'], mount['origin'], mount['transform_direction']),
                         ('base_link', 'ground_projected', 'body_from_camera'))
        self.assertEqual(mount['child_frame'], vendor['frame_id'])
        self.assertEqual(mount['topic'], decl['topic'] + '/body_mount')
        for key in ('epoch', 'version'):
            self.assertTrue(isinstance(mount[key], str) and mount[key])
        self.assertTrue(isinstance(vendor['clock_id'], str) and vendor['clock_id'])
        self.assertIs(mount['accuracy_validated'], False)
        self.assertEqual(result['realsense_mount'], {'configured': True, 'measured_on': '2026-12-18',
                                                     'error': None})
        plugin.dispatch('start', {'instance_id': 'card-a'})
        session = plugin._sessions['test-a']
        self.assertEqual((session.mount['epoch'], session.network_iface), (mount['epoch'], 'eth0'))
        counts = {'available': 4, 'unavailable': 1, 'last_reason': 'stale'}
        with mock.patch.object(session, 'info', return_value={'body_mount': counts}):
            info = plugin.dispatch('info', {'instance_id': 'card-a'})
        self.assertEqual(info['body_mount'], counts)

    def test_infrared_and_color_never_carry_a_mount(self):
        plugin = ext.ExtCameraPlugin({'realsense_mount': MOUNT}, 'robot_a', None)
        for channel in ('infrared', 'rgb'):
            plugin.dispatch('config', {'instance_id': 'card-a', 'channel': channel})
            decl = plugin.dispatch('info', {'instance_id': 'card-a'})['camera_info'][0]
            self.assertNotIn('body_mount', decl['vendor'])

    def test_malformed_mount_is_reported_and_treated_as_unmeasured(self):
        plugin = ext.ExtCameraPlugin({'realsense_mount': {**MOUNT, 'measured_on': ''}}, 'robot_a', None)
        decl, result = self.depth(plugin)
        self.assertNotIn('body_mount', decl['vendor'])
        self.assertFalse(result['realsense_mount']['configured'])
        self.assertIn('measured_on', result['realsense_mount']['error'])

    def mounted_plugin(self, devices, serials):
        ext._enumerate_ext_cameras.return_value = devices
        ext._usb_serial.side_effect = lambda path: serials.get(path, '')
        return ext.ExtCameraPlugin({'realsense_mount': MOUNT}, 'robot_a', None)

    def test_two_realsense_cameras_at_construction_disable_mount_but_still_start(self):
        devices = [
            {**self.devices[0], 'path': '/dev/video4', 'usb_path': 'usb-a'},
            {**self.devices[0], 'path': '/dev/video10', 'usb_path': 'usb-b'},
        ]
        with self.assertLogs(ext.log, level='WARNING') as logs:
            plugin = self.mounted_plugin(devices, {'usb-a': 'serial-a', 'usb-b': 'serial-b'})
        self.assertEqual(sum('several RealSense cameras' in entry for entry in logs.output), 1)
        self.assertFalse(any('Experimental body_mount' in entry for entry in logs.output))
        self.assertFalse(any(serial in entry for entry in logs.output for serial in ('serial-a', 'serial-b')))
        for instance_id, path in (('card-a', '/dev/video4'), ('card-b', '/dev/video10')):
            plugin.dispatch('start', {'instance_id': instance_id, 'device_path': path, 'channel': 'depth'})
            decl = plugin.dispatch('info', {'instance_id': instance_id})['camera_info'][0]
            self.assertNotIn('body_mount', decl['vendor'])
            self.assertNotIn('timestamp_semantics', decl['vendor'])
            self.assertIsNone(plugin._sessions[plugin._instance_configs[instance_id]['realsense_usb_path']].mount)
            self.assertEqual(plugin._nodes[instance_id].session.info(instance_id, 'depth')['state'], 'running')
        result = plugin.dispatch('info', {'instance_id': 'card-a'})
        self.assertFalse(result['realsense_mount']['configured'])
        self.assertIn('several RealSense cameras', result['realsense_mount']['error'])

    def test_second_realsense_seen_before_failed_validation_drops_existing_session_mount(self):
        first = {**self.devices[0], 'usb_path': 'usb-a'}
        second = {**self.devices[0], 'path': '/dev/video10', 'usb_path': 'usb-b'}
        plugin = self.mounted_plugin([first], {'usb-a': 'serial-a', 'usb-b': 'serial-b'})
        plugin.dispatch('start', {'instance_id': 'card-a', 'device_path': first['path'], 'channel': 'depth'})
        session = plugin._sessions['usb-a']
        ext._enumerate_ext_cameras.return_value = [first, second]
        with self.assertRaisesRegex(ValueError, 'unavailable'):
            plugin.dispatch('config', {'instance_id': 'card-b', 'device_path': '/dev/missing', 'channel': 'depth'})
        self.assertEqual(session.drop_calls, 1)
        decl = plugin.dispatch('info', {'instance_id': 'card-a'})['camera_info'][0]
        self.assertNotIn('body_mount', decl['vendor'])
        self.assertNotIn('timestamp_semantics', decl['vendor'])

    def test_drop_mount_runs_outside_the_lock_so_other_instances_stay_responsive(self):
        first = {**self.devices[0], 'usb_path': 'usb-a'}
        second = {**self.devices[0], 'path': '/dev/video10', 'usb_path': 'usb-b'}
        webcam = self.devices[1]
        plugin = self.mounted_plugin([first, webcam], {'usb-a': 'serial-a', 'usb-b': 'serial-b'})
        plugin.dispatch('start', {'instance_id': 'card-a', 'device_path': first['path'], 'channel': 'depth'})
        plugin.dispatch('start', {'instance_id': 'card-b', 'device_path': webcam['path'], 'channel': 'rgb'})
        session = plugin._sessions['usb-a']
        seen = []
        original_drop = session.drop_mount

        def slow_drop():
            done = threading.Event()
            worker = threading.Thread(target=lambda: (
                seen.append(plugin.dispatch('info', {'instance_id': 'card-b'})), done.set()))
            worker.start()
            self.assertTrue(done.wait(2), 'info blocked while dropping mount')
            original_drop()

        session.drop_mount = slow_drop
        ext._enumerate_ext_cameras.return_value = [first, second, webcam]
        plugin.dispatch('config', {'instance_id': 'card-a', 'device_path': first['path'], 'channel': 'depth'})
        self.assertEqual(session.drop_calls, 1)
        self.assertEqual(seen[0]['state'], 'running')

    def test_mount_stays_disabled_after_second_camera_disappears(self):
        first = {**self.devices[0], 'usb_path': 'usb-a'}
        second = {**self.devices[0], 'path': '/dev/video10', 'usb_path': 'usb-b'}
        plugin = self.mounted_plugin([first], {'usb-a': 'serial-a', 'usb-b': 'serial-b'})
        ext._enumerate_ext_cameras.return_value = [first, second]
        plugin.dispatch('config', {'instance_id': 'card-a', 'device_path': first['path'], 'channel': 'depth'})
        self.assertIsNone(plugin._mount)
        ext._enumerate_ext_cameras.return_value = [first]
        plugin.dispatch('config', {'instance_id': 'card-a', 'device_path': first['path'], 'channel': 'depth'})
        self.assertIsNone(plugin._mount)
        self.assertFalse(plugin.dispatch('info', {'instance_id': 'card-a'})['realsense_mount']['configured'])

    def test_same_serial_nodes_do_not_disable_mount(self):
        same_camera = [
            {**self.devices[0], 'path': '/dev/video4', 'usb_path': 'usb-a'},
            {**self.devices[0], 'path': '/dev/video5', 'usb_path': 'usb-b'},
        ]
        plugin = self.mounted_plugin(same_camera, {'usb-a': 'serial-a', 'usb-b': 'serial-a'})
        plugin.dispatch('config', {'instance_id': 'card-a', 'device_path': '/dev/video4', 'channel': 'depth'})
        result = plugin.dispatch('info', {'instance_id': 'card-a'})
        self.assertTrue(result['realsense_mount']['configured'])
        self.assertIsNone(result['realsense_mount']['error'])

    def test_one_realsense_and_an_ordinary_webcam_do_not_disable_mount(self):
        plugin = self.mounted_plugin(self.devices, {'test-a': 'serial-a'})
        plugin.dispatch('config', {'instance_id': 'card-a', 'device_path': '/dev/video4', 'channel': 'depth'})
        result = plugin.dispatch('info', {'instance_id': 'card-a'})
        self.assertTrue(result['realsense_mount']['configured'])
        self.assertIsNone(result['realsense_mount']['error'])

    def test_two_unreadable_serials_count_by_usb_path(self):
        devices = [
            {**self.devices[0], 'path': '/dev/video4', 'usb_path': 'usb-a'},
            {**self.devices[0], 'path': '/dev/video10', 'usb_path': 'usb-b'},
        ]
        plugin = self.mounted_plugin(devices, {})
        self.assertEqual(plugin._seen_realsense, {'usb-a', 'usb-b'})
        plugin.dispatch('config', {'instance_id': 'card-a', 'device_path': '/dev/video4', 'channel': 'depth'})
        self.assertFalse(plugin.dispatch('info', {'instance_id': 'card-a'})['realsense_mount']['configured'])


if __name__ == '__main__':
    unittest.main()
