"""Camera discovery regression tests using V4L2 output from the Go2 host."""
import sys
from contextlib import nullcontext
import threading
import types
import unittest
import numpy as np  # Load before patching sys.modules so NumPy is not reimported.
from pathlib import Path
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
for _path in (ROOT, ROOT / 'unitree/go2'):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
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
    def __init__(self, namespace, usb_path):
        self.usb_path = usb_path
        self.routes = {}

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
        # navi goes BLIND on registration_to_color 'unknown'; the ids guard instead.
        self.assertNotIn('registration_to_color', depth['vendor'])
        self.assertEqual(depth['vendor']['frame_id'], 'robot_a_depth_optical')
        self.assertEqual(depth['pipeline'], ['unitree/go2/ext_camera', 'native_depth'])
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

    def test_color_size_without_factory_entry_is_unknown(self):
        self.plugin.dispatch('start', {'instance_id': 'card-a', 'resolution': '640x480'})
        decl, _ = self.declaration()
        self.assertEqual((decl['K'], decl['source']), (None, 'unknown'))

    def test_probe_failure_is_reported_retried_and_does_not_stop_streaming(self):
        self.probe.side_effect = [RuntimeError('probe timed out'), INTRINSICS]
        result = self.plugin.dispatch('start', {'instance_id': 'card-a', 'channel': 'depth'})
        self.assertEqual(result['state'], 'running')
        self.assertIn('probe timed out', result['camera_info_error'])
        self.assertEqual(result['camera_info'][0]['source'], 'unknown')
        self.plugin.dispatch('start', {'instance_id': 'card-a'})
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


if __name__ == '__main__':
    unittest.main()
