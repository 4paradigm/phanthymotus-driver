"""Depth-card tests use a fake capture session, fake ROS transport and fake SDK objects."""
import os
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zlib

import numpy as np

from agilex.piper.camera_depth import (PiperCameraDepth, depth_settings, encode_depth, intrinsics,
                                       select_device)


K = [600., 0, 320., 0, 601., 240., 0, 0, 1]


class Transport:
    def __init__(self):
        self.messages = []
        self.closed = 0
    def publish(self, payload, stamp):
        self.messages.append((payload, stamp))
    def close(self):
        self.closed += 1


class Session:
    def __init__(self, settings, *, error=None):
        self.settings = settings
        self.error = error
        self.sequence = 0
        self.next_frame = 0
    def read(self):
        if self.error:
            return None, self.error
        if time.monotonic() >= self.next_frame:
            self.sequence += 1
            self.next_frame = time.monotonic() + .05
        return dict(sequence=self.sequence, timestamp=time.time(), width=640, height=480, capture_fps=15.,
                    payload=b'depth-' + str(self.sequence).encode(),
                    metadata=dict(usb_serial='USB-TEST', sdk_serial='SDK-TEST',
                                  depth=dict(K=K, D=[0.] * 5, distortion_model='pinhole',
                                             vendor={'realsense_distortion_model': 'none'}))), None
    def close(self):
        return True
    def dispose(self):
        pass


class DepthCardTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.runtime = SimpleNamespace(config={'camera': {'warmup_seconds': 0}}, topic='/agilex/piper/rgb',
                                       data_dir=Path(self.tmp.name), camera_enabled=True)
        self.transports, self.sessions = [], []
        env = patch.dict(os.environ, {'PIPER_DEPTH_ENABLED': '1'})
        env.start()
        self.addCleanup(env.stop)

    def make(self, factory=Session):
        def publisher(*args):
            transport = Transport(); self.transports.append(transport); return transport
        def session(settings):
            value = factory(settings); self.sessions.append(value); return value
        plugin = PiperCameraDepth(self.runtime, object(), publisher_factory=publisher, session_factory=session)
        plugin.RETRY_SECONDS = .03
        self.addCleanup(plugin.stop)
        return plugin

    def wait(self, condition, timeout=2):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                self.fail('timed out waiting for depth test condition')
            time.sleep(.01)

    def test_sensor_card_publishes_depth_on_its_own_topic(self):
        plugin = self.make()
        definition = plugin.get_tools()[0]
        self.assertEqual((definition['name'], definition['type'], definition['title']),
                         ('piper_camera_depth', 'sensor', 'Depth camera'))
        self.assertEqual(definition['topic_out'], [{'topic': '/agilex/piper/camera/depth', 'format': 'image/depth-zlib'}])
        self.assertEqual(plugin.dispatch('piper_camera_depth', {'action': 'start'})['state'], 'starting')
        self.wait(lambda: len(self.transports[0].messages) >= 2)
        self.assertTrue(all(payload.startswith(b'depth-') for payload, _ in self.transports[0].messages))

    def test_factory_metadata_travels_on_depth_port(self):
        from agilex.piper.camera_depth import calibration_metadata
        sdk = DepthCalibrationTests()
        plugin = self.make()
        with patch('agilex.piper.camera_depth.usb_serial_from_sysfs', return_value='USB-A'):
            plugin._metadata = calibration_metadata(sdk.device(), sdk.rs(), sdk.profile(2))
        port, = plugin.info()['camera_info']
        self.assertEqual(port['K'], K)
        self.assertEqual(port['topic'], '/agilex/piper/camera/depth')
        self.assertEqual((port['vendor']['serial'], port['vendor']['sdk_serial']), ('USB-A', 'SDK-123'))
        pair = port['vendor']['realsense_rgbd']
        self.assertEqual(set(pair), {'color', 'depth_to_color'})
        for absent in ('serial', 'depth', 'depth_scale_m'):
            self.assertNotIn(absent, pair)
        self.assertEqual(port['vendor']['realsense_distortion_model'], 'none')
        self.assertEqual(pair['depth_to_color']['translation'], [.015, 0., 0.])
        self.assertEqual(pair['depth_to_color']['rotation_order'], 'column-major')
        self.assertEqual(pair['depth_to_color']['translation_unit'], 'm')
        pair['color']['K'].clear()
        self.assertEqual(plugin._metadata['color']['K'], K)

    def test_depth_identity_survives_unmatched_color_resolution(self):
        from agilex.piper.camera_depth import calibration_metadata
        sdk = DepthCalibrationTests()
        plugin = self.make()
        with patch('agilex.piper.camera_depth.usb_serial_from_sysfs', return_value='USB-A'):
            plugin._metadata = calibration_metadata(sdk.device(), sdk.rs(), sdk.profile(2), (320, 240))
        port, = plugin.info()['camera_info']
        self.assertEqual(port['vendor']['serial'], 'USB-A')
        self.assertEqual(port['K'], K)
        self.assertNotIn('realsense_rgbd', port['vendor'])

    def test_missing_usb_identity_is_null_and_never_uses_the_sdk_serial(self):
        from agilex.piper.camera_depth import calibration_metadata
        sdk = DepthCalibrationTests()
        plugin = self.make()
        plugin._metadata = calibration_metadata(sdk.device(physical_port=None), sdk.rs(), sdk.profile(2))
        port, = plugin.info()['camera_info']
        self.assertIsNone(port['vendor']['serial'])
        self.assertEqual(port['vendor']['sdk_serial'], 'SDK-123')
        self.assertNotEqual(port['vendor']['serial'], port['vendor']['sdk_serial'])

    def test_camera_consent_and_depth_override_are_both_required(self):
        for camera_enabled, depth_enabled in ((False, '1'), (True, '0')):
            with self.subTest(camera=camera_enabled, depth=depth_enabled), \
                    patch.dict(os.environ, {'PIPER_DEPTH_ENABLED': depth_enabled}):
                self.runtime.camera_enabled = camera_enabled
                self.assertEqual(self.make().dispatch('piper_camera_depth', {'action': 'start'})['state'], 'disabled')
        self.assertEqual(self.sessions, [])

    def test_camera_info_is_per_model_and_carries_intrinsics_once_streaming(self):
        plugin = self.make()
        before = plugin.info()['camera_info'][0]
        self.assertEqual((before['id'], before['K'], before['source']), ('intel/realsense/depth', None, 'unknown'))
        plugin.start()
        self.wait(lambda: plugin.info()['state'] == 'running')
        info = plugin.info()['camera_info'][0]
        self.assertEqual((info['id'], info['topic'], info['format']),
                         ('intel/realsense/depth', '/agilex/piper/camera/depth', 'image/depth-zlib'))
        self.assertEqual((info['K'], info['source'], info['width'], info['height']), (K, 'derived-from-K', 640, 480))
        self.assertEqual((info['vendor']['serial'], info['vendor']['sdk_serial']), ('USB-TEST', 'SDK-TEST'))
        self.assertNotIn('realsense_rgbd', info['vendor'])

    def test_outage_publishes_no_fake_depth_frame_and_retries(self):
        plugin = self.make(lambda settings: Session(settings, error='RealSense unplugged'))
        plugin.start()
        self.wait(lambda: len(self.sessions) >= 2)
        self.assertEqual(plugin.info()['state'], 'offline')
        self.assertEqual(self.transports[0].messages, [])

    def test_default_transport_uses_depth_encoding_and_frame(self):
        plugin = PiperCameraDepth(self.runtime, object())
        self.assertEqual(plugin.publisher_factory.keywords,
                         {'encoding': '16UC1; compressedDepth zlib', 'frame_id': 'piper_camera_depth_optical_frame'})


class DepthEncodingTests(unittest.TestCase):
    def test_millimetre_frames_are_compressed_little_endian(self):
        frame = np.arange(640 * 480, dtype=np.uint16).reshape(480, 640)
        decoded = np.frombuffer(zlib.decompress(encode_depth(frame, .001)), '<u2').reshape(480, 640)
        np.testing.assert_array_equal(decoded, frame)

    def test_other_scales_convert_to_millimetres_and_out_of_range_is_invalid(self):
        frame = np.zeros((480, 640), np.uint16)
        frame[0, :3] = (1000, 65535, 1)
        decoded = np.frombuffer(zlib.decompress(encode_depth(frame, .0001)), '<u2')
        self.assertEqual(decoded[:3].tolist(), [100, 6554, 0])
        frame[0, 0] = 40000
        decoded = np.frombuffer(zlib.decompress(encode_depth(frame, .002)), '<u2')
        self.assertEqual(decoded[0], 0)

    def test_wrong_frames_and_scales_are_rejected(self):
        for frame, scale in ((np.zeros((480, 640), np.uint8), .001), (np.zeros((240, 320), np.uint16), .001),
                             (np.zeros((480, 640), np.uint16), 0), (np.zeros((480, 640), np.uint16), float('nan'))):
            with self.subTest(shape=frame.shape, dtype=frame.dtype, scale=scale), self.assertRaises(ValueError):
                encode_depth(frame, scale)


class DepthDeviceTests(unittest.TestCase):
    def test_serial_setting_is_validated_and_depth_is_off_without_the_override(self):
        with patch.dict(os.environ, {}, clear=True):
            settings = depth_settings({'camera': {'depth': {'serial': '123456789012'}}})
        self.assertEqual((settings['serial'], settings['enabled'], settings['width'], settings['height']),
                         ('123456789012', False, 640, 480))
        for serial in (12, '../dev', 'a' * 33):
            with self.subTest(serial=serial), self.assertRaises(ValueError):
                depth_settings({'camera': {'depth': {'serial': serial}}})

    def test_device_is_the_only_realsense_or_the_configured_serial(self):
        class Device:
            def __init__(self, serial):
                self.serial = serial
            def supports(self, field):
                return True
            def get_info(self, field):
                return self.serial
        def sdk(*serials):
            context = SimpleNamespace(query_devices=lambda: [Device(s) for s in serials])
            return SimpleNamespace(context=lambda: context, camera_info=SimpleNamespace(serial_number='serial'))
        self.assertEqual(select_device(sdk('A1'), '').serial, 'A1')
        self.assertEqual(select_device(sdk('A1', 'B2'), 'B2').serial, 'B2')
        for rs, serial in ((sdk(), ''), (sdk('A1', 'B2'), ''), (sdk('A1'), 'B2')):
            with self.subTest(serial=serial), self.assertRaisesRegex(RuntimeError, 'camera.depth.serial'):
                select_device(rs, serial)

    def test_intrinsics_come_from_the_opened_profile(self):
        def profile(**values):
            intr = SimpleNamespace(fx=600., fy=601., ppx=320., ppy=240., coeffs=[0.] * 5, model='distortion.none')
            intr.__dict__.update(values)
            return SimpleNamespace(get_intrinsics=lambda: intr)
        self.assertEqual(intrinsics(profile()), dict(K=K, D=[0.] * 5, distortion_model='pinhole',
                                                     vendor={'realsense_distortion_model': 'none'}))
        self.assertEqual(intrinsics(profile(model='distortion.brown_conrady'))['distortion_model'], 'unknown')
        for bad in ({'fx': 0}, {'ppx': float('nan')}):
            with self.subTest(**bad), self.assertRaises(ValueError):
                intrinsics(profile(**bad))


class DepthCalibrationTests(unittest.TestCase):
    def rs(self):
        return SimpleNamespace(
            stream=SimpleNamespace(color=1, depth=2),
            format=SimpleNamespace(yuyv=10, rgb8=11, bgr8=12),
            camera_info=SimpleNamespace(serial_number='serial_number', physical_port='physical_port'))

    def profile(self, kind=1, rotation=None, translation=None):
        intr = SimpleNamespace(fx=600., fy=601., ppx=320., ppy=240., coeffs=[0.] * 5,
                               model='distortion.none')
        extr = SimpleNamespace(rotation=rotation or np.eye(3).reshape(9, order='F').tolist(),
                               translation=translation or [.015, 0., 0.])
        result = SimpleNamespace(
            as_video_stream_profile=lambda: result,
            stream_type=lambda: kind, format=lambda: 10, fps=lambda: 30,
            width=lambda: 640, height=lambda: 480,
            get_intrinsics=lambda: intr, get_extrinsics_to=lambda _: extr)
        return result

    def device(self, *videos, physical_port='/sys/devices/usb1/1-2/video4linux/video0'):
        # SDK base profiles expose dimensions only after conversion to video.
        def base(video):
            return SimpleNamespace(stream_type=video.stream_type, format=video.format,
                                   fps=video.fps, as_video_stream_profile=lambda: video)
        profiles = [base(video) for video in (videos or [self.profile()])]
        sensor = SimpleNamespace(get_stream_profiles=lambda: profiles)
        info = {'serial_number': 'SDK-123'}
        if physical_port is not None:
            info['physical_port'] = physical_port
        return SimpleNamespace(first_color_sensor=lambda: sensor,
                               supports=lambda field: field in info, get_info=lambda field: info[field])

    def test_usb_serial_is_resolved_from_physical_port(self):
        from agilex.piper.camera_depth import calibration_metadata
        with patch('agilex.piper.camera_depth.usb_serial_from_sysfs', return_value='USB-123') as resolve:
            metadata = calibration_metadata(self.device(), self.rs(), self.profile(2))
        resolve.assert_called_once_with('/sys/devices/usb1/1-2/video4linux/video0')
        self.assertEqual((metadata['usb_serial'], metadata['sdk_serial']), ('USB-123', 'SDK-123'))

    def test_missing_physical_port_leaves_usb_serial_unresolved(self):
        from agilex.piper.camera_depth import calibration_metadata
        with patch('agilex.piper.camera_depth.usb_serial_from_sysfs') as resolve:
            metadata = calibration_metadata(self.device(physical_port=None), self.rs(), self.profile(2))
        resolve.assert_not_called()
        self.assertIsNone(metadata['usb_serial'])
        self.assertEqual(metadata['sdk_serial'], 'SDK-123')

    def test_factory_color_alignment_is_published(self):
        from agilex.piper.camera_depth import calibration_metadata
        metadata = calibration_metadata(self.device(), self.rs(), self.profile(2))
        self.assertIsNone(metadata['usb_serial'])
        self.assertEqual(metadata['sdk_serial'], 'SDK-123')
        self.assertEqual(metadata['color']['width'], 640)
        self.assertEqual(metadata['depth']['K'], K)
        self.assertEqual(metadata['depth_to_color']['translation'], [.015, 0., 0.])

    def test_calibration_matches_live_size_without_resizing_depth(self):
        from agilex.piper.camera_depth import calibration_metadata
        settings = depth_settings({'camera': {'live': {'width': 1280, 'height': 720}}})
        hd = self.profile()
        hd.width, hd.height = lambda: 1280, lambda: 720
        hd.get_intrinsics().fx = 950.
        data = calibration_metadata(self.device(self.profile(), hd), self.rs(), self.profile(2),
                                    settings['color_size'])
        self.assertEqual((data['color']['width'], data['color']['height']), (1280, 720))
        self.assertEqual(data['color']['K'][0], 950.)
        self.assertEqual((data['depth']['width'], data['depth']['height']), (640, 480))

    def test_missing_color_sensor_keeps_depth_only(self):
        from agilex.piper.camera_depth import calibration_metadata
        device = self.device()
        device.first_color_sensor = lambda: (_ for _ in ()).throw(RuntimeError('no color'))
        metadata = calibration_metadata(device, self.rs(), self.profile(2))
        self.assertNotIn('color', metadata)
        self.assertNotIn('depth_to_color', metadata)

    def test_invalid_extrinsics_are_rejected(self):
        from agilex.piper.camera_depth import depth_to_color
        with self.assertRaises(ValueError):
            depth_to_color(self.profile(2, rotation=np.diag([-1, 1, 1]).flatten().tolist()), self.profile(1))
        with self.assertRaises(ValueError):
            depth_to_color(self.profile(2, translation=[0., 0., 2.]), self.profile(1))
        with self.assertRaises(ValueError):
            depth_to_color(self.profile(2, rotation=[0.] * 9), self.profile(1))


if __name__ == '__main__':
    unittest.main()
