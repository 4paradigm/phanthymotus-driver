"""Synthetic rectified RGB-D fixture, not a calibration for hardware."""
import json
import math
import sys
import unittest
import zlib
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import mock_open, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pick_place.geometry import align_depth, load_config, plan_transfer, validate_args


OBS_Q = [.026899, .2612, -.02709991, -1.5477003, .265, .0180999, -.0614999,
         .008999, -.269, .02069998, -1.5567001, -.254, -.02309972, .06469989]


def profile():
    def camera():
        return dict(width=640, height=480, distortion_model='plumb_bob', D=[0] * 5,
                    K=[500, 0, 320, 0, 500, 240, 0, 0, 1])

    return dict(arm='left', accid='DACH_TRON2A_TEST', firmware='test-fw', camera_serial='test-camera',
                accepted_for_robot_motion=True, T_tcp_from_color=np.eye(4).tolist(),
                rgb_intrinsics=camera(), depth_intrinsics=camera(), depth_scale_m=.001,
                depth_to_color=dict(rotation=np.eye(3).tolist(), translation=[0, 0, 0]),
                observation_q=list(OBS_Q), table_z_m=-.03, table_z_min_m=-.02, grasp_offset_m=-.015,
                approach_m=.06, lift_m=.09, open_mm=65, close_mm=5, speed=10, force=15)


def bridge_meta(cfg):
    depth = cfg['depth_intrinsics']
    extr = cfg['depth_to_color']
    flat = np.asarray(extr['rotation']).T.flatten().tolist()
    return dict(cam_id=1, rs_name='left', serial_number=cfg['camera_serial'],
                depth_frame_id='left_depth_optical_frame', rgb_frame_id='tron2_left_wrist_camera',
                depth_scale_m=.001, depth_unit='mm', depth_aligned_to_rgb=False,
                invalid_depth_values=[0, 65535],
                rgb_intrinsics=dict(cfg['rgb_intrinsics'], frame_id='left_color_optical_frame'),
                depth_intrinsics=dict(depth, frame_id='left_depth_optical_frame', native_width=640,
                                      native_height=480, native_K=depth['K'], resize_interpolation='none'),
                depth_to_color=dict(rotation_flat=flat, rotation=np.reshape(flat, (3, 3)).tolist(),
                                    translation=extr['translation']))


def observation():
    grid = np.full((480, 640), .35)
    grid[220:261, 300:341] = .30
    return dict(tcp=[.42, .26, .32, 1., 0., 0., 0.], right_tcp=[.42, -.26, .32, 1., 0., 0., 0.],
                q=list(OBS_Q), rgb_size=(640, 480), aligned_depth=grid)


BY = dict(start_point_x=0, start_point_y=0, delta_x=40, delta_y=0)


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.cfg = profile()
        self.obs = observation()
        self.reader = SimpleNamespace(
            serial=self.cfg['accid'], configuration={'mode': 'upper_limb'},
            sample=lambda name: dict(available=True, data={'sw_version': 'test-fw'}))

    def load(self, meta=None):
        with patch.object(Path, 'open', mock_open(read_data=json.dumps(self.cfg).encode())):
            return load_config(self.reader, meta)

    def test_profile_must_be_verified_and_bound(self):
        self.assertEqual(self.load()['calibration_source'], 'local')
        for key, value in [('arm', 'right'), ('accepted_for_robot_motion', 1), ('accid', 'other'),
                           ('firmware', ''), ('speed', True), ('force', 101), ('observation_q', [4] * 14),
                           ('table_z_min_m', -.05), ('grasp_offset_m', -.07),
                           ('close_mm', 63), ('approach_m', math.nan),
                           ('depth_scale_m', 1), ('T_tcp_from_color', np.diag([1, -1, 1, 1]).tolist())]:
            with self.subTest(field=key), patch.dict(self.cfg, {key: value}), self.assertRaises(ValueError):
                self.load()
        with patch.object(Path, 'open', side_effect=OSError('private path')), self.assertRaises(ValueError) as e:
            load_config(self.reader)
        self.assertNotIn('private path', str(e.exception))
        self.reader.sample = lambda _: {'available': False}
        with self.assertRaises(ValueError):
            self.load()

    def test_bridge_all_or_nothing(self):
        meta = bridge_meta(self.cfg)
        loaded = self.load(meta)
        self.assertEqual(loaded['calibration_source'], 'bridge')
        self.assertEqual(json.loads(json.dumps(loaded)), loaded)
        for field, value in [('serial_number', 'other'), ('cam_id', True), ('rs_name', 'right'),
                             ('depth_unit', 'm'), ('depth_scale_m', .01), ('rgb_intrinsics', None),
                             ('depth_aligned_to_rgb', True), ('depth_to_color', {})]:
            with self.subTest(field=field), patch.dict(meta, {field: value}), self.assertRaises(ValueError):
                self.load(meta)
        meta.update(rgb_intrinsics=None, depth_intrinsics=None, depth_to_color=None)
        self.assertEqual(self.load(meta)['calibration_source'], 'local')
        del meta['depth_intrinsics']
        with self.assertRaises(ValueError):
            self.load(meta)

    def test_refuse_unverified_optics_and_wrong_distortion(self):
        meta = bridge_meta(self.cfg)
        for field, value in [('K', [True] * 9), ('D', [0, .1, 0, 0, 0]), ('D', []),
                             ('distortion_model', 'equidistant'), ('frame_id', 'other'), ('width', 848)]:
            with self.subTest(field=field), patch.dict(meta['rgb_intrinsics'], {field: value}), \
                    self.assertRaises(ValueError):
                self.load(meta)
        meta['depth_to_color']['rotation_flat'][2] = 1
        with self.assertRaises(ValueError):
            self.load(meta)

    def test_resized_depth_uses_native_pixels_and_column_major_rotation(self):
        native = [500, 0, 424, 0, 500, 240, 0, 0, 1]
        self.cfg['rgb_intrinsics'].update(width=848, K=native)
        self.cfg['depth_intrinsics']['K'][0] = round(500 * 640 / 848, 6)
        self.cfg['depth_to_color']['rotation'] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
        meta = bridge_meta(self.cfg)
        meta['depth_intrinsics'].update(native_width=848, native_K=native,
                                       resize_interpolation='INTER_NEAREST')
        cfg = self.load(meta)
        image = np.zeros((480, 640), dtype='<u2')
        image[240, 322] = 500  # native u=floor(322*848/640)=426, +2px becomes +2px in v
        result = align_depth(zlib.compress(image.tobytes()), (848, 480), cfg)
        self.assertEqual(result.shape, (480, 848))
        self.assertEqual(result[242, 424], .5)
        meta['depth_intrinsics']['native_width'] = 840
        with self.assertRaises(ValueError):
            self.load(meta)

    def test_z_buffer_and_payload_validation(self):
        image = np.zeros((480, 640), dtype='<u2')
        image[240, 320:323] = [350, 500, 65535]
        self.cfg['rgb_intrinsics']['K'][0] = 200
        self.cfg['depth_to_color']['translation'][2] = .01
        raw = image.tobytes()
        packet = zlib.compress(raw)
        aligned = align_depth(packet, (640, 480), self.cfg)
        self.assertAlmostEqual(aligned[240, 320], .36)
        self.assertEqual(np.count_nonzero(aligned), 1)
        for data in (packet[:-1], packet + b'x', b'bad', zlib.compress(raw * 2), zlib.compress(bytes(len(raw)))):
            with self.assertRaises(ValueError):
                align_depth(data, (640, 480), self.cfg)
        with self.assertRaises(ValueError):
            align_depth(packet, (848, 480), self.cfg)

    def test_transfer_order_and_image_axes(self):
        # Color right maps to base -Y; color down maps to base -X.
        self.cfg['T_tcp_from_color'][:3] = [[0, -1, 0, .01], [1, 0, 0, .02], [0, 0, 1, 0]]
        steps = plan_transfer('grab_by', dict(BY, delta_y=30, rotation_deg=90), self.obs, self.cfg)
        self.assertEqual([s for s, _ in steps], ['above_pick', 'approach', 'descend', 'close', 'lift',
                                                 'rotate', 'above_place', 'place', 'open', 'retreat',
                                                 'unrotate', 'return_raise', 'return'])
        goals = dict(steps)
        np.testing.assert_allclose(goals['descend'][:3], [.43, .24, .005])
        np.testing.assert_allclose(goals['place'][:3], [.40, .20, .005])
        np.testing.assert_allclose(goals['rotate'][3:], [2**-.5, -2**-.5, 0, 0])
        np.testing.assert_allclose(goals['return'], self.obs['tcp'])
        self.assertEqual([p for s, p in steps if isinstance(p, str)], ['close', 'open'])

    def test_absolute_target_edge_and_rotation_only(self):
        args = dict(start_point_x=0, start_point_y=0, target_point_x=1, target_point_y=1)
        steps = dict(plan_transfer('grab_to', args, self.obs, self.cfg))
        np.testing.assert_allclose(steps['place'][:2], [.42 + 319*.35/500, .26 - 239*.35/500])
        for angle in (-180, 180):
            steps = dict(plan_transfer('grab_by', dict(BY, delta_x=0, rotation_deg=angle), self.obs, self.cfg))
            self.assertEqual(steps['place'][:3], steps['descend'][:3])
            self.assertAlmostEqual(steps['rotate_half'][4], -math.copysign(2**-.5, angle))

    def test_reject_unsafe_input_and_depth(self):
        for bad in (dict(start_point_y=False), dict(start_point_x=1.01), dict(delta_x=0),
                    dict(delta_y=math.inf), dict(rotation_deg='1'), dict(rotation_deg=181)):
            with self.assertRaises(ValueError):
                validate_args('grab_by', dict(BY, **bad))
        for pixel, value in [((240, 320), 0), ((241, 321), .5), ((240, 377), .28), ((239, 319), math.nan)]:
            obs = observation()
            obs['aligned_depth'][pixel] = value
            with self.assertRaises(ValueError):
                plan_transfer('grab_by', BY, obs, self.cfg)

    def test_preflight_entire_path_not_just_pick(self):
        self.obs['right_tcp'] = [.52, .10, .095, 1., 0., 0., 0.]
        # Endpoints clear the peer TCP by >18cm; midpoint of the carry does not.
        with self.assertRaisesRegex(ValueError, 'right TCP'):
            plan_transfer('grab_by', dict(BY, delta_x=200), self.obs, self.cfg)
        for cfg in (dict(self.cfg, grasp_offset_m=-.06), dict(self.cfg, table_z_min_m=.01)):
            with self.assertRaises(ValueError):
                plan_transfer('grab_by', BY, observation(), cfg)
        self.obs = observation()
        self.obs['tcp'][0] = .71
        with self.assertRaisesRegex(ValueError, 'MoveP'):
            plan_transfer('grab_by', BY, self.obs, self.cfg)
