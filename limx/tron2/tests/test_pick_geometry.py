"""Synthetic RGB-D fixture, not a calibration for hardware."""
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
from pick_place.geometry import _surface, align_depth, configured_arm, load_config, plan_press, plan_transfer, validate_args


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
    arm = cfg['arm']
    return dict(cam_id=1 if arm == 'left' else 2, rs_name=arm, serial_number=cfg['camera_serial'],
                depth_frame_id=f'{arm}_depth_optical_frame', rgb_frame_id=f'tron2_{arm}_wrist_camera',
                depth_scale_m=.001, depth_unit='mm', depth_aligned_to_rgb=False,
                invalid_depth_values=[0, 65535],
                rgb_intrinsics=dict(cfg['rgb_intrinsics'], frame_id=f'{arm}_color_optical_frame'),
                depth_intrinsics=dict(depth, frame_id=f'{arm}_depth_optical_frame', native_width=640,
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
        for key, value in [('arm', 'both'), ('accepted_for_robot_motion', 1), ('accid', 'other'),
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

    def test_discovery_requires_unambiguous_arm_but_never_caches(self):
        for raw, side in [(b'{"arm":"right"}', 'right'), (b'{"arm":"both"}', 'left'),
                          (b'{"arm":"left","arm":"right"}', 'left'), (b'[]', 'left'),
                          (b'{"arm":"right"}' + b' ' * 32768, 'left')]:
            with patch.object(Path, 'open', mock_open(read_data=raw)):
                self.assertEqual(configured_arm(), side)
        with patch.object(Path, 'open', side_effect=OSError):
            self.assertEqual(configured_arm(), 'left')

    def test_bind_only_the_configured_wrist(self):
        calls = []
        self.cfg['arm'] = 'both'
        with self.assertRaises(ValueError):
            self.load(calls.append)
        self.assertEqual(calls, [])
        for arm, other in [('right', 'left'), ('left', 'right')]:
            self.cfg['arm'] = arm
            meta = bridge_meta(self.cfg)
            opposite = bridge_meta(dict(self.cfg, arm=other))
            self.assertEqual(self.load(calls.append)['calibration_source'], 'local')
            self.assertEqual(calls.pop(), arm)
            self.assertEqual(self.load({arm: meta}.__getitem__)['calibration_source'], 'bridge')
            with self.assertRaises(ValueError):
                self.load(opposite)
            for key in ('cam_id', 'rs_name', 'rgb_frame_id', 'depth_frame_id', 'rgb_intrinsics', 'depth_intrinsics'):
                with self.subTest(arm=arm, field=key), self.assertRaises(ValueError):
                    self.load({**meta, key: opposite[key]})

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

    def test_d405_native_plane_occlusion_and_missing_samples(self):
        # Left color CameraInfo only, not the hand-eye candidate. Simulate matching depth optics.
        k = [434.6204528808594, 0, 422.2611083984375, 0, 433.6893310546875, 242.20968627929688, 0, 0, 1]
        d = [-.05235009267926216, .05442330986261368, -.0002377944183535874,
             -.00021369731985032558, -.017879873514175415]
        self.cfg['rgb_intrinsics'].update(width=848, K=k, D=d)
        self.cfg['depth_intrinsics'].update(K=[v * 640 / 848 for v in k[:3]] + k[3:], D=d)
        meta = bridge_meta(self.cfg)
        for name in ('rgb_intrinsics', 'depth_intrinsics'):
            for field in ('K', 'D'):
                meta[name][field] = [round(v, 6) for v in meta[name][field]]
        meta['depth_intrinsics'].update(native_width=848, native_K=meta['rgb_intrinsics']['K'],
                                       resize_interpolation='INTER_NEAREST')
        cfg = self.load(meta)
        self.assertEqual(cfg['rgb_intrinsics']['D'], meta['rgb_intrinsics']['D'])
        image = np.full((480, 640), 350, dtype='<u2')
        aligned = align_depth(zlib.compress(image.tobytes()), (848, 480), cfg)
        np.testing.assert_allclose(aligned, .35)  # includes the last column, native 847
        image[:, 319] = 300
        image[:, 323] = 0
        aligned = align_depth(zlib.compress(image.tobytes()), (848, 480), cfg)
        # At u=423 the nearer return wins the overlap. Native u=427 is truly missing.
        np.testing.assert_allclose(aligned[240, [422, 423, 424, 427]], [.30, .30, .35, 0.])
        self.obs.update(rgb_size=(848, 480), aligned_depth=aligned)
        with self.assertRaisesRegex(ValueError, 'occlusion'):
            plan_transfer('grab_by', BY, self.obs, cfg)
        # The narrow hole is recoverable, but the surrounding table isn't a pick target.
        with self.assertRaisesRegex(ValueError, 'Pick surface'):
            plan_transfer('grab_by', dict(BY, start_point_x=427/424 - 1), self.obs, cfg)
        meta['depth_intrinsics']['D'][1] += .001
        with self.assertRaises(ValueError):
            self.load(meta)

    def test_depth_inverse_and_color_projection_independently(self):
        # At x=.5, y=0, radial k1=.04 shifts u by 2 and tangential p1=.01 shifts v by 1.
        for camera, src, dst in [('depth_intrinsics', (241, 522), (240, 520)),
                                 ('rgb_intrinsics', (240, 520), (241, 522))]:
            cfg = profile()
            for key in ('depth_intrinsics', 'rgb_intrinsics'):
                cfg[key]['K'] = [400, 0, 320, 0, 400, 240, 0, 0, 1]
            cfg[camera]['D'] = [.04, 0, .01, 0, 0]
            image = np.zeros((480, 640), dtype='<u2')
            image[src] = 350
            aligned = align_depth(zlib.compress(image.tobytes()), (640, 480), cfg)
            self.assertAlmostEqual(aligned[dst], .35)
            self.assertEqual(np.count_nonzero(aligned), 1)

    def test_distorted_surface_and_relative_destination(self):
        # Ideal x=.5 at z=.30 projects to u=518. After +60 mm, x=.6 at z=.35 -> u=557.
        rgb = self.cfg['rgb_intrinsics']
        rgb['K'][0] = 400
        rgb['D'][0] = -.04
        cfg = self.load()
        depth = self.obs['aligned_depth']
        depth[238:243, 516:521] = .30
        args = dict(BY, start_point_x=518/320 - 1, delta_x=60)
        goals = dict(plan_transfer('grab_by', args, self.obs, cfg))
        np.testing.assert_allclose(goals['descend'][:3], [.57, .26, .005])
        np.testing.assert_allclose(goals['place'][:3], [.63, .26, .005])
        depth[238:243, 555:560] = 0  # The undistorted pixel u=560 would still pass.
        with self.assertRaisesRegex(ValueError, 'Sparse depth'):
            plan_transfer('grab_by', args, self.obs, cfg)
        for k1 in (math.inf, -2):
            rgb['D'][0] = k1
            with self.assertRaises(ValueError):
                self.load()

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

    def test_grab_by_rejects_out_of_frame_destinations_before_sampling(self):
        mm_per_pixel = 350 / 500  # Table depth (mm) / focal length (px).
        for u, v in ((-1, 240), (320, -1), (640, 240), (320, 480)):
            args = dict(BY, delta_x=(u - 320) * mm_per_pixel, delta_y=(v - 240) * mm_per_pixel)
            with self.subTest(u=u, v=v), patch('pick_place.geometry._surface', wraps=_surface) as surface:
                with self.assertRaisesRegex(ValueError, 'Destination is outside the camera view'):
                    plan_transfer('grab_by', args, self.obs, self.cfg)
                self.assertEqual([call.args[1:3] for call in surface.call_args_list], [(320, 240)])

    def test_grab_by_balances_both_projected_axes(self):
        def displacement(dx, dy):
            args = dict(BY, delta_x=dx, delta_y=dy)
            goals = dict(plan_transfer('grab_by', args, self.obs, self.cfg))
            return np.subtract(goals['place'][:2], goals['descend'][:2])

        y, x = np.ogrid[:480, :640]
        for pitch, roll in ((35, 45), (0, 0), (35, 0)):
            with self.subTest(pitch=pitch, roll=roll):
                p, r = map(math.radians, (pitch, roll))
                a, b, c, s = math.cos(p), math.sin(p), math.cos(r), math.sin(r)
                # Ry(pitch) @ Rz(roll); intersect each optical ray with the horizontal table.
                self.cfg['T_tcp_from_color'][:3] = [[a*c, -a*s, b, 0], [s, c, 0, 0], [-b*c, b*s, a, 0]]
                depth = .35 / (a - b * (c*(x-320) - s*(y-240)) / 500)
                depth[238:243, 318:323] = .30
                self.obs['aligned_depth'] = depth
                # Pitch compresses only the first row; the downward TCP flips the second.
                axes = np.column_stack((displacement(40, 0), displacement(0, 40))) / .04
                np.testing.assert_allclose(axes, [[c, -s], [-s, -c]], atol=1e-12)
                if pitch and roll:
                    projected = np.array([[a*c, -a*s], [-s, -c]])
                    errors = np.linalg.norm(axes - projected / np.linalg.norm(projected, axis=0), axis=0)
                    self.assertAlmostEqual(errors[0], errors[1])
                    self.assertGreater(errors[0], .05)  # old perpendicular construction kept X exact
                delta = displacement(40, 30)
                np.testing.assert_allclose(delta, axes @ [.04, .03], atol=1e-12)
                self.assertAlmostEqual(math.hypot(*delta), math.hypot(40, 30) / 1000, places=12)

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
        depth = self.obs['aligned_depth']
        for value in (0., 1.5, math.nan, .37):
            depth[238:241, 318:323] = value
            depth[241, 318] = value  # 9 valid samples, or a 70 mm step for .37.
            with self.assertRaisesRegex(ValueError, 'Sparse depth|occlusion'):
                plan_transfer('grab_by', BY, self.obs, self.cfg)

    def test_surface_median_ignores_glare_and_isolated_outliers(self):
        depth = self.obs['aligned_depth']
        depth[240, 320], depth[241, 321], depth[239, 319] = 0, .5, .12
        depth[240, 377] = .28  # Isolated noise at the landing point.
        steps = dict(plan_transfer('grab_by', BY, self.obs, self.cfg))
        self.assertAlmostEqual(steps['descend'][2], .005)
        rgb = self.cfg['rgb_intrinsics']
        patch = np.zeros((5, 5))
        patch[:2] = .30  # Exactly 40%, no central return.
        self.assertAlmostEqual(_surface(patch, 2, 2, rgb['K'], rgb['D'])[2], .30)
        patch[:2] = 0
        patch[0] = .30
        with self.assertRaises(ValueError):
            _surface(patch, 0, 0, rgb['K'], rgb['D'])

    def test_right_arm_motion_uses_left_peer_and_right_workspace(self):
        self.cfg['arm'] = 'right'
        cfg = self.load(bridge_meta(self.cfg))
        obs = self.obs
        obs['peer_tcp'], obs['tcp'] = obs['tcp'], obs.pop('right_tcp')
        for steps in (plan_transfer('grab_by', BY, obs, cfg),
                      plan_press(dict(point_x=0, point_y=0), obs, cfg)):
            self.assertEqual(steps[-1], ('return', obs['tcp']))
        obs['peer_tcp'][:3] = [.52, -.10, .095]
        with self.assertRaisesRegex(ValueError, 'left TCP'):
            plan_transfer('grab_by', dict(BY, delta_x=200), obs, cfg)
        obs['peer_tcp'][1] = -.30
        with self.assertRaisesRegex(ValueError, 'left MoveP'):
            plan_transfer('grab_by', BY, obs, cfg)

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
