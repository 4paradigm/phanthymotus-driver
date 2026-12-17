"""Offline D405 geometry, real bridge packet parsing, and MoveP with an in-memory reader."""
import asyncio
import io
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import AsyncMock, patch
import zlib

import numpy as np
from PIL import Image

DRIVER = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DRIVER.parents[1]))
sys.path.insert(0, str(DRIVER))

import bridge_client as bc
import device
import eef
import test_eef
import vision_capture as vc
import wrist_ruler as wr


def calibration():
    cam = dict(width=640, height=480, K=[400, 0, 320, 0, 400, 240, 0, 0, 1])
    return dict(T_tcp_from_color=np.diag([1, -1, -1, 1]).tolist(),
                rgb_intrinsics=dict(cam, D=[0]*5, distortion_model='plumb_bob'),
                depth_intrinsics=cam,
                depth_to_color=dict(rotation=np.eye(3).tolist(), translation=[0, 0, 0]))


def frame(value=0):
    return np.full((480, 640), value, dtype='<u2')


class GeometryTests(unittest.TestCase):
    def test_per_wrist_config_and_invalid_calibration_degrade(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'calibration.json'
            with patch.dict(os.environ, TRON2_WRIST_RULER_CONFIG=str(path)):
                self.assertEqual(wr.load_config(), {})
                path.write_text(json.dumps({'left_wrist': calibration(),
                                            'right_wrist': dict(calibration(), tip_offset_mm=72.)}))
                cfg = wr.load_config()
                self.assertEqual(cfg['left_wrist']['tip_offset_mm'], 65.)
                self.assertEqual(cfg['right_wrist']['tip_offset_mm'], 72.)
                self.assertEqual(cfg['right_wrist']['depth_scale_m'], .001)
                for change in ({'tip_offset_mm': 121}, {'tip_offset_mm': True}, {'depth_scale_m': float('nan')},
                               {'T_tcp_from_color': np.eye(3).tolist()}, {'min_pts': 11.5}, {'grid_mm': 0},
                               {'T_tcp_from_color': np.diag([1, 1, -1, 1]).tolist()},
                               {'depth_to_color': dict(calibration()['depth_to_color'], translation=[0, False, 0])},
                               {'rgb_intrinsics': dict(calibration()['rgb_intrinsics'], K=[0]*9)},
                               {'depth_intrinsics': dict(calibration()['depth_intrinsics'], native_K=[1]*9)}):
                    path.write_text(json.dumps({'left_wrist': {**calibration(), **change}}))
                    with self.subTest(change=change), self.assertLogs('wrist_ruler', 'WARNING'):
                        self.assertEqual(wr.load_config(), {})
                path.write_text('{')
                with self.assertLogs('wrist_ruler', 'WARNING'):
                    self.assertEqual(wr.load_config(), {})

    def test_median_ignores_sentinels_preserves_holes_and_half_mm(self):
        a, b, c = frame(), frame(), frame()
        a[0, :5] = [100, 0, 65535, 0, 65535]
        b[0, :5] = [900, 101, 65535, 1, 4]
        c[0, :5] = [102, 102, 0, 65535, 4]
        self.assertIs(wr.median_depth_mm([a]), a)
        np.testing.assert_equal(wr.median_depth_mm([a, b])[0, :5], [500, 101, 0, 1, 4])
        np.testing.assert_equal(wr.median_depth_mm([a, b, c])[0, :5], [102, 101.5, 0, 1, 4])
        for bad in ([], [a]*4, [a.astype(float)], [b[:, :-1]]):
            with self.assertRaises(ValueError):
                wr.median_depth_mm(bad)

    def test_brown_conrady_and_metric_transforms(self):
        cfg = calibration()
        cfg['rgb_intrinsics']['D'] = [.1, -.02, .01, -.005, .003]
        cfg['depth_to_color']['translation'] = [.01, -.005, .05]
        cfg['T_tcp_from_color'][0][3] = .012
        depth = frame()
        depth[190, 420], depth[0, 0] = 200, 65535
        uv, xyz = wr.samples('left_wrist', depth, cfg)
        np.testing.assert_allclose(xyz, [[72, 30, -250]])
        # In color: (60, -30, 250) mm. Independent values for all five distortion terms.
        radial = 1 + .1*.072 - .02*.072**2 + .003*.072**3
        np.testing.assert_allclose(uv, [[320 + 400*(.24*radial - .001512),
                                         240 + 400*(-.12*radial + .001296)]])
        cfg['depth_to_color']['translation'][0] = .19
        self.assertFalse(len(wr.samples('left_wrist', depth, cfg)[0]))

    def test_native_nearest_uses_source_column_not_resized_pixel_centre(self):
        sample = json.loads((DRIVER / 'deploy/wrist_ruler.example.json').read_text())
        cfg = wr.validate_arm(sample['left_wrist'])
        depth = frame()
        depth[240, 322] = 212
        uv, xyz = wr.samples('right_wrist', depth, cfg)
        np.testing.assert_allclose(uv, [[426, 240]])  # floor(322 * 848 / 640)
        np.testing.assert_allclose(xyz, [[1, 0, -212]])
        cfg['depth_intrinsics']['K'][0] = 424
        with self.assertRaisesRegex(ValueError, 'scaled depth K'):
            wr.validate_arm(cfg)

    def test_tilted_horizontal_layers_keep_local_gap_and_suppress_duplicates(self):
        x, y = np.mgrid[-20:21, -18:19].reshape(2, -1)
        uv = np.c_[x + 100, y + 100]
        for angle in (10, 30, 50):
            s, c = np.sin(np.deg2rad(angle)), np.cos(np.deg2rad(angle))
            up = np.array([s, 0, c])
            table = np.c_[c*x, y, -s*x] - 180*up
            obj = table + 25*up
            ps = wr.patches(np.vstack([uv, uv, uv + 100]), np.vstack([table, table + 3*up, obj]),
                            tip_offset_mm=65., world_up_in_tcp=up)
            self.assertEqual(len(ps), 2)
            item = next(p for p in ps if p['uv_px'][0] > 150)
            self.assertAlmostEqual(item['gap_mm'], 155*c - 65, places=3)
            self.assertAlmostEqual(item['gap_m'], item['gap_mm']/1000, places=6)
            self.assertEqual(item['std_mm'], 0.)
            self.assertEqual(item['pts'], len(uv))
            self.assertNotIn('label', item)
            self.assertFalse(wr.patches(uv, table, tip_offset_mm=65.))

    def test_jaw_mask_moves_with_tips_and_limits_results(self):
        x, y = np.mgrid[-5:6, -5:6].reshape(2, -1)
        uv = np.c_[x+10, y+10]
        xyz = np.c_[x, y, x*0-67]
        self.assertEqual(wr.patches(uv, xyz, tip_offset_mm=65), [])
        self.assertEqual(wr.patches(uv, xyz, tip_offset_mm=60)[0]['gap_mm'], 7.)
        many = wr.patches(np.vstack([uv + [20*i, 0] for i in range(12)]),
                          np.vstack([xyz + [30*i, 0, 0] for i in range(12)]), tip_offset_mm=60)
        self.assertEqual(len(many), 10)

    def test_roi_robust_medians_confidence_and_empty_crop(self):
        u, v = np.mgrid[10:20, 10:20].reshape(2, -1)
        uv, xyz = np.c_[u, v], np.c_[u, -v, -150.-u]
        opts = dict(tip_offset_mm=50, world_up_in_tcp=[1, 0, 1], rgb_size=(640, 480))
        box = [10, 10, 20, 20]
        result = wr.measure_roi(uv, xyz, box, **opts)
        self.assertTrue(result['reliable'])
        self.assertEqual(result['xy_m'], [.0145, -.0145])
        self.assertEqual(result['gap_m'], .1145)
        self.assertEqual(result['std_mm'], 0.)
        for n in (0, 14, 29, 30):
            result = wr.measure_roi(uv[:n], xyz[:n], box, **opts)
            self.assertEqual(result['reliable'], n >= 30)
            self.assertEqual(result['valid_ratio'], n / 100)
            if n < 30:
                self.assertEqual(result['reason'], 'insufficient_depth')
        xyz[0, 2] -= 100
        result = wr.measure_roi(uv, xyz, box, **opts)
        self.assertFalse(result['reliable'])
        self.assertEqual(result['reason'], 'high_depth_noise')
        self.assertEqual(result['gap_mm'], 115.)
        empty = wr.measure_roi(uv, xyz, [20, 10, 30, 20], **opts)
        self.assertNotIn('gap_m', empty)
        json.dumps(empty, allow_nan=False)


class CaptureTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        settings = test_eef._settings(enabled_cards=['vision_capture', 'eef'],
                                      bridge=dict(host='127.0.0.1', port=19400, enabled=False))
        self.adapter = device.Adapter(lambda *a: None, settings, reader=test_eef.FakeReader())
        self.camera = self.adapter.vision_capture
        self.camera.ruler_config = {role: wr.validate_arm(calibration()) for role in wr.WRISTS}
        self.bridge = self.adapter.bridge
        self.bridge._connected = True  # No acquire(), socket, ROS participant or vendor call.
        file = io.BytesIO()
        Image.new('RGB', (640, 480)).save(file, 'JPEG')
        self.jpeg = file.getvalue()
        self.stamp = 1_000_000_000
        self.skew = 0
        self.depth = 150
        self.adapter.cameras['camera_left'].capture_fresh = self.fresh
        for name in ('camera', 'camera_right'):
            self.adapter.cameras[name].capture_fresh = AsyncMock(return_value=(self.jpeg, (640, 480), time.monotonic()))

    def feed(self, value):
        self.stamp += 65_000_000
        depth = frame()
        depth[200:280, 280:360] = value
        blob = zlib.compress(depth.tobytes()) if value else b'invalid'
        header = bc.CAMERA_PAIR_HEADER.pack(self.stamp, self.stamp+self.skew, 640, 480, len(self.jpeg), len(blob))
        self.bridge._handle_packet(bc.MSG_CAMERA_PAIR, 1, header + self.jpeg + blob)
        return self.bridge.get_latest_rgb('left_wrist')

    async def fresh(self, timeout):
        stamp, w, h, jpeg, mono = self.feed(self.depth)
        return jpeg, (w, h), mono

    async def capture(self, **args):
        if 'cameras' not in args:
            args.setdefault('camera', 'left_wrist')
        result = await self.adapter.execute_tool('vision_capture', dict(action='capture_photo', **args))
        self.assertTrue(result['ok'] and result['_mcp_images'])
        self.assertFalse(result['motion_sent'])
        json.dumps(result, allow_nan=False)
        return result

    async def test_crop_uses_exact_packet_recent_median_and_off_loop_worker(self):
        for z in (600, 100, 102):
            self.feed(z)
        self.skew = 50_000_000
        main_thread = threading.get_ident()
        worker = []
        original = wr.median_depth_mm

        def median(frames):
            worker.append((threading.get_ident(), len(frames)))
            return original(frames)

        with patch.object(wr, 'median_depth_mm', median):
            result = await self.capture(bbox=[.45, .45, .55, .55])
        self.assertNotEqual(worker[0][0], main_thread)
        self.assertEqual(worker[0][1], 3)
        self.assertEqual(result['images'][0]['crop_pixels'], [288, 216, 352, 264])
        ruler = result['wrist_ruler']
        self.assertEqual(ruler['mode'], 'roi')
        self.assertEqual(ruler['frame'], 'local TCP')
        self.assertTrue(ruler['roi']['reliable'])
        self.assertEqual(ruler['roi']['gap_mm'], 37.)
        self.assertEqual(ruler['roi']['pts'], 64*48)
        self.assertFalse(ruler['world_z_aligned'])
        self.assertNotIn('eef_feedback', result)

    async def test_mixed_head_wrist_real_relay_and_measured_up(self):
        stamp = time.time_ns()
        pose = dict(recv_ns=stamp, frame_id='base_Link', pose=[0, 0, 0, 0, 0, 0, 1])
        tel = dict(bridge_ts_ns=stamp, left_ee_pose=pose)
        self.bridge._handle_packet(bc.MSG_TELEMETRY, 0, json.dumps(tel).encode())
        stream = self.adapter.cameras['camera_left']
        del stream.capture_fresh
        stream.active = True
        self.bridge.add_pair_listener('offline', stream._on_bridge_pair)
        task = asyncio.create_task(self.capture(cameras=['head', 'left_wrist']))
        await asyncio.sleep(0)
        asyncio.get_running_loop().call_soon(self.feed, 150)
        result = await task
        self.assertEqual(len(result['_mcp_images']), 2)
        self.assertEqual(result['wrist_ruler']['mode'], 'patches')
        self.assertTrue(result['wrist_ruler']['world_z_aligned'])
        self.assertEqual(result['wrist_ruler']['patches'][0]['gap_mm'], 85.)
        pose['pose'][4:] = [.5, 0, math.sqrt(.75)]
        self.bridge._handle_packet(bc.MSG_TELEMETRY, 0, json.dumps(tel).encode())
        np.testing.assert_allclose(vc._world_up(self.bridge, 'left_wrist'), [-math.sqrt(.75), 0, .5], atol=1e-6)
        pose['recv_ns'] -= 600_000_000
        self.bridge._handle_packet(bc.MSG_TELEMETRY, 0, json.dumps(tel).encode())
        self.assertIsNone(vc._world_up(self.bridge, 'left_wrist'))

    async def test_omit_on_wrong_pair_staleness_corruption_or_missing_calibration(self):
        self.skew = 50_000_001
        self.assertNotIn('wrist_ruler', await self.capture())
        self.skew = 0
        self.stamp = time.time_ns() - 2_000_000_000
        self.assertNotIn('wrist_ruler', await self.capture())
        self.stamp = 1_000_000_000
        self.depth = 0
        self.assertNotIn('wrist_ruler', await self.capture())
        self.depth = 150
        self.assertNotIn('wrist_ruler', await self.capture(camera='all'))
        self.assertNotIn('wrist_ruler', await self.capture(camera='head'))
        # The unstamped JPEG from HTTP may be byte-for-byte equal, but is not this pair.
        async def unpaired(timeout):
            _, width, height, jpeg, mono = self.feed(150)
            self.assertEqual(jpeg, self.jpeg)
            self.assertIsNot(jpeg, self.jpeg)
            return self.jpeg, (width, height), mono

        with patch.object(self.adapter.cameras['camera_left'], 'capture_fresh', unpaired):
            self.assertNotIn('wrist_ruler', await self.capture())
        with patch.object(self.adapter.eef, 'runtime_snapshot', side_effect=ValueError):
            self.assertNotIn('wrist_ruler', await self.capture())
        self.camera.ruler_config.clear()
        self.assertNotIn('wrist_ruler', await self.capture())

    async def test_right_wrist_uses_own_calibration_and_rollover_clears_history(self):
        self.camera.ruler_config['right_wrist']['tip_offset_mm'] = 70.
        blob = zlib.compress(frame(155).tobytes())

        async def right(timeout):
            stamp = 870_000_000
            header = bc.CAMERA_PAIR_HEADER.pack(stamp, stamp, 640, 480, len(self.jpeg), len(blob))
            self.bridge._handle_packet(bc.MSG_CAMERA_PAIR, 2, header + self.jpeg + blob)
            _, w, h, jpeg, mono = self.bridge.get_latest_rgb('right_wrist')
            return jpeg, (w, h), mono

        self.adapter.cameras['camera_right'].capture_fresh = right
        self.feed(80)
        with patch.object(vc, '_measure', wraps=vc._measure) as worker:
            for _ in range(2):
                result = await self.capture(camera='right_wrist', bbox=[.45, .45, .55, .55])
                self.assertEqual(result['wrist_ruler']['roi']['gap_mm'], 85.)
                self.assertEqual(len(worker.call_args.args[2]), 1)

    async def test_motion_settling_and_mid_compute_motion_omit_ruler_not_feedback(self):
        owner = self.adapter.eef
        owner.last = dict(action_id='a', status='completed', target_reached=False, clipped=True,
                          diagnostic='clipped', actual={'eef': {'position_m': [.3, 0, 0]}})
        for phase in ('moving', 'settling'):
            owner._set_runtime(motion_active=phase == 'moving', phase=phase)
            result = await self.capture()
            self.assertNotIn('wrist_ruler', result)
            self.assertEqual(result['eef_feedback'], owner.last)
            result['eef_feedback']['actual'].clear()
            self.assertIn('eef', owner.last['actual'])
        owner._set_runtime(motion_active=False, phase='idle')
        self.adapter.motion.active = {'action_id': 'peer'}
        self.assertNotIn('wrist_ruler', await self.capture())
        self.adapter.motion.active = None

        def raced(*args):
            owner._set_runtime(motion_active=True, phase='moving')
            owner._set_runtime(motion_active=False, phase='idle')
            return {'mode': 'patches'}

        with patch.object(vc, '_measure', raced):
            self.assertNotIn('wrist_ruler', await self.capture())

    async def test_no_history_from_before_motion_or_old_received_packet(self):
        self.feed(90)
        self.feed(90)
        self.adapter.eef._set_runtime(motion_active=False, phase='idle')
        result = await self.capture(bbox=[.45, .45, .55, .55])
        self.assertEqual(result['wrist_ruler']['roi']['gap_mm'], 85.)
        with patch.object(self.bridge, 'wrist_snapshot', return_value=(1, ((1, b'', time.monotonic()-1),))), \
                patch.object(vc, '_measure') as measure:
            self.assertNotIn('wrist_ruler', await self.capture())
            measure.assert_not_called()


class GuardTests(unittest.IsolatedAsyncioTestCase):
    _make_adapter = test_eef.EefExecutionTests._make_adapter
    _run = test_eef.EefExecutionTests._run_and_await_completion

    def guarded(self, config):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'guard.json'
            path.write_text(json.dumps(config))
            with patch.dict(os.environ, TRON2_WORKSPACE_GUARD_CONFIG=str(path)):
                return self._make_adapter()

    async def test_table_endpoint_and_thin_overhang_crossing_reject_before_any_send(self):
        box = dict(x_min=.431, x_max=.432, y_min=.2, y_max=.3, z_min=0, z_max=.1)
        adapter, reader = self.guarded({'left': {'table_z_min_m': -.02, 'tip_offset_m': .065,
                                                   'overhang_boxes': [box]}})
        for motion, diagnostic in ((dict(action='move_by', dz_m=-.01, opening_delta_m=.01), 'table'),
                                   (dict(action='move_to', x_m=.5, y_m=.25, z_m=.05, qx=0, qy=0, qz=0,
                                         qw=1, opening_m=.02), 'overhang')):
            _, status, result = await self._run(adapter, dict(arm='left', **motion))
            self.assertEqual(status, 'error')
            self.assertFalse(result['motion_sent'])
            self.assertEqual(result['segments_sent'], 0)
            self.assertEqual(result['error_code'], 'workspace_guard')
            self.assertIn(diagnostic, adapter.eef.last['diagnostic'])
            self.assertFalse(reader.movep_calls or reader.gripper_calls)
        with test_eef._fast_timing():
            _, status, _ = await self._run(adapter, dict(action='move_by', arm='right', dz_m=-.01))
        self.assertEqual(status, 'completed')

    async def test_invalid_guard_blocks_movep(self):
        with self.assertLogs('eef', 'ERROR'):
            adapter, reader = self.guarded({'right': {'table_z_min_m': -.3, 'tip_offset_m': -.065}})
        _, status, result = await self._run(adapter, dict(action='move_by', arm='right', dx_m=.02))
        self.assertEqual(status, 'error')
        self.assertFalse(result['motion_sent'] or reader.movep_calls)

    def test_total_refinement_bias_is_bounded_by_axis_norm_and_vendor_workspace(self):
        goal = [.4, -.25, .05, 0, 0, 0, 1]
        actual = [.36, -.27, .09, 0, 0, 0, 1]
        cmd = eef._refinement('right', goal, actual, goal, False)
        self.assertAlmostEqual(math.dist(cmd[:3], goal[:3]), .010)
        self.assertLessEqual(max(abs(x-y) for x, y in zip(cmd, goal)), .008)
        self.assertLess(cmd[2], goal[2])
        goal[0] = .731
        self.assertAlmostEqual(eef._refinement('right', goal, actual, goal, False)[0], .732)

    async def test_descent_corrects_lateral_loss_without_adding_downward_bias(self):
        for lateral in (0., .005):
            adapter, reader = self._make_adapter()
            send = reader.send_move_p

            async def sag(left, right, duration, token):
                await send(left, right, duration, token)
                reader.poses['right'][0] -= lateral
                reader.poses['right'][2] += .006

            reader.send_move_p = sag
            with test_eef._fast_timing():
                _, _, result = await self._run(adapter, dict(action='move_by', arm='right', dz_m=-.015))
            self.assertEqual(result['segments_sent'], 2 if lateral else 1)
            self.assertAlmostEqual(reader.movep_calls[-1][1][0], .4 + lateral)
            self.assertTrue(all(call[1][2] >= .035 - 1e-10 for call in reader.movep_calls))
            self.assertEqual(result['position_error_m'], .006)
            self.assertEqual(adapter.eef.last['actual'], result['actual'])
            self.assertFalse(adapter.eef.last['clipped'])

    async def test_corrected_endpoint_cannot_enter_guard_or_trigger_gripper(self):
        box = dict(x_min=.417, x_max=.425, y_min=-.3, y_max=-.2, z_min=0, z_max=.1)
        adapter, reader = self.guarded({'right': {'overhang_boxes': [box]}})
        send = reader.send_move_p

        async def short(left, right, duration, token):
            await send(left, right, duration, token)
            reader.poses['right'][0] -= .006

        reader.send_move_p = short
        with test_eef._fast_timing():
            _, status, result = await self._run(adapter, dict(action='move_by', arm='right', dx_m=.015,
                                                              opening_delta_m=.01))
        self.assertEqual(status, 'error')
        self.assertIn('overhang', result['reason'])
        self.assertTrue(result['motion_sent'])
        self.assertEqual(len(reader.movep_calls), 1)
        self.assertFalse(reader.gripper_calls)
