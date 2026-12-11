"""Offline unit tests for Cruzr Y1 dual_arm_grasp card and manipulation telemetry."""
from __future__ import annotations

import math
import struct
import threading
import time
import unittest
from unittest.mock import Mock, patch

from cards import FactoryMotionPlugin, MotionGate
from factory_ros import FactorySensors, pose_sample, string_sample, wrench_sample
from grasp import (
    DEFAULT_HEAD_CAMERA_EXTRINSICS,
    DualArmGraspPlugin,
    FactoryPrimitiveBackend,
    GraspSafetyLimits,
    camera_to_torso,
    deproject_depth_point,
    parse_extrinsics,
)
from native_backend import NativeBackend


def _make_depth_frame(width=640, height=360, depth_mm=800, *, overrides=None, big_endian=False):
    fmt = '>H' if big_endian else '<H'
    grid = [depth_mm] * (width * height)
    for (u, v), val in (overrides or {}).items():
        grid[v * width + u] = val
    raw = struct.pack(f'{">" if big_endian else "<"}{width * height}H', *grid)
    return {
        'stream_id': 'depth',
        'width': width,
        'height': height,
        'step': width * 2,
        'encoding': '16UC1',
        'is_big_endian': big_endian,
        'data_bytes': raw,
        'camera_info_raw': {
            'width': width,
            'height': height,
            'k': [400.0, 0.0, width / 2.0, 0.0, 400.0, height / 2.0, 0.0, 0.0, 1.0],
        },
    }


class SimulatedGraspWorker:
    """In-memory mock of NativeBackend RPCs for DualArmGraspPlugin."""

    def __init__(self, *, lift_pos=0.10, force_per_squeeze_step=5.0, lift_load_fz=7.5,
                 depth_frame=None, block_skill_event=None, payload_text='loaded',
                 left_frame_id='torso', right_frame_id='torso',
                 in_flight_squeeze_force_on_poll=None,
                 initial_left_ft=None, initial_right_ft=None):
        self.calls = []
        self.lift_pos = lift_pos
        self.left_xyz = [0.50, 0.25, -0.05]
        self.right_xyz = [0.50, -0.25, -0.05]
        self.left_ft = list(initial_left_ft) if initial_left_ft is not None else [0.0, 0.0, 0.0]
        self.right_ft = list(initial_right_ft) if initial_right_ft is not None else [0.0, 0.0, 0.0]
        self.left_frame_id = left_frame_id
        self.right_frame_id = right_frame_id
        self.force_per_squeeze_step = force_per_squeeze_step
        self.lift_load_fz = lift_load_fz
        self.depth_frame = depth_frame or _make_depth_frame(depth_mm=700)
        self.block_skill_event = block_skill_event
        self.payload_text = payload_text
        self.in_flight_squeeze_force_on_poll = in_flight_squeeze_force_on_poll
        self.skills = {}
        self.skill_polls = {}
        self.telemetry_active = False
        self.lock = threading.RLock()

    def _eef_feed(self, xyz, frame_id):
        feed = {
            'available': True,
            'position': {'x': xyz[0], 'y': xyz[1], 'z': xyz[2]},
            'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
        }
        if frame_id is not None:
            feed['header'] = {'frame_id': frame_id}
        return feed

    def call(self, method, **params):
        with self.lock:
            self.calls.append((method, params))
            if method == 'grasp.telemetry_start':
                self.telemetry_active = True
                return {'started': ['left_eef', 'right_eef', 'left_ft', 'right_ft', 'payload'], 'read_only': True}
            if method == 'grasp.telemetry_stop':
                self.telemetry_active = False
                return {'state': 'idle', 'read_only': True}
            if method == 'grasp.telemetry_latest':
                return {
                    'available': True,
                    'feeds': {
                        'left_eef': self._eef_feed(self.left_xyz, self.left_frame_id),
                        'right_eef': self._eef_feed(self.right_xyz, self.right_frame_id),
                        'left_ft': {'available': True, 'force': {'x': self.left_ft[0], 'y': self.left_ft[1], 'z': self.left_ft[2]}, 'torque': {'x': 0, 'y': 0, 'z': 0}},
                        'right_ft': {'available': True, 'force': {'x': self.right_ft[0], 'y': self.right_ft[1], 'z': self.right_ft[2]}, 'torque': {'x': 0, 'y': 0, 'z': 0}},
                        'payload': {'available': True, 'data': self.payload_text},
                    },
                }
            if method == 'grasp.depth_capture':
                return self.depth_frame
            if method == 'lift.status':
                return {'position': self.lift_pos, 'limits_m': [-0.35, 0.40], 'within_limits': True}
            if method == 'lift.set_target':
                delta = float(params['target_height']) - self.lift_pos
                self.lift_pos = float(params['target_height'])
                if delta > 0:
                    self.left_ft[2] += self.lift_load_fz * 0.5
                    self.right_ft[2] += self.lift_load_fz * 0.5
                return {'accepted': True}
            if method == 'lift.hold':
                return {'position': self.lift_pos}
            if method == 'skills.start':
                aid = params['action_id']
                instr = params['instruction']
                act = instr['actionId']
                self.skills[aid] = {'action_id': aid, 'state': 'running', 'instruction': instr}
                self.skill_polls[aid] = 0
                is_squeeze = False
                # Apply simulated hand displacement & squeeze force for factory move_components_json.
                if act == 'move_components_json':
                    args = instr.get('args') or {}
                    comps = args.get('component_names') or []
                    if args.get('mode') == 3 and 'delta' in args:
                        delta = args['delta']
                        if comps == ['left_arm', 'right_arm'] and len(delta) == 12:
                            ldx, ldy, ldz = delta[0], delta[1], delta[2]
                            rdx, rdy, rdz = delta[6], delta[7], delta[8]
                            self.left_xyz[0] += ldx
                            self.left_xyz[1] += ldy
                            self.left_xyz[2] += ldz
                            self.right_xyz[0] += rdx
                            self.right_xyz[1] += rdy
                            self.right_xyz[2] += rdz
                            if (abs(ldx) < 1e-6 and abs(ldz) < 1e-6 and ldy < 0 and
                                    abs(rdx) < 1e-6 and abs(rdz) < 1e-6 and rdy > 0):
                                is_squeeze = True
                                if self.in_flight_squeeze_force_on_poll is None:
                                    self.left_ft[1] += self.force_per_squeeze_step
                                    self.right_ft[1] -= self.force_per_squeeze_step
                        elif comps == ['left_arm'] and len(delta) == 6:
                            self.left_xyz[0] += delta[0]
                            self.left_xyz[1] += delta[1]
                            self.left_xyz[2] += delta[2]
                        elif comps == ['right_arm'] and len(delta) == 6:
                            self.right_xyz[0] += delta[0]
                            self.right_xyz[1] += delta[1]
                            self.right_xyz[2] += delta[2]
                self.skills[aid]['is_squeeze'] = is_squeeze
                if self.block_skill_event is None and not (is_squeeze and self.in_flight_squeeze_force_on_poll is not None):
                    self.skills[aid]['state'] = 'succeeded'
                return {'action_id': aid, 'state': 'running'}
            if method == 'skills.stop':
                aid = params['action_id']
                if aid in self.skills:
                    self.skills[aid]['state'] = 'stopped'
                return {'action_id': aid, 'state': 'stopped', 'accepted': True}
            if method == 'skills.status':
                aid = params['action_id']
                self.skill_polls[aid] = self.skill_polls.get(aid, 0) + 1
                if self.skills[aid].get('is_squeeze') and self.in_flight_squeeze_force_on_poll is not None:
                    trigger_poll, force_val, max_polls = self.in_flight_squeeze_force_on_poll
                    if self.skills[aid]['state'] == 'running':
                        if self.skill_polls[aid] == trigger_poll:
                            self.left_ft[1] += force_val
                        elif self.skill_polls[aid] >= max_polls:
                            self.skills[aid]['state'] = 'succeeded'
                if self.block_skill_event is not None and self.block_skill_event.is_set():
                    self.skills[aid]['state'] = 'succeeded'
                return dict(self.skills[aid])
            raise RuntimeError('unexpected_worker_call: ' + method)


class FactoryFeedTests(unittest.TestCase):
    def test_pose_wrench_string_parsers_validate_values(self):
        pose = pose_sample(
            {'pose': {'position': {'x': 0.5, 'y': 0.2, 'z': -0.1}, 'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}},
            '/mc/manipulation/left_eef_calibrated/PoseStamped',
        )
        self.assertEqual(0.5, pose['position']['x'])
        with self.assertRaises(ValueError):
            pose_sample({'pose': {'position': {'x': float('nan'), 'y': 0, 'z': 0}, 'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}}, 's')

        wrench = wrench_sample(
            {'wrench': {'force': {'x': 1.0, 'y': -2.5, 'z': 3.0}, 'torque': {'x': 0.1, 'y': 0.2, 'z': 0.3}}},
            '/mc/ft_states/L_hand_ft',
        )
        self.assertEqual(-2.5, wrench['force']['y'])
        with self.assertRaises(ValueError):
            wrench_sample({'wrench': {'force': {'x': True, 'y': 0, 'z': 0}, 'torque': {'x': 0, 'y': 0, 'z': 0}}}, 's')

        s = string_sample({'data': 'loaded'}, '/mc/manipulation/payload_state')
        self.assertEqual('loaded', s['data'])
        with self.assertRaises(ValueError):
            string_sample({'data': 123}, '/mc/manipulation/payload_state')

    def test_native_backend_grasp_telemetry_and_depth_capture_ownership(self):
        created = []

        class FakeSubscription:
            def __init__(self, url, topics, convert, max_age=5.0, throttle_ms=100):
                self.topics = topics
                self.closed = False
                self.frame = _make_depth_frame(depth_mm=650)
                created.append(self)

            def start(self):
                return self

            def snapshot(self):
                topic = self.topics[0][0]
                if topic.endswith('/payload_state'):
                    raise RuntimeError('factory_source_loading')
                if '/depth/' in topic:
                    return self.frame
                return {'source': topic}

            def close(self):
                self.closed = True

        with patch('factory_ros.Subscription', FakeSubscription):
            factory = FactorySensors()
            backend = NativeBackend(Mock(), rpc=Mock(), factory=factory)
            self.assertEqual(5, len(backend.call('grasp.telemetry_start', {})['started']))
            tel = backend.call('grasp.telemetry_latest', {})
            # Optional payload missing must not mark telemetry unavailable.
            self.assertTrue(tel['available'])
            self.assertFalse(tel['feeds']['payload']['available'])

            # When depth wasn't open, depth_capture acquires and closes its temporary reader.
            frame = backend.call('grasp.depth_capture', {'camera_id': 'camera-head-rgbd', 'timeout_s': 1.0})
            self.assertEqual(640, frame['width'])
            self.assertNotIn(('camera-head-rgbd', 'depth'), factory.readers)
            self.assertTrue(created[-1].closed)

            # When CameraCard already owns depth, depth_capture must NOT close it.
            backend.call('camera.start', {'camera_id': 'camera-head-rgbd', 'stream_type': 'depth'})
            cam_reader = factory.readers[('camera-head-rgbd', 'depth')]
            backend.call('grasp.depth_capture', {'camera_id': 'camera-head-rgbd', 'timeout_s': 1.0})
            self.assertIs(cam_reader, factory.readers.get(('camera-head-rgbd', 'depth')))
            self.assertFalse(cam_reader.closed)
            backend.call('camera.stop_streams', {'camera_id': 'camera-head-rgbd', 'streams': ['depth']})
            self.assertTrue(cam_reader.closed)

            backend.call('grasp.telemetry_stop', {})
            self.assertEqual({}, factory.readers)

    def test_concurrent_depth_capture_and_camera_stream_ownership(self):
        # Verify atomic lease refcounting when:
        # 1) CameraCard opens depth while depth_capture is in-flight;
        # 2) Two simultaneous depth_capture calls overlap;
        # 3) CameraCard closes depth while depth_capture is still in-flight.
        class GatedDepthSubscription:
            def __init__(self, url, topics, convert, max_age=5.0, throttle_ms=100):
                self.topics = topics
                self.closed = False
                self.close_count = 0
                self.read_entered = threading.Event()
                self.release_read = threading.Event()
                self.frame = _make_depth_frame(depth_mm=680)

            def start(self):
                return self

            def snapshot(self):
                self.read_entered.set()
                self.release_read.wait(2.0)
                return self.frame

            def close(self):
                self.closed = True
                self.close_count += 1

        with patch('factory_ros.Subscription', GatedDepthSubscription):
            factory = FactorySensors()
            backend = NativeBackend(Mock(), rpc=Mock(), factory=factory)

            # Scenario 1: depth_capture opens stream first, CameraCard opens mid-flight,
            # depth_capture finishes -> reader MUST remain open for CameraCard.
            results = []
            t1 = threading.Thread(
                target=lambda: results.append(
                    backend.call('grasp.depth_capture', {'camera_id': 'camera-head-rgbd', 'timeout_s': 2.0})
                )
            )
            t1.start()
            deadline = time.monotonic() + 2.0
            while ('camera-head-rgbd', 'depth') not in factory.readers and time.monotonic() < deadline:
                time.sleep(0.005)
            reader1 = factory.readers[('camera-head-rgbd', 'depth')]
            self.assertTrue(reader1.read_entered.wait(2.0))

            # Interleave CameraCard open before depth_capture exits.
            backend.call('camera.start', {'camera_id': 'camera-head-rgbd', 'stream_type': 'depth'})
            reader1.release_read.set()
            t1.join(timeout=2.0)
            self.assertEqual(1, len(results))
            self.assertFalse(reader1.closed)
            self.assertIs(reader1, factory.readers.get(('camera-head-rgbd', 'depth')))

            # Scenario 3: CameraCard stops while another depth_capture holds a lease ->
            # close is deferred until the in-flight capture finishes.
            reader1.read_entered.clear()
            reader1.release_read.clear()
            t2 = threading.Thread(
                target=lambda: results.append(
                    backend.call('grasp.depth_capture', {'camera_id': 'camera-head-rgbd', 'timeout_s': 2.0})
                )
            )
            t2.start()
            self.assertTrue(reader1.read_entered.wait(2.0))
            backend.call('camera.stop_streams', {'camera_id': 'camera-head-rgbd', 'streams': ['depth']})
            self.assertFalse(reader1.closed)
            reader1.release_read.set()
            t2.join(timeout=2.0)
            self.assertTrue(reader1.closed)
            self.assertEqual(1, reader1.close_count)
            self.assertNotIn(('camera-head-rgbd', 'depth'), factory.readers)

            # Scenario 2: Two simultaneous depth_capture calls overlap ->
            # first finishing must NOT close the reader while second is still polling.
            first_done = threading.Event()
            second_entered = threading.Event()
            release_second = threading.Event()
            call_lock = threading.Lock()
            call_count = {'n': 0}

            class TwoShotSub(GatedDepthSubscription):
                def snapshot(self):
                    with call_lock:
                        call_count['n'] += 1
                        idx = call_count['n']
                    if idx == 1:
                        # Wait until second capture has acquired its lease too.
                        second_entered.wait(2.0)
                        return self.frame
                    second_entered.set()
                    release_second.wait(2.0)
                    return self.frame

            with patch('factory_ros.Subscription', TwoShotSub):
                pair = []
                def _run_capture():
                    pair.append(backend.call('grasp.depth_capture', {'camera_id': 'camera-head-rgbd', 'timeout_s': 2.0}))
                    first_done.set()

                ta = threading.Thread(target=_run_capture)
                tb = threading.Thread(target=_run_capture)
                ta.start()
                tb.start()
                self.assertTrue(second_entered.wait(2.0))
                self.assertTrue(first_done.wait(2.0))
                # First capture finished and released its lease, but second is still blocked in snapshot.
                reader2 = factory.readers[('camera-head-rgbd', 'depth')]
                self.assertFalse(reader2.closed)
                release_second.set()
                ta.join(timeout=2.0)
                tb.join(timeout=2.0)
                self.assertEqual(2, len(pair))
                self.assertTrue(reader2.closed)
                self.assertEqual(1, reader2.close_count)
                self.assertNotIn(('camera-head-rgbd', 'depth'), factory.readers)


class VisionDeprojectionTests(unittest.TestCase):
    def test_head_camera_extrinsics_orientation_matches_y1_frame(self):
        ext = parse_extrinsics(DEFAULT_HEAD_CAMERA_EXTRINSICS)
        # Optical +Z (1 m forward from head camera) -> torso forward (+X) and ~42 deg down (-Z).
        p_fwd = camera_to_torso((0.0, 0.0, 1.0), ext)
        self.assertGreater(p_fwd[0], 0.70)
        self.assertAlmostEqual(0.01, p_fwd[1], delta=0.05)
        self.assertLess(p_fwd[2], -0.25)
        # Moving right (+X_cam) moves toward robot right (-Y_torso).
        p_right = camera_to_torso((0.2, 0.0, 1.0), ext)
        self.assertLess(p_right[1], p_fwd[1] - 0.15)

    def test_deproject_preview_letterbox_median_and_padding_rejection(self):
        ext = parse_extrinsics(DEFAULT_HEAD_CAMERA_EXTRINSICS)
        # Center of 640x360 is (320, 180); inject zero holes & spikes in patch to verify median.
        frame = _make_depth_frame(
            depth_mm=700,
            overrides={(320, 180): 0, (319, 180): 0, (321, 180): 9999, (320, 179): 710, (320, 181): 690},
        )
        proj = deproject_depth_point(frame, 0.0, 0.0, ext, coordinate_space='preview')
        self.assertAlmostEqual(0.70, proj['depth_m'], places=3)
        self.assertEqual([320.0, 180.0], proj['pixel_uv'])
        self.assertGreaterEqual(proj['valid_samples'], 20)
        # Top/bottom letterbox black bars (py < 60 or py >= 420 on 480px preview) must be rejected.
        with self.assertRaisesRegex(ValueError, 'padding'):
            deproject_depth_point(frame, 0.0, -0.95, ext, coordinate_space='preview')
        with self.assertRaisesRegex(ValueError, 'padding'):
            deproject_depth_point(frame, 0.0, 0.95, ext, coordinate_space='preview')
        # Native coordinate space accepts edges directly.
        proj_native = deproject_depth_point(frame, 0.0, -0.95, ext, coordinate_space='native')
        self.assertAlmostEqual(0.70, proj_native['depth_m'], places=3)


class DualArmGraspCardTests(unittest.TestCase):
    def _make_card(self, worker=None, gate=None, config=None):
        events = []
        done = threading.Event()

        def notify(ident, status, result, name):
            events.append((ident, status, result, name))
            done.set()

        cfg = {'poll_s': 0.001, **(config or {})}
        card = DualArmGraspPlugin(cfg, worker or SimulatedGraspWorker(), gate or MotionGate(), notify=notify)
        return card, events, done

    def test_simplified_schema_plain_language_and_debug_toggle(self):
        card, _, _ = self._make_card()
        tool_def = card.get_tool()
        schema = tool_def['inputSchema']
        action_params = schema['x-action-params']

        # Exactly 6 public actions; start/stop/observe/action_status/move_joints are absent.
        self.assertEqual(
            {'prepare', 'pick', 'place', 'release', 'cancel', 'info'},
            set(action_params.keys()),
        )
        self.assertEqual(
            ['point_x', 'point_y', 'object_width_m', 'confirm_motion'],
            action_params['pick']['params'],
        )
        self.assertEqual(
            ['point_x', 'point_y', 'object_width_m', 'confirm_motion'],
            action_params['pick']['required'],
        )
        self.assertEqual(['confirm_motion'], action_params['place']['params'])
        self.assertEqual(['confirm_motion'], action_params['place']['required'])
        self.assertEqual([], action_params['cancel']['params'])
        self.assertEqual(['point_x', 'point_y'], action_params['info']['params'])
        self.assertEqual(
            {'action', 'point_x', 'point_y', 'object_width_m', 'confirm_motion'},
            set(schema['properties'].keys()),
        )

        # No internal engineering jargon or LLM directives in card/action/param descriptions.
        texts = [tool_def['description']]
        for name, prop in schema['properties'].items():
            if name != 'confirm_motion':
                texts.append(prop.get('description', ''))
        for meta in action_params.values():
            texts.append(meta.get('description', ''))
        joined = '\n'.join(texts)
        for forbidden in (
            'torso', 'skills.stop', 'rosbridge', '500 Hz', '20 Hz', 'VOP',
            'avatar/', 'move_components_json', 'MetaClamp', 'URDF', '16UC1',
            'holding_object_possible', 'priority',
        ):
            self.assertNotIn(forbidden, joined)

        # debug_torso_target=true exposes target_*_m in schema and makes visual/direct optional pair.
        dbg_card, _, _ = self._make_card(config={'debug_torso_target': True})
        dbg_schema = dbg_card.get_tool()['inputSchema']
        for key in ('target_x_m', 'target_y_m', 'target_z_m'):
            self.assertIn(key, dbg_schema['properties'])
            self.assertIn(key, dbg_schema['x-action-params']['pick']['params'])
        self.assertEqual(
            ['object_width_m', 'confirm_motion'],
            dbg_schema['x-action-params']['pick']['required'],
        )

    def test_config_yaml_defaults_keep_card_disabled_and_debug_off(self):
        from pathlib import Path
        import yaml

        cfg_path = Path(__file__).resolve().parents[1] / 'config.yaml'
        cfg = yaml.safe_load(cfg_path.read_text(encoding='utf-8'))
        grasp_cfg = cfg['plugins']['dual_arm_grasp']
        self.assertIs(False, grasp_cfg['enabled'])
        self.assertIs(False, grasp_cfg['debug_torso_target'])
        limits = GraspSafetyLimits(grasp_cfg)
        self.assertEqual(8.0, limits.max_force_n)
        self.assertEqual(0.08, limits.lift_height_m)
        self.assertEqual(0.025, limits.squeeze_step_m)
        self.assertEqual(0.04, limits.clearance_m)
        self.assertEqual(-0.28, limits.z_min)
        self.assertEqual('preview', limits.coordinate_space)
        self.assertEqual('contact', limits.place_mode)
        self.assertIsNone(limits.drop_lift_m)

    def test_config_tuning_validation_rejects_out_of_bounds_at_init(self):
        for bad_cfg in (
            {'max_force_n': 25.0},
            {'max_force_n': 1.0},
            {'lift_height_m': 0.50},
            {'squeeze_step_m': 0.05},
            {'clearance_m': 0.20},
            {'coordinate_space': 'invalid'},
            {'place_mode': 'invalid'},
            {'drop_lift_m': 0.30},
            {'table_z_min_m': 0.50},
        ):
            with self.subTest(bad_cfg=bad_cfg):
                with self.assertRaises(ValueError):
                    GraspSafetyLimits(bad_cfg)

    def test_safety_rejections_fail_before_io_or_gate_claim(self):
        # Default mode: direct target_*_m and config-only tuning params are rejected before I/O.
        worker, gate = Mock(), MotionGate()
        card, _, _ = self._make_card(worker, gate)
        default_bad_cases = [
            # Missing point_x/point_y
            {'confirm_motion': True, 'object_width_m': 0.30},
            # Direct target disabled by default
            {'confirm_motion': True, 'object_width_m': 0.30, 'target_x_m': 0.5, 'target_y_m': 0.0, 'target_z_m': 0.0},
            # Point out of [-1, 1]
            {'confirm_motion': True, 'object_width_m': 0.30, 'point_x': 1.5, 'point_y': 0.0},
            # Missing point_y
            {'confirm_motion': True, 'object_width_m': 0.30, 'point_x': 0.0},
            # Width out of bounds
            {'confirm_motion': True, 'object_width_m': 0.02, 'point_x': 0.0, 'point_y': 0.0},
            # Non-finite width
            {'confirm_motion': True, 'object_width_m': float('nan'), 'point_x': 0.0, 'point_y': 0.0},
            # Config-only parameters rejected on pick
            {'confirm_motion': True, 'object_width_m': 0.30, 'point_x': 0.0, 'point_y': 0.0, 'max_force_n': 6.0},
            {'confirm_motion': True, 'object_width_m': 0.30, 'point_x': 0.0, 'point_y': 0.0, 'lift_height_m': 0.05},
            {'confirm_motion': True, 'object_width_m': 0.30, 'point_x': 0.0, 'point_y': 0.0, 'table_z_min_m': -0.10},
            {'confirm_motion': True, 'object_width_m': 0.30, 'point_x': 0.0, 'point_y': 0.0, 'coordinate_space': 'native'},
        ]
        for args in default_bad_cases:
            with self.subTest(mode='default', args=args):
                res = card.dispatch('pick', args)
                self.assertEqual('error', res['state'])
        # Config-only parameters also rejected on place.
        for bad_place in (
            {'confirm_motion': True, 'place_mode': 'release_only'},
            {'confirm_motion': True, 'drop_lift_m': 0.05},
        ):
            self.assertEqual('error', card.dispatch('place', bad_place)['state'])

        # Debug mode: direct torso workspace & span checks still fail closed before I/O.
        dbg_card, _, _ = self._make_card(worker, gate, config={'debug_torso_target': True, 'clearance_m': 0.10})
        dbg_bad_cases = [
            # Both visual and direct
            {'confirm_motion': True, 'object_width_m': 0.30, 'point_x': 0, 'point_y': 0,
             'target_x_m': 0.5, 'target_y_m': 0.0, 'target_z_m': 0.0},
            # Below table guard
            {'confirm_motion': True, 'object_width_m': 0.30, 'target_x_m': 0.5, 'target_y_m': 0.0, 'target_z_m': -0.35},
            # Outside X workspace
            {'confirm_motion': True, 'object_width_m': 0.30, 'target_x_m': 0.95, 'target_y_m': 0.0, 'target_z_m': 0.0},
            # Valid centre (y=0) but width/clearance-derived pre-grasp hands at +/-0.35 exceed [-0.30, 0.30]
            {'confirm_motion': True, 'object_width_m': 0.50,
             'target_x_m': 0.55, 'target_y_m': 0.0, 'target_z_m': -0.05},
            # Valid off-centre target (y=0.18) with clearance=0.10 -> left_pre.y = 0.38 > 0.30
            {'confirm_motion': True, 'object_width_m': 0.20,
             'target_x_m': 0.55, 'target_y_m': 0.18, 'target_z_m': -0.05},
            # Visual pick with impossible lateral span (0.50/2 + 0.10 = 0.35 > 0.30)
            {'confirm_motion': True, 'object_width_m': 0.50, 'point_x': 0.0, 'point_y': 0.0},
        ]
        for args in dbg_bad_cases:
            with self.subTest(mode='debug', args=args):
                res = dbg_card.dispatch('pick', args)
                self.assertEqual('error', res['state'])
        # Tightened config table_z_min_m rejects higher targets too.
        tight_card, _, _ = self._make_card(
            worker, gate, config={'debug_torso_target': True, 'table_z_min_m': -0.05}
        )
        self.assertEqual(
            'error',
            tight_card.dispatch('pick', {
                'confirm_motion': True, 'object_width_m': 0.30,
                'target_x_m': 0.5, 'target_y_m': 0.0, 'target_z_m': -0.10,
            })['state'],
        )
        worker.call.assert_not_called()
        self.assertIsNone(gate.owner)

    def test_visual_pick_rejects_out_of_workspace_pre_grasp_hand_before_motion(self):
        # point_x=0.30 at depth=0.70m deprojects to valid centre y ~ -0.16m,
        # but with object_width_m=0.28 + clearance_m=0.04 -> right_pre.y ~ -0.34m < -0.30m.
        worker = SimulatedGraspWorker(depth_frame=_make_depth_frame(depth_mm=700))
        gate = MotionGate()
        card, events, done = self._make_card(worker, gate, config={'clearance_m': 0.04})
        res = card.dispatch('pick', {
            'confirm_motion': True,
            'point_x': 0.30,
            'point_y': 0.0,
            'object_width_m': 0.28,
        })
        self.assertEqual('running', res['state'])
        self.assertTrue(done.wait(3.0))
        _, status, out, _ = events[-1]
        self.assertEqual('error', status)
        self.assertIn('pre_grasp_right_hand_y_outside_workspace', out['error'])
        self.assertEqual('no_motion', out['physical_outcome'])
        self.assertFalse(any(m in ('skills.start', 'lift.set_target') for m, _ in worker.calls))
        self.assertIsNone(gate.owner)

    def test_info_merges_status_telemetry_projection_and_cancel_closes_telemetry(self):
        from canvas_lifecycle import CanvasCard

        worker = SimulatedGraspWorker(depth_frame=_make_depth_frame(depth_mm=700))
        card, _, _ = self._make_card(worker)
        wrapped = CanvasCard(card)

        # CanvasCard start does NOT start telemetry prematurely.
        self.assertEqual('ready', wrapped.dispatch('start', {})['state'])
        self.assertFalse(worker.telemetry_active)

        # info auto-starts telemetry and returns merged status + telemetry without projection.
        info1 = wrapped.dispatch('info', {})
        self.assertEqual('idle', info1['state'])
        self.assertTrue(worker.telemetry_active)
        self.assertTrue(info1['telemetry']['available'])
        self.assertNotIn('projection', info1)
        self.assertIsNone(info1['latest'])

        # info with point_x/point_y includes torso_xyz and in_workspace.
        info2 = wrapped.dispatch('info', {'point_x': 0.0, 'point_y': 0.0})
        self.assertEqual('idle', info2['state'])
        self.assertTrue(info2['projection']['in_workspace'])
        self.assertEqual(3, len(info2['projection']['torso_xyz']))
        self.assertAlmostEqual(0.70, info2['projection']['depth_m'], places=3)

        # Invalid partial point_x fails before RPC.
        self.assertEqual('error', wrapped.dispatch('info', {'point_x': 0.0})['state'])

        # cancel stops telemetry even when idle.
        cancel_res = wrapped.dispatch('cancel', {})
        self.assertEqual('idle', cancel_res['state'])
        self.assertFalse(worker.telemetry_active)

    def test_direct_pick_stops_at_light_force_and_lifts_synchronously_then_places(self):
        worker = SimulatedGraspWorker(lift_pos=0.10, force_per_squeeze_step=4.5, lift_load_fz=8.0)
        gate = MotionGate()
        card, events, done = self._make_card(worker, gate, config={
            'debug_torso_target': True,
            'max_force_n': 8.0,
            'lift_height_m': 0.08,
            'squeeze_step_m': 0.015,
            'clearance_m': 0.04,
        })
        res = card.dispatch('pick', {
            'confirm_motion': True,
            'target_x_m': 0.55,
            'target_y_m': 0.0,
            'target_z_m': -0.05,
            'object_width_m': 0.32,
        })
        self.assertEqual('running', res['state'])
        self.assertTrue(done.wait(3.0))
        _, status, out, name = events[-1]
        self.assertEqual('completed', status)
        self.assertEqual('dual_arm_grasp', name)
        self.assertTrue(out['ok'])
        self.assertTrue(out['squeeze_force_reached'])
        self.assertGreaterEqual(out['peak_squeeze_force_n'], 8.0)
        self.assertAlmostEqual(0.18, worker.lift_pos, places=4)
        self.assertAlmostEqual(8.0, out['lift_delta_fz_n'], places=1)
        self.assertEqual('loaded', out['payload_state'])
        self.assertIsNone(gate.owner)

        # info reports latest completed pick and holding_object_possible=True.
        after_pick = card.dispatch('info', {})
        self.assertEqual('idle', after_pick['state'])
        self.assertEqual('pick', after_pick['latest']['action'])
        self.assertTrue(after_pick['holding_object_possible'])

        # Verify synchronized dual-arm move_components_json (mode=3, 12-element torso delta).
        skill_starts = [p['instruction'] for m, p in worker.calls if m == 'skills.start']
        dual_moves = [i for i in skill_starts if i['actionId'] == 'move_components_json']
        self.assertGreaterEqual(len(dual_moves), 2)
        self.assertEqual(['left_arm', 'right_arm'], dual_moves[0]['args']['component_names'])
        self.assertEqual(3, dual_moves[0]['args']['mode'])
        self.assertEqual(12, len(dual_moves[0]['args']['delta']))

        # Now place back down (no args): auto-lowers torso by 0.08 m and runs contact place action.
        done.clear()
        res_place = card.dispatch('place', {'confirm_motion': True})
        self.assertEqual('running', res_place['state'])
        self.assertTrue(done.wait(3.0))
        _, status_p, out_p, _ = events[-1]
        self.assertEqual('completed', status_p)
        self.assertTrue(out_p['release_completed'])
        self.assertFalse(out_p['holding_object_possible'])
        self.assertAlmostEqual(0.10, worker.lift_pos, places=4)
        actions = [p['instruction']['actionId'] for m, p in worker.calls if m == 'skills.start']
        self.assertIn('avatar/put_bin_down_with_contact_detection', actions)

    def test_visual_pick_deprojects_depth_and_executes(self):
        worker = SimulatedGraspWorker(depth_frame=_make_depth_frame(depth_mm=700), force_per_squeeze_step=8.5)
        card, events, done = self._make_card(worker, config={'max_force_n': 8.0, 'lift_height_m': 0.05})
        res = card.dispatch('pick', {
            'confirm_motion': True,
            'point_x': 0.0,
            'point_y': 0.0,
            'object_width_m': 0.30,
        })
        self.assertEqual('running', res['state'])
        self.assertTrue(done.wait(3.0))
        _, status, out, _ = events[-1]
        self.assertEqual('completed', status)
        self.assertIsNotNone(out['projection'])
        self.assertAlmostEqual(0.70, out['projection']['depth_m'], places=3)

    def test_collision_force_spike_aborts_and_retains_gate_until_explicit_stop(self):
        # Single squeeze step spikes past 25 N collision abort threshold.
        worker = SimulatedGraspWorker(force_per_squeeze_step=30.0)
        gate = MotionGate()
        card, events, done = self._make_card(worker, gate, config={'debug_torso_target': True})
        card.dispatch('pick', {
            'confirm_motion': True,
            'target_x_m': 0.52,
            'target_y_m': 0.0,
            'target_z_m': -0.05,
            'object_width_m': 0.30,
        })
        self.assertTrue(done.wait(3.0))
        _, status, out, _ = events[-1]
        self.assertEqual('error', status)
        self.assertIn('grasp_force_protection_triggered', out['error'])
        self.assertTrue(out['holding_object_possible'])
        self.assertTrue(out['recovery_required'])
        # Gate stays claimed after unconfirmed error until explicit stop/cancel.
        self.assertIsNotNone(gate.owner)
        card.dispatch('cancel', {})
        self.assertIsNone(gate.owner)

    def test_mid_pick_cancel_stops_skill_closes_telemetry_and_marks_recovery(self):
        unblock = threading.Event()
        worker = SimulatedGraspWorker(block_skill_event=unblock)
        gate = MotionGate()
        card, events, done = self._make_card(worker, gate, config={'debug_torso_target': True})
        card.dispatch('pick', {
            'confirm_motion': True,
            'target_x_m': 0.55,
            'target_y_m': 0.0,
            'target_z_m': -0.05,
            'object_width_m': 0.30,
        })
        # Wait until first skill starts.
        deadline = time.monotonic() + 2.0
        while not worker.skills and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(worker.skills)
        self.assertTrue(worker.telemetry_active)
        cancel_res = card.dispatch('cancel', {})
        self.assertEqual('cancelling', cancel_res['state'])
        self.assertFalse(worker.telemetry_active)
        self.assertTrue(done.wait(3.0))
        _, status, out, _ = events[-1]
        self.assertEqual('cancelled', status)
        self.assertTrue(out['cancelled'])
        self.assertIsNone(gate.owner)

    def test_prepare_release_and_motion_gate_exclusivity(self):
        worker = SimulatedGraspWorker()
        gate = MotionGate()
        card, events, done = self._make_card(worker, gate)
        arm_card = FactoryMotionPlugin({}, worker, gate)

        # Claiming gate from arm_gesture must block dual_arm_grasp.
        gate.claim('other_arm_task')
        blocked = card.dispatch('prepare', {'confirm_motion': True})
        self.assertEqual('error', blocked['state'])
        gate.release('other_arm_task')

        # Prepare works cleanly.
        self.assertEqual('running', card.dispatch('prepare', {'confirm_motion': True})['state'])
        self.assertTrue(done.wait(3.0))
        self.assertEqual('completed', events[-1][1])

        # Release executes 2 synchronized dual-arm steps (unload + 30 deg outward roll + widen).
        done.clear()
        self.assertEqual('running', card.dispatch('release', {'confirm_motion': True})['state'])
        self.assertTrue(done.wait(3.0))
        _, status, out, _ = events[-1]
        self.assertEqual('completed', status)
        self.assertTrue(out['release_completed'])
        self.assertEqual(2, len(out['steps']))
        self.assertIsNotNone(arm_card.get_tool())

    def test_failed_skills_stop_during_cancel_retains_gate_and_reports_unknown(self):
        unblock = threading.Event()
        worker = SimulatedGraspWorker(block_skill_event=unblock)
        orig_call = worker.call

        def flaky_call(method, **params):
            if method == 'skills.stop':
                raise RuntimeError('stop_transport_failed')
            return orig_call(method, **params)

        worker.call = flaky_call
        gate = MotionGate()
        card, events, done = self._make_card(worker, gate, config={'debug_torso_target': True})
        card.dispatch('pick', {
            'confirm_motion': True,
            'target_x_m': 0.55,
            'target_y_m': 0.0,
            'target_z_m': -0.05,
            'object_width_m': 0.30,
        })
        deadline = time.monotonic() + 2.0
        while not worker.skills and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(worker.skills)

        cancel_res = card.dispatch('cancel', {})
        self.assertEqual('error', cancel_res['state'])
        self.assertEqual('unknown', cancel_res['physical_state'])
        self.assertFalse(cancel_res['terminal_confirmed'])
        self.assertIsNotNone(gate.owner)

        # Once the underlying skill finishes or a later stop succeeds, recovery completes.
        unblock.set()
        self.assertTrue(done.wait(3.0))
        self.assertIsNone(gate.owner)

    def test_failed_lift_hold_during_cancel_retains_gate_and_reports_unknown(self):
        lift_started = threading.Event()
        worker = SimulatedGraspWorker(lift_pos=0.10, force_per_squeeze_step=9.0)
        orig_call = worker.call

        def flaky_lift_call(method, **params):
            if method == 'lift.set_target':
                lift_started.set()
                return {'accepted': True}
            if method == 'lift.status' and lift_started.is_set():
                # Keep position away from target so lift waits for cancel.
                return {'position': 0.11, 'limits_m': [-0.35, 0.40], 'within_limits': True}
            if method == 'lift.hold':
                raise RuntimeError('lift_hold_failed')
            return orig_call(method, **params)

        worker.call = flaky_lift_call
        gate = MotionGate()
        card, events, done = self._make_card(
            worker, gate, config={'debug_torso_target': True, 'lift_height_m': 0.08}
        )
        card.dispatch('pick', {
            'confirm_motion': True,
            'target_x_m': 0.55,
            'target_y_m': 0.0,
            'target_z_m': -0.05,
            'object_width_m': 0.30,
        })
        self.assertTrue(lift_started.wait(2.0))

        cancel_res = card.dispatch('cancel', {})
        self.assertEqual('error', cancel_res['state'])
        self.assertEqual('unknown', cancel_res['physical_state'])
        self.assertFalse(cancel_res['terminal_confirmed'])
        self.assertTrue(done.wait(3.0))
        _, status, out, _ = events[-1]
        self.assertEqual('error', status)
        self.assertEqual('unknown', out['physical_outcome'])
        self.assertIsNotNone(gate.owner)

        # After lift.hold recovers, explicit cancel releases the gate.
        worker.call = orig_call
        card.dispatch('cancel', {})
        self.assertIsNone(gate.owner)

    def test_non_torso_or_missing_eef_frame_rejected_before_motion(self):
        for left_frame, right_frame in (
            ('', 'torso'),
            (None, 'torso'),
            ('base_link', 'torso'),
            ('torso', 'camera_link'),
            ('torso', ''),
        ):
            with self.subTest(left_frame=left_frame, right_frame=right_frame):
                worker = SimulatedGraspWorker(left_frame_id=left_frame, right_frame_id=right_frame)
                gate = MotionGate()
                card, events, done = self._make_card(worker, gate, config={'debug_torso_target': True})
                res = card.dispatch('pick', {
                    'confirm_motion': True,
                    'target_x_m': 0.55,
                    'target_y_m': 0.0,
                    'target_z_m': -0.05,
                    'object_width_m': 0.30,
                })
                self.assertEqual('running', res['state'])
                self.assertTrue(done.wait(3.0))
                _, status, out, _ = events[-1]
                self.assertEqual('error', status)
                self.assertIn('eef_frame_mismatch', out['error'])
                self.assertEqual('no_motion', out['physical_outcome'])
                self.assertFalse(any(m in ('skills.start', 'lift.set_target') for m, _ in worker.calls))
                self.assertIsNone(gate.owner)

    def test_in_flight_light_force_threshold_sends_skills_stop_before_step_completes(self):
        # Squeeze step stays running for 20 polls; wrench crosses 8 N on poll 2 while still running.
        worker = SimulatedGraspWorker(
            lift_pos=0.10,
            in_flight_squeeze_force_on_poll=(2, 9.5, 20),
        )
        gate = MotionGate()
        card, events, done = self._make_card(
            worker, gate, config={'debug_torso_target': True, 'max_force_n': 8.0, 'lift_height_m': 0.05}
        )
        res = card.dispatch('pick', {
            'confirm_motion': True,
            'target_x_m': 0.55,
            'target_y_m': 0.0,
            'target_z_m': -0.05,
            'object_width_m': 0.30,
        })
        self.assertEqual('running', res['state'])
        self.assertTrue(done.wait(3.0))
        _, status, out, _ = events[-1]
        self.assertEqual('completed', status)
        self.assertTrue(out['squeeze_force_reached'])
        self.assertEqual(1, out['squeeze_steps'])
        # Confirm skills.stop was issued mid-flight for the squeeze action instead of waiting for succeeded.
        stops = [p['action_id'] for m, p in worker.calls if m == 'skills.stop']
        self.assertEqual(1, len(stops))
        self.assertEqual('stopped', worker.skills[stops[0]]['state'])
        self.assertLess(worker.skill_polls[stops[0]], 20)
        self.assertIsNone(gate.owner)

    def test_in_flight_collision_abort_sends_skills_stop_immediately(self):
        # Wrench crosses 25 N collision abort threshold on poll 2 while squeeze step is still running.
        worker = SimulatedGraspWorker(
            lift_pos=0.10,
            in_flight_squeeze_force_on_poll=(2, 28.0, 20),
        )
        gate = MotionGate()
        card, events, done = self._make_card(
            worker, gate, config={'debug_torso_target': True, 'max_force_n': 8.0}
        )
        card.dispatch('pick', {
            'confirm_motion': True,
            'target_x_m': 0.55,
            'target_y_m': 0.0,
            'target_z_m': -0.05,
            'object_width_m': 0.30,
        })
        self.assertTrue(done.wait(3.0))
        _, status, out, _ = events[-1]
        self.assertEqual('error', status)
        self.assertIn('grasp_force_protection_triggered', out['error'])
        stops = [p['action_id'] for m, p in worker.calls if m == 'skills.stop']
        self.assertTrue(stops)
        self.assertEqual('stopped', worker.skills[stops[0]]['state'])
        self.assertLess(worker.skill_polls[stops[0]], 20)
        self.assertIsNotNone(gate.owner)
        card.dispatch('cancel', {})
        self.assertIsNone(gate.owner)

    def test_pick_fails_without_lift_when_squeeze_force_never_reached(self):
        # Object absent or zero force reading: squeeze travel exhausts with peak_fy == 0 < 8 N.
        worker = SimulatedGraspWorker(lift_pos=0.10, force_per_squeeze_step=0.0)
        gate = MotionGate()
        card, events, done = self._make_card(
            worker, gate, config={'debug_torso_target': True, 'max_force_n': 8.0, 'lift_height_m': 0.08}
        )
        card.dispatch('pick', {
            'confirm_motion': True,
            'target_x_m': 0.55,
            'target_y_m': 0.0,
            'target_z_m': -0.05,
            'object_width_m': 0.30,
        })
        self.assertTrue(done.wait(3.0))
        _, status, out, _ = events[-1]
        self.assertEqual('error', status)
        self.assertIn('grasp_force_not_reached', out['error'])
        self.assertFalse(any(m == 'lift.set_target' for m, _ in worker.calls))
        self.assertAlmostEqual(0.10, worker.lift_pos, places=4)
        self.assertTrue(out['holding_object_possible'])
        self.assertTrue(out['recovery_required'])
        self.assertIsNotNone(gate.owner)
        card.dispatch('cancel', {})
        self.assertIsNone(gate.owner)

    def test_immediate_completion_approach_collision_aborts_before_squeeze(self):
        # Dual-arm approach completes immediately on first poll while causing a 30 N collision spike.
        worker = SimulatedGraspWorker(lift_pos=0.10)
        orig_call = worker.call

        def spike_on_approach(method, **params):
            res = orig_call(method, **params)
            if method == 'skills.start' and params['instruction']['actionId'] == 'move_components_json':
                worker.left_ft[0] += 30.0
            return res

        worker.call = spike_on_approach
        gate = MotionGate()
        card, events, done = self._make_card(worker, gate, config={'debug_torso_target': True})
        card.dispatch('pick', {
            'confirm_motion': True,
            'target_x_m': 0.55,
            'target_y_m': 0.0,
            'target_z_m': -0.05,
            'object_width_m': 0.30,
        })
        self.assertTrue(done.wait(3.0))
        _, status, out, _ = events[-1]
        self.assertEqual('error', status)
        self.assertIn('grasp_force_protection_triggered', out['error'])
        moves = [p['instruction'] for m, p in worker.calls if m == 'skills.start']
        # Must abort immediately after the single approach move without entering squeeze.
        self.assertEqual(1, len(moves))
        self.assertEqual('move_components_json', moves[0]['actionId'])
        self.assertIsNotNone(gate.owner)
        card.dispatch('cancel', {})
        self.assertIsNone(gate.owner)

    def test_pre_existing_high_wrench_rejected_before_motion(self):
        # If either wrist already reports >= 25 N before pick begins, fail closed without moving.
        for left_ft, right_ft in (
            ([30.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
            ([0.0, 0.0, 0.0], [0.0, 26.0, 0.0]),
            ([18.0, 18.0, 0.0], [0.0, 0.0, 0.0]),  # norm ~ 25.46 N >= 25 N
        ):
            with self.subTest(left_ft=left_ft, right_ft=right_ft):
                worker = SimulatedGraspWorker(initial_left_ft=left_ft, initial_right_ft=right_ft)
                gate = MotionGate()
                card, events, done = self._make_card(worker, gate, config={'debug_torso_target': True})
                res = card.dispatch('pick', {
                    'confirm_motion': True,
                    'target_x_m': 0.55,
                    'target_y_m': 0.0,
                    'target_z_m': -0.05,
                    'object_width_m': 0.30,
                })
                self.assertEqual('running', res['state'])
                self.assertTrue(done.wait(3.0))
                _, status, out, _ = events[-1]
                self.assertEqual('error', status)
                self.assertIn('grasp_force_protection_triggered', out['error'])
                self.assertEqual('no_motion', out['physical_outcome'])
                self.assertFalse(any(m in ('skills.start', 'lift.set_target') for m, _ in worker.calls))
                self.assertIsNone(gate.owner)

    def test_cumulative_absolute_wrench_aborts_even_when_delta_below_limit(self):
        # Safe initial 18 N baseline plus 9 N squeeze delta reaches 27 N absolute >= 25 N limit.
        worker = SimulatedGraspWorker(
            lift_pos=0.10,
            initial_left_ft=[0.0, 18.0, 0.0],
            force_per_squeeze_step=9.0,
        )
        gate = MotionGate()
        card, events, done = self._make_card(
            worker, gate, config={'debug_torso_target': True, 'max_force_n': 8.0, 'lift_height_m': 0.08}
        )
        card.dispatch('pick', {
            'confirm_motion': True,
            'target_x_m': 0.55,
            'target_y_m': 0.0,
            'target_z_m': -0.05,
            'object_width_m': 0.30,
        })
        self.assertTrue(done.wait(3.0))
        _, status, out, _ = events[-1]
        self.assertEqual('error', status)
        self.assertIn('grasp_force_protection_triggered', out['error'])
        self.assertFalse(any(m == 'lift.set_target' for m, _ in worker.calls))
        self.assertIsNotNone(gate.owner)
        card.dispatch('cancel', {})
        self.assertIsNone(gate.owner)

    def test_plugin_contract_prefix_start_and_removed_actions_return_none(self):
        card, _, _ = self._make_card()
        self.assertEqual('dual_arm_grasp', DualArmGraspPlugin.PREFIX)
        self.assertEqual(DualArmGraspPlugin.PREFIX, DualArmGraspPlugin.NAME)
        self.assertEqual({'state': 'ready'}, card.start())
        for removed in ('observe', 'action_status', 'move_joints', 'unknown_action'):
            self.assertIsNone(card.dispatch(removed, {}))

    def test_allow_empty_eef_frame_id_accepts_empty_but_still_rejects_mismatched_or_missing(self):
        # Verified Y1 firmware emits header.frame_id="" for X_TorsoEE poses.
        worker_ok = SimulatedGraspWorker(
            lift_pos=0.10, force_per_squeeze_step=9.0, left_frame_id='', right_frame_id=''
        )
        card, events, done = self._make_card(worker_ok, config={
            'allow_empty_eef_frame_id': True,
            'debug_torso_target': True,
            'lift_height_m': 0.05,
        })
        res = card.dispatch('pick', {
            'confirm_motion': True,
            'target_x_m': 0.55,
            'target_y_m': 0.0,
            'target_z_m': -0.05,
            'object_width_m': 0.30,
        })
        self.assertEqual('running', res['state'])
        self.assertTrue(done.wait(3.0))
        self.assertEqual('completed', events[-1][1])

        # Non-empty wrong frame or missing header must still fail closed before motion.
        for left_frame, right_frame in (('base_link', ''), (None, ''), ('', 'camera_link')):
            with self.subTest(left_frame=left_frame, right_frame=right_frame):
                worker_bad = SimulatedGraspWorker(left_frame_id=left_frame, right_frame_id=right_frame)
                gate = MotionGate()
                card_bad, ev_bad, done_bad = self._make_card(
                    worker_bad, gate, config={'allow_empty_eef_frame_id': True, 'debug_torso_target': True}
                )
                card_bad.dispatch('pick', {
                    'confirm_motion': True,
                    'target_x_m': 0.55,
                    'target_y_m': 0.0,
                    'target_z_m': -0.05,
                    'object_width_m': 0.30,
                })
                self.assertTrue(done_bad.wait(3.0))
                self.assertEqual('error', ev_bad[-1][1])
                self.assertIn('eef_frame_mismatch', ev_bad[-1][2]['error'])
                self.assertEqual('no_motion', ev_bad[-1][2]['physical_outcome'])
                self.assertIsNone(gate.owner)

    def test_native_skills_cleans_up_terminal_workflow_once(self):
        from native_skills import NativeSkills
        deleted = []
        rpc = Mock()

        def fake_call(board, service, method, args=None):
            if method == 'ListSkills':
                return {'ok': {'value': [{'package_id': 'atomic', 'metadata': {'skill_id': 'Motion', 'version': 1}}]}}
            if method == 'InFlightWorkflowStatus':
                return {'current_none': {}}
            if method == 'CreateWorkflow':
                return {'ok': {'id': 'wf-42'}}
            if method == 'StartWorkflow':
                return {'ok': {}}
            if method == 'ObserveWorkflowStatus':
                return {'current': {'state': 'WORKFLOW_STATE_SUCCEEDED', 'active_skill_status': {'success_result': {}}}}
            if method == 'DeleteWorkflows':
                deleted.append(args['workflow_ids'])
                return {}
            raise AssertionError(f'unexpected rpc {method}')

        rpc.call.side_effect = fake_call
        skills = NativeSkills(rpc)
        skills.call('skills.start', {'action_id': 'a1', 'skill': 'Motion', 'instruction': {'actionId': 'avatar/clamp_avatar_ready'}})
        st1 = skills.call('skills.status', {'action_id': 'a1'})
        st2 = skills.call('skills.status', {'action_id': 'a1'})
        self.assertEqual('succeeded', st1['state'])
        self.assertEqual('succeeded', st2['state'])
        self.assertEqual([['wf-42']], deleted)


if __name__ == '__main__':
    unittest.main()
