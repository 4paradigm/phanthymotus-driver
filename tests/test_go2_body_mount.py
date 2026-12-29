"""Go2 dynamic camera body mount: geometry, pose gating and per-frame samples."""
import importlib.util
import math
from pathlib import Path
import sys
import types
import unittest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

_spec = importlib.util.spec_from_file_location('go2_body_mount_test', ROOT / 'unitree/go2/body_mount.py')
body_mount = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = body_mount
_spec.loader.exec_module(body_mount)

MOUNT = {'forward_m': 0.30, 'left_m': 0.02, 'up_m': 0.10, 'pitch_down_deg': 15.0,
         'measured_on': '2026-12-18'}


def apply(m, v, w=1.0):
    return [sum(m[i][k] * x for k, x in enumerate((*v, w))) for i in range(3)]


def optical_axis_down_deg(m):
    """How far below horizontal the camera's optical z axis points."""
    x, _, z = apply(m, (0., 0., 1.), w=0.)
    return math.degrees(math.atan2(-z, x))


def state(height=0.32, roll=0.0, pitch=0.0):
    return types.SimpleNamespace(body_height=height,
                                 imu_state=types.SimpleNamespace(rpy=[roll, pitch, 0.4]))


class ConfigTests(unittest.TestCase):
    def test_unmeasured_mount_is_none(self):
        self.assertIsNone(body_mount.parse_config(None))

    def test_valid_mount_round_trips(self):
        self.assertEqual(body_mount.parse_config(MOUNT), MOUNT)

    def test_rejects_unmodelled_axes_and_misspelled_fields(self):
        for key in ('roll_deg', 'yaw_deg', 'lateral_m'):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                body_mount.parse_config({**MOUNT, key: 3})

    def test_rejects_what_cannot_be_a_measured_mount(self):
        for bad in ({**MOUNT, 'up_m': 'high'}, {**MOUNT, 'forward_m': float('nan')},
                    {**MOUNT, 'left_m': True}, {**MOUNT, 'forward_m': 1.5},
                    {**MOUNT, 'pitch_down_deg': 120}, {**MOUNT, 'measured_on': ' '},
                    {k: v for k, v in MOUNT.items() if k != 'pitch_down_deg'}, [1, 2]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                body_mount.parse_config(bad)


class GeometryTests(unittest.TestCase):
    def test_level_camera_looks_forward_with_right_and_down_mapped(self):
        m = body_mount.body_from_optical({**MOUNT, 'pitch_down_deg': 0.})
        self.assertEqual([round(v, 9) for v in apply(m, (0., 0., 1.), w=0.)], [1, 0, 0])
        self.assertEqual([round(v, 9) for v in apply(m, (1., 0., 0.), w=0.)], [0, -1, 0])
        self.assertEqual([round(v, 9) for v in apply(m, (0., 1., 0.), w=0.)], [0, 0, -1])
        self.assertEqual(apply(m, (0., 0., 0.)), [0.30, 0.02, 0.10])

    def test_mount_pitch_tilts_the_optical_axis_down(self):
        m = body_mount.body_from_optical(MOUNT)
        self.assertAlmostEqual(optical_axis_down_deg(m), 15.0)

    def test_ground_projection_lifts_by_body_height(self):
        m = body_mount.ground_projected(body_mount.body_from_optical(MOUNT), 0.32, 0., 0.)
        self.assertAlmostEqual(apply(m, (0., 0., 0.))[2], 0.42)

    def test_nose_down_trunk_pitch_adds_to_the_mount_pitch(self):
        # Positive IMU pitch is nose down (rotation about +y, the left axis).
        m = body_mount.ground_projected(body_mount.body_from_optical(MOUNT), 0.32, 0., math.radians(5))
        self.assertAlmostEqual(optical_axis_down_deg(m), 20.0)

    def test_floor_seen_by_the_camera_lands_at_zero_height(self):
        """The property navi relies on: floor pixels project to z = 0."""
        pitch = math.radians(4)
        m = body_mount.ground_projected(body_mount.body_from_optical(MOUNT), 0.30, math.radians(2), pitch)
        cam = apply(m, (0., 0., 0.))
        # A ray 25 deg below the optical axis, straight ahead in the image.
        ray = apply(m, (0., math.sin(math.radians(25)), math.cos(math.radians(25))), w=0.)
        t = -cam[2] / ray[2]
        hit = [c + t * r for c, r in zip(cam, ray)]
        self.assertAlmostEqual(hit[2], 0.0)
        self.assertGreater(hit[0], 0.0)

    def test_result_is_rigid(self):
        m = body_mount.ground_projected(body_mount.body_from_optical(MOUNT), 0.3, 0.1, -0.2)
        r = [row[:3] for row in m[:3]]
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(sum(r[k][i] * r[k][j] for k in range(3)), float(i == j))
        self.assertEqual(m[3], [0., 0., 0., 1.])


class PoseCacheTests(unittest.TestCase):
    def setUp(self):
        self.now = 10_000_000_000
        self.cache = body_mount.PoseCache(clock=lambda: self.now)

    def test_no_state_yet(self):
        pose, reason = self.cache.at(self.now)
        self.assertIsNone(pose)
        self.assertIn('sportmodestate', reason)

    def test_fresh_standing_pose_is_used(self):
        self.cache.on_state(state(pitch=0.05))
        pose, reason = self.cache.at(self.now + 50_000_000)
        self.assertIsNone(reason)
        self.assertEqual((pose['height_m'], pose['pitch_rad']), (0.32, 0.05))

    def test_stale_pose_is_refused(self):
        self.cache.on_state(state())
        pose, reason = self.cache.at(self.now + 150_000_000)
        self.assertIsNone(pose)
        self.assertIn('stale', reason)

    def test_one_queued_usb2_frame_cannot_use_a_newer_pose(self):
        self.cache.on_state(state())
        self.assertIsNotNone(self.cache.at(self.now - 100_000_000)[0])
        pose, reason = self.cache.at(self.now - 1_000_000_000 // 6)
        self.assertIsNone(pose)
        self.assertIn('stale', reason)

    def test_lying_down_is_not_a_mount(self):
        self.cache.on_state(state(height=0.06))
        pose, reason = self.cache.at(self.now)
        self.assertIsNone(pose)
        self.assertIn('standing', reason)

    def test_malformed_and_non_finite_states_are_ignored(self):
        self.cache.on_state(state())
        self.cache.on_state(state(pitch=float('nan')))
        self.cache.on_state(types.SimpleNamespace())
        self.assertEqual(self.cache.at(self.now)[0]['pitch_rad'], 0.0)


class SampleTests(unittest.TestCase):
    matrix = body_mount.body_from_optical(MOUNT)

    def make(self, pose, reason=None):
        return body_mount.sample(frame_id='robot_depth_optical', epoch='go2-ext-camera-x',
                                 stamp_ns=123, body_from_camera=self.matrix, pose=pose, reason=reason)

    def test_available_sample_carries_identity_and_matrix(self):
        out = self.make({'height_m': 0.32, 'roll_rad': 0., 'pitch_rad': 0.})
        decl = body_mount.declaration(topic='/robot/ext_camera/a/depth/body_mount',
                                      frame_id='robot_depth_optical', epoch='go2-ext-camera-x')
        for key in ('schema', 'mode', 'length_unit', 'transform_direction', 'parent_frame',
                    'child_frame', 'epoch', 'version'):
            self.assertEqual(out[key], decl[key])
        self.assertEqual((out['status'], out['stamp_ns'], out['stamp_source'], out['clock_id']),
                         ('available', 123, 'measurement', body_mount.CLOCK_ID))
        self.assertIs(out['accuracy_validated'], False)
        self.assertAlmostEqual(out['matrix'][2][3], 0.42)

    def test_missing_pose_is_unavailable_with_its_reason(self):
        out = self.make(None, 'body pose is stale relative to the depth frame')
        self.assertEqual(out['status'], 'unavailable')
        self.assertIn('stale', out['reason'])
        self.assertNotIn('matrix', out)


if __name__ == '__main__':
    unittest.main()
