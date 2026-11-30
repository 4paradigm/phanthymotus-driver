"""Relocalization relies on held chassis feedback, independent of upper ROS."""
import importlib.util
import math
import random
import hashlib
import tempfile
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

spec = importlib.util.spec_from_file_location('map_relocalize',
    Path(__file__).resolve().parents[1]/'host/map_relocalize.py')
helper = importlib.util.module_from_spec(spec)
spec.loader.exec_module(helper)


class RelocalizationHoldTests(unittest.TestCase):
    @unittest.skipUnless(importlib.util.find_spec('numpy'), 'ROS NumPy is required for grid search')
    def test_saved_keyframe_resolves_without_ros_or_trusting_old_pose(self):
        beams, grid, score, expected = self.global_scene()
        keyframe={'beams':beams,'stamp':100.,'pose':{'x':-100.,'y':30.,'yaw':-2.}}
        with patch.object(helper,'saved_grid',return_value=(grid,(0.,0.,0.),.05)):
            result=helper.main({'operation':'resolve_mapping_tag','args':{
                'map_name':'new','grid_sha256':'expected','keyframe':keyframe}})
        self.assertEqual(result['state'],'resolved')
        self.assertEqual(result['grid_sha256'],'expected')
        self.assertEqual(result['stamp'],100.)
        self.assertLess(helper.separation(tuple(result['pose'][k] for k in ('x','y','yaw')),expected)[0],.15)

    @unittest.skipUnless(importlib.util.find_spec('numpy'), 'ROS NumPy is required for grid search')
    def test_saved_grid_checks_identity_and_ros_pixel_orientation(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            pgm=b'P5\n# comment\n2 2\n255\n'+bytes([0,254,205,254])
            metadata=b'resolution: 0.05\norigin: [1, 2, 0.4]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
            (root/'new.pgm').write_bytes(pgm);(root/'new.yaml').write_bytes(metadata)
            digest=hashlib.sha256(b'.pgm'+pgm+b'.yaml'+metadata).hexdigest()
            cells,origin,resolution=helper.saved_grid('new',digest,root)
            self.assertEqual(cells.tolist(),[[-1,0],[100,0]])
            self.assertEqual(origin,(1.,2.,.4));self.assertEqual(resolution,.05)
            with self.assertRaisesRegex(ValueError,'changed'):
                helper.saved_grid('new','wrong',root)
            with self.assertRaisesRegex(ValueError,'invalid_map_name'):
                helper.saved_grid('../new',digest,root)

    @unittest.skipUnless(importlib.util.find_spec('numpy'), 'ROS NumPy is required for grid search')
    def test_global_search_finds_pose_far_from_obsolete_mapping_anchor(self):
        beams, grid, score, expected = self.global_scene()
        result, pose = helper.global_estimate(score, grid, beams, (0., 0., 0.), .05)
        self.assertEqual(result['state'], 'matched')
        self.assertGreaterEqual(result['scan_match'], .8)
        distance, angle = helper.separation(pose, expected)
        self.assertLess(distance, .15)
        self.assertLess(angle, math.radians(5))

    @unittest.skipUnless(importlib.util.find_spec('numpy'), 'ROS NumPy is required for grid search')
    def test_global_search_rejects_two_identical_locations(self):
        beams, grid, score, expected = self.global_scene(twin=True)
        result, pose = helper.global_estimate(score, grid, beams, (0., 0., 0.), .05)
        self.assertEqual(result['state'], 'no_distinct_global_match')
        self.assertIsNone(pose)

    @unittest.skipUnless(importlib.util.find_spec('numpy'), 'ROS NumPy is required for grid search')
    def test_global_search_rejects_low_confidence_even_when_unique(self):
        beams, grid, score, expected = self.global_scene()
        result, pose = helper.global_estimate(lambda p: .7*score(p), grid, beams, (0., 0., 0.), .05)
        self.assertEqual(result['state'], 'no_distinct_global_match')
        self.assertIsNone(pose)

    @unittest.skipUnless(importlib.util.find_spec('numpy'), 'ROS NumPy is required for grid search')
    def test_global_search_deadline_returns_no_pose(self):
        with patch.object(helper.time, 'monotonic', side_effect=[0., 11.]):
            result, pose = helper.global_estimate(lambda p: 1., [[0]*10 for _ in range(10)],
                                                  [(1., 0.)], (0., 0., 0.), .05)
        self.assertEqual(result['state'], 'global_search_timeout')
        self.assertIsNone(pose)

    @staticmethod
    def global_scene(twin=False):
        rng = random.Random(13)
        beams = [(rng.uniform(.4, 1.3)*math.cos(a), rng.uniform(.4, 1.3)*math.sin(a))
                 for a in (rng.uniform(-math.pi, math.pi) for _ in range(100))]
        grid = [[0]*160 for _ in range(80)]
        expected = (2., 2., math.pi/2)
        for x, y in [expected[:2]]+([(6., 2.)] if twin else []):
            for px, py in beams:
                grid[math.floor((y+px)/.05)][math.floor((x-py)/.05)] = 100
        occupied = {(x+dx,y+dy) for y,row in enumerate(grid) for x,value in enumerate(row)
                    if value == 100 for dx in (-1,0,1) for dy in (-1,0,1)}
        def score(pose):
            x,y,a=pose;c,s=math.cos(a),math.sin(a)
            return sum((math.floor((x+c*px-s*py)/.05),math.floor((y+s*px+c*py)/.05))
                       in occupied for px,py in beams)/len(beams)
        return beams, grid, score, expected

    def test_only_fresh_held_stationary_chassis_passes(self):
        for held, age, speed, expected in (
                (True, .1, 0., True), (False, .1, 0., False),
                (True, .6, 0., False), (True, -.1, 0., False),
                (True, .1, .02, False), (True, .1, float('nan'), False)):
            with self.subTest(held=held, age=age, speed=speed):
                odom = NS(header=NS(stamp=NS(to_sec=lambda: 10.-age)),
                    twist=NS(twist=NS(linear=NS(x=speed, y=0.), angular=NS(z=0.))))
                self.assertEqual(helper.stationary_hold(NS(soft_estop=held), odom, 10.), expected)

    def test_tf_warmup_uses_a_new_scan_at_its_actual_stamp(self):
        old = NS(header=NS(frame_id='laser', stamp=1))
        fresh = NS(header=NS(frame_id='laser', stamp=2))
        transform = Mock(side_effect=[LookupError(), (0., 0., 0.)])
        with patch.object(helper.time, 'monotonic', side_effect=[0., .1, .2]):
            scan, mounting = helper.scan_with_transform(Mock(side_effect=[old, fresh]), transform, (LookupError,))
        self.assertIs(scan, fresh)
        self.assertEqual(mounting, (0., 0., 0.))
        self.assertEqual(transform.call_args.args, ('base_link', 'laser', 2))

    def test_missing_tf_stays_unconfirmed(self):
        scan = NS(header=NS(frame_id='laser', stamp=1))
        with patch.object(helper.time, 'monotonic', side_effect=[0., .1, 4.]):
            self.assertEqual(helper.scan_with_transform(lambda: scan,
                Mock(side_effect=LookupError()), (LookupError,)), (None, None))

