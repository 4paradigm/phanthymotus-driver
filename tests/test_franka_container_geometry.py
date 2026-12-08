"""Container measurement without camera hardware or motion."""
import sys
from pathlib import Path
import unittest
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'franka/fr3')]
from franka.fr3.pick_place.container_geometry import measure


class ContainerGeometryTests(unittest.TestCase):
    def fixture(self, height=45.):
        h,w=240,320
        image=np.full((h,w,3),210,np.uint8)
        image[50:190,80:240]=[65,105,155]
        depth=np.full((h,w),1000,np.uint16)
        depth[50:190,80:240]=int(1000-height)
        depth[60:180,90:230]=995
        pose=np.diag([1.,-1.,-1.,1.]);pose[2,3]=1.
        obs=dict(jpeg=cv2.imencode('.jpg',image)[1].tobytes(),result={'observation_id':'test'},
                 metadata=dict(O_T_EE=pose.flatten(order='F').tolist(), width=w, height=h,
                    arm_endpoint='arm', input_identity=dict(camera_serial='rgbd', session_id='test'),
                    depth_aligned_to='color', depth_encoding='zlib/uint16-le',
                    calibration=dict(serial_number='rgbd', session_id='test',
                        rgb_intrinsics=dict(width=w, height=h, fx=300., fy=300., ppx=160., ppy=120., coeffs=[0]*5))))
        scene=dict(table_normal_base=[0,0,1],table_point_base_mm=[0,0,0],centre_base_mm=[-150,30,20])
        return obs,scene,dict(EE_T_camera=np.eye(4).tolist(), robot_ip='arm', camera_serial='rgbd'),depth

    def estimate(self, height=45., change=None):
        obs,scene,handeye,depth=self.fixture(height)
        if change: change(depth)
        return measure(obs,scene,handeye,[0,0],depth=depth)

    def test_new_container_height_is_measured_not_saved(self):
        for height in (25.,45.,95.):
            result=self.estimate(height)
            self.assertAlmostEqual(result['measured_rim_height_mm'],height,places=4)
            self.assertGreater(result['opening_clearance_mm'],100)
            self.assertEqual(result['observation_id'],'test')

    def test_relative_target_selects_the_correct_surface(self):
        from franka.fr3.pick_place.placement_detection import resolve_placement
        from franka.fr3.pick_place.transfer import destination

        obs, scene, eye, depth = self.fixture()
        obs['result']['objects'] = [dict(position=[0, 0])]
        options = dict(displacement_mm=[175, 20])
        target = resolve_placement(obs, scene, eye, options, depth)
        np.testing.assert_allclose(target['container_geometry']['opening_point_base_mm'], [25, 10, 45], atol=.01)
        np.testing.assert_allclose(destination(obs, scene, eye, dict(options, **target)), [.175, -.02, 0])
        self.assertEqual(resolve_placement(obs, scene, eye, dict(displacement_mm=[-250, 0]), depth),
                         dict(placement_mode='table'))
        with self.assertRaisesRegex(ValueError, 'outside the observed tabletop'):
            resolve_placement(obs, scene, eye, dict(displacement_mm=[900, 0]), depth)

    def test_absolute_destination_resolves_opening_table_and_ambiguous_depth(self):
        from franka.fr3.pick_place.placement_detection import resolve_placement

        obs, scene, eye, depth = self.fixture()
        self.assertEqual(resolve_placement(obs, scene, eye, dict(target_position=[0, 0]), depth)['placement_mode'],
                         'container')
        obs['result']['objects'] = [dict(position=[0, 0])]
        for position, mode in (([.1, .1], 'container'), ([.7, -.6], 'table')):
            self.assertEqual(resolve_placement(obs, scene, eye, dict(target_position=position), depth)['placement_mode'],
                             mode)
        with self.assertRaisesRegex(ValueError, 'container rim'):
            resolve_placement(obs, scene, eye, dict(target_position=[-.48, 0]), depth)
        obs['object_boxes'] = [dict(bbox=[80, 50, 240, 190])]
        depth[50:190, 80:240] = 1000
        with self.assertRaisesRegex(ValueError, 'without a verified opening'):
            resolve_placement(obs, scene, eye, dict(target_position=[0, 0]), depth)
        depth[:50, :] = 0
        with self.assertRaisesRegex(ValueError, 'lacks reliable tabletop depth'):
            resolve_placement(obs, scene, eye, dict(target_position=[.7, -.8]), depth)

    def test_confirmed_opening_does_not_search_again_from_the_destination(self):
        from unittest.mock import patch
        from franka.fr3.pick_place.container_observation import measured_openings
        from franka.fr3.pick_place.placement_detection import resolve_placement

        obs, scene, eye, depth = self.fixture()
        detected = dict(name='box', position=[0, 0], bbox_area_px2=22400)
        obs['result']['objects'] = [detected]
        destination = dict(target_position=[.006, -.01])
        opening = measure(obs, scene, eye, detected['position'], depth=depth)
        duplicate = dict(opening, bbox=[81, 50, 160, 140])
        replies = [[(detected, opening)], [(destination, duplicate)]]
        with patch('franka.fr3.pick_place.placement_detection.measured_openings', side_effect=replies) as scan:
            result = resolve_placement(obs, scene, eye, destination, depth)
        self.assertEqual(result['placement_mode'], 'container')
        scan.assert_called_once_with(obs, scene, eye, [detected], depth)

        obs['result']['objects'] = []
        with patch('franka.fr3.pick_place.placement_detection.measured_openings', wraps=measured_openings) as scan:
            result = resolve_placement(obs, scene, eye, destination, depth)
        self.assertEqual(result['placement_mode'], 'container')
        self.assertEqual(scan.call_args.args[3], [dict(position=destination['target_position'], bbox_area_px2=0)])

    def test_nearly_identical_openings_are_merged_without_merging_distinct_ones(self):
        from unittest.mock import patch
        from franka.fr3.pick_place.container_observation import measured_openings

        obs, scene, eye, depth = self.fixture()
        box, orange, other, taller = [dict(position=[i / 10, 0]) for i in range(4)]
        opening = measure(obs, scene, eye, [0, 0], depth=depth)
        points = np.asarray(opening['opening_boundary_px'])
        x, y, w, h = opening['bbox']
        duplicate = dict(opening, bbox=[x - 1, y, w + 1, h],
                         opening_boundary_px=(points + [1, 0]).tolist(),
                         measured_rim_height_mm=opening['measured_rim_height_mm'] + 1,
                         valid_rim_fraction=opening['valid_rim_fraction'] + .001)
        distinct = dict(opening, bbox=[x + 120, y, w, h],
                        opening_boundary_px=(points + [120, 0]).tolist())
        different_height = dict(opening, measured_rim_height_mm=opening['measured_rim_height_mm'] + 12)
        with patch('franka.fr3.pick_place.container_observation.measure',
                   side_effect=[opening, duplicate, distinct, different_height]), \
             patch('franka.fr3.pick_place.container_observation._inside_opening_depth', return_value=True):
            result = measured_openings(obs, scene, eye, [box, orange, other, taller], depth)

        self.assertEqual(result, [(box, duplicate), (other, distinct), (taller, different_height)])

    def test_missing_center_depth_does_not_prevent_rim_fit(self):
        result=self.estimate(change=lambda d:d.__setitem__((slice(110,130),slice(150,170)),0))
        self.assertAlmostEqual(result['measured_rim_height_mm'],45.)

    def test_more_low_sidewall_points_do_not_hide_the_higher_lip(self):
        def change(d):
            yy,xx=np.mgrid[:d.shape[0],:d.shape[1]]
            d[(d==955)&((xx+yy)%3!=0)]=985
        self.assertAlmostEqual(self.estimate(change=change)['measured_rim_height_mm'],45.)

    def test_distributed_missing_depth_and_far_outliers_are_rejected_as_samples(self):
        def change(d):
            rng=np.random.default_rng(55)
            d[rng.random(d.shape)<.3]=0
            d[rng.random(d.shape)<.05]=4000
        self.assertAlmostEqual(self.estimate(change=change)['measured_rim_height_mm'],45.)

    def test_single_observed_edge_cannot_certify_opening(self):
        def change(d):
            d[60:190,80:240]=0
        with self.assertRaisesRegex(ValueError,'two separated supported edges'):
            self.estimate(change=change)

    def test_bottom_depth_cannot_be_used_as_rim(self):
        with self.assertRaisesRegex(ValueError,'no raised rim'):
            self.estimate(height=5.)

    def test_missing_depth_does_not_fall_back_to_previous_height(self):
        self.estimate(95.)
        with self.assertRaisesRegex(ValueError,'insufficient valid rim depth'):
            self.estimate(change=lambda d:d.fill(0))

    def test_target_outside_container_does_not_select_whole_image(self):
        obs,scene,handeye,depth=self.fixture()
        with self.assertRaisesRegex(ValueError,'clipped'):
            measure(obs,scene,handeye,[-.9,-.9],depth=depth)

    def test_one_missing_side_uses_measured_parallel_table_height(self):
        result=self.estimate(change=lambda d:d.__setitem__((slice(50,64),slice(80,240)),0))
        self.assertEqual(result['method'],'rgb_outline_partial_rim_parallel_table')
        self.assertAlmostEqual(result['measured_rim_height_mm'],45.,places=4)
        np.testing.assert_allclose(result['rim_plane_normal_base'],[0,0,1])
        self.assertGreaterEqual(len(result['partial_rim']['supported_edges']),2)

    def test_missing_wall_blocks_sideways_housing_but_permits_rotated_grasp(self):
        from franka.fr3.pick_place.grasp_obstacles import add_container_walls, Guard
        geometry = self.estimate(change=lambda d: d.__setitem__((slice(50,64), slice(80,240)), 0))
        field = dict(axes=np.eye(3).tolist(), origin=[0,0,0], centres=[], half=[],
                     kinds=[], margin=.008, diagnostics={})
        add_container_walls(field, geometry)
        wall_y = np.max(np.asarray(geometry['outer_boundary_base_mm'])[:, 1]) / 1000
        housing = dict(kind='housing', center=[0,0,0], axes=np.eye(3).tolist(),
                       half=[.032,.102,.046])
        ee = np.eye(4)
        ee[:3,3] = [0, wall_y+.075, .065]
        guard = Guard(field, [housing])
        with self.assertRaisesRegex(ValueError, 'container_wall'):
            guard.check(ee, 'descend')
        ee[:3,:3] = [[0,-1,0],[1,0,0],[0,0,1]]
        self.assertGreater(guard.check(ee, 'descend'), 0)
        ee[:3,3] = [0,0,.065]
        self.assertGreater(guard.check(ee, 'descend'), 0)
        ee[:3,3] = [0,wall_y,.15]
        self.assertGreater(guard.check(ee, 'lift'), 0)

    def test_two_opposite_edges_are_enough_without_four_side_depth(self):
        def change(d):
            d[50:190,80:96]=0;d[50:190,224:240]=0
        result=self.estimate(change=change)
        self.assertEqual(result['method'],'rgb_outline_partial_rim_parallel_table')
        self.assertEqual(set(result['partial_rim']['supported_edges']),{'top','bottom'})
        self.assertAlmostEqual(result['measured_rim_height_mm'],45.,places=4)

    def test_two_adjacent_long_edges_are_enough_for_flat_box(self):
        def change(d):
            d[176:190,80:240]=0;d[50:190,224:240]=0
        result=self.estimate(change=change)
        self.assertEqual(result['method'],'rgb_outline_partial_rim_parallel_table')
        self.assertEqual(set(result['partial_rim']['supported_edges']),{'top','left'})
        self.assertAlmostEqual(result['measured_rim_height_mm'],45.,places=4)

    def test_corner_patches_do_not_masquerade_as_separated_edges(self):
        obs,scene,eye,depth=self.fixture()
        depth[50:190,80:240]=0
        depth[50:68,80:98]=955;depth[50:68,222:240]=955
        with self.assertRaisesRegex(ValueError,'CONTAINER_GEOMETRY'):
            measure(obs,scene,eye,[0,0],depth=depth)

    def test_partial_edges_with_inconsistent_heights_are_rejected(self):
        def change(d):
            d[50:190,80:96]=0;d[50:190,224:240]=0
            d[50:60,96:224]=950;d[180:190,96:224]=960
        with self.assertRaisesRegex(ValueError,'heights disagree'):
            self.estimate(change=change)

    def test_partial_edges_accept_shared_rim_band_despite_biased_medians(self):
        from franka.fr3.pick_place.container_geometry import _partial_flat_rim

        span = np.linspace(21, 79, 35)
        x, y = np.r_[span, np.full(35, 94)], np.r_[np.full(35, 6), span]
        heights = np.r_[np.tile([54, 55, 56, 57, 61, 62, 63], 5),
                        np.tile([61, 62, 63, 64, 65, 66, 67], 5)]
        x, y, heights = (np.tile(v, 4) for v in (x, y, heights))
        points = np.column_stack((x, y, heights)) / 1000
        result = _partial_flat_rim(points, heights, x, y, np.zeros(3),
                                   np.array([0, 0, 1]), 0, 0, 100, 100)
        diagnostics = result[-1]
        self.assertEqual(diagnostics['supported_edges'], ['top', 'right'])
        self.assertEqual(diagnostics['edge_height_spread_mm'], 7.)
        self.assertAlmostEqual(diagnostics['estimated_height_mm'], 60.5)

    def test_four_side_depth_keeps_tilted_plane_model(self):
        obs,scene,eye,depth=self.fixture()
        yy,xx=np.mgrid[:240,:320];region=depth==955
        depth[region]=np.rint(955+(xx[region]-160)*.06).astype(np.uint16)
        result=measure(obs,scene,eye,[0,0],depth=depth)
        self.assertEqual(result['method'],'rgb_connected_outline_depth_plane')
        self.assertIsNone(result['partial_rim'])
        self.assertGreater(result['measured_rim_height_mm'],48.)


if __name__=='__main__': unittest.main()
