"""Above-rim drop selection from fresh RGB-D, without robot motion."""
import copy
import unittest
import time
from unittest.mock import Mock

import cv2
import numpy as np
import test_franka_container_geometry as geometry_fixtures
import test_franka_observe as fixtures
from franka.fr3.pick_place.container_geometry import measure
from franka.fr3.pick_place.container_space import select, reserve
from franka.fr3.pick_place import transfer


class ContainerSpaceTests(unittest.TestCase):
    def fixture(self):
        obs,scene,eye,depth = geometry_fixtures.ContainerGeometryTests().fixture()
        obs['metadata']['calibration']['rgb_intrinsics'].update(fx=1000.,fy=1000.)
        scene.update(centre_base_mm=[-200,0,15],diameter_mm=30.,height_mm=30.)
        return obs,scene,eye,depth

    def choose(self, fixture=None, previous=None, rotation=0):
        obs,scene,eye,depth = fixture or self.fixture()
        geometry = measure(obs,scene,eye,[0,0],depth=depth)
        return select(obs,scene,eye,geometry,depth=depth,previous=previous,rotation_deg=rotation)

    def test_first_drop_is_near_center_and_history_only_spreads_next_drop(self):
        f=self.fixture();first,state=self.choose(f)
        self.assertEqual(first['placement_policy'],'above_rim_drop')
        self.assertAlmostEqual(first['floor_height_mm'],5.)
        second,_=self.choose(f,previous=reserve(state,first))
        a,b=np.array(first['opening_point_base_mm']),np.array(second['opening_point_base_mm'])
        self.assertLess(first['space_diagnostics']['selected_centre_distance_mm'],5.)
        self.assertGreater(np.linalg.norm(a-b),6.)
        self.assertEqual(first['reserved_slots'],0)
        self.assertEqual(second['reserved_slots'],0)
        self.assertEqual(second['recent_release_count'],1)

    def test_high_contents_affect_ranking_and_release_height_without_vetoing_overlap(self):
        f=self.fixture();obs,scene,eye,depth=f
        image=cv2.imdecode(np.frombuffer(obs['jpeg'],np.uint8),cv2.IMREAD_COLOR)
        image[100:140,140:180]=[240,240,240]
        obs['jpeg']=cv2.imencode('.jpg',image)[1].tobytes()
        depth[100:140,140:180]=920
        result,_=self.choose(f)
        self.assertAlmostEqual(result['contents_upper_height_mm'],80.)
        self.assertGreater(np.max(np.abs(result['opening_point_base_mm'][:2])),20.)
        self.assertTrue(result['space_diagnostics']['projection_overlap_allowed'])

    def test_covered_floor_still_allows_drop_with_existing_floor_reference(self):
        f=self.fixture();_,state=self.choose(f)
        f[3][60:180,90:230]=970
        result,_=self.choose(f,previous=state)
        self.assertGreater(result['free_candidate_count'],0)
        self.assertFalse(result['space_diagnostics']['floor_free_space_required'])

    def test_floor_need_not_be_visible_on_first_observation(self):
        obs,scene,eye,depth=self.fixture()
        g=measure(obs,scene,eye,[0,0],depth=depth)
        depth[60:180,90:230]=940 # all contents above 45-mm rim; no floor exposed
        result,state=select(obs,scene,eye,g,depth=depth)
        self.assertIsNone(result['floor_height_mm'])
        self.assertIsNone(state['floor_point_base_mm'])
        self.assertAlmostEqual(result['contents_upper_height_mm'],60.)
        self.assertGreater(result['free_candidate_count'],0)

    def test_no_interior_measurements_report_depth_error_not_full_box(self):
        obs,scene,eye,depth=self.fixture()
        g=measure(obs,scene,eye,[0,0],depth=depth)
        depth.fill(0)
        with self.assertRaisesRegex(ValueError,'CONTAINER_SPACE_DEPTH'):
            select(obs,scene,eye,g,depth=depth)

    def test_long_object_must_still_fit_through_opening(self):
        f=self.fixture();f[1]['diameter_mm']=20.
        f[1]['footprint_base_mm']=[[-300,-10,15],[-100,-10,15],[-100,10,15],[-300,10,15]]
        with self.assertRaisesRegex(ValueError,'CONTAINER_NO_SPACE'):
            self.choose(f)

    def test_tight_fit_can_pass_without_extra_margin(self):
        f=self.fixture();f[1]['diameter_mm']=20.
        f[1]['footprint_base_mm']=[[-253,-10,15],[-147,-10,15],[-147,10,15],[-253,10,15]]
        result,_=self.choose(f)
        self.assertGreater(result['free_candidate_count'],0)
        rotated,_=self.choose(f,rotation=90)
        self.assertEqual(rotated['footprint_margin_mm'],0.)
        self.assertGreater(rotated['free_candidate_count'],0)

    def test_moved_box_does_not_reuse_release_history(self):
        f=self.fixture();first,state=self.choose(f);state=reserve(state,first)
        state['boundary_base_mm']=(np.array(state['boundary_base_mm'])+[100,0,0]).tolist()
        result,_=self.choose(f,previous=state)
        self.assertEqual(result['recent_release_count'],0)

    def test_history_never_blocks_all_candidates_even_when_covering_whole_box(self):
        f=self.fixture();first,state=self.choose(f)
        # Old format: a forbidden footprint covering the entire opening.
        state['reservations']=[dict(footprint_base_mm=state['boundary_base_mm'],released_at=time.time())]*32
        state.pop('release_history')
        result,new=self.choose(f,previous=state)
        self.assertGreater(result['free_candidate_count'],0)
        self.assertEqual(result['reserved_slots'],0)
        self.assertEqual(result['recent_release_count'],4)
        self.assertEqual(len(new['release_history']),4)

    def test_recent_releases_are_bounded_and_are_not_permanent_occupancy(self):
        first,state=self.choose()
        for _ in range(10):state=reserve(state,first)
        self.assertEqual(len(state['release_history']),4)
        result,_=self.choose(previous=state)
        self.assertGreater(result['free_candidate_count'],0)
        self.assertEqual(result['reserved_slots'],0)

    def test_no_space_error_means_opening_fit_not_floor_capacity(self):
        from franka.fr3.pick_place.container_space import ContainerSpaceError
        f=self.fixture();f[1]['diameter_mm']=200
        with self.assertRaises(ContainerSpaceError)as e:self.choose(f)
        self.assertIn('cannot pass the measured opening',str(e.exception))
        d=e.exception.diagnostics
        self.assertGreater(d['free_cells'],0)
        self.assertEqual(d['free_candidate_count'],0)
        self.assertEqual(d['candidate_basis'],'opening_fit_only')
        self.assertFalse(d['floor_free_space_required'])

    def test_same_box_new_table_origin_keeps_physical_floor(self):
        f=self.fixture();_,state=self.choose(f)
        f[1]['table_point_base_mm']=[0,0,3]
        result,_=self.choose(f,previous=state)
        self.assertAlmostEqual(result['floor_height_mm'],2.)

    def test_container_to_table_fallback_is_blocked_before_thread_or_motion(self):
        card = fixtures.ObserveTests().dual_plugin()
        card.config['force_n'] = 10
        card.container_retry = dict(arm=card.arm,source=[0,0],target=[.2,.2])
        card.manager = Mock()
        result = card.dispatch('grab_to',dict(confirm_motion=True,start_point_x=0,start_point_y=0,
                               target_point_x=.2,target_point_y=.2,placement_mode='table'))
        self.assertEqual(result['code'],'CONTAINER_MODE_REQUIRED')
        card.manager.acquire.assert_not_called()


class ContentsHeightTests(unittest.TestCase):
    def test_release_and_transit_clear_tall_contents_and_keep_existing_guards(self):
        from test_franka_basket_release import BasketReleaseTests
        f = BasketReleaseTests();f.setUp()
        f.options['container_geometry']['contents_upper_height_mm'] = 100.
        goals = f.goals();placement = goals['placement']
        self.assertEqual(placement['obstacle_guard_height_mm'],105.)
        self.assertGreaterEqual(placement['lowest_modeled_height_mm'],110.)
        self.assertGreaterEqual(placement['transit_ee_height_mm'],placement['release_ee_height_mm']+20.)
        self.assertAlmostEqual(placement['rim_plane_point_base_m'][2],.105)


if __name__ == '__main__':unittest.main()
