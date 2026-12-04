"""Observation contracts, isolation and terminal feedback without robot motion."""
import importlib.util
import json
import math
from pathlib import Path
import sys
import threading
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'franka/fr3'))
from franka.fr3.pick_place import PickPlacePlugin, joint_target, pose_vector
from franka.fr3.pick_place.inputs import resolve_topics, detection, ObservationInputs
from franka.fr3.pick_place.alignment import decode_depth
import numpy as np
import zlib

ANGLES = '-36.09,53.79,-17.09,-137.78,-89.19,244.19,33.34'


class Inputs:
    topics = ['/test/rgb', '/test/depth', '/test/rgb/objects']
    def select_serial(self, serial): self.serial = serial
    def prepare(self): pass
    def binding(self): return {'serial_number':'test'}
    def info(self): return {'state':'running', 'fresh':True}
    def snapshot(self, after, cancel, check):
        check()
        return dict(jpeg=b'jpeg', depth_zlib=zlib.compress(np.full((720,1280),400,dtype="<u2").tobytes()), captured_at=after+.7,
                    width=1280,height=720, objects=[dict(name='orange',position=[.1,.2],confidence=.8)],
                    objects_timestamp=after+.8,input_identity={},synchronization={},calibration={})


class Session:
    def __init__(self): self.moves=[]
    def snapshot(self):
        return dict(connected=True,data_age_ms=10,robot_mode=1,
                    q=[math.radians(x) for x in joint_target(ANGLES)],dq=[0]*7,
                    O_T_EE=np.eye(4).flatten(order='F').tolist())
    def move(self,*args,**kwargs): self.moves.append(args);raise AssertionError('Unexpected motion')


class Manager:
    def __init__(self): self.session=Session();self.released=False
    def acquire(self,*args):return self.session
    def release(self,*args):self.released=True


class ObserveTests(unittest.TestCase):
    def plugin(self):
        self.manager=Manager();self.completions=[]
        return PickPlacePlugin({'motion_arm_ips':{'right':'172.16.0.3'},
            'vision_pick_and_drop':{'camera_serial':'test','observation_joints_deg':ANGLES}},
            self.manager,None,None,inputs=Inputs(),callback=lambda *a:self.completions.append(a))

    def dual_plugin(self):
        return PickPlacePlugin({'motion_arm_ips': {'left':'172.16.0.2','right':'172.16.0.3'},
            'vision_pick_and_drop': {'camera_serial':'right-camera','observation_joints_deg':ANGLES,
                'planning': {'handeye': {'robot_ip':'172.16.0.3','camera_serial':'right-camera'}},
                'arm_profiles': {'left': {'camera_serial':'left-camera',
                    'observation_joints_deg':'-129.3,-47.8,134.6,-131.4,-122.5,144.0,52.1',
                    'planning': {'grasp_depth_offset_mm':25, 'handeye': {'robot_ip':'172.16.0.2','camera_serial':'left-camera'}}}}}},
            Manager(),None,None,inputs=Inputs(),callback=lambda *a:None)

    def test_observe_uses_placement_mode_without_side(self):
        p = self.dual_plugin()
        p.enabled = True
        schema = p.get_tools()[0]['inputSchema']
        self.assertNotIn('container_side', schema['properties'])
        self.assertEqual(schema['properties']['placement_mode']['enum'], ['table', 'cabinet'])
        summary = dict(container_status='confirmed', container={}, pick_candidates=[])
        with mock.patch.object(p, 'run_observation', return_value=('completed', {'objects': []})), \
             mock.patch('franka.fr3.pick_place.container_observation.summarize', return_value=summary) as summarize:
            for args in ({}, {'placement_mode': 'table'}):
                self.assertEqual(p.dispatch('observe', dict(confirm_motion=True, **args))['result'], {'objects': []})
            summarize.assert_not_called()
            for mode in ('cabinet', 'container'):
                result = p.dispatch('observe', dict(confirm_motion=True, placement_mode=mode))['result']
                self.assertEqual(result['container_status'], 'confirmed')

    def test_transfers_and_cancel_inherit_observe_mode_and_ignore_overrides(self):
        p = self.dual_plugin()
        p.config['force_n'] = 30
        p.enabled = True
        p.gripper_manager = mock.Mock()
        p.planning_profile['handeye']['accepted'] = True
        summary = dict(container_status='confirmed', container={}, pick_candidates=[])
        args = dict(confirm_motion=True, start_point_x=.1, start_point_y=.2,
                    target_point_x=.3, target_point_y=.4, delta_x=50, delta_y=0)
        with mock.patch.object(p, 'run_observation', return_value=('completed', {'objects': []})), \
             mock.patch('franka.fr3.pick_place.container_observation.summarize', return_value=summary), \
             mock.patch('franka.fr3.pick_place.threading.Thread'):
            for mode, inherited in (('cabinet', 'container'), ('table', 'table'), ('cabinet', 'container')):
                self.assertEqual(p.dispatch('observe', dict(confirm_motion=True, placement_mode=mode))['state'], 'completed')
                for action in ('grab_to', 'grab_by'):
                    for override in (None, 'table', 'cabinet', 'bad'):
                        p.observation = {'result': {'objects': [{'position': [.3, .4]}]}}
                        call = args if override is None else dict(args, placement_mode=override)
                        reply = p.dispatch(action, call)
                        self.assertEqual(reply['state'], 'running', reply)
                        self.assertEqual(p.active['transfer']['placement_mode'], inherited)
                        p.dispatch('cancel', {'placement_mode': 'bad'})
                        self.assertTrue(p.active['cancel'].is_set())
                        self.assertEqual(p.placement_mode, inherited)
                        p.active = None
                        p.container_retry = None

    def test_failed_observation_does_not_downgrade_selected_cabinet_mode(self):
        p = self.dual_plugin()
        p.config['force_n'] = 30
        p.enabled = True
        with mock.patch.object(p, 'run_observation', return_value=('error', {'message': 'camera failed'})):
            self.assertEqual(p.dispatch('observe', dict(confirm_motion=True, placement_mode='cabinet'))['state'], 'error')
        self.assertEqual(p.placement_mode, 'container')
        reply = p.dispatch('grab_to', dict(confirm_motion=True, start_point_x=0, start_point_y=0,
                                          target_point_x=.3, target_point_y=.4, placement_mode='table'))
        self.assertEqual(reply['code'], 'CONTAINER_TARGET_NOT_OBSERVED')

    def test_arm_switch_selects_profile_and_invalidates_the_previous_photograph(self):
        p=self.dual_plugin();p.observation={'old':'right'}
        args={**p.config,'arm':'172.16.0.2（左手）','force_n':30}
        result=p.dispatch('config',args)
        self.assertTrue(result['ok'])
        self.assertEqual((p.address,p.serial,p.inputs.serial),('172.16.0.2','left-camera','left-camera'))
        self.assertEqual(p.planning_profile['handeye']['robot_ip'],'172.16.0.2')
        self.assertTrue(p.config['observation_joints_deg'].startswith('-129.3'))
        self.assertEqual(p.config['z_compensation_mm'],0)
        self.assertIsNone(p.observation)
        # Replayed forms must not copy the foreign observation pose back into this arm.
        p.dispatch('config',args)
        self.assertTrue(p.config['observation_joints_deg'].startswith('-129.3'))
        p.dispatch('config',dict(p.config,arm='172.16.0.3（右手）'))
        self.assertEqual(p.config['observation_joints_deg'],ANGLES)
        self.assertEqual((p.address,p.serial),('172.16.0.3','right-camera'))
        self.assertEqual(p.config['z_compensation_mm'],0)
        for value in (float('nan'),0,True,10.5,float('inf')):
            self.assertEqual(p.dispatch('config',{'speed_deg_s':value})['code'],'INVALID_CONFIG')

    def test_arm_specific_observation_fields_and_legacy_offset(self):
        p = self.dual_plugin()
        schema = p.get_tools()[0]['configSchema']['properties']
        self.assertNotIn('left_observation_joints_deg', schema)
        self.assertNotIn('x_compensation_mm', schema)
        result = p.dispatch('config', {
            'arm': '172.16.0.2（左手）', 'left_observation_joints_deg': ANGLES,
            'depth_compensation_mm': 25, 'x_compensation_mm': 3})
        self.assertTrue(result['ok'])
        self.assertTrue(result['observation_joints_deg'].startswith('-129.3'))
        self.assertEqual(result['z_compensation_mm'], 0)
        self.assertEqual(result['x_compensation_mm'], 0)

    def test_arm_switch_rejects_active_motion_and_mismatched_calibration(self):
        p=self.dual_plugin();p.active={'action_id':'moving'}
        self.assertEqual(p.dispatch('config',{'arm':'172.16.0.2（左手）'})['code'],'ACTION_IN_PROGRESS')
        self.assertEqual(p.address,'172.16.0.3')
        p.active=None
        p.profiles['left']['planning']['handeye']['robot_ip']='172.16.0.3'
        self.assertEqual(p.dispatch('config',{'arm':'172.16.0.2（左手）'})['code'],'INVALID_CONFIG')
        self.assertEqual(p.address,'172.16.0.3')


if __name__ == '__main__': unittest.main()

class ObservationDepthSupportTests(unittest.TestCase):
    def test_sparse_box_depth_retained_and_empty_gripper_dropped(self):
        from franka.fr3.pick_place import depth_supported_objects
        depth = np.zeros((100, 100), dtype=np.uint16)
        depth[50, 48:53] = 420
        depth[84, 89] = 420
        box = dict(name='cabinet', position=[0, 0])
        gripper = dict(name='box', position=[.8, .68])
        self.assertEqual(depth_supported_objects([box, gripper], depth), [box])

    def test_container_target_checks_only_latest_candidates(self):
        from franka.fr3.pick_place import container_target_observed
        observation = dict(result=dict(objects=[dict(position=[.40235, -.23649])]))
        self.assertTrue(container_target_observed(observation, [.402, -.236]))
        self.assertFalse(container_target_observed(observation, [.824, .682]))
        self.assertFalse(container_target_observed(None, [.402, -.236]))

    def test_container_summary_groups_labels_and_excludes_contents(self):
        from franka.fr3.pick_place import container_observation as summary
        items = [
            dict(name='cabinet', position=[.6, -.3], bbox_area_px2=800),
            dict(name='window', position=[.6, -.3], bbox_area_px2=800),
            dict(name='poster', position=[-.1, -.6], bbox_area_px2=200),
            dict(name='orange', position=[.55, -.2], bbox_area_px2=100),
        ]
        obs = dict(metadata=dict(width=100, height=100), depth_zlib=b'depth')
        scene = dict(table_normal_base=[0, 0, 1], table_point_base_mm=[0, 0, 0])
        geometry = dict(bbox=[60, 10, 30, 30],
                        outer_boundary_base_mm=[[10,10,30],[50,10,30],[50,50,30],[10,50,30]])

        def locate(_, position, *args, **kwargs):
            return dict(base_xyz_mm=[30, 30, 20] if position[0] > 0 else [-20, 0, 20])

        second = dict(geometry, bbox=[70, 10, 20, 20])
        openings = {(.6, -.3): geometry}

        def measure(_, scene, handeye, position, **kwargs):
            if tuple(position) not in openings:
                raise ValueError('No open container')
            return openings[tuple(position)]

        with mock.patch.object(summary, 'decode_depth', return_value=np.zeros((100, 100))), \
             mock.patch.object(summary, 'locate', side_effect=locate), \
             mock.patch.object(summary, 'estimate', return_value=scene), \
             mock.patch.object(summary, 'measure', side_effect=measure) as measured, \
             mock.patch.object(summary, '_inside_opening_depth', return_value=True):
            result = summary.summarize(obs, items, {})
            self.assertEqual(measured.call_count, 3)
            self.assertEqual(result['container'], dict(items[0], opening_bbox_px=geometry['bbox']))
            self.assertEqual(result['pick_candidates'], [items[2]])
            openings[(.55, -.2)] = second
            result = summary.summarize(obs, items, {})
        self.assertEqual(result['container_status'], 'ambiguous')
        self.assertIsNone(result['container'])
        self.assertEqual(result['pick_candidates'], [])
        self.assertEqual([row['container']['opening_bbox_px'] for row in result['container_options']],
                         [geometry['bbox'], second['bbox']])
