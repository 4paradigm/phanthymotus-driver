"""Hardware-free basket-plane targeting and continuous release clearance."""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'franka/fr3')]
from franka.fr3.pick_place import transfer
from franka.fr3.pick_place.remote_execution import RemoteExecution


class BasketReleaseTests(unittest.TestCase):
    def setUp(self):
        self.r=np.diag([1.,-1.,-1.])
        self.camera=transfer.rigid(self.r,[0,0,1.])
        self.obs={'metadata':{'O_T_EE':self.camera.flatten(order='F').tolist()}}
        self.handeye={'EE_T_camera':np.eye(4).tolist()}
        self.scene={'table_point_base_mm':[0,0,0],'table_normal_base':[0,0,1],
                    'centre_base_mm':[0,0,20],'diameter_mm':40}
        grasp=transfer.rigid(self.r,[0,0,.05])
        self.pick={'poses':[grasp,grasp,transfer.rigid(self.r,[0,0,.06])],
                   'sdk_to_pad_offset_mm':20,'observation_id':'saved-photo'}
        self.options={'placement_mode':'container', 'target_position':[.2,0],'rotation_deg':0,
                      'container_geometry':dict(measured_rim_height_mm=45., rim_height_allowance_mm=5.,
                          opening_point_base_mm=[187.73512,0,45.], opening_clearance_mm=100.)}
        self.points=np.array([[0,0,.08],[.02,.02,.03],[-.02,-.02,.03]])

    def goals(self, **kwargs):
        return transfer.moveit_targets(self.obs,self.pick,self.scene,self.handeye,self.options,
                                       delta=np.array([.2,0,0]),hand_points=self.points,**kwargs)

    def test_container_target_does_not_need_depth_at_opening_center(self):
        with patch.object(transfer, 'locate', side_effect=AssertionError('must use measured plane')):
            delta=transfer.destination(self.obs,self.scene,self.handeye,self.options)
        np.testing.assert_allclose(delta,[.18773512,0,0])
        with patch.object(transfer,'locate',return_value={'base_xyz_mm':[200,0,0]}):
            old=transfer.destination(self.obs,self.scene,self.handeye,{**self.options,'placement_mode':'table'})
        np.testing.assert_allclose(old,[.2,0,0])

    def test_grasp_offset_and_hand_geometry_raise_release_above_rim(self):
        g=self.goals();p=g['placement'];land=g['carry'][-1]
        self.assertAlmostEqual(p['grasp_ee_height_mm'],50)
        self.assertAlmostEqual(p['hand_below_ee_mm'],80)
        self.assertAlmostEqual(p['clearance_offset_mm'],80)
        lowest=(self.points@land[:3,:3].T+land[:3,3])[:,2].min()*1000
        self.assertAlmostEqual(lowest,55.)
        self.assertAlmostEqual(lowest-p['obstacle_guard_height_mm'],5.)
        self.assertGreater(g['lift'][2,3],land[2,3])
        self.assertGreater(g['carry'][-2][2,3],land[2,3])

    def test_ee_to_table_distance_is_retained_even_for_short_fingers(self):
        self.points=np.array([[0,0,.005]])
        p=self.goals()['placement']
        self.assertEqual(p['clearance_offset_mm'],50)
        self.assertAlmostEqual(p['lowest_modeled_height_mm']-p['obstacle_guard_height_mm'],5.)

    def test_low_observed_load_bottom_adds_clearance(self):
        self.scene['diameter_mm']=60
        self.points=np.array([[0,0,.005]])
        p=self.goals()['placement']
        self.assertAlmostEqual(p['load_below_ee_mm'],60)
        self.assertAlmostEqual(p['clearance_offset_mm'],60)

    def test_release_rotation_and_sloped_table_follow_normal(self):
        rotate=transfer.rotation([1,0,0],.3)
        self.scene['table_normal_base']=(rotate@np.array([0,0,1])).tolist()
        self.scene['centre_base_mm']=(rotate@np.array([0,0,20])).tolist()
        self.pick['poses']=[rotate_pose(p,rotate) for p in self.pick['poses']]
        self.options['rotation_deg']=90
        g=self.goals();n=np.array(self.scene['table_normal_base']);ee=g['carry'][-1]
        np.testing.assert_allclose(ee[:3,2],-n,atol=1e-8)
        self.assertAlmostEqual(ee[:3,3]@n*1000,g['placement']['release_ee_height_mm'])

    def test_basket_mode_rejects_invalid_height_and_missing_geometry(self):
        with self.assertRaisesRegex(ValueError, 'no measured opening'):
            transfer.destination(self.obs, self.scene, self.handeye,
                                 dict(placement_mode='container', displacement_mm=[50, 0]))
        for value in (float('nan'),float('inf'),True,-1,400):
            with self.subTest(value=value),self.assertRaises(ValueError):
                transfer.placement_settings({'container_geometry':{'measured_rim_height_mm':value, 'rim_height_allowance_mm':5.}})
        with self.assertRaises(ValueError):
            transfer.moveit_targets(self.obs,self.pick,self.scene,self.handeye,self.options,delta=np.zeros(3))

    def test_default_table_mode_does_not_raise_release(self):
        options={**self.options,'placement_mode':'table'}
        g=transfer.moveit_targets(self.obs,self.pick,self.scene,self.handeye,options,delta=np.array([.2,0,0]))
        self.assertNotIn('placement',g)
        self.assertAlmostEqual(g['carry'][-1][2,3],.05)

    def test_config_unchanged_and_mode_is_only_an_observe_argument(self):
        import test_franka_observe as fixtures
        p=fixtures.ObserveTests().dual_plugin()
        before=dict(p.config)
        self.assertNotIn('placement_mode',p.get_tools()[0]['configSchema']['properties'])
        invalid=p.dispatch('config',{'placement_mode':'container'})
        self.assertFalse(invalid['ok'])
        self.assertEqual(p.config,before)
        schema=p.get_tools()[0]['inputSchema']
        self.assertEqual(schema['properties']['placement_mode']['default'],'table')
        self.assertNotIn('placement_mode',schema['required'])
        self.assertIn('placement_mode',schema['x-action-params']['observe']['params'])
        self.assertNotIn('placement_mode',schema['x-action-params']['grab_to']['params'])
        self.assertNotIn('placement_mode',schema['x-action-params']['grab_by']['params'])
        self.assertNotIn('placement_mode',schema['x-action-params']['cancel']['params'])
        args=dict(start_point_x=0,start_point_y=0,target_point_x=.2,target_point_y=0,delta_x=10,delta_y=0)
        self.assertEqual(transfer.parameters('grab_to',args)['placement_mode'],'table')
        self.assertEqual(transfer.parameters('grab_to',{**args,'placement_mode':'container'})['placement_mode'],'container')
        self.assertEqual(transfer.parameters('grab_by', args)['placement_mode'], 'table')
        self.assertEqual(transfer.parameters('grab_by', {**args, 'placement_mode':'cabinet'})['placement_mode'], 'container')
        with self.assertRaises(ValueError): transfer.parameters('grab_to',{**args,'placement_mode':'bad'})
        with self.assertRaises(ValueError): transfer.placement_settings({})

    def test_object_must_fit_opening(self):
        self.options['container_geometry']['opening_clearance_mm']=10.
        with self.assertRaisesRegex(ValueError,'too small'): self.goals()

    def test_continuous_curve_rejects_midpath_dip_even_with_clear_endpoints(self):
        from scipy.interpolate import BPoly
        execution=RemoteExecution.__new__(RemoteExecution)
        execution.hand_points=self.points
        execution.check=lambda:None
        class Model:
            def pose(_,q):return transfer.rigid(np.diag([1.,-1.,-1.]),[0,0,q[0]])
        execution.model=Model()
        guard=self.goals()['placement']
        def plan(heights):
            return {'basket_guard':guard,'segments':[(1.,np.column_stack((heights,np.zeros((6,6)))).tolist())]}
        safe=plan([.18]*6);execution.validate_basket_path(safe)
        self.assertGreater(safe['basket_clearance_bound_mm'],10)
        with self.assertRaises(ValueError):
            execution.validate_basket_path(plan([.18,.18,.06,.06,.18,.18]))


def rotate_pose(p, r):
    p=np.asarray(p);return transfer.rigid(r@p[:3,:3],r@p[:3,3])

if __name__=='__main__':unittest.main()
