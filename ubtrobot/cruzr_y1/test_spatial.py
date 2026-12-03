"""Real map-service contracts and controlled workflow lifecycle without motion."""
import copy
import unittest
from unittest.mock import Mock
from spatial_backend import SpatialBackend
from controlled_spatial import ControlledSpatial,LocalizationWorkflow
from cards import MotionGate


class SpatialTests(unittest.TestCase):
    def backend(self):
        rpc=Mock();skills=Mock();skills.assert_factory_idle=Mock();maps=[{'uuid':'map1','name':'office','markers':[],
              'virtual_walls':[{'start':{'x':1,'y':2},'end':{'x':2,'y':3}}],'base_map':'actual-file'}]
        def call(board,service,method,args=None):
            if method=='FindAllMaps':return {'value':copy.deepcopy(maps)}
            if method=='GetActiveMapUuid':return {'value':'map1'}
            if method=='GetStatus' and service.endswith('Navigator'):return {'value':{'state':'NAVIGATION_STATE_STOPPED'}}
            if method=='GetStatus' and service.endswith('Mapper'):return {'value':{'state':'MAPPING_STATE_IDLE','map_uuid':'map1'}}
            if method=='GetStatus' and service.endswith('Localizer'):return {'value':{'state':'LOCALIZATION_STATE_MAP_LOADING','pose':{'position':{'x':1e20,'y':1e20}}}}
            return {}
        rpc.call.side_effect=call
        tags=Mock();tags.list.return_value=[]
        return SpatialBackend(rpc,skills,tags),rpc

    def test_map_loading_pose_is_never_reported_as_valid_localization(self):
        b,_=self.backend();out=b.call('spatial.get_pose',{})
        self.assertFalse(out['available']);self.assertNotIn('pose',out)

    def test_tag_save_keeps_factory_map_assets_and_walls(self):
        b,rpc=self.backend()
        out=b.call('spatial.tag_place',{'map_uuid':'map1','name':'desk','confirm':True,
                                      'pose':{'position':{'x':1,'y':2},'rotation':.3}})
        saved=b.tags.save.call_args.args[1]
        self.assertEqual('desk',saved[0]['name'])
        self.assertFalse(any(c.args[2]=='SaveMap' for c in rpc.call.call_args_list))
        self.assertEqual('desk',out['tags'][0]['name'])

    def test_no_confirm_active_map_delete_and_other_mapping_are_rejected(self):
        b,rpc=self.backend()
        for method,args in [('spatial.start_mapping',{'map_name':'new'}),
                            ('spatial.delete_map',{'map_uuid':'map1','confirm':True}),
                            ('spatial.stop_mapping',{'confirm':True})]:
            with self.assertRaises((ValueError,RuntimeError)):b.call(method,args)
        self.assertFalse(any(c.args[2] in ('StartMapping','CompleteMapping','DeleteMapByUuids') for c in rpc.call.call_args_list))

    def test_mapping_start_timeout_retains_ownership_and_can_finish(self):
        b,rpc=self.backend();original=rpc.call.side_effect
        def call(board,service,method,args=None):
            if method=='StartMapping':raise TimeoutError('outcome_unknown')
            return original(board,service,method,args)
        rpc.call.side_effect=call
        with self.assertRaises(TimeoutError):b.call('spatial.start_mapping',{'map_name':'new','confirm':True})
        self.assertTrue(b.mapping_owned)
        self.assertTrue(b.call('spatial.stop_mapping',{'confirm':True})['terminal_confirmed'])
        self.assertFalse(b.mapping_owned)

    def test_localization_is_optional_seed_and_timeout_not_odometry_reset(self):
        w=LocalizationWorkflow({},Mock(),'controlled_spatial','Localization','base')
        out=w._instruction({'x':1,'y':2,'yaw':.3,'timeout_ms':4000})
        self.assertEqual({'position':{'x':1.,'y':2.},'rotation':.3},out['pose'])
        self.assertEqual(4000,out['timeoutMs'])

    def test_mapping_stop_lifecycle_never_discards_map_silently(self):
        w=Mock();g=MotionGate();p=ControlledSpatial({},w,g)
        p.mapping=True
        self.assertEqual('error',p.dispatch('stop',{})['state']);w.call.assert_not_called()
        self.assertEqual('error',p.dispatch('navigate_to_pose',{'confirm_motion':True})['state'])

    def test_map_operations_respect_other_card_base_ownership(self):
        w=Mock();g=MotionGate();g.claim('base-servo');p=ControlledSpatial({},w,g)
        out=p.dispatch('load_map',{'map_uuid':'map1','confirm':True})
        self.assertEqual('error',out['state']);w.call.assert_not_called()
        self.assertEqual('base-servo',g.owner)

    def test_local_points_persist_per_map_without_changing_vendor_map(self):
        import tempfile
        from pathlib import Path
        from spatial_backend import MapTags
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'tags.json'
            tags=MapTags(path);tags.save('map1',[{'name':'desk','position':{'x':1,'y':2},'rotation':.3}])
            loaded=MapTags(path)
            self.assertEqual('desk',loaded.list('map1')[0]['name'])
            self.assertEqual([],loaded.list('map2'))

    def test_complete_mapping_refuses_if_base_servo_is_still_moving(self):
        w=Mock();g=MotionGate();p=ControlledSpatial({},w,g);p.mapping=True
        g.claim('cruzr_servo')
        out=p.dispatch('stop_mapping',{'confirm':True})
        self.assertEqual('error',out['state']);w.call.assert_not_called()
        self.assertTrue(p.mapping)

    def test_mapping_rejected_before_native_start_does_not_leave_fake_owner(self):
        w=Mock();g=MotionGate();p=ControlledSpatial({},w,g)
        def call(method,**args):
            if method=='spatial.start_mapping':raise RuntimeError('operator_busy')
            return {'mapping_owned':False}
        w.call.side_effect=call
        self.assertEqual('error',p.dispatch('start_mapping',{'map_name':'new','confirm':True})['state'])
        self.assertFalse(p.mapping);self.assertIsNone(g.owner)

    def test_status_removes_uninitialized_map_loading_pose(self):
        b,_=self.backend()
        loc=b.call('spatial.status',{})['localization']
        self.assertFalse(loc['pose_available']);self.assertNotIn('pose',loc)
