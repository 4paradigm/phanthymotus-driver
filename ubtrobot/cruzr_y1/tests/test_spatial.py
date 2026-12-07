"""Real map-service contracts and controlled workflow lifecycle without motion."""
import copy
import unittest
from unittest.mock import Mock
from spatial_backend import SpatialBackend
from controlled_spatial import ControlledSpatial,LocalizationWorkflow
from cards import MotionGate


class SpatialTests(unittest.TestCase):
    def mapping_backend(self,folder,uuid='new-map',pose_uuid='new-map',tracking=True):
        from pathlib import Path
        from spatial_backend import MapTags
        b,rpc=self.backend()
        b.tags=MapTags(Path(folder)/'tags.json')
        b.mapping_owned=True;b.mapping_name='new office'
        original=rpc.call.side_effect
        def call(board,service,method,args=None):
            if method=='GetStatus' and service.endswith('Mapper'):
                return {'value':{'state':'MAPPING_STATE_MAPPING','map_uuid':uuid}}
            if method=='GetStatus' and service.endswith('Localizer'):
                return {'value':{'state':'LOCALIZATION_STATE_TRACKING' if tracking else 'LOCALIZATION_STATE_MAP_LOADING',
                                 'map_uuid':pose_uuid,'pose':{'position':{'x':1.,'y':2.},'rotation':.3}}}
            return original(board,service,method,args)
        rpc.call.side_effect=call
        return b,rpc

    def test_mapping_tag_list_delete_use_new_uuid_before_map_is_in_repository(self):
        import tempfile
        from spatial_backend import MapTags
        with tempfile.TemporaryDirectory() as folder:
            b,rpc=self.mapping_backend(folder)
            out=b.call('spatial.tag_place',{'name':'desk','confirm':True})
            self.assertEqual('new-map',out['map_uuid'])
            self.assertEqual(.3,out['tags'][0]['rotation'])
            self.assertEqual('desk',b.call('spatial.list_tags',{})['tags'][0]['name'])
            self.assertEqual('desk',MapTags(b.tags.path).list('new-map')[0]['name'])
            self.assertEqual([],b.tags.list('map1'))
            self.assertEqual([],b.call('spatial.untag_place',{'name':'desk','confirm':True})['tags'])
            self.assertFalse(any(c.args[2] in ('SaveMap','CompleteMapping','StartMapping') for c in rpc.call.call_args_list))

    def test_mapping_tag_rejects_unknown_uuid_old_pose_untracked_and_supplied_pose(self):
        import tempfile
        for uuid,pose_uuid,tracking,args in [('', 'map1',True,{}),('new-map','map1',True,{}),
                ('new-map','new-map',False,{}),('new-map','new-map',True,{'pose':{'position':{'x':0,'y':0},'rotation':0}}),
                ('new-map','new-map',True,{'map_uuid':'map1'})]:
            with self.subTest(uuid=uuid,pose_uuid=pose_uuid,tracking=tracking,args=args),tempfile.TemporaryDirectory() as folder:
                b,_=self.mapping_backend(folder,uuid,pose_uuid,tracking)
                with self.assertRaises((RuntimeError,ValueError)):
                    b.call('spatial.tag_place',{'name':'desk','confirm':True,**args})
                self.assertFalse(b.tags.path.exists())

    def test_mapping_uuid_change_never_relabels_points(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            b,_=self.mapping_backend(folder)
            b.mapping_uuid='original-map'
            with self.assertRaisesRegex(RuntimeError,'uuid_changed'):
                b.call('spatial.tag_place',{'name':'desk','confirm':True})
            self.assertFalse(b.tags.path.exists())

    def test_mapping_tags_survive_completion_with_same_uuid(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            b,rpc=self.mapping_backend(folder)
            b.call('spatial.tag_place',{'name':'desk','confirm':True})
            original=rpc.call.side_effect
            def call(board,service,method,args=None):
                if method=='GetStatus' and service.endswith('Mapper'):
                    return {'value':{'state':'MAPPING_STATE_COMPLETED','map_uuid':'new-map'}}
                if method=='FindAllMaps':return {'value':[{'uuid':'new-map','name':'factory'}]}
                return original(board,service,method,args)
            rpc.call.side_effect=call
            out=b.call('spatial.stop_mapping',{'confirm':True})
            self.assertTrue(out['terminal_confirmed']);self.assertFalse(b.mapping_owned)
            self.assertEqual('desk',b.tags.list(out['map_uuid'])[0]['name'])

    def test_mapping_allows_tag_edits_but_still_blocks_load_and_delete(self):
        worker=Mock();worker.call.return_value={'tags':[]}
        card=ControlledSpatial({'password':'private'},worker,MotionGate());card.mapping=True
        for action,args in [('tag_place',{'name':'desk'}),('untag_place',{'name':'desk','password':'private'}),('list_tags',{})]:
            self.assertNotEqual('error',card.dispatch(action,args).get('state'))
            worker.call.assert_called_with('spatial.'+action,**({'name':'desk','confirm':True} if action!='list_tags' else {}))
        worker.reset_mock()
        for action in ('load_map','delete_map'):
            self.assertEqual('error',card.dispatch(action,{'map_name':'old','password':'private'})['state'])
        worker.call.assert_not_called()

    def test_mapping_completion_cannot_reassign_tags_to_different_uuid(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            b,rpc=self.mapping_backend(folder)
            b.call('spatial.tag_place',{'name':'desk','confirm':True})
            original=rpc.call.side_effect
            def call(board,service,method,args=None):
                if method=='GetStatus' and service.endswith('Mapper'):
                    return {'value':{'state':'MAPPING_STATE_COMPLETED','map_uuid':'different-map'}}
                return original(board,service,method,args)
            rpc.call.side_effect=call
            with self.assertRaisesRegex(RuntimeError,'saved_map_uuid_differs'):
                b.call('spatial.stop_mapping',{'confirm':True})
            self.assertTrue(b.mapping_owned)
            self.assertEqual('desk',b.tags.list('new-map')[0]['name'])
            self.assertEqual([],b.tags.list('different-map'))
            self.assertFalse(any(c.args[2]=='SaveMap' for c in rpc.call.call_args_list))

    def backend(self):
        rpc=Mock();skills=Mock();skills.assert_factory_idle=Mock();maps=[{'uuid':'map1','name':'office','markers':[],
              'virtual_walls':[{'start':{'x':1,'y':2},'end':{'x':2,'y':3}}],'base_map':'actual-file'}]
        def call(board,service,method,args=None):
            if method=='ObserveStatus':return {'current':{'mode':'CHASSIS_MODE_FREE_DRIVE','moving':False,'estop':False,'fault':False}}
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
        out=p.dispatch('stop_mapping',{'confirm_motion':True,'confirm':True})
        self.assertEqual('error',out['state']);w.call.assert_not_called()
        self.assertTrue(p.mapping)

    def test_mapping_rejected_before_native_start_does_not_leave_fake_owner(self):
        w=Mock();g=MotionGate();p=ControlledSpatial({},w,g)
        def call(method,**args):
            if method=='spatial.start_mapping':raise RuntimeError('operator_busy')
            return {'mapping_owned':False}
        w.call.side_effect=call
        self.assertEqual('error',p.dispatch('start_mapping',{'confirm_motion':True,'map_name':'new','confirm':True})['state'])
        self.assertFalse(p.mapping);self.assertIsNone(g.owner)

    def test_status_removes_uninitialized_map_loading_pose(self):
        b,_=self.backend()
        loc=b.call('spatial.status',{})['localization']
        self.assertFalse(loc['pose_available']);self.assertNotIn('pose',loc)
