"""Mapping brake-mode handoff and failed-navigation read-only diagnostics."""
import unittest
from unittest.mock import Mock,patch

from native_skills import NativeSkills
from spatial_backend import SpatialBackend,AUTO,FREE,PARKED,CHASSIS


class MappingModeTests(unittest.TestCase):
    def backend(self,mode=AUTO):
        state={'mode':mode,'moving':False,'estop':False,'fault':False}
        mapping={'state':'MAPPING_STATE_IDLE','map_uuid':'new'}
        rpc=Mock();skills=Mock();skills.assert_factory_idle=Mock()
        def call(board,service,method,args=None,**kwargs):
            if method=='ObserveStatus':return {'current':dict(state)}
            if method=='EnterFreeDrive':state['mode']=FREE
            if method=='Stop':state['mode']=AUTO
            if method=='Park':state['mode']=PARKED
            if method=='StartMapping':mapping['state']='MAPPING_STATE_MAPPING'
            if method=='CompleteMapping':mapping['state']='MAPPING_STATE_COMPLETED'
            if method=='GetStatus':
                return {'value':dict(mapping) if service.endswith('Mapper') else {'state':'NAVIGATION_STATE_STOPPED'}}
            if method=='FindAllMaps':return {'value':[{'uuid':'new','name':'factory'}]}
            return {}
        rpc.call.side_effect=call
        return SpatialBackend(rpc,skills),rpc,state

    def test_mapping_enters_push_mode_then_restores_original(self):
        for original in (AUTO,PARKED,FREE):
            with self.subTest(original=original):
                b,rpc,state=self.backend(original)
                b.call('spatial.start_mapping',{'confirm':True,'map_name':'office'})
                self.assertEqual(FREE,state['mode'])
                result=b.call('spatial.stop_mapping',{'confirm':True})
                self.assertEqual(original,state['mode']);self.assertTrue(result['terminal_confirmed'])
                mutations=[c.args[2] for c in rpc.call.call_args_list if c.args[2] in ('EnterFreeDrive','Stop','Park')]
                self.assertEqual([] if original==FREE else ['EnterFreeDrive','Stop' if original==AUTO else 'Park'],mutations)

    def test_unsafe_or_unknown_chassis_never_starts_mapping(self):
        for change in ({'moving':True},{'estop':True},{'fault':True},{'mode':'unknown'},{'moving':None}):
            b,rpc,state=self.backend();state.update(change)
            with self.subTest(change=change),self.assertRaisesRegex(RuntimeError,'stationary_healthy'):
                b.call('spatial.start_mapping',{'confirm':True,'map_name':'office'})
            self.assertFalse(b.mapping_owned)
            self.assertFalse(any(c.args[2]=='StartMapping' for c in rpc.call.call_args_list))

    def test_start_mapping_failure_does_not_release_brake(self):
        b,rpc,state=self.backend();original=rpc.call.side_effect
        def call(*args,**kwargs):
            if args[2]=='StartMapping':raise TimeoutError()
            return original(*args,**kwargs)
        rpc.call.side_effect=call
        with self.assertRaises(TimeoutError):b.call('spatial.start_mapping',{'confirm':True,'map_name':'office'})
        self.assertEqual(AUTO,state['mode']);self.assertTrue(b.mapping_owned)
        self.assertFalse(any(c.args[2]=='EnterFreeDrive' for c in rpc.call.call_args_list))

    def test_enter_timeout_keeps_restore_intent_without_retry(self):
        b,rpc,state=self.backend();original=rpc.call.side_effect
        def call(*args,**kwargs):
            result=original(*args,**kwargs)
            if args[2]=='EnterFreeDrive':raise TimeoutError()
            return result
        rpc.call.side_effect=call
        with self.assertRaises(TimeoutError):b.call('spatial.start_mapping',{'confirm':True,'map_name':'office'})
        self.assertTrue(b.mapping_restore_pending)
        self.assertTrue(b.mapping_owned);self.assertEqual(FREE,state['mode'])
        b.call('spatial.stop_mapping',{'confirm':True})
        self.assertEqual(AUTO,state['mode'])
        self.assertEqual(1,sum(c.args[2]=='EnterFreeDrive' for c in rpc.call.call_args_list))

    def test_operator_mode_change_not_overwritten(self):
        b,rpc,state=self.backend()
        b.call('spatial.start_mapping',{'confirm':True,'map_name':'office'})
        state['mode']=PARKED
        out=b.call('spatial.stop_mapping',{'confirm':True})
        self.assertEqual('external_mode_change_preserved',out['chassis_mode_restore'])
        self.assertFalse(any(c.args[2] in ('Stop','Park') for c in rpc.call.call_args_list))

    def test_push_in_progress_prevents_completion_and_brake(self):
        b,rpc,state=self.backend()
        b.call('spatial.start_mapping',{'confirm':True,'map_name':'office'})
        state['moving']=True
        with self.assertRaises(RuntimeError):b.call('spatial.stop_mapping',{'confirm':True})
        self.assertTrue(b.mapping_owned)
        self.assertFalse(any(c.args[2] in ('Stop','Park','CompleteMapping') for c in rpc.call.call_args_list))

    def test_restore_failure_can_retry_without_completing_or_saving_map_twice(self):
        b,rpc,state=self.backend()
        b.call('spatial.start_mapping',{'confirm':True,'map_name':'office'})
        original=rpc.call.side_effect
        def call(*args,**kwargs):
            if args[2]=='Stop':raise TimeoutError()
            return original(*args,**kwargs)
        rpc.call.side_effect=call
        with self.assertRaises(TimeoutError):b.call('spatial.stop_mapping',{'confirm':True})
        self.assertTrue(b.mapping_owned);self.assertTrue(b.mapping_restore_pending)
        rpc.call.side_effect=original
        self.assertTrue(b.call('spatial.stop_mapping',{'confirm':True})['terminal_confirmed'])
        for method in ('CompleteMapping','SaveMap'):
            self.assertEqual(1,sum(c.args[2]==method for c in rpc.call.call_args_list))

    def test_unconfirmed_mode_transition_is_error(self):
        b,rpc,state=self.backend();original=rpc.call.side_effect
        rpc.call.side_effect=lambda *a,**k: {} if a[2]=='EnterFreeDrive' else original(*a,**k)
        with patch('spatial_backend.time.sleep'),self.assertRaisesRegex(RuntimeError,'transition_unconfirmed'):
            b.call('spatial.start_mapping',{'confirm':True,'map_name':'office'})
        self.assertTrue(b.mapping_restore_pending)


class NavigationDiagnosticsTests(unittest.TestCase):
    def test_failed_workflow_includes_native_pnc_code_without_retry(self):
        rpc=Mock();skills=NativeSkills(rpc)
        skills.jobs['a']={'action_id':'a','workflow_id':'w','skill':'Navigation','state':'running'}
        def call(board,service,method,args=None,**kwargs):
            if method=='ObserveWorkflowStatus':
                return {'current':{'state':'WORKFLOW_STATE_FAILED','failure':{'skill_failure':'{"code":1027,"message":"navigation aborted by PNC"}'}}}
            if service.endswith('Navigator'):return {'value':{'state':'NAVIGATION_STATE_ABORTED','err_code':42}}
            if method=='ObserveStatus':return {'current':{'mode':FREE,'moving':False}}
            return {'value':{'state':'test'}}
        rpc.call.side_effect=call
        out=skills.call('skills.status',{'action_id':'a'})
        self.assertEqual(42,out['diagnostics']['pnc']['err_code'])
        self.assertEqual(FREE,out['diagnostics']['chassis']['mode'])
        self.assertIn('1027',out['result']['skill_failure'])
        self.assertEqual(out,skills.call('skills.status',{'action_id':'a'}))
        self.assertEqual(5,rpc.call.call_count)
        self.assertFalse(any(c.args[2] in ('StartWorkflow','Stop','StartNavigation','ResetEstop') for c in rpc.call.call_args_list))

    def test_diagnostic_failure_does_not_mask_original_navigation_error(self):
        rpc=Mock();skills=NativeSkills(rpc)
        skills.jobs['a']={'action_id':'a','workflow_id':'w','skill':'Navigation','state':'running'}
        def call(*args,**kwargs):
            if args[2]=='ObserveWorkflowStatus':return {'current':{'state':'WORKFLOW_STATE_FAILED','failure':{'message':'original'}}}
            raise TimeoutError()
        rpc.call.side_effect=call
        out=skills.call('skills.status',{'action_id':'a'})
        self.assertEqual({'message':'original'},out['result'])
        self.assertTrue(all(v=={'available':False} for v in out['diagnostics'].values()))
