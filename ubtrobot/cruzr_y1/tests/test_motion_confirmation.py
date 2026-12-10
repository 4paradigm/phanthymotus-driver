"""Public motion admission must fail before I/O, ownership or worker creation."""
import copy
import unittest
from unittest.mock import Mock, patch
from common.vendor_runtime import DriverBundle
from canvas_lifecycle import CanvasCard
from cards import BaseDrivePlugin, FactoryMotionPlugin, MotionGate
from chest_panel import ChestPanelPlugin
from controlled_spatial import ControlledSpatial
from grasp import DualArmGraspPlugin
from lift import LiftPlugin


class MotionConfirmationTests(unittest.TestCase):
    def cases(self):
        return [
            (BaseDrivePlugin, ('move', {'duration':1})),
            (BaseDrivePlugin, ('move_relative', {'x':1,'y':0,'yaw':0})),
            (LiftPlugin, ('set_position', {'position_m':.1})),
            (LiftPlugin, ('home', {})),
            (DualArmGraspPlugin, ('prepare', {})),
            (DualArmGraspPlugin, ('pick', {'target_x_m': 0.5, 'target_y_m': 0.0, 'target_z_m': 0.0, 'object_width_m': 0.30})),
            (DualArmGraspPlugin, ('place', {})),
            (DualArmGraspPlugin, ('release', {})),
            (DualArmGraspPlugin, ('move_joints', {'arm': 'left', 'joint_angles': [0.0] * 7})),
            (ChestPanelPlugin, ('open', {})),
            (ChestPanelPlugin, ('close', {})),
            *[(FactoryMotionPlugin,(c['id'],{c['id']+'_preset':c['presets'][0]['id']}))
              for c in FactoryMotionPlugin.CATEGORIES],
            *[(ControlledSpatial,(a,{'x':0,'y':0,'yaw':0,'tag_name':'desk','map_name':'new','password':'private'}))
              for a in ControlledSpatial.MOTION_ACTIONS],
        ]

    def make_card(self, cls, worker, gate):
        return cls(worker,gate) if cls is ChestPanelPlugin else cls({'password':'private'},worker,gate)

    def test_direct_mcp_dispatch_rejects_missing_and_nonboolean_confirmation_without_side_effects(self):
        missing=object()
        for cls,(action,args) in self.cases():
            for value in (missing,False,None,0,1,'true',{},[]):
                worker,gate=Mock(),MotionGate()
                card=self.make_card(cls,worker,gate)
                # Even a previously started canvas card must reject this action.
                wrapped=CanvasCard(card);wrapped.started=True
                bundle=DriverBundle([wrapped])
                request={'action':action,**args}
                if value is not missing:request['confirm_motion']=value
                original=copy.deepcopy(request)
                with self.subTest(card=cls.__name__,action=action,value=value),patch('threading.Thread') as thread:
                    result=bundle.dispatch(card.get_tool()['name'],request)
                    self.assertEqual('error',result['state'])
                    self.assertIn('confirm_motion',result['error'])
                    self.assertEqual(original,request)
                    worker.call.assert_not_called();thread.assert_not_called()
                    self.assertIsNone(gate.owner)

    def test_schemas_expose_confirmation_only_for_motion_and_never_default_to_true(self):
        for cls,(action,_) in self.cases():
            schema=self.make_card(cls,Mock(),MotionGate()).get_tool()['inputSchema']
            prop=schema['properties']['confirm_motion']
            self.assertEqual('boolean',prop['type']);self.assertNotIn('default',prop)
            self.assertIn('confirm_motion',schema['x-action-params'][action]['params'])
            self.assertIn('confirm_motion',schema['x-action-params'][action]['required'])
            for name,definition in schema['x-action-params'].items():
                if name in ('start','stop','stop_move','stop_nav','stop_motion','cancel','info','status','action_status','observe'):
                    self.assertNotIn('confirm_motion',definition['params'])

    def test_navigation_preserves_caller_acknowledgement_and_never_adds_map_confirm(self):
        for action in ('navigate_to_pose','navigate_to_tag','relocalize'):
            worker,gate=Mock(),MotionGate()
            def call(method,**params):
                if method=='spatial.get_pose':return {'available':True,'map_uuid':'m'}
                if method=='spatial.status':return {'active_map_uuid':'m'}
                return {'map_uuid':'m','x':0,'y':0,'yaw':0}
            worker.call.side_effect=call
            card=ControlledSpatial({},worker,gate)
            args={'x':0,'y':0,'yaw':0,'tag_name':'desk','confirm_motion':True}
            original=copy.deepcopy(args)
            with patch('cards.BuiltinSkillPlugin.dispatch',return_value={'state':'running'}) as dispatch:
                self.assertEqual('running',card.dispatch(action,args)['state'])
            forwarded=dispatch.call_args.args[1]
            self.assertIs(True,forwarded['confirm_motion'])
            self.assertNotIn('confirm',forwarded)
            self.assertEqual(original,args)

    def test_unconfirmed_cancellation_remains_available_for_active_motion(self):
        for cls,action,method in ((BaseDrivePlugin,'stop_move','chassis.stop'),
                                 (LiftPlugin,'stop','lift.hold'),
                                 (ChestPanelPlugin,'stop_motion','chest_panel.stop')):
            worker,gate=Mock(),MotionGate();card=self.make_card(cls,worker,gate)
            import threading
            if cls is BaseDrivePlugin:
                card._active=('cruzr_move_test',threading.Event());gate.claim('cruzr_move_test')
                worker.call.return_value={'moving':False}
            elif cls is LiftPlugin:
                card.active='lift';card.monitoring=True;worker.call.return_value={'position':.1}
            else:card.active={'id':'chest','cancelled':threading.Event()};worker.call.return_value={}
            self.assertNotEqual('error',card.dispatch(action,{})['state'])
            self.assertIn(method,[c.args[0] for c in worker.call.call_args_list])
