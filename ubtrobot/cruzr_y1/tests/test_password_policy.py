"""Protected-map password configuration must fail closed and never be exposed."""
import json
import unittest
from unittest.mock import Mock,patch
from cards import MotionGate,FactoryMotionPlugin
from canvas_lifecycle import CanvasCard
from controlled_spatial import ControlledSpatial
from device import build_plugins
from test_adapters import MappingWorker
from pathlib import Path


class PasswordPolicyTests(unittest.TestCase):
    def test_unconfigured_password_never_matches_absent_empty_or_old_default(self):
        worker=Mock();card=ControlledSpatial({},worker,MotionGate())
        for action in ('start_mapping','delete_map','untag_place'):
            for password in (None,'','123456'):
                out=card.dispatch(action,{'password':password,'map_name':'test','name':'test'})
                self.assertEqual('error',out['state'])
                self.assertIn('not_configured',out['error'])
        worker.call.assert_not_called()

    def test_private_password_is_masked_not_defaulted_or_forwarded(self):
        secret='private-测试-map-password'
        worker=MappingWorker({'spatial.start_mapping':{'state':'mapping'}})
        card=ControlledSpatial({'password':secret},worker,MotionGate())
        schema=card.get_tool()
        for name in ('inputSchema','configSchema'):
            prop=schema[name]['properties']['password']
            self.assertTrue(prop['x-sensitive']);self.assertEqual('password',prop['format'])
            self.assertNotIn('default',prop)
        self.assertNotIn(secret,json.dumps(schema,ensure_ascii=False))
        for value in ('wrong',None,123,[]):
            out=card.dispatch('start_mapping',{'confirm_motion':True,'map_name':'new','password':value})
            self.assertEqual('error',out['state']);self.assertNotIn(secret,json.dumps(out,ensure_ascii=False))
        self.assertFalse(worker.calls)
        out=card.dispatch('start_mapping',{'confirm_motion':True,'map_name':'new','password':secret})
        self.assertEqual('mapping',out['state'])
        self.assertTrue(worker.calls)
        for method,args in worker.calls:self.assertNotIn('password',args)

    def test_runtime_config_can_set_and_clear_password_without_echoing(self):
        worker=Mock();card=ControlledSpatial({},worker,MotionGate())
        secret='deployment-value'
        result=card.dispatch('config',{'password':secret})
        self.assertNotIn(secret,json.dumps(result));self.assertNotIn(secret,json.dumps(card.get_tool()))
        card.dispatch('config',{'password':''})
        out=card.dispatch('delete_map',{'map_name':'test','password':secret})
        self.assertIn('not_configured',out['error']);worker.call.assert_not_called()
        blank=ControlledSpatial({'password':''},worker,MotionGate())
        self.assertIn('not_configured',blank.dispatch('start_mapping',{'confirm_motion':True,'password':''})['error'])

    def test_canvas_gate_still_blocks_all_public_motion_without_start(self):
        import yaml
        config=yaml.safe_load((Path(__file__).resolve().parents[1] / 'config.yaml').read_text())
        self.assertNotIn('password',config['plugins']['controlled_spatial'])
        actions={'base_drive':('move',{'duration':1}), 'arm_gesture':('posture',{'posture_preset':'greetings'}),
                 'lifting':('set_position',{'position_m':0}), 'controlled_spatial':('navigate_to_pose',{'x':0,'y':0,'yaw':0})}
        for plugin in build_plugins(config,'test',None):
            name=plugin.get_tool()['name']
            if name in actions:
                wrapped=CanvasCard(plugin);wrapped.start()
                action,args=actions[name]
                with patch.object(plugin,'dispatch') as dispatch:
                    out=wrapped.dispatch(action,args)
                self.assertIn('card_not_started',out['error']);dispatch.assert_not_called()

    def test_gesture_does_not_synthesize_a_confirmation_argument(self):
        card=FactoryMotionPlugin({},Mock(),MotionGate())
        args={'posture_preset':'greetings','confirm_motion':True}
        with patch('cards.BuiltinSkillPlugin.dispatch',return_value={'state':'running'}) as dispatch:
            card.dispatch('posture',args)
        self.assertEqual(('execute',{'preset_id':'greetings','confirm_motion':True}),dispatch.call_args.args)
        self.assertIs(True,args['confirm_motion'])
