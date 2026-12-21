"""Categorized canvas selectors and admission, without executing hardware."""
import re
import unittest
from pathlib import Path
from unittest.mock import Mock,patch
from cards import FactoryMotionPlugin,MotionGate
from canvas_lifecycle import CanvasCard


class MotionCategoryTests(unittest.TestCase):
    def setUp(self):
        self.worker,self.gate=Mock(),MotionGate()
        self.card=FactoryMotionPlugin({},self.worker,self.gate)

    def test_catalog_covers_every_documented_preset_once(self):
        documented=re.findall(r'^\| `([^`]+)` \|',(Path(__file__).resolve().parents[1] / 'PRESET_CATALOG.md').read_text(),re.M)
        ids=[p['id'] for c in self.card.CATEGORIES for p in c['presets']]
        self.assertEqual(153,len(ids));self.assertEqual(153,len(set(ids)))
        self.assertEqual(set(documented)-{'avatar_up','avatar_down'},set(ids))
        for category in self.card.CATEGORIES:
            for preset in category['presets']:
                self.assertTrue(re.fullmatch('[a-z0-9_.]+',preset['id']))
                self.assertTrue(preset['label'])
                if preset.get('blocked_reason'):
                    self.assertIn(preset['blocked_reason'],self.card.BLOCKED_REASONS)
                    self.assertIn(preset['blocked_reason'],self.card.BLOCKED_LABELS)

    def test_canvas_action_switch_exposes_only_its_own_selector(self):
        schema=self.card.get_tool()['inputSchema']
        self.assertNotIn('gesture',schema['properties'])
        self.assertNotIn('list',schema['properties']['action']['enum'])
        for category in self.card.CATEGORIES:
            key=category['id'];field=key+'_preset'
            self.assertEqual([field,'confirm_motion'],schema['x-action-params'][key]['params'])
            self.assertEqual([field,'confirm_motion'],schema['x-action-params'][key]['required'])
            self.assertEqual([p['id'] for p in category['presets']],schema['properties'][field]['enum'])
            self.assertIn(key,schema['x-completion']['actions'])
            for option,preset in zip(schema['properties'][field]['oneOf'],category['presets']):
                self.assertNotIn('未接通',option['title'])
                if preset.get('blocked_reason'):
                    self.assertIn(self.card.BLOCKED_LABELS[preset['blocked_reason']],option['title'])
        self.assertEqual(['cancel','cancel'],[v['action'] for v in schema['x-hooks'].values()])

    def test_all_callable_presets_route_to_exact_motion_workflow(self):
        for category in self.card.CATEGORIES:
            key=category['id']
            for preset in category['presets']:
                if preset.get('blocked_reason'):continue
                card=FactoryMotionPlugin({},self.worker,MotionGate())
                with self.subTest(preset=preset['id']),patch('cards.threading.Thread') as thread:
                    out=card.dispatch(key,{key+'_preset':preset['id'],'confirm_motion':True})
                    self.assertEqual('running',out['state'])
                    instruction=thread.call_args.kwargs['args'][1]
                    self.assertEqual({'actionId':'avatar/'+preset['id'],'args':{},'completionTimeoutMs':280000},instruction)
                self.worker.call.assert_not_called()

    def test_unavailable_presets_reject_before_gate_thread_or_worker(self):
        for category in self.card.CATEGORIES:
            key=category['id']
            for preset in category['presets']:
                if not preset.get('blocked_reason'):continue
                with self.subTest(preset=preset['id']),patch('cards.threading.Thread') as thread:
                    out=self.card.dispatch(key,{key+'_preset':preset['id'],'confirm_motion':True})
                    self.assertEqual('error',out['state'])
                    self.assertIn('preset_not_available',out['error'])
                    self.assertIsNone(self.gate.owner)
                    thread.assert_not_called();self.worker.call.assert_not_called()

    def test_cross_category_missing_or_arbitrary_input_never_defaults_to_a_motion(self):
        with patch('cards.threading.Thread') as thread:
            for args in ({},{'posture_preset':'put_avatar_carton'},
                         {'box_handling_preset':'put_avatar_carton'},
                         {'posture_preset':'../../servo_disable'},
                         {'posture_preset':['greetings']}):
                self.assertEqual('error',self.card.dispatch('posture',args)['state'])
            for action in ('start','info','action_status','stop'):
                self.assertNotEqual('error',self.card.dispatch(action,{})['state'])
            thread.assert_not_called();self.worker.call.assert_not_called()
        self.assertIsNone(self.gate.owner)

    def test_canvas_lifecycle_blocks_new_category_actions_until_started(self):
        wrapped=CanvasCard(self.card)
        args={'posture_preset':'greetings','confirm_motion':True}
        with patch('cards.threading.Thread') as thread:
            self.assertIn('card_not_started',wrapped.dispatch('posture',args)['error'])
            thread.assert_not_called()
            wrapped.dispatch('start',{})
            self.assertEqual('running',wrapped.dispatch('posture',args)['state'])
            thread.assert_called_once()

    def test_removed_legacy_execute_is_rejected_without_side_effects(self):
        with patch('cards.threading.Thread') as thread:
            for args in ({'gesture': 'greetings'}, {'preset_id': 'greetings'}):
                self.assertEqual('error', self.card.dispatch('execute', args)['state'])
            thread.assert_not_called()
        self.worker.call.assert_not_called()
        self.assertIsNone(self.gate.owner)

    def test_image_contains_runtime_catalog(self):
        self.assertIn('COPY resource/motion_presets.json /work/resource/motion_presets.json',
                      (Path(__file__).resolve().parents[1] / 'Dockerfile').read_text())
