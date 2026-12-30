"""Gestures default on, respecting explicit disables and loaded dependencies."""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import yaml
import test_driver as fixtures


class GestureRegistrationTests(unittest.TestCase):
    def names(self, config):
        with tempfile.TemporaryDirectory() as folder, patch.dict(os.environ, {'KUAVO_DATA_DIR': folder}):
            ros = fixtures.FakeRos1()
            bundle = fixtures.driver.KuavoBundle(config, 'test', ros, fixtures.FakeNode())
            try:
                names = {tool['name'] for tool in bundle.get_all_tools()}
                for tool in bundle.get_all_tools():
                    if tool['name'] not in ('head_gesture', 'arm_gesture'):
                        continue
                    schema = tool['inputSchema']
                    for action in schema['x-completion']['actions']:
                        self.assertEqual(schema['x-action-params'][action]['required'], ['confirm'])
                        for confirm in ({}, {'confirm': False}, {'confirm': 'true'}, {'confirm': 1}):
                            reply = bundle.dispatch(tool['name'], {'action': action, **confirm})
                            self.assertIn('confirmation_required', reply['error'])
                for card in ('head_gesture', 'arm_gesture'):
                    if card not in names:
                        self.assertIsNone(bundle.dispatch(card, {'action': 'start'}))
                    else:
                        self.assertEqual(bundle.dispatch(card, {'action': 'start'})['state'], 'ready')
                if 'arm_gesture' in names:
                    # Even a confirmed preset needs a real model and fresh joints
                    # before it can enable the controller.
                    info = bundle.dispatch('arm_gesture', {'action': 'info'})
                    self.assertIn('feedback_error', info)
                    result = bundle.dispatch('arm_gesture', {'action': 'salute', 'confirm': True})
                    self.assertEqual(result['state'], 'error', result)
                    self.assertEqual(bundle.dispatch('arm_gesture', {'action': 'stop'})['state'], 'idle')
                    self.assertFalse(bundle.tracker._active)
                self.assertEqual(ros.published, [])
                self.assertEqual(ros.sent_services, [])
                self.assertEqual(ros.services, [])
                return names
            finally:
                bundle.close()

    def test_fresh_and_persisted_configs_enable_gestures_when_dependencies_are_loaded(self):
        shipped = yaml.safe_load((Path(fixtures.ROOT) / 'config.yaml').read_text())
        for card in ('head_gesture', 'arm_gesture'):
            self.assertIs(shipped['plugins'][card]['enabled'], True)
        for config in ({}, shipped, {'plugins': {'head': {'enabled': True}, 'arm': {'enabled': True}}}):
            with self.subTest(config=config):
                names = self.names(config)
                self.assertIn('head_gesture', names)
                self.assertIn('arm_gesture', names)

    def test_arm_alone_enables_presets_without_teleop_or_teaching(self):
        for plugins in ({'arm': {'enabled': True}},
                        {'arm': {'enabled': True}, 'teleop_control': {'enabled': False},
                         'kuavo5w_teaching': {'enabled': False}}):
            with self.subTest(plugins=plugins):
                self.assertEqual(self.names({'plugins': plugins}), {'arm', 'arm_gesture'})

    def test_arm_gesture_respects_arm_allowlist_and_explicit_disable(self):
        for plugins in ({'arm_gesture': {'enabled': True}},
                        {'arm': {'enabled': False}, 'arm_gesture': {'enabled': True}},
                        {'arm': {'enabled': True}, 'arm_gesture': {'enabled': False},
                         'teleop_control': {'enabled': True, 'mode': 'live'},
                         'kuavo5w_teaching': {'enabled': True}}):
            with self.subTest(plugins=plugins):
                self.assertNotIn('arm_gesture', self.names({'plugins': plugins}))
