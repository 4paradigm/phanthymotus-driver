"""Gesture discovery requires opt-in and loaded playback dependencies."""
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
                for card in ('head_gesture', 'arm_gesture'):
                    if card not in names:
                        self.assertIsNone(bundle.dispatch(card, {'action': 'start'}))
                self.assertEqual(ros.published, [])
                self.assertEqual(ros.sent_services, [])
                return names
            finally:
                bundle.close()

    def test_fresh_and_persisted_configs_default_both_gestures_off(self):
        shipped = yaml.safe_load((Path(fixtures.ROOT) / 'config.yaml').read_text())
        for card in ('head_gesture', 'arm_gesture'):
            self.assertIs(shipped['plugins'][card]['enabled'], False)
        for config in ({}, shipped, {'plugins': {'head': {'enabled': True}, 'arm': {'enabled': True}}}):
            with self.subTest(config=config):
                self.assertTrue({'head_gesture', 'arm_gesture'}.isdisjoint(self.names(config)))

    def test_arm_gesture_requires_all_configured_dependencies(self):
        for teleop, teaching, expected in [
                (None, None, False),
                ({'enabled': False, 'mode': 'live'}, {'enabled': True}, False),
                ({'enabled': True, 'mode': 'preview'}, {'enabled': True}, False),
                ({'enabled': True, 'mode': 'live'}, {'enabled': False}, False),
                ({'enabled': True, 'mode': 'live'}, {'enabled': True}, True)]:
            plugins = {'arm': {'enabled': True}, 'arm_gesture': {'enabled': True}}
            if teleop is not None:
                plugins['teleop_control'] = teleop
            if teaching is not None:
                plugins['kuavo5w_teaching'] = teaching
            with self.subTest(teleop=teleop, teaching=teaching):
                self.assertEqual('arm_gesture' in self.names({'plugins': plugins}), expected)

    def test_explicit_arm_gesture_disable_wins_with_dependencies_loaded(self):
        plugins = {'arm': {'enabled': True}, 'arm_gesture': {'enabled': False},
                   'teleop_control': {'enabled': True, 'mode': 'live'},
                   'kuavo5w_teaching': {'enabled': True}}
        self.assertNotIn('arm_gesture', self.names({'plugins': plugins}))
