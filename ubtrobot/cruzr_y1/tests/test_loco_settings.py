"""Y1 连续速度卡的配置和画布接口，不连接 ROS 或设备。"""
import json
import math
import unittest
from pathlib import Path

import yaml

from common.control import parse_descriptor
from loco_settings import configure, defaults, definition, descriptor


GEAR = dict(dry_run=True, auto_arm_on_start=False, rotate_only=False, speed_preset='normal')
FIXED = dict(max_linear_speed_mps=.8, max_vy=.8, wz_limit=1., linear_acceleration=1.,
             angular_acceleration=1., min_vx=0., min_vy=0., min_wz=0., min_wz_moving=0.,
             footprint_half_length=.35, footprint_half_width=.35, turn_radius_m=0.)
FOOTPRINT = dict(half_length=.35, half_width=.35, source='estimate')


class LocoSettingsTests(unittest.TestCase):
    def setUp(self):
        self.drive = {'max_linear_speed_mps': 0.8, 'max_angular_speed_rad_s': 1.0}
        self.settings = defaults({'enabled': True, 'expected_hz': 10}, self.drive)

    def test_default_navi_contract(self):
        raw = descriptor(self.settings, self.drive, 10)
        self.assertEqual('motus.control/1', raw['control_interface'])
        self.assertIs(True, raw['dry_run'])
        self.assertIs(False, raw['rotate_only'])
        parsed = parse_descriptor(raw)
        self.assertEqual(('twist', 6, 'base_link'), (parsed.mode, parsed.dof, parsed.frame))
        self.assertEqual(('vx', 'vy', 'vz', 'wx', 'wy', 'wz'), parsed.joint_names)
        self.assertEqual((0.3, 0.3, 0, 0, 0, 1.), parsed.upper)
        self.assertEqual((.10, .10, 1e-6, 1e-6, 1e-6, .10), parsed.max_delta_per_step)
        self.assertTrue(parsed.zero_immediate)
        self.assertEqual(300, parsed.max_command_ttl_ms)
        self.assertEqual((10, 20, 300, 500), (parsed.expected_hz, parsed.max_hz,
                                              parsed.watchdog_ms, parsed.max_obs_age_ms))
        self.assertEqual(FOOTPRINT, raw['footprint'])
        self.assertNotIn('min_magnitude', raw['limits'])
        self.assertNotIn('min_magnitude_moving', raw['limits'])

    def test_missing_drive_caps_stay_conservative_on_each_axis(self):
        for drive, linear, angular in (
                ({}, .1, .2),
                ({'max_linear_speed_mps': .45}, .45, .2),
                ({'max_angular_speed_rad_s': .7}, .1, .7),
                (self.drive, .8, 1.),
                ({'max_linear_speed_mps': 1.2, 'max_angular_speed_rad_s': 1.5}, .8, 1.)):
            with self.subTest(drive=drive):
                settings = defaults({'speed_preset': 'fast'}, drive)
                self.assertEqual((linear, linear, angular),
                                 (settings['max_linear_speed_mps'], settings['max_vy'], settings['wz_limit']))
                raw = descriptor(settings, drive, 10)
                self.assertEqual([min(linear, .5)] * 2 + [0., 0., 0., angular], raw['limits']['upper'])

    def test_deployment_keeps_only_gear_and_launch_fields(self):
        config = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config.yaml').read_text())['plugins']
        self.assertEqual(dict(GEAR, enabled=True, expected_hz=10), config['base_servo'])
        drive = config['base_drive']
        settings = defaults(config['base_servo'], drive)
        self.assertEqual(self.settings, settings)
        for key, value in FIXED.items():
            self.assertEqual(value, settings[key])
        self.assertEqual(FOOTPRINT, descriptor(settings, drive, 10)['footprint'])

    def test_retired_settings_rejected_even_at_current_values(self):
        for key, value in dict(FIXED, footprint_source='estimate', speed_preset='custom').items():
            with self.subTest(key=key):
                change = {'dry_run': False, key: value}
                with self.assertRaises(ValueError):
                    configure(self.settings, change, self.drive)
                with self.assertRaises(ValueError):
                    defaults(change, self.drive)
        self.assertEqual(defaults({}, self.drive), self.settings)

    def test_descriptor_rejects_tampering_with_fixed_parameters(self):
        changes = dict(max_linear_speed_mps=.6, max_vy=.4, wz_limit=.5,
                       linear_acceleration=.3, angular_acceleration=.6, min_vx=.04, min_vy=.05,
                       min_wz=.1, min_wz_moving=.06, footprint_half_width=.30,
                       footprint_half_length=.40, turn_radius_m=.5, footprint_source='measured')
        for key, value in changes.items():
            with self.subTest(key=key), self.assertRaises(ValueError):
                descriptor({**self.settings, key: value}, self.drive, 10)

    def test_descriptor_rejects_boolean_substitutes_for_zero_and_one(self):
        for key, value in FIXED.items():
            if value in (0., 1.):
                with self.subTest(key=key), self.assertRaises(ValueError):
                    descriptor({**self.settings, key: bool(value)}, self.drive, 10)

    def test_vehicle_caps_override_the_three_speed_presets(self):
        for cap in (.12, .22, .8):
            drive = {**self.drive, 'max_linear_speed_mps': cap}
            for preset, speed in [('slow', .15), ('normal', .30), ('fast', .50)]:
                with self.subTest(cap=cap, preset=preset):
                    settings = defaults({'speed_preset': preset}, drive)
                    limits = descriptor(settings, drive, 10)['limits']
                    self.assertEqual([min(cap, speed)] * 2, limits['upper'][:2])
                    self.assertEqual([-min(cap, speed)] * 2, limits['lower'][:2])

    def test_preset_changes_recalculate_acceleration_without_carrying_the_previous_step(self):
        cfg = self.settings
        for preset, speed, linear, angular in (
                ('slow', .15, .3, .6), ('normal', .30, 1., 1.),
                ('fast', .50, .3, .6), ('normal', .30, 1., 1.)):
            with self.subTest(preset=preset):
                cfg = configure(cfg, {'speed_preset': preset}, self.drive)
                self.assertEqual((linear, angular), (cfg['linear_acceleration'], cfg['angular_acceleration']))
                raw = descriptor(cfg, self.drive, 10)
                self.assertEqual([speed, speed, 0, 0, 0, 1.], raw['limits']['upper'])
                self.assertEqual([linear / 10, linear / 10, 1e-6, 1e-6, 1e-6, angular / 10],
                                 raw['limits']['max_delta_per_step'])
                self.assertEqual(FOOTPRINT, raw['footprint'])
                self.assertNotIn('min_magnitude', raw['limits'])
                self.assertNotIn('min_magnitude_moving', raw['limits'])

    def test_step_follows_hz_while_rotate_only_stays_a_chassis(self):
        settings = configure(self.settings, {'dry_run': False, 'rotate_only': True}, self.drive)
        raw = descriptor(settings, self.drive, 20)
        self.assertIs(False, raw['dry_run'])
        self.assertIs(True, raw['rotate_only'])
        parsed = parse_descriptor(raw)
        self.assertEqual((.3, .3, 0., 0., 0., 1.), parsed.upper)
        self.assertEqual(tuple(-v for v in parsed.upper), parsed.lower)
        self.assertEqual((.05, .05, 1e-6, 1e-6, 1e-6, .05), parsed.max_delta_per_step)

    def test_metadata_is_ignored_and_invalid_config_is_atomic(self):
        replay = {'_tool_name': 'base_servo', 'instance_id': 'card-1', **GEAR}
        self.assertEqual(self.settings, configure(self.settings, replay, self.drive))
        invalid = {'dry_run': 0, 'rotate_only': 'true', 'speed_preset': [],
                   'max_linear_speed_mps': 0.81, 'max_vy': 0.81, 'wz_limit': 1.01,
                   'confirm_motion': True, 'expected_hz': 15, 'unknown': 1}
        for key, value in invalid.items():
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, key):
                configure(self.settings, {'dry_run': False, key: value}, self.drive)
        self.assertEqual(self.settings, defaults({}, self.drive))

    def test_numeric_inputs_must_be_positive_finite_and_within_hardware_limits(self):
        for value in (False, True, 0, -1, '0.2', None, math.nan, math.inf, 10**500):
            for key in ('max_linear_speed_mps', 'max_vy', 'wz_limit',
                        'linear_acceleration', 'angular_acceleration'):
                with self.subTest(key=key, value=value), self.assertRaisesRegex(ValueError, key):
                    configure(self.settings, {key: value}, self.drive)
            with self.assertRaises(ValueError):
                descriptor(self.settings, self.drive, value)
            for key in ('max_linear_speed_mps', 'max_angular_speed_rad_s'):
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    defaults({}, {key: value})
        with self.assertRaises(ValueError):
            descriptor(self.settings, self.drive, 20.01)

    def test_canvas_exposes_manual_actions_and_never_persists_confirmation(self):
        raw = descriptor(self.settings, self.drive, 10)
        card = definition(self.settings, self.drive, raw)
        json.dumps(card, allow_nan=False)
        self.assertEqual(('base_servo', 'actuator', False),
                         (card['name'], card['type'], card['multiInstance']))
        self.assertNotIn('/actucore/navi/cmd', json.dumps(card))
        self.assertEqual([{'format': 'control/velocity',
                           'desc': 'motus.control/1 twist [vx,vy,vz,wx,wy,wz]'}],
                         card['topic_in'])
        schema = card['inputSchema']
        self.assertEqual(['base'], schema['x-resource'])
        self.assertTrue(schema['x-is-dangerous'])
        for name in ('on_interrupt_motion', 'on_interrupt_all'):
            self.assertEqual({'action': 'pause'}, schema['x-hooks'][name])
        actions = schema['x-action-params']
        self.assertEqual(['input_topic'], actions['start']['params'])
        self.assertEqual(['start', 'stop', 'pause', 'resume', 'info', 'config'],
                         schema['properties']['action']['enum'])
        public = [key for key in schema['properties']['action']['enum']
                  if key not in ('start', 'stop', 'info', 'config')]
        self.assertEqual(['pause', 'resume'], public)
        self.assertNotIn('topic_out', card)
        for name in public:
            self.assertEqual([], actions[name]['params'])
        for key in ('instance_id', 'input_topic'):
            self.assertEqual('string', schema['properties'][key]['type'])
            self.assertNotIn(key, card['configSchema']['properties'])
            self.assertNotIn(key, schema['required'])
        self.assertNotIn('confirm_motion', schema['properties'])
        fields = card['configSchema']['properties']
        self.assertNotIn('confirm_motion', fields)
        self.assertEqual(['slow', 'normal', 'fast'], fields['speed_preset']['enum'])
        self.assertNotIn('enum', schema['properties']['speed_preset'])
        self.assertEqual([{'const': name} for name in ('slow', 'normal', 'fast')],
                         schema['properties']['speed_preset']['oneOf'])
        self.assertEqual(set(GEAR), set(fields))
        self.assertEqual(set(GEAR) | {'action', 'input_topic', 'instance_id'}, set(schema['properties']))
        self.assertEqual(set(fields), set(actions['config']['params']))
        for key, field in fields.items():
            self.assertEqual('shared', field['scope'])
            self.assertNotIn('default', schema['properties'][key])
            self.assertEqual(GEAR[key], field['default'])
        card['control_interface']['limits']['upper'][0] = 123
        self.assertEqual(0.30, raw['limits']['upper'][0])

    def test_estimated_footprint_cannot_be_hidden_resized_or_relabelled(self):
        for change in ({'footprint_source': 'vendor-spec'}, {'footprint_source': 'measured'},
                       {'footprint_half_width': .42, 'footprint_source': 'measured'},
                       {'footprint_half_width': 0, 'turn_radius_m': 0},
                       {'footprint_half_length': .4}, {'turn_radius_m': .54},
                       {'turn_radius_m': math.inf}, {'footprint_half_width': math.nan}):
            with self.subTest(change=change):
                with self.assertRaises(ValueError):
                    configure(self.settings, change, self.drive)
                with self.assertRaises(ValueError):
                    defaults(change, self.drive)
        self.assertEqual(FOOTPRINT, descriptor(self.settings, self.drive, 10)['footprint'])
