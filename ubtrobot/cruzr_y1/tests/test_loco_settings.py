"""Y1 连续速度卡的配置和画布接口，不连接 ROS 或设备。"""
import json
import math
import unittest
from pathlib import Path

import yaml

from common.control import parse_descriptor
from loco_settings import configure, defaults, definition, descriptor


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
        self.assertEqual((0.03, 0.03, 1e-6, 1e-6, 1e-6, 0.06), parsed.max_delta_per_step)
        self.assertTrue(parsed.zero_immediate)
        self.assertEqual(300, parsed.max_command_ttl_ms)
        self.assertEqual((10, 20, 300, 500), (parsed.expected_hz, parsed.max_hz,
                                              parsed.watchdog_ms, parsed.max_obs_age_ms))
        self.assertEqual({'half_length': .35, 'half_width': .35, 'source': 'estimate'}, raw['footprint'])
        self.assertNotIn('min_magnitude', raw['limits'])

    def test_missing_drive_caps_stay_conservative_on_each_axis(self):
        for drive, linear, angular in (
                ({}, .1, .2),
                ({'max_linear_speed_mps': .45}, .45, .2),
                ({'max_angular_speed_rad_s': .7}, .1, .7),
                (self.drive, .8, 1.)):
            with self.subTest(drive=drive):
                settings = defaults({'speed_preset': 'custom'}, drive)
                raw = descriptor(settings, drive, 10)
                fields = definition(settings, drive, raw)['configSchema']['properties']
                self.assertEqual([linear, linear, 0, 0, 0, angular], raw['limits']['upper'])
                for key, cap in [('max_linear_speed_mps', linear), ('max_vy', linear), ('wz_limit', angular)]:
                    self.assertEqual(cap, fields[key]['maximum'])
                    self.assertEqual(cap, fields[key]['default'])
                    with self.assertRaisesRegex(ValueError, key):
                        configure(settings, {key: cap + .01}, drive)

    def test_deployed_footprint_matches_canvas_and_keeps_explicit_overrides(self):
        config = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config.yaml').read_text())['plugins']
        drive = config['base_drive']
        settings = defaults(config['base_servo'], drive)
        raw = descriptor(settings, drive, 10)
        self.assertEqual({'half_length': .35, 'half_width': .35, 'source': 'estimate'}, raw['footprint'])
        self.assertTrue(raw['dry_run'])
        fields = definition(settings, drive, raw)['configSchema']['properties']
        self.assertEqual(.35, fields['footprint_half_length']['default'])
        self.assertEqual(.35, fields['footprint_half_width']['default'])
        self.assertEqual('estimate', fields['footprint_source']['default'])
        self.assertEqual(0, fields['turn_radius_m']['default'])
        for saved, expected in [
                ({'footprint_half_width': 0}, None),
                ({'footprint_half_width': .42, 'footprint_source': 'measured'},
                 {'half_width': .42, 'source': 'measured'})]:
            with self.subTest(saved=saved):
                restored = configure(settings, saved, drive)
                tuned = configure(restored, {'speed_preset': 'slow'}, drive)
                self.assertEqual(expected, descriptor(tuned, drive, 10).get('footprint'))

    def test_rectangular_footprint_preserves_length_and_acceleration(self):
        current = descriptor(self.settings, self.drive, 10)
        cfg = configure(self.settings, {'footprint_half_width': .30}, self.drive)
        raw = descriptor(cfg, self.drive, 10)
        self.assertEqual({'half_length': .35, 'half_width': .30, 'source': 'estimate'}, raw['footprint'])
        self.assertEqual(current['limits'], raw['limits'])
        for radius in (.35, .4, .46):
            with self.assertRaisesRegex(ValueError, 'turn_radius_m'):
                configure(cfg, {'turn_radius_m': radius}, self.drive)
        self.assertEqual(.47, configure(cfg, {'turn_radius_m': .47}, self.drive)['turn_radius_m'])
        cfg = configure(cfg, {'footprint_half_length': .40, 'footprint_half_width': .32,
                              'footprint_source': 'measured'}, self.drive)
        self.assertEqual({'half_length': .40, 'half_width': .32, 'source': 'measured'},
                         descriptor(cfg, self.drive, 10)['footprint'])
        for change in ({'turn_radius_m': .38}, {'footprint_half_width': .29},
                       {'footprint_half_length': 0}, {'footprint_half_length': .34},
                       {'footprint_half_length': True}, {'footprint_half_length': math.nan}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                configure(cfg, change, self.drive)

    def test_source_without_width_cannot_relabel_an_implicit_estimate(self):
        for source in ('measured', 'vendor-spec'):
            cfg = defaults({'footprint_source': source}, self.drive)
            self.assertNotIn('footprint', descriptor(cfg, self.drive, 10))
            with self.assertRaisesRegex(ValueError, 'footprint_half_width'):
                configure(self.settings, {'footprint_source': source}, self.drive)
            confirmed = configure(self.settings, {'footprint_half_width': .35, 'footprint_source': source}, self.drive)
            self.assertEqual(source, descriptor(confirmed, self.drive, 10)['footprint']['source'])

    def test_presets_are_capped_by_vehicle_and_not_by_inactive_custom_field(self):
        for cap in (0.12, 0.22, 0.8):
            drive = {**self.drive, 'max_linear_speed_mps': cap}
            for preset, speed in [('slow', 0.15), ('normal', 0.30), ('fast', 0.50), ('custom', cap)]:
                with self.subTest(cap=cap, preset=preset):
                    settings = defaults({'speed_preset': preset}, drive)
                    if preset != 'custom':
                        settings = configure(settings, {'max_linear_speed_mps': 0.05}, drive)
                    limits = descriptor(settings, drive, 10)['limits']
                    self.assertEqual([min(cap, speed)] * 2, limits['upper'][:2])
                    self.assertEqual([-min(cap, speed)] * 2, limits['lower'][:2])

    def test_custom_limits_and_step_follow_hz_while_rotate_only_stays_a_chassis(self):
        settings = configure(self.settings, {
            'dry_run': False, 'rotate_only': True, 'speed_preset': 'custom',
            'max_linear_speed_mps': 0.6, 'max_vy': 0.2, 'wz_limit': 0.45,
            'linear_acceleration': 0.4, 'angular_acceleration': 0.8,
        }, self.drive)
        raw = descriptor(settings, self.drive, 20)
        self.assertIs(False, raw['dry_run'])
        self.assertIs(True, raw['rotate_only'])
        parsed = parse_descriptor(raw)
        self.assertEqual((0.6, 0.2, 0., 0., 0., 0.45), parsed.upper)
        self.assertEqual(tuple(-v for v in parsed.upper), parsed.lower)
        self.assertEqual((0.02, 0.02, 1e-6, 1e-6, 1e-6, 0.04), parsed.max_delta_per_step)

    def test_metadata_is_ignored_and_invalid_config_is_atomic(self):
        replay = {'_tool_name': 'base_servo', 'instance_id': 'card-1', **self.settings}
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
                if key == 'max_vy' and type(value) is int and value == 0:
                    continue
                with self.subTest(key=key, value=value), self.assertRaisesRegex(ValueError, key):
                    configure(self.settings, {key: value}, self.drive)
            with self.assertRaises(ValueError):
                descriptor(self.settings, self.drive, value)
            with self.assertRaises(ValueError):
                defaults({}, {'max_angular_speed_rad_s': value})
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
        self.assertEqual(['slow', 'normal', 'fast', 'custom'], fields['speed_preset']['enum'])
        self.assertEqual({'speed_preset': 'custom'}, fields['max_linear_speed_mps']['x-show-when'])
        self.assertNotIn('enum', schema['properties']['speed_preset'])
        self.assertNotIn('enum', schema['properties']['footprint_source'])
        self.assertEqual(['estimate', 'vendor-spec', 'measured'], fields['footprint_source']['enum'])
        self.assertEqual(set(self.settings), set(fields))
        self.assertEqual(set(fields), set(actions['config']['params']))
        for key, field in fields.items():
            self.assertEqual('shared', field['scope'])
            self.assertNotIn('default', schema['properties'][key])
            self.assertEqual(self.settings[key], field['default'])
        card['control_interface']['limits']['upper'][0] = 123
        self.assertEqual(0.30, raw['limits']['upper'][0])

    def test_calibrated_floors_reach_navi_only_when_configured(self):
        cfg = configure(self.settings, dict(min_vx=.04, min_vy=.05, min_wz=.12, min_wz_moving=.06), self.drive)
        limits = descriptor(cfg, self.drive, 10)['limits']
        self.assertEqual([.04, .05, 0, 0, 0, .12], limits['min_magnitude'])
        self.assertEqual([.04, .05, 0, 0, 0, .06], limits['min_magnitude_moving'])
        for key, value in (('min_vx', .31), ('min_wz', -.2), ('min_vy', False),
                           ('min_wz_moving', math.nan), ('wz_limit', .1), ('max_vy', .01)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                configure(cfg, {key: value}, self.drive)

    def test_each_step_covers_both_stationary_and_moving_floors(self):
        for spin, moving in ((.15, .08), (.07, .2), (0, .17)):
            cfg = configure(self.settings, dict(min_vx=.06, min_vy=.04,
                                                min_wz=spin, min_wz_moving=moving), self.drive)
            limits = descriptor(cfg, self.drive, 10)['limits']
            step = limits['max_delta_per_step']
            self.assertEqual((.06, .04, max(spin, moving)), (step[0], step[1], step[5]))
            for name in ('min_magnitude', 'min_magnitude_moving'):
                for budget, floor in zip(step, limits[name]):
                    self.assertGreaterEqual(budget, floor)

    def test_footprint_requires_explicit_measurement_source(self):
        cfg = configure(self.settings, {'footprint_half_width': .41}, self.drive)
        self.assertEqual({'half_width': .41, 'source': 'estimate'},
                         descriptor(cfg, self.drive, 10)['footprint'])
        spec = configure(cfg, {'footprint_source': 'vendor-spec'}, self.drive)
        self.assertEqual('vendor-spec', descriptor(spec, self.drive, 10)['footprint']['source'])
        cfg = configure(cfg, {'turn_radius_m': .54, 'footprint_source': 'measured'}, self.drive)
        self.assertEqual({'half_width': .41, 'source': 'measured', 'turn_radius_m': .54},
                         descriptor(cfg, self.drive, 10)['footprint'])
        for change in ({'turn_radius_m': .4}, {'footprint_half_width': 0}, {'footprint_source': 'guessed'},
                       {'turn_radius_m': True}, {'footprint_half_width': -1},
                       {'turn_radius_m': math.inf}, {'footprint_half_width': math.nan}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                configure(cfg, change, self.drive)
        cfg = configure(cfg, {'footprint_half_width': 0, 'turn_radius_m': 0}, self.drive)
        self.assertNotIn('footprint', descriptor(cfg, self.drive, 10))
