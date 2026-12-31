"""使用实际 Y1 卡片和模拟后端，校验离线标定数据契约。"""
import json
import unittest
from types import SimpleNamespace

from calibrate_loco import estimate
from common.odom import build_sample
from loco_settings import configure, defaults, descriptor


def simulated_capture():
    from test_base_servo_stream import ServoTests

    rig = ServoTests()
    rig.setUp()

    def record(x, y, w, observed):
        rig.ms += 55
        rig.card._tick()
        rig.ms += 55
        rig.send(seq=rig.ms // 110, x=x, y=y, w=w)
        rig.card._tick()
        mx, my, mw = observed
        msg = build_sample(stamp_ms=1_000_000_000 + rig.ms, twist=[mx, my, None, None, None, mw])
        rig.card._odom(SimpleNamespace(data=json.dumps(msg)), rig.card.stream)
        return rig.card._info()

    try:
        rig.activate()
        quiet = [record(0, 0, 0, [.0005, 0, 0]) for _ in range(6)]
        trials = []
        for axis, threshold in enumerate((.04, .05, .1, .06)):
            for sign in (-1, 1):
                levels = [.01, threshold] if axis else [.01, .03, threshold]
                for level in levels:
                    command = [.09 if axis == 3 else 0., 0., 0.]
                    k = min(axis, 2)
                    command[k] = level * sign
                    response = command.copy()
                    if level < threshold and not (axis == 0 and sign == 1 and level == .03):
                        response[k] = 0.
                    for _ in range(2):
                        record(0, 0, 0, [0, 0, 0])
                        rows = [record(*command, response) for _ in range(14)]
                        trials.append(rows[-11:])
        return json.loads(json.dumps(dict(stationary=quiet, trials=trials), allow_nan=False))
    finally:
        rig.doCleanups()


class CalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = simulated_capture()

    def test_candidate_values_remain_offline_and_do_not_update_gear_or_navi(self):
        report = estimate(self.data)
        self.assertFalse(report['clock_verified'])
        self.assertIn('源时钟未验证', report['note'])
        self.assertEqual(dict(min_vx=.04, min_vy=.05, min_wz=.1, min_wz_moving=.06),
                         report['candidates'])
        self.assertEqual((.09, 0), report['moving_vx_vy'])
        vx = report['evidence']['min_vx']
        self.assertEqual([True, False, False, False, True, True], [r['stable'] for r in vx])
        drive = dict(max_linear_speed_mps=.8, max_angular_speed_rad_s=1.)
        cfg = defaults({'dry_run': False}, drive)
        before = descriptor(cfg, drive, 10)
        with self.assertRaises(ValueError):
            configure(cfg, report['candidates'], drive)
        self.assertEqual(defaults({'dry_run': False}, drive), cfg)
        self.assertEqual(before, descriptor(cfg, drive, 10))
        self.assertNotIn('min_magnitude', before['limits'])
        self.assertNotIn('min_magnitude_moving', before['limits'])

    def test_requires_repeats_and_lower_bound_both_directions(self):
        trials = self.data['trials']
        for incomplete in ([], trials[1:], trials[4:], trials[:-4], trials[:-8]):
            with self.subTest(length=len(incomplete)), self.assertRaises(ValueError):
                estimate(dict(self.data, trials=incomplete))

    def test_historical_captures_remain_readable_but_owners_cannot_be_mixed(self):
        from copy import deepcopy
        old = deepcopy(self.data)
        for window in [old['stationary'], *old['trials']]:
            for row in window:
                self.assertEqual('cruzr_servo', row['owner'])
                row['owner'] = 'cruzr_loco_servo'
        self.assertEqual(estimate(self.data), estimate(old))
        old['trials'][-1] = self.data['trials'][-1]
        with self.assertRaises(ValueError):
            estimate(old)

    def test_invalid_snapshots_and_feedback(self):
        trials = self.data['trials']
        trial = trials[4]  # vx = -0.04
        last, old = trial[-1], trial[-2]
        changes = [
            dict(dry_run=True), dict(armed=False), dict(measured=None), dict(last_drive=None),
            dict(lease_remaining_ms=0), dict(owner='other'), dict(vx_limit=.01),
            dict(measured=old['measured']), dict(last_drive=old['last_drive'], last_command=old['last_command']),
            dict(last_drive=dict(last['last_drive'], accepted=False)),
            dict(last_drive=dict(last['last_drive'], returned_ms=1)),
        ]
        for patch in (dict(vx=.04), dict(vx=0), dict(vx=-.001), dict(vx=True), dict(vy=.03),
                      dict(vx=float('nan')), dict(vx=None), dict(units={'linear': 'cm/s'}),
                      dict(stamp_ms=1), dict(received_ms=last['measured']['received_ms'] + 200)):
            changes.append(dict(measured=dict(last['measured'], **patch)))
        for i, patch in enumerate(changes):
            edited = trials.copy()
            edited[4] = [*trial[:-1], dict(last, **patch)]
            with self.subTest(i=i), self.assertRaises(ValueError):
                estimate(dict(self.data, trials=edited))

    def test_rejects_noisy_baseline_missing_translation_and_short_windows(self):
        noisy = [dict(s, measured=dict(s['measured'], vx=.02)) for s in self.data['stationary']]
        with self.assertRaises(ValueError):
            estimate(dict(self.data, stationary=noisy))
        trials = self.data['trials']
        stalled = [dict(s, measured=dict(s['measured'], vx=0)) for s in trials[-1]]
        for bad in (stalled, trials[-1][:6]):
            with self.assertRaises(ValueError):
                estimate(dict(self.data, trials=[*trials[:-1], bad]))
