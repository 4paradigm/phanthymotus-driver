"""ROS2 navi stream -> guarded ROS1 base, tested without motors or ROS runtime."""
import json
import sys
import math
import os
from pathlib import Path
import time
import threading
import tempfile
import types
import unittest
from unittest.mock import patch
import test_driver as fixtures
from test_driver import driver, wait_until
from base_servo import BaseServo, INPUT_DEPTH, build_descriptor
from common.control import parse_descriptor


class BaseServoTests(unittest.TestCase):
    def setUp(self):
        fixtures.DriverContractTests.setUp(self)
        self.node.create_subscription = lambda kind, topic, callback, depth: callback
        self.node.destroy_subscription = lambda subscription: None
        self.bundle.spatial.start_chassis = lambda: {'state': 'running'}
        self.bundle.spatial.startup_status = lambda: {'state': 'running'}
        # Existing live-stream tests explicitly opt in. Default profiles are
        # exercised separately, including the actual shipped YAML.
        self.servo = self.bundle.base_servo = BaseServo(self.bundle, self.node, {'dry_run': False})
        self.ros.emit('/twist_mux_new/out/nav_source_used', 'nav_mpc_move_base')
        self.bundle.upper_bridge.ready.set()
        self.heartbeat = patch.object(self.bundle.upper_bridge, 'require_servo_ready')
        self.heartbeat.start()
        self.addCleanup(self.heartbeat.stop)
        self.odometry = patch.object(self.bundle.sensors, 'require_servo_odometry')
        self.odometry.start()
        self.addCleanup(self.odometry.stop)
        self.bundle.peripherals._on_battery({'data': json.dumps({'sources': {
            '/battery': {'received_ms': int(time.time()*1000), 'values': {'percentage': 95.}}}})})
        self.seq = 0

    tearDown = fixtures.DriverContractTests.tearDown
    call = fixtures.DriverContractTests.call

    def start(self, **args):
        with patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}):
            return self.call('base_servo', 'start', input_topic='/actucore/navi/cmd', **args)

    def send(self, *, with_echo=True, **changes):
        self.seq += 1
        if 'stamp_ms' not in changes:
            # Simulate a new controller tick after the lifecycle millisecond.
            # Same-ms and stale cases provide their exact wire stamps.
            time.sleep(.002)
        now = int(time.time()*1000)
        message = {'schema': 'motus.control/1', 'mode': 'twist', 'dof': 6,
                   'source': 'test_navi', 'seq': self.seq, 'stamp_ms': now,
                   'obs_stamp_ms': now, 'ttl_ms': 300, 'priority': 50,
                   'values': [.1, 0., 0., 0., 0., .1]}
        # Simulate an attached policy echoing the real downstream descriptor.
        # The sparse-echo, unconnected and wrong-port cases opt out below.
        if with_echo and not self.servo._dry_run:
            message['control_interface'] = self.servo._descriptor()
        message.update(changes)
        self.servo._receive(types.SimpleNamespace(data=json.dumps(message)))

    def nonzero(self):
        return [p for p in self.ros.published if p[0] == '/cmd_vel'
                and any(abs(v)>1e-9 for d in p[2].values() for v in d.values())]

    def stable_wall_clock(self):
        # Simulate a synchronized publisher and receiver throughout the burst.
        # The lifecycle test below separately exercises a backwards clock step.
        epoch = time.time() - time.monotonic()
        wall = patch.object(time, 'time', lambda: epoch + time.monotonic())
        wall.start()
        self.addCleanup(wall.stop)

    def test_navi_head_yaw_never_reaches_the_base_even_without_descriptor_echo(self):
        self.stable_wall_clock()
        from head_servo import build_descriptor as head_descriptor
        desc = self.start()['control_interface']
        yaw = [0.,0.,0.,0.,0.,.1]
        minimal = {k:desc[k] for k in ('control_interface', 'mode', 'dof', 'joint_names')}
        for echo in ({}, {'control_interface':minimal}, {'control_interface':head_descriptor()}):
            last = self.servo._last
            self.send(source='mcp__actucore__navi_head', values=yaw, with_echo=False, **echo)
            self.assertTrue(wait_until(lambda:self.servo._last is not last))
            self.assertEqual(self.servo._last['verdict'], 'rejected')
            self.assertIn('head', self.servo._last['reason'])
            self.assertFalse(self.ros.published or self.ros.sent_services)
        for i, source in enumerate(('mcp__actucore__navi', 'other_base_policy'), 1):
            self.send(source=source, values=yaw, control_interface=desc)
            self.assertTrue(wait_until(lambda:len(self.nonzero()) == i),
                            (source, self.servo._last, self.servo._error, self.ros.published))
            self.assertEqual(self.nonzero()[-1][2]['angular']['z'], .1)

    def test_primary_head_markers_revoke_the_shared_navi_source_until_a_new_echo(self):
        self.stable_wall_clock()
        from head_servo import build_descriptor as head_descriptor
        desc = self.start()['control_interface']
        base = {'format': 'control/velocity', 'resource': 'base'}
        head = {'format': 'control/head_velocity', 'resource': 'head'}

        def frame(seq, **changes):
            last = self.servo._last
            self.send(seq=seq, with_echo=False, source='mcp__actucore__navi',
                      values=[0., 0., 0., 0., 0., .1], **changes)
            self.assertTrue(wait_until(lambda: self.servo._last is not last))
            return self.servo._last['verdict']

        # Navi's single-port head uses the same source as a base. A relay
        # might keep just one marker or only the periodic descriptor.
        for i, conflict in enumerate((head, {'resource': 'head'}, {'format': head['format']},
                                      dict(base, resource='head'),
                                      {'control_interface': head_descriptor()},
                                      {'control_interface': dict(desc, resource='head')})):
            with self.subTest(conflict=conflict):
                seq = i * 3 + 1
                self.assertEqual(frame(seq, **base, control_interface=desc), 'applied')
                self.assertEqual(frame(seq + 1, **conflict), 'rejected')
                self.assertIsNone(self.servo.info()['confirmed_source'])
                self.assertIsNone(self.servo._lease)
                self.assertEqual(self.ros.published[-1][2]['angular']['z'], 0.)
                self.assertEqual(frame(seq + 1), 'rejected')
                self.assertEqual(len(self.nonzero()), i * 3 + 1)
                # Rejected frames do not consume the sequence.
                self.assertEqual(frame(seq + 1, **base, control_interface=desc), 'applied')
                self.assertEqual(frame(seq + 2, **base), 'applied')
                self.assertEqual(len(self.nonzero()), (i + 1) * 3)
        self.assertFalse(self.ros.sent_services)

    def test_marked_navi_contract_does_not_authorize_unmarked_motion_but_still_stops(self):
        self.stable_wall_clock()
        self.start()
        target = {'format': 'control/velocity', 'resource': 'base'}

        def frame(seq, **changes):
            last = self.servo._last
            self.send(seq=seq, source='mcp__actucore__navi', **changes)
            self.assertTrue(wait_until(lambda: self.servo._last is not last))
            return self.servo._last

        frame(1, **target)
        self.assertEqual(len(self.nonzero()), 1)
        result = frame(2, with_echo=False, values=[0., 0., 0., 0., 0., .1])
        self.assertEqual(result['verdict'], 'rejected')
        self.assertIn('target', result['reason'])
        self.assertIsNone(self.servo._lease)
        self.assertEqual(len(self.nonzero()), 1)
        frame(2, with_echo=False, resource='base')
        frame(3, with_echo=False, format='control/velocity')
        self.assertEqual(len(self.nonzero()), 3)
        frame(4, with_echo=False, values=[0.] * 6)
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)
        self.assertEqual(frame(5, with_echo=False)['verdict'], 'rejected')
        self.assertEqual(len(self.nonzero()), 3)
        # A valid full base descriptor is sufficient on its own.
        frame(5)
        self.assertEqual(len(self.nonzero()), 4)

    def test_head_target_cannot_be_hidden_by_a_bare_frame_in_the_same_tick(self):
        self.stable_wall_clock()
        self.start()
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        with self.servo._lock:
            previous = self.servo._last
            self.send(with_echo=False, resource='head')
            self.send(with_echo=False)
        self.assertTrue(wait_until(lambda: self.servo._last is not previous))
        self.assertEqual(self.servo._last['verdict'], 'rejected')
        self.assertEqual(len(self.nonzero()), 1)
        self.assertIsNone(self.servo._lease)
        self.assertIsNone(self.servo.info()['confirmed_source'])
        self.assertFalse(self.ros.sent_services)

    def test_live_needs_current_units_before_sparse_navi_output(self):
        self.stable_wall_clock()
        descriptor = self.start()['control_interface']
        old = dict(descriptor, groups=[dict(descriptor['groups'][0], unit='m/s')])

        def frame(seq, **args):
            last = self.servo._last
            self.send(seq=seq, with_echo=False, source='mcp__actucore__navi', **args)
            self.assertTrue(wait_until(lambda: self.servo._last is not last))
            return self.servo._last

        # Driver restarted between two periodic echoes from an old producer.
        for seq, changes in ((2, {}), (51, {'control_interface': old}), (52, {})):
            problem = frame(seq, **changes)
            self.assertEqual(problem['verdict'], 'rejected')
            self.assertIn('reconnect', problem['reason'])
            if seq == 51:
                self.assertIn('unit', problem['reason'])
        self.assertFalse(self.ros.published or self.ros.sent_services)
        self.assertIsNone(self.servo._lease)
        # A fresh real descriptor then allows the ordinary non-echo frames.
        frame(53, control_interface=descriptor)
        frame(54)
        self.assertEqual(len(self.nonzero()), 2)
        self.assertEqual(frame(55, control_interface=old)['verdict'], 'rejected')
        self.assertIsNone(self.servo._lease)
        self.assertEqual(frame(56)['verdict'], 'rejected')
        self.assertEqual(len(self.nonzero()), 2)
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)
        self.call('base_servo', 'stop')
        descriptor = self.start()['control_interface']
        self.assertEqual(frame(1)['verdict'], 'rejected')
        frame(1, control_interface=descriptor)
        self.assertEqual(len(self.nonzero()), 3)

    def test_echo_must_be_accepted_and_scoped_to_source_and_live_configuration(self):
        self.stable_wall_clock()
        self.start(dry_run=True)

        def frame(**changes):
            last = self.servo._last
            self.send(with_echo=False, **changes)
            self.assertTrue(wait_until(lambda: self.servo._last is not last))
            return self.servo._last

        frame()
        self.assertEqual(self.servo._dry_run_applied, 1)
        frame(control_interface=self.servo._descriptor())
        self.assertEqual(self.call('base_servo', 'config', dry_run=False)['state'], 'paused')
        self.assertEqual(self.call('base_servo', 'resume')['state'], 'running')
        desc = self.servo._descriptor()
        minimal = {k: desc[k] for k in ('control_interface', 'mode', 'dof', 'joint_names')}
        for bad in ({}, {'control_interface': minimal}, {'control_interface': desc, 'stamp_ms': 1},
                    {'control_interface': desc, 'values': [9., 0., 0., 0., 0., 0.]}, {}):
            self.assertEqual(frame(**bad)['verdict'], 'rejected')
        self.assertFalse(self.ros.published or self.ros.sent_services)
        frame(control_interface=desc)
        frame()
        self.assertEqual(len(self.nonzero()), 2)
        self.assertEqual(frame(source='other_policy')['verdict'], 'rejected')
        self.assertIsNone(self.servo._lease)
        frame(source='other_policy', control_interface=desc)
        frame(source='other_policy', values=[0.] * 6)
        self.assertEqual(len(self.nonzero()), 3)
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)

    def test_bad_group_cannot_be_hidden_by_a_later_bare_frame_in_same_tick(self):
        self.stable_wall_clock()
        desc = self.start()['control_interface']
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        old = dict(desc, groups=[dict(desc['groups'][0], unit='m/s')])
        with self.servo._lock:
            previous = self.servo._last
            self.send(control_interface=old)
            self.send(with_echo=False)
        self.assertTrue(wait_until(lambda: self.servo._last is not previous))
        self.assertEqual(self.servo._last['verdict'], 'rejected')
        self.assertIn('reconnect', self.servo._last['reason'])
        self.assertIsNone(self.servo._lease)
        self.assertEqual(len(self.nonzero()), 1)
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)

    def test_future_wire_clock_reports_field_and_offset_without_tolerance(self):
        now = [int(time.time() * 1000)]
        with patch.object(time, 'time', side_effect=lambda: (now[0] + .25) / 1000):
            self.start()
            now[0] += 2
            for key in ('stamp_ms', 'obs_stamp_ms'):
                last = self.servo._last
                self.send(stamp_ms=now[0] + (key == 'stamp_ms'),
                          obs_stamp_ms=now[0] + (key == 'obs_stamp_ms'))
                self.assertTrue(wait_until(lambda: self.servo._last is not last))
                self.assertEqual(self.servo._last['verdict'], 'rejected')
                reason = self.servo._last['reason']
                for detail in (key, '1 ms', 'clock sync'):
                    self.assertIn(detail, reason)
            self.assertFalse(self.ros.published or self.ros.sent_services)
            self.send(stamp_ms=now[0], obs_stamp_ms=now[0])
            self.assertTrue(wait_until(self.nonzero))

    def test_echo_conflict_during_submit_revokes_inflight_motion(self):
        self.stable_wall_clock()
        desc = self.start()['control_interface']
        sink = self.servo._sink
        entered, release = threading.Event(), threading.Event()
        original = sink._apply
        def delayed(*args):
            entered.set()
            release.wait(2)
            return original(*args)
        with patch.object(sink, '_apply', side_effect=delayed):
            self.send(control_interface=desc)
            try:
                self.assertTrue(entered.wait(1))
                self.send(control_interface=dict(desc, groups=[dict(desc['groups'][0], unit='m/s')]))
            finally:
                release.set()
            self.assertTrue(wait_until(lambda: self.servo._last and self.servo._last['verdict'] == 'rejected'))
        self.assertFalse(self.ros.published or self.ros.sent_services)
        self.assertIsNone(self.servo.info()['confirmed_source'])
        self.send()
        self.assertTrue(wait_until(self.nonzero))

    def test_previous_dry_or_speed_preset_echo_cannot_authorize_current_motion(self):
        self.stable_wall_clock()
        dry = self.start(dry_run=True, speed_preset='medium')['control_interface']
        self.call('base_servo', 'config', dry_run=False, speed_preset='low')
        low = self.call('base_servo', 'resume')['control_interface']
        self.call('base_servo', 'config', speed_preset='medium')
        current = self.call('base_servo', 'resume')['control_interface']
        for descriptor in (dry, low):
            with self.subTest(dry=descriptor.get('dry_run', False)):
                last = self.servo._last
                self.send(control_interface=descriptor)
                self.assertTrue(wait_until(lambda: self.servo._last is not last))
                self.assertEqual(self.servo._last['verdict'], 'rejected')
                self.assertIn('reconnect', self.servo._last['reason'])
                self.assertFalse(self.nonzero())
        self.send(control_interface=current)
        self.assertTrue(wait_until(self.nonzero))

    def test_unknown_source_can_stop_but_not_inherit_base_negotiation(self):
        self.stable_wall_clock()
        self.start()
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        self.send(source='other', with_echo=False, values=[0.] * 6)
        self.assertTrue(wait_until(lambda: self.servo._lease is None))
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)
        for source in ('other', 'test_navi'):
            previous = self.servo._last
            self.send(source=source, with_echo=False)
            self.assertTrue(wait_until(lambda: self.servo._last is not previous))
            self.assertEqual(self.servo._last['verdict'], 'rejected')
        self.assertEqual(len(self.nonzero()), 1)

    def test_top_and_echo_twist_metadata_must_agree(self):
        self.stable_wall_clock()
        desc = self.start()['control_interface']
        self.assertEqual(desc['units'], {'linear':'m/s', 'angular':'rad/s', 'time':'s'})
        self.assertEqual(desc['groups'], [{'name':'base','offset':0,'count':6,'resource':'base'}])
        for conflict in ({'frame_id':'map'}, {'frame':'head_link'}, {'mode':'joint_position'}, {'dof':7},
                         {'units':{'angular':'deg/s'}}, {'units':{'linear':'cm/s'}},
                         {'units':{'time':'ms'}}, {'units':'m/s'}, {'unit':'m/s'},
                         {'format':'control/head_velocity'}, {'resource':'head'}, {'resource':None},
                         {'groups':[dict(desc['groups'][0], unit=None)]},
                         {'groups':[dict(desc['groups'][0], units='m/s')]},
                         {'groups':[{'name':'head','offset':0,'count':6}]},
                         {'joint_names':list(reversed(desc['joint_names']))}):
            for envelope in (conflict, {'control_interface': conflict}):
                with self.subTest(envelope=envelope):
                    last = self.servo._last
                    self.send(**envelope)
                    self.assertTrue(wait_until(lambda:self.servo._last is not last))
                    self.assertEqual(self.servo._last['verdict'], 'rejected')
                    self.assertFalse(self.ros.published or self.ros.sent_services)
        self.send(frame_id='base_link', units=desc['units'], control_interface=desc)
        self.assertTrue(wait_until(self.nonzero), (self.servo._last, self.servo._error))

    def test_config_start_and_same_millisecond_replay_at_each_lifecycle_boundary(self):
        import test_main
        http = test_main.McpTests()
        now = [int(time.time()*1000)]
        def rpc(action, **args):
            status, response = http.request(http.rpc('base_servo', {'action':action, **args}))
            self.assertEqual(status, 200)
            self.assertFalse(response['result'].get('isError', False), response)
            return json.loads(response['result']['content'][0]['text'])
        def frame(seq, verdict, motions):
            last = self.servo._last
            self.send(seq=seq, stamp_ms=now[0], obs_stamp_ms=now[0])
            self.assertTrue(wait_until(lambda:self.servo._last is not last))
            self.assertEqual(self.servo._last['verdict'], verdict, self.servo._last)
            self.assertEqual(len(self.nonzero()), motions)

        wire = {'input_topic':'/actucore/navi/cmd'}
        with patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}), \
                patch.object(test_main.main,'_bundle',self.bundle), \
                patch.object(time,'time',side_effect=lambda:(now[0]+.25)/1000):
            rpc('config', dry_run=True, speed_preset='medium')
            started = rpc('start', **wire)
            self.assertTrue(started['dry_run'])
            self.assertTrue(started['deployment_allows_live'])
            self.assertEqual(started['speed_preset'], 'medium')
            frame(9, 'rejected', 0)
            now[0] -= 1517
            frame(10, 'rejected', 0)
            self.assertIn('predates', self.servo._last['reason'])
            now[0] += 1517
            now[0] += 2
            frame(10, 'clamped', 0)
            self.assertEqual(self.servo._dry_run_applied, 1)
            self.assertEqual(rpc('config', dry_run=False, speed_preset='low')['state'], 'paused')
            self.assertEqual(rpc('start', **wire)['stream_state'], 'paused')
            rpc('resume')
            frame(11, 'rejected', 0)
            now[0] += 2
            frame(9, 'dropped', 0)
            frame(11, 'clamped', 1)
            self.assertAlmostEqual(self.servo._sink.descriptor.upper[0], .24)
            rpc('pause')
            rpc('resume')
            frame(12, 'rejected', 1)
            now[0] += 2
            frame(10, 'dropped', 1)
            frame(12, 'clamped', 2)
            rpc('stop')
            rpc('start', **wire)
            frame(13, 'rejected', 2)
            now[0] += 2
            frame(1, 'clamped', 3)
            rpc('stop')

    def test_packaged_and_missing_dry_run_are_safe_with_explicit_live_opt_in(self):
        import yaml
        package = yaml.safe_load((fixtures.ROOT / 'config.yaml').read_text(encoding='utf-8'))
        self.assertTrue(package['plugins']['base_servo']['enabled'])
        for config, dry in ((package['plugins']['base_servo'], True), ({}, True),
                            ({'enabled': True}, True), ({'dry_run': False}, False)):
            servo = BaseServo(self.bundle, self.node, config)
            tool = servo.tool()
            self.assertIs(tool['configSchema']['properties']['dry_run']['default'], dry)
            for schema in ('configSchema', 'inputSchema'):
                field = tool[schema]['properties']['dry_run']
                if dry:
                    self.assertEqual(field['enum'], [True])
                else:
                    self.assertNotIn('enum', field)
            self.assertEqual('仅允许空跑' in tool['description'], dry)
            self.assertIs(servo.info()['dry_run'], dry)
            self.assertIs(servo.info()['deployment_allows_live'], not dry)
        self.bundle.state.motion_enabled = False
        self.assertEqual(self.start(dry_run=False)['state'], 'error')
        self.assertEqual(self.start(dry_run=True)['state'], 'ready')
        self.send()
        self.assertTrue(wait_until(lambda: self.servo._dry_run_applied == 1))
        self.assertFalse(self.ros.published or self.ros.sent_services)

    def test_rejected_start_never_commits_live_settings(self):
        self.call('base_servo', 'config', dry_run=True)
        for failure in (patch.object(self.bundle, '_transition', {'action': 'resume'}),
                        patch.object(self.node, 'create_subscription', side_effect=RuntimeError('no DDS')),
                        patch.object(self.bundle.state, 'motion_enabled', False)):
            with failure:
                self.assertEqual(self.start(dry_run=False, speed_preset='high')['state'], 'error')
            self.assertIsNone(self.servo._subscription)
            self.assertTrue(self.servo.info()['dry_run'])
            self.assertEqual(self.servo.info()['speed_preset'], 'low')
        self.assertTrue(self.start()['dry_run'])
        self.send()
        self.assertTrue(wait_until(lambda: self.servo._dry_run_applied == 1))
        self.assertFalse(self.ros.sent_services or self.ros.published)

    def test_worker_creation_failure_allows_a_real_retry(self):
        self.call('base_servo', 'config', dry_run=True)
        with patch.object(threading.Thread, 'start', side_effect=RuntimeError('no worker')):
            self.assertEqual(self.start(dry_run=False)['state'], 'error')
        self.assertIsNone(self.servo._thread)
        self.assertIsNone(self.servo._subscription)
        self.assertTrue(self.start()['dry_run'])
        self.assertTrue(self.servo._thread.is_alive())
        self.send()
        self.assertTrue(wait_until(lambda: self.servo._dry_run_applied == 1))
        self.assertFalse(self.ros.sent_services or self.ros.published)

    def test_bad_repeat_start_preserves_live_subscription_and_lease(self):
        self.start()
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        old, lease = self.servo._subscription, self.servo._lease
        for args in ({'input_topic':'/actucore/navi/cmd', 'speed_preset':'bogus'},
                     {'input_topic':'/other'}):
            reply = self.call('base_servo', 'start', **args)
            self.assertEqual(reply['state'], 'error')
            self.assertIs(self.servo._subscription, old)
            self.assertIs(self.servo._lease, lease)
            self.assertEqual(self.servo.info()['input'], '/actucore/navi/cmd')
        self.send()
        self.assertTrue(wait_until(lambda: len(self.nonzero()) == 2))

    def test_repeat_start_releases_driver_lock_during_failed_zero_recovery(self):
        self.start()
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        entered, release = threading.Event(), threading.Event()
        original_pause = self.bundle.pause
        def slow_pause(*a, **kw):
            entered.set()
            release.wait(2)
            return original_pause(*a, **kw)
        result = []
        with patch.object(self.bundle, 'pause', side_effect=slow_pause), \
                patch.object(self.ros, 'publish', side_effect=ConnectionError('failed zero')):
            worker = threading.Thread(target=lambda: result.append(self.start(dry_run=True)))
            worker.start()
            try:
                self.assertTrue(entered.wait(1))
                acquired = self.bundle.tracker.lock.acquire(timeout=.25)
                if acquired:
                    self.bundle.tracker.lock.release()
                self.assertTrue(acquired)
            finally:
                release.set()
                worker.join(2)
        self.assertFalse(worker.is_alive())
        self.assertEqual(result[0]['state'], 'error')
        self.assertTrue(self.bundle.state.motion_send_uncertain)
        self.assertTrue(self.servo._paused)
        self.assertFalse(self.servo._dry_run)
        self.assertEqual(len(self.nonzero()), 1)

    def test_acquire_base_lease_rechecks_epoch_and_ready_route_without_preparation(self):
        args = dict(linear_limit=.24, angular_limit=.3, validate=lambda:None)
        with patch.object(self.bundle, 'start_motion') as prepare:
            with self.assertRaises(InterruptedError):
                self.bundle.acquire_base_lease(request_epoch=self.bundle._stop_epoch-1, **args)
            self.bundle._upper_route_key = None
            with self.assertRaisesRegex(RuntimeError, 'upper velocity route'):
                self.bundle.acquire_base_lease(request_epoch=self.bundle._stop_epoch, **args)
            prepare.assert_not_called()
            self.assertFalse(self.ros.sent_services or self.ros.published)
            self.assertNotIn('base', self.bundle.tracker._active)

    def test_measured_speed_above_active_low_preset_stops_even_below_vendor_cap(self):
        self.odometry.stop()
        def odom(vx):
            n = time.time_ns()
            self.bundle.sensors._on_odom({'child_frame_id':'base_link',
                'header':{'stamp':{'secs':n//10**9, 'nsecs':n%10**9}},
                'twist':{'twist':{'linear':{'x':vx,'y':0.},'angular':{'z':0.}}}})
        odom(0.)
        self.assertEqual(self.start()['state'], 'ready')
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        with self.servo._lock:
            odom(.6)
            self.send()
        self.assertTrue(wait_until(lambda:self.servo._paused))
        self.assertIn('vx=0.6', self.servo._error)
        self.assertIn('linear_limit=0.24', self.servo._error)
        self.assertEqual(len(self.nonzero()), 1)
        self.assertTrue(wait_until(lambda:any(
            p[0]=='/cmd_vel' and p[2]['linear']['x']==0. for p in self.ros.published[2:])))

    def test_info_counts_local_and_sink_outcomes_once_without_claiming_priority(self):
        self.stable_wall_clock()
        self.start()
        sink = self.servo._sink
        expected = {}

        def frame(seq, verdict, **changes):
            last = self.servo._last
            self.send(seq=seq, **changes)
            self.assertTrue(wait_until(lambda: self.servo._last is not last))
            info = self.call('base_servo', 'info')
            self.assertEqual(info['last']['verdict'], verdict)
            expected[verdict] = expected.get(verdict, 0) + 1
            self.assertEqual({k:v for k,v in info['counters'].items() if v}, expected)

        # This frame fails both local confirmation and the sink bounds check.
        frame(1, 'rejected', with_echo=False, priority=99, values=[1.,0.,0.,0.,0.,0.])
        self.assertEqual(sink.stats()['counters'], {'rejected': 1})
        frame(1, 'rejected', with_echo=False, priority=99)
        frame(1, 'rejected', with_echo=False, priority=99, resource='head')
        self.assertIsNone(sink.stats()['holder'])
        self.assertFalse(self.ros.published or self.ros.sent_services)
        frame(1, 'clamped', format='control/velocity', resource='base')
        frame(2, 'rejected', with_echo=False)
        self.assertEqual(len(self.nonzero()), 1)
        self.assertIsNone(self.servo._lease)
        frame(2, 'clamped', with_echo=False, resource='base')
        frame(2, 'dropped', with_echo=False, resource='base')
        frame(3, 'rejected', values=[1.,0.,0.,0.,0.,0.])
        self.assertEqual(sink.stats()['counters']['rejected'], 2)
        frame(3, 'applied', values=[0.]*6)
        self.assertEqual(len(self.nonzero()), 2)
        self.servo.info()['counters'].clear()
        self.assertEqual(sum(self.servo.info()['counters'].values()), 9)

    def test_info_counts_expiry_at_screening_or_output_as_one_drop_per_frame(self):
        now = [int(time.time() * 1000)]
        with patch.object(time, 'time', side_effect=lambda: (now[0] + .25) / 1000):
            self.start()
            now[0] += 2
            sink = self.servo._sink
            self.send(seq=1, with_echo=False, stamp_ms=now[0], obs_stamp_ms=1)
            self.assertTrue(wait_until(lambda: self.servo._last is not None))
            self.assertEqual(self.servo.info()['last']['verdict'], 'dropped')
            self.assertEqual(sink.stats()['counters'], {'dropped': 1})
            self.assertIsNone(sink.stats()['holder'])
            previous = self.servo._last
            apply = sink._apply

            def after_expiry(*args):
                now[0] += 201
                return apply(*args)

            with patch.object(sink, '_apply', side_effect=after_expiry):
                self.send(seq=1, ttl_ms=200, stamp_ms=now[0], obs_stamp_ms=now[0])
                self.assertTrue(wait_until(lambda: self.servo._last is not previous))
            info = self.servo.info()
            self.assertEqual(info['last']['reason'], 'expired before output')
            self.assertEqual(info['counters']['dropped'], 2)
            self.assertEqual(sum(info['counters'].values()), 2)
            self.assertEqual(info['applied'], 0)
            self.assertFalse(self.ros.published or self.ros.sent_services)

    def test_info_does_not_count_zero_prescreen_or_watchdog_as_submitted_frames(self):
        self.stable_wall_clock()
        self.start()
        with self.servo._lock:
            self.send(seq=100, stamp_ms=1, values=[0.]*6)
            self.send(seq=1, values=[0.]*6)
            self.send(seq=2)
        self.assertTrue(wait_until(lambda: self.servo._last is not None))
        self.assertEqual(self.servo.info()['last']['verdict'], 'applied')
        self.assertEqual(sum(self.servo.info()['counters'].values()), 1)
        self.assertEqual(self.servo._sink.stats()['counters'], {'applied': 1})
        self.assertFalse(self.ros.published or self.ros.sent_services)
        self.send(seq=2, ttl_ms=180)
        self.assertTrue(wait_until(self.nonzero))
        self.assertTrue(wait_until(lambda: self.servo._lease is None))
        self.assertEqual(sum(self.servo.info()['counters'].values()), 2)
        self.assertEqual(self.servo.info()['counters']['clamped'], 1)

    def test_stale_zero_does_not_hide_a_new_command_or_consume_sequence(self):
        self.start()
        with self.servo._lock:
            self.send(seq=100, stamp_ms=1, values=[0.]*6)
            self.send(seq=1)
        self.assertTrue(wait_until(self.nonzero))
        with self.servo._lock:
            self.send(seq=2, values=[0.]*6)
            self.send(seq=3)
        self.assertTrue(wait_until(lambda:self.servo._applied == 2))
        self.assertEqual(len(self.nonzero()), 1)
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)

    def test_invalid_zero_then_valid_zero_still_wins_over_motion_in_same_tick(self):
        self.stable_wall_clock()
        self.start()
        for invalid in ({'stamp_ms':1}, {'source':'mcp__actucore__navi_head'}, {'frame':'map'}):
            with self.subTest(invalid=invalid):
                count = self.servo._applied
                self.send()
                self.assertTrue(wait_until(lambda: self.servo._applied == count + 1))
                emitted = len(self.nonzero())
                with self.servo._lock:
                    self.send(values=[0.]*6, **invalid)
                    self.send(values=[0.]*6)
                    self.send()
                self.assertTrue(wait_until(lambda: self.servo._applied == count + 2))
                self.assertEqual(len(self.nonzero()), emitted)
                self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)
                self.assertEqual(self.ros.published[-1][2]['angular']['z'], 0.)

    def test_stop_burst_is_bounded_and_never_overflows_into_motion(self):
        self.stable_wall_clock()
        self.start()
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        with self.servo._lock:
            for _ in range(INPUT_DEPTH):
                self.send(values=[0.]*6, stamp_ms=1)
            self.send(values=[0.]*6)
            self.send()
            self.assertEqual(len(self.servo._pending_zeros), INPUT_DEPTH)
        self.assertTrue(wait_until(lambda: self.servo._lease is None))
        self.assertEqual(len(self.nonzero()), 1)
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)
        self.send()
        self.assertTrue(wait_until(lambda: len(self.nonzero()) == 2))
        self.assertAlmostEqual(self.nonzero()[-1][2]['linear']['x'], .05)

    def test_first_and_resumed_commands_rebase_and_stop_survives_newer_rejected_frame(self):
        self.start()
        for rejected in ({'values': [1.,0.,0.,0.,0.,0.]}, {'frame': 'map'}, {'seq': 0},
                         {'stamp_ms': 1}, {'source': 'other', 'priority': 1}):
            with self.subTest(rejected=rejected):
                count = self.servo._applied
                self.send(values=[.24,0.,0.,0.,0.,.3])
                self.assertTrue(wait_until(lambda: self.servo._applied == count+1))
                self.assertEqual(self.ros.published[-1][2]['linear']['x'], .05)
                self.assertEqual(self.ros.published[-1][2]['angular']['z'], .1)
                with self.servo._lock:
                    self.send(values=[0.]*6)
                    self.send(**rejected)
                self.assertTrue(wait_until(lambda: self.servo._applied == count+2))
                self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)
                self.assertEqual(self.ros.published[-1][2]['angular']['z'], 0.)
                self.assertEqual(self.call('base_servo', 'pause')['state'], 'paused')
                self.assertEqual(self.call('base_servo', 'resume')['state'], 'running')

    def test_rejected_latest_never_revives_old_motion_and_bad_frame_cannot_renew_lease(self):
        self.start()
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        with self.servo._lock:
            self.send(values=[.2,0.,0.,0.,0.,.2])
            self.send(values=[.9,0.,0.,0.,0.,.2])
        self.assertTrue(wait_until(lambda: self.servo._last['verdict'] == 'rejected'))
        self.assertIn('outside', self.servo._last['reason'])
        self.assertIsNone(self.servo._lease)
        self.assertEqual(len(self.nonzero()), 1)
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)
        self.assertEqual(self.ros.published[-1][2]['angular']['z'], 0.)
        self.send(values=[.24,0.,0.,0.,0.,.2])
        self.assertTrue(wait_until(lambda: self.servo._applied == 2))
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], .05)
        for invalid in ({'frame': 'map'}, {'frame_id': 'odom'},
                        {'control_interface': {'frame':'world'}}):
            self.send(**invalid)
            time.sleep(.06)
        self.assertTrue(wait_until(lambda: self.servo._lease is None))
        self.assertEqual(self.servo._applied, 2)
        self.assertEqual(self.ros.published[-1][2]['angular']['z'], 0.)

    def test_missing_or_unready_control_never_requests_enable_mode_or_native_handoff(self):
        with patch.object(self.bundle.spatial, 'start_chassis') as chassis, \
                patch.object(self.bundle.spatial.client, 'native') as native, \
                patch.object(self.bundle.upper_bridge, 'ensure') as ensure:
            for missing in (patch.object(self.bundle, '_upper_route_key', None),
                            patch.object(self.bundle.spatial, 'base_preparation_required', True),
                            patch.object(self.bundle.state, 'motion_blocked', True),
                            patch.object(self.bundle.peripherals, 'snapshot', return_value={'valid':False})):
                with missing:
                    self.assertEqual(self.start()['state'], 'error')
                    self.assertIsNone(self.servo._subscription)
            self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 1)
            self.assertEqual(self.start()['state'], 'error')
            self.ros.emit('/mobile_manipulator/lb_mpc_control_mode', 3)
            self.ros.emit('/enable_vel_control_state', False)
            self.assertEqual(self.start()['state'], 'error')
            self.ros.emit('/enable_vel_control_state', True)
            self.assertEqual(self.start()['state'], 'ready')
            self.bundle._upper_route_key = None
            time.sleep(.12)
            self.send()
            self.assertTrue(wait_until(lambda: self.servo._paused))
            self.assertEqual(self.call('base_servo', 'resume')['state'], 'error')
            self.assertFalse(self.ros.published or self.ros.sent_services)
            chassis.assert_not_called()
            native.assert_not_called()
            ensure.assert_not_called()

    def test_chassis_feedback_required_at_start_resume_and_before_every_nonzero(self):
        self.heartbeat.stop()
        bridge = self.bundle.upper_bridge
        with patch.object(self.bundle.spatial, 'start_chassis') as chassis, \
                patch.object(self.bundle.spatial.client, 'native') as native:
            for feedback in (None, {}, {'error': None, 'age_s': .31},
                             {'error': 'soft_estop', 'age_s': 0.}, {'error': 'estop', 'age_s': 0.}):
                bridge._record_chassis_feedback(feedback, time.monotonic())
                self.assertEqual(self.start()['state'], 'error')
                self.assertIsNone(self.servo._subscription)
            bridge._record_chassis_feedback({'age_s': .2, 'error': None}, time.monotonic() - .15)
            self.assertEqual(self.start()['state'], 'error')
            bridge._record_chassis_feedback({'age_s': 0., 'error': None}, time.monotonic())
            self.assertEqual(self.start()['state'], 'ready')
            bridge._record_chassis_feedback({'age_s': 0., 'error': 'soft_estop'}, time.monotonic())
            self.send()
            self.assertTrue(wait_until(lambda: self.servo._paused))
            self.assertIn('soft_estop', self.servo.info()['error'])
            self.assertEqual(self.call('base_servo', 'resume')['state'], 'error')
            self.assertFalse(self.ros.published or self.ros.sent_services)
            chassis.assert_not_called()
            native.assert_not_called()

    def test_combined_chassis_age_pauses_a_lease_until_explicit_recovery(self):
        self.stable_wall_clock()
        self.heartbeat.stop()
        bridge = self.bundle.upper_bridge
        bridge._record_chassis_feedback({'age_s': .01, 'error': None}, time.monotonic())
        self.assertEqual(self.start()['state'], 'ready')
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        # Both the sample age and round trip are under 300 ms, but their sum
        # exceeds the budget. Even with no next frame the lease must stop.
        bridge._record_chassis_feedback({'age_s': .2, 'error': None}, time.monotonic() - .15)
        self.assertTrue(wait_until(lambda: self.servo._paused))
        self.assertIn('chassis feedback missing or stale', self.servo._error)
        self.assertTrue(wait_until(lambda: any(
            p[0] == '/cmd_vel' and p[2]['linear']['x'] == 0. for p in self.ros.published[2:])))
        bridge._record_chassis_feedback({'age_s': .01, 'error': None}, time.monotonic())
        self.send()
        self.assertTrue(self.servo._paused)
        self.assertIsNone(self.servo._latest)
        self.assertEqual(len(self.nonzero()), 1)

    def test_stale_odometry_receive_time_blocks_start_even_with_a_fresh_stamp(self):
        self.odometry.stop()
        self.heartbeat.stop()
        self.bundle.upper_bridge._record_chassis_feedback({'age_s': .01, 'error': None}, time.monotonic())
        stamp = 1_800_000_000
        with patch.object(fixtures.sensors_module, 'time', wraps=time) as clock:
            clock.time.return_value = stamp
            clock.time_ns.return_value = stamp * 10**9
            clock.monotonic.return_value = time.monotonic()
            sample = {'child_frame_id': 'base_link', 'header': {'stamp': {'secs': stamp, 'nsecs': 0}},
                      'twist': {'twist': {'linear': {'x': 0., 'y': 0.}, 'angular': {'z': 0.}}}}
            self.bundle.sensors._on_odom(sample)
            clock.monotonic.return_value += .6
            result = self.start()
            self.assertEqual(result['state'], 'error')
            self.assertIn('capture=fresh', result['error'])
            self.assertIn('receive=stale', result['error'])
            self.assertIn('receive_age_s=0.600', result['error'])
            self.assertIsNone(self.servo._subscription)
            self.bundle.sensors._on_odom(sample)
            self.assertEqual(self.start()['state'], 'ready')
            self.assertFalse(self.ros.published or self.ros.sent_services)

    def test_servo_rejects_missing_stale_wrong_frame_and_moving_odometry(self):
        self.odometry.stop()
        self.assertEqual(self.start()['state'], 'error')
        for age, frame, vx, vy, wz in ((1.,'base_link',0.,0.,0.), (0.,'map',0.,0.,0.),
                                        (0.,'base_link',.1,0.,0.), (0.,'base_link',0.,-.1,0.),
                                        (0.,'base_link',0.,0.,.1), (0.,'base_link',None,0.,0.),
                                        (0.,'base_link',0.,0.,0.)):
            stamp = time.time_ns() - int(age*1e9)
            self.bundle.sensors._on_odom({'child_frame_id':frame,
                'header': {'stamp':{'secs':stamp//10**9, 'nsecs':stamp%10**9}},
                'twist':{'twist':{'linear':{'x':vx, 'y':vy}, 'angular':{'z':wz}}}})
            expected = 'ready' if (age,frame,vx,vy,wz) == (0.,'base_link',0.,0.,0.) else 'error'
            self.assertEqual(self.start()['state'], expected)
        self.assertFalse(self.ros.published or self.ros.sent_services)
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        self.assertTrue(wait_until(lambda: self.servo._lease is None))
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)

    def test_descriptor_and_lifecycle_do_not_move_without_input(self):
        descriptor = parse_descriptor(build_descriptor())
        self.assertEqual(descriptor.mode, 'twist')
        self.assertTrue(descriptor.zero_immediate)
        self.assertEqual(self.call('base_servo', 'start')['state'], 'error')
        result = self.start()
        self.assertEqual(result['state'], 'ready')
        self.assertEqual(result['stream_state'], 'running')
        self.assertEqual(self.start()['state'], 'ready')
        self.assertEqual(result['control_interface']['units']['angular'], 'rad/s')
        time.sleep(.08)
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)
        self.assertEqual(self.call('base_servo','stop')['state'], 'idle')
        self.assertEqual(self.start()['state'], 'ready')

    def test_navi_reports_half_the_runtime_chassis_length_from_either_source(self):
        from base_servo import footprint_from_model, footprint_from_polygon

        polygon = footprint_from_polygon([[.5,.2], [.5,-.2], [-.4,-.2], [-.4,.2]], .01)
        model = footprint_from_model(
            '<robot><link name="base_link"><collision><origin xyz="0.02 0 0"/>'
            '<geometry><cylinder radius="0.37" length="0.32"/></geometry></collision></link></robot>')
        for shape, half_length in ((polygon, .46), (model, .37)):
            with patch.object(self.bundle.peripherals, 'footprint', return_value=shape):
                f = self.servo.info()['control_interface']['footprint']
            self.assertAlmostEqual(f['half_length'], half_length)
            self.assertAlmostEqual(2*f['half_length'], f['front'] + f['rear'])
        self.assertNotIn('footprint', build_descriptor())

    def test_deployment_dry_run_blocks_mcp_config_start_and_replay_without_motion(self):
        import test_main
        http = test_main.McpTests()
        wire = {'input_topic': '/actucore/navi/cmd'}
        self.stable_wall_clock()

        def rpc(action, *, denied=False, **args):
            status, response = http.request(http.rpc('base_servo', {'action': action, **args}))
            self.assertEqual(status, 200)
            result = response['result']
            reply = json.loads(result['content'][0]['text'])
            self.assertEqual(result.get('isError', False), denied, reply)
            if denied:
                self.assertEqual(reply['state'], 'error')
                self.assertIn('plugins.base_servo.dry_run', reply['error'])
            return reply

        with patch.dict(os.environ, {'CONFIG_PATH': str(fixtures.ROOT / 'config.yaml')}):
            shipped = test_main.main._load_config()['plugins']['base_servo']
        for name, config in (('shipped', shipped), ('missing', {})):
            with self.subTest(name=name), patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}), \
                    patch.object(test_main.main, '_bundle', self.bundle), \
                    patch.object(self.bundle, 'acquire_base_lease', wraps=self.bundle.acquire_base_lease) as acquire:
                self.servo.close()
                self.servo = self.bundle.base_servo = BaseServo(self.bundle, self.node, config)
                replay = dict(dry_run=False, speed_preset='high', instance_id='canvas',
                              deployment_allows_live=True)
                rpc('config', dry_run=False, denied=True)
                rpc('start', **wire, **replay, denied=True)
                self.assertIsNone(self.servo._subscription)
                self.assertEqual(rpc('info')['speed_preset'], 'low')
                rpc('config', speed_preset='medium')
                self.assertTrue(rpc('start', **wire)['dry_run'])
                rpc('config', **replay, denied=True)
                rpc('start', **wire, **replay, denied=True)
                info = rpc('info')
                self.assertEqual(info['state'], 'running')
                self.assertEqual(info['speed_preset'], 'medium')
                self.assertTrue(info['dry_run'] and info['control_interface']['dry_run'])
                self.assertFalse(info['deployment_allows_live'])
                self.assertEqual(rpc('pause', dry_run=False)['state'], 'paused')
                rpc('config', **replay, denied=True)
                self.assertEqual(rpc('info')['state'], 'paused')
                self.assertTrue(rpc('resume', **replay)['dry_run'])
                self.send()
                self.assertTrue(wait_until(lambda: self.servo._dry_run_applied == 1))
                self.assertEqual(rpc('stop', dry_run=False)['state'], 'idle')
                rpc('start', **wire, **replay, denied=True)
                self.assertTrue(rpc('start', **wire)['dry_run'])
                rpc('stop')
                acquire.assert_not_called()
                self.assertFalse(self.ros.published or self.ros.sent_services)

    def test_legacy_navigation_mount_is_visible_in_dry_run_and_disabled_stays_disabled(self):
        plugins = {'base_drive': {'enabled': True}, 'loco_state': {'enabled': True}}
        for extra, visible in (({}, True), ({'base_servo': {'enabled': True}}, True),
                               ({'base_servo': {'enabled': False}}, False),
                               ({'base_servo': {'enabled': False, 'dry_run': False}}, False),
                               ({'base_drive': {'enabled': False}}, False)):
            bundle = driver.KuavoBundle({'plugins': {**plugins, **extra}},
                                        'legacy', fixtures.FakeRos1(), fixtures.FakeNode())
            try:
                tools = {t['name']: t for t in bundle.get_all_tools()}
                self.assertEqual('base_servo' in tools, visible)
                info = bundle.dispatch('base_servo', {'action': 'info'})
                replay = bundle.dispatch('base_servo', {'action': 'config', 'dry_run': False})
                if visible:
                    self.assertEqual(replay['state'], 'error')
                    self.assertIn('plugins.base_servo.dry_run', replay['error'])
                    self.assertTrue(bundle.dispatch('base_servo', {'action': 'info'})['dry_run'])
                    self.assertTrue(info['dry_run'])
                    self.assertEqual(info['state'], 'idle')
                    self.assertNotIn('dry_run', tools['base_servo']['inputSchema']
                                     ['x-action-params']['config']['params'])
                else:
                    self.assertIsNone(info)
                    self.assertIsNone(replay)
                self.assertFalse(bundle.ros1.published or bundle.ros1.sent_services)
            finally:
                bundle.close()
        with self.assertRaises(ValueError):
            driver.KuavoBundle({'plugins': {'base_servo': {'enabled': 'false'}}},
                               'legacy', fixtures.FakeRos1(), fixtures.FakeNode())

    def test_malformed_navigation_mount_names_bad_section_before_ros_setup(self):
        import test_main
        import yaml

        def reject(plugins, path):
            config.write_text(yaml.safe_dump({'plugins': plugins}), encoding='utf-8')
            ros = fixtures.FakeRos1()
            with self.assertRaises(ValueError) as error:
                driver.KuavoBundle(test_main.main._load_config(), 'legacy', ros, fixtures.FakeNode())
            self.assertIn(path, str(error.exception))
            self.assertFalse(ros.advertised or ros.subscriptions or ros.published or ros.sent_services)

        with tempfile.TemporaryDirectory() as folder:
            config = Path(folder) / 'config.yaml'
            with patch.dict(os.environ, {'CONFIG_PATH': str(config)}):
                reject(None, 'plugins')
                for name in ('base_drive', 'loco_state'):
                    for bad in (None, False, 'disabled', [], {'enabled':'false'}, {'enabled':1}):
                        with self.subTest(name=name, bad=bad):
                            plugins = {'base_drive': {}, 'loco_state': {}, name: bad}
                            reject(plugins, 'plugins.' + name)
                            reject({**plugins, 'base_servo': {'enabled': False}}, 'plugins.' + name)
                reject({'loco': None, 'loco_state': {}}, 'plugins.loco')
                bundle = driver.KuavoBundle({'plugins': {'loco': None, 'base_drive': {'enabled': False}}},
                                            'legacy', fixtures.FakeRos1(), fixtures.FakeNode())
                try:
                    self.assertFalse(bundle.get_all_tools())
                finally:
                    bundle.close()

    def test_callback_parsed_across_pause_resume_is_not_queued(self):
        self.stable_wall_clock()
        self.start()
        entered, release = threading.Event(), threading.Event()
        stamp = int(time.time()*1000)
        frame = json.dumps({'schema':'motus.control/1', 'mode':'twist', 'dof':6, 'source':'test_navi',
                            'seq':1, 'stamp_ms':stamp, 'obs_stamp_ms':stamp, 'ttl_ms':300,
                            'priority':50, 'values':[0.]*6})
        class Delayed:
            @property
            def data(self):
                entered.set()
                release.wait(2)
                return frame
        worker = threading.Thread(target=self.servo._subscription, args=(Delayed(),))
        worker.start()
        try:
            self.assertTrue(entered.wait(1))
            self.assertEqual(self.call('base_servo', 'pause')['state'], 'paused')
            self.assertEqual(self.call('base_servo', 'resume')['state'], 'running')
        finally:
            release.set()
            worker.join(2)
        self.assertFalse(worker.is_alive())
        with self.servo._lock:
            self.assertIsNone(self.servo._latest)
            self.assertIsNone(self.servo._last)
            self.assertFalse(self.servo._pending_zeros)
        self.assertFalse(self.ros.published or self.ros.sent_services)
        self.send()
        self.assertTrue(wait_until(self.nonzero))

    def test_single_control_input_only_before_chassis_work(self):
        with patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}), \
                patch.object(self.bundle.spatial, 'start_chassis') as start:
            for args in ({'input_topic':'/a', 'input_topics':['/a','/b']},
                         {'input_topic':'/a', 'input_topics':['/b']},
                         {'input_topics':'/a'}, {'input_topics':[]}, {'input_topics':[' ']},
                         {'input_topic':'/actucore/navi/head_cmd'},
                         {'input_topic':'/a', 'input_format':'control/head_velocity'}):
                self.assertEqual(self.call('base_servo','start', **args)['state'], 'error')
                self.assertIsNone(self.servo._subscription)
            start.assert_not_called()
            result = self.call('base_servo','start',input_topics=['/a'],dry_run=True)
            self.assertEqual(result['input'], '/a')
            self.assertEqual(self.call('base_servo','pause')['state'], 'paused')
            self.assertEqual(self.call('base_servo','resume')['state'], 'running')
            self.bundle._upper_route_key = None
            with patch.object(self.bundle.upper_bridge, 'ensure') as ensure:
                time.sleep(.11)
                ensure.assert_not_called()
            self.send()
            self.assertTrue(wait_until(lambda:self.servo._dry_run_applied == 1))
            start.assert_not_called()
            self.assertFalse(self.ros.published or self.ros.sent_services)

    def test_queued_dry_frame_never_becomes_motion_after_reconfigure(self):
        self.call('base_servo', 'config', dry_run=True)
        self.start()
        with self.servo._lock:
            self.send()
            self.assertIsNotNone(self.servo._latest)
            result = self.call('base_servo', 'config', dry_run=False)
            self.assertEqual(result['state'], 'paused')
            self.assertIsNone(self.servo._latest)
        old = int(time.time() * 1000) - 10
        self.assertEqual(self.call('base_servo','resume')['state'], 'running')
        self.send(stamp_ms=old)
        self.assertTrue(wait_until(lambda:self.servo._last is not None))
        self.assertFalse(self.nonzero())
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        self.assertEqual(self.call('base_servo', 'config', speed_preset='medium')['state'], 'paused')
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)
        self.assertNotIn('base', self.bundle.tracker._active)

    def test_inflight_dry_submission_is_fenced_by_same_topic_start(self):
        self.call('base_servo', 'config', dry_run=True)
        self.start()
        entered, release = threading.Event(), threading.Event()
        original = self.servo._sink.submit
        def delayed(command):
            entered.set()
            release.wait(2)
            return original(command)
        with patch.object(self.servo._sink, 'submit', side_effect=delayed), \
                patch.object(self.bundle,'start_motion') as start:
            self.send()
            self.assertTrue(entered.wait(1))
            try:
                result = self.call('base_servo', 'start', input_topic='/actucore/navi/cmd', dry_run=False)
                self.assertEqual(result['stream_state'], 'paused')
                self.assertEqual(self.call('base_servo', 'resume')['state'], 'running')
            finally:
                release.set()
            time.sleep(.12)
            start.assert_not_called()
            self.assertFalse(self.ros.published or self.ros.sent_services)

    def test_idle_zero_never_acquires_base_and_active_zeros_are_immediate(self):
        self.stable_wall_clock()
        def applied(count):
            self.assertTrue(wait_until(lambda: self.servo._applied == count),
                            (count, self.servo._applied, self.servo._last, self.servo._error))
        self.start()
        self.send(values=[0.]*6)
        self.assertTrue(wait_until(lambda:self.servo._last is not None))
        self.assertFalse(self.ros.published or self.ros.sent_services)
        for i in range(1,5):
            self.send(values=[i*.05,0,0,0,0,.25])
            applied(i)
        self.send(values=[0.,0.,0.,0.,0.,.25])
        applied(5)
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)
        self.assertAlmostEqual(self.ros.published[-1][2]['angular']['z'], .25)
        self.send(values=[0.]*6)
        applied(6)
        self.assertEqual(self.ros.published[-1][2]['angular']['z'], 0.)

    def test_rejected_raw_limits_future_and_priority_do_not_refresh_motion(self):
        self.start()
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        future = int(time.time()*1000) + 10_000
        for invalid in ({'values':[9.,0.,0.,0.,0.,.1]}, {'stamp_ms':future},
                        {'obs_stamp_ms':future}, {'source':'other','priority':1}):
            self.send(**invalid)
            time.sleep(.06)
        self.assertEqual(len(self.nonzero()), 1)
        self.assertTrue(wait_until(lambda:self.servo._lease is None))
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)

    def test_missing_observation_time_is_not_replaced_with_command_time(self):
        self.start()
        time.sleep(.002)  # isolate missing observation from the start-ms guard
        command = {'schema': 'motus.control/1', 'mode': 'twist', 'dof': 6,
                   'source': 'test_navi', 'seq': 1, 'stamp_ms': int(time.time()*1000),
                   'ttl_ms': 200, 'priority': 50, 'values': [.1, 0., 0., 0., 0., .1]}
        self.servo._subscription(types.SimpleNamespace(data=json.dumps(command)))
        self.assertTrue(wait_until(lambda:self.servo._last is not None))
        self.assertIn('obs_stamp_ms', self.servo._last['reason'])
        self.assertFalse(self.ros.published or self.ros.sent_services)
        self.send(seq=2)
        self.assertTrue(wait_until(self.nonzero))

    def test_failed_config_zero_latches_delivery_error_without_changing_mode(self):
        self.start()
        self.send()
        self.assertTrue(wait_until(self.nonzero))
        with patch.object(self.ros, 'publish', side_effect=ConnectionError('stop delivery failed')):
            result = self.call('base_servo', 'config', dry_run=True)
        self.assertEqual(result['state'], 'error')
        self.assertTrue(self.bundle.state.motion_send_uncertain)
        self.assertTrue(self.bundle.state.motion_blocked)
        self.assertFalse(self.servo.info()['dry_run'])
        self.assertEqual(self.servo.info()['state'], 'paused')
        self.assertEqual(self.call('base_servo','resume')['state'], 'error')
        self.assertEqual(self.call('base_servo','stop')['state'], 'idle')
        self.assertEqual(self.start()['state'], 'error')
        self.assertEqual(self.call('base_drive','move',vx=.1,duration=.1)['state'], 'error')
        self.assertEqual(len(self.nonzero()), 1)

    def test_stream_relay_watchdog_and_recovery(self):
        self.start();self.send()
        self.assertTrue(wait_until(lambda:self.servo._applied == 1))
        self.assertTrue(self.nonzero())
        self.assertTrue(wait_until(lambda:self.servo._lease is None))
        self.assertEqual(self.ros.published[-1][2]['linear']['x'], 0.)
        self.assertFalse(self.callbacks)  # stream sessions have no pending ACP
        self.send()
        self.assertTrue(wait_until(lambda:self.servo._applied == 2))
        self.assertAlmostEqual(self.nonzero()[-1][2]['linear']['x'], .05)

    def test_retired_watchdog_and_abort_cannot_hold_or_rebase_a_new_lease(self):
        self.stable_wall_clock()
        self.assertEqual(self.start()['state'], 'ready')
        self.send()
        self.assertTrue(wait_until(lambda: self.servo._applied == 1))
        retired = self.servo._sink
        self.assertEqual(self.call('base_servo', 'stop')['state'], 'idle')
        self.assertEqual(self.start()['state'], 'ready')
        self.assertIsNot(retired, self.servo._sink)
        for count in (2, 3):
            self.send(values=[.2,0.,0.,0.,0.,0.])
            self.assertTrue(wait_until(lambda: self.servo._applied == count))
        with self.servo._lock:
            lease, published = self.servo._lease, len(self.ros.published)
            self.assertIsNotNone(lease)
            # Force an old sink's expiry and escalation after a full restart.
            for step in range(1, 7):
                with patch.object(retired, '_clock', return_value=retired._last_apply_ms + step * 301):
                    retired.tick()
            self.assertTrue(retired._stood_down)
            self.assertIs(self.servo._lease, lease)
            self.assertEqual(len(self.ros.published), published)
        self.send(values=[.2,0.,0.,0.,0.,0.])
        self.assertTrue(wait_until(lambda: self.servo._applied == 4))
        self.assertAlmostEqual(self.nonzero()[-1][2]['linear']['x'], .15)

    def test_final_freshness_check_fails_closed_without_observation(self):
        self.assertEqual(self.start(dry_run=True)['state'], 'ready')
        self.send()
        self.assertTrue(wait_until(lambda: self.servo._dry_run_applied == 1))
        with self.servo._lock:
            self.assertTrue(self.servo._fresh())
            command = dict(self.servo._command)
            del command['obs_stamp_ms']
            with patch.object(self.servo, '_command', command):
                self.assertFalse(self.servo._fresh())
        self.assertFalse(self.ros.sent_services or self.ros.published)

    def test_stop_confirms_idle_without_replaying_a_historical_stream_error(self):
        self.start()
        self.servo._error = 'control-enable verification is missing or stale'
        callback = self.servo._subscription
        for _ in range(2):
            self.assertEqual(self.call('base_servo', 'stop'), {'state': 'idle'})
        import test_main
        http = test_main.McpTests()
        with patch.object(test_main.main, '_bundle', self.bundle):
            status, response = http.request(http.rpc('base_servo', {'action': 'stop'}))
        self.assertEqual(status, 200)
        self.assertFalse(response['result'].get('isError', False))
        self.assertEqual(json.loads(response['result']['content'][0]['text']), {'state': 'idle'})
        info = self.servo.info()
        self.assertEqual(info['state'], 'idle')
        self.assertEqual(info['input'], '')
        self.assertEqual(info['error'], 'control-enable verification is missing or stale')
        self.assertIsNone(self.servo._subscription)
        self.assertTrue(self.servo._paused)
        self.assertIsNone(self.servo._latest)
        callback(types.SimpleNamespace(data=json.dumps({'values': [.1]*6})))
        self.assertIsNone(self.servo._latest)
        self.assertFalse(self.ros.published)

    def test_stop_preserves_a_current_zero_send_failure(self):
        self.start(); self.send()
        self.assertTrue(wait_until(lambda: self.nonzero()))
        original = self.ros.publish
        def failure(topic, *args):
            if topic == '/cmd_vel':
                raise ConnectionError('failed stop')
            return original(topic, *args)
        try:
            with patch.object(self.ros, 'publish', side_effect=failure):
                result = self.call('base_servo', 'stop')
                self.assertEqual(result['state'], 'error')
                self.assertIn('zero velocity send failed', result['error'])
                self.assertTrue(self.bundle.state.motion_send_uncertain)
                self.assertTrue(self.bundle.state.motion_blocked)
        finally:
            self.call('base_servo', 'stop')

    def test_start_and_pause_do_not_fail_mcp_because_of_a_previous_stream_error(self):
        import test_main
        http = test_main.McpTests()
        self.start()
        self.servo._error = 'previous stream verification failure'
        with patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}), \
                patch.object(test_main.main, '_bundle', self.bundle):
            for action in ('start', 'pause', 'stop', 'start', 'pause'):
                _, response = http.request(http.rpc('base_servo', {
                    'action': action, 'input_topic': '/actucore/navi/cmd'}))
                result = json.loads(response['result']['content'][0]['text'])
                self.assertFalse(response['result'].get('isError', False), (action, result))
                self.assertEqual(result['state'], {'start': 'ready', 'pause': 'paused', 'stop': 'idle'}[action])
                if action != 'stop':
                    self.assertEqual(result['last_stream_error'], 'previous stream verification failure')
                self.assertEqual(self.servo.info()['error'], 'previous stream verification failure')
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)
        self.assertEqual(self.call('base_servo', 'resume')['state'], 'running')
        self.assertIsNone(self.servo.info()['error'])

    def test_stop_does_not_confirm_idle_when_subscription_cleanup_raises(self):
        self.start()
        with patch.object(self.node, 'destroy_subscription', side_effect=RuntimeError('cleanup failed')):
            result = self.call('base_servo', 'stop')
        self.assertEqual(result['state'], 'error')
        self.assertIn('cleanup failed', result['error'])
        self.assertIsNotNone(self.servo._subscription)
        self.assertTrue(self.servo._paused)
        self.assertEqual(self.call('base_servo', 'stop'), {'state': 'idle'})

    def test_stale_wrong_mode_pinned_axes_and_replayed_frames_are_rejected(self):
        self.start()
        for changes in ({'stamp_ms': 1}, {'obs_stamp_ms': 1}, {'mode': 'joint'},
                        {'values': [0.,0.,.1,0.,0.,0.]}, {'values': [float('nan')]*6}):
            self.send(**changes);time.sleep(.06)
        self.assertFalse(self.nonzero())
        self.send(seq=100)
        self.assertTrue(wait_until(lambda:self.servo._applied == 1))
        self.send(seq=100)
        time.sleep(.08)
        self.assertEqual(self.servo._applied,1)

    def test_pause_is_latched_and_global_stop_does_not_auto_resume(self):
        self.start();self.send()
        self.assertTrue(wait_until(lambda:self.nonzero()))
        self.assertEqual(self.call('base_servo','pause')['state'], 'paused')
        count = len(self.nonzero());self.send();time.sleep(.1)
        self.assertEqual(len(self.nonzero()),count)
        self.call('base_servo','resume');self.send()
        self.assertTrue(wait_until(lambda:len(self.nonzero())>count))
        self.bundle.pause('test_global_stop')
        count=len(self.nonzero());self.send();time.sleep(.1)
        self.assertEqual(len(self.nonzero()),count)
        self.assertEqual(self.servo.info()['state'],'paused')

    def test_explicit_base_command_preempts_stream(self):
        self.start();self.send()
        self.assertTrue(wait_until(lambda:self.nonzero()))
        result=self.call('base_drive','move',vx=.1,duration=.2)
        self.assertEqual(result['state'],'executing')
        self.assertEqual(self.servo.info()['state'],'paused')
        self.send();time.sleep(.06)
        self.assertNotEqual(self.bundle.tracker._active['base'][1],'base_servo')

    def test_explicit_native_navigation_preempts_stream_and_keeps_it_paused(self):
        import tempfile
        from controlled_spatial import SpatialStore
        from test_controlled_spatial import Client
        with tempfile.TemporaryDirectory() as folder:
            self.bundle.spatial.client = client = Client()
            self.bundle.spatial.store = SpatialStore(folder+'/db')
            client.check = {'success': True, 'status': 1, 'arrived': False}
            self.start(); self.send()
            self.assertTrue(wait_until(lambda: self.nonzero()))
            result = self.call('controlled_spatial', 'navigate_to_pose', x=1, y=2, yaw=.3)
            self.assertEqual(result['state'], 'executing')
            self.assertTrue(wait_until(lambda: (self.bundle.spatial._task or {}).get('task_id')))
            self.assertEqual(self.servo.info()['state'], 'paused')
            before = self.servo._applied
            self.send(); time.sleep(.06)
            self.assertEqual(self.servo._applied, before)
            self.assertEqual(self.bundle.tracker._active['base'][1], 'controlled_spatial')
            self.assertIs(self.bundle.state.read('upper_velocity_enabled')[0], False)
            self.assertEqual(self.call('controlled_spatial', 'stop_nav')['state'], 'paused')

    def test_starting_servo_during_base_drive_only_connects_a_paused_input(self):
        result = self.call('base_drive', 'move', vx=.1, duration=1)
        started = self.start()
        self.assertEqual(started['state'], 'ready')
        self.assertEqual(started['stream_state'], 'paused')
        self.send(); time.sleep(.06)
        self.assertTrue(self.bundle.tracker.current('base', result['action_id']))
        self.assertEqual(self.servo._applied, 0)

    def test_start_connects_paused_without_overriding_an_unresolved_native_task(self):
        with patch.object(self.bundle.spatial,'unresolved',return_value=True):
            result = self.start()
            self.assertEqual(result['state'], 'ready')
            self.assertEqual(result['stream_state'], 'paused')
            self.send()
            time.sleep(.06)
            self.assertEqual(self.call('base_servo', 'resume')['state'], 'error')
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)

    def test_loading_explains_discarded_input_and_does_not_replay_it_on_ready(self):
        self.stable_wall_clock()
        with patch.object(self.bundle.spatial, 'startup_status', return_value={'state': 'loading'}):
            self.assertEqual(self.start()['stream_state'], 'loading')
            self.assertIsNone(self.servo.info()['last'])
            self.send(seq=1)
            self.assertTrue(wait_until(lambda: self.servo._latest is None))
            self.assertEqual(self.servo.info()['last'],
                             {'verdict': 'dropped', 'reason': 'chassis startup in progress'})
            self.assertEqual(self.servo.info()['counters']['dropped'], 1)
        self.assertIsNone(self.servo.info()['confirmed_source'])
        self.assertFalse(self.ros.published or self.ros.sent_services)
        self.send(seq=1, with_echo=False)
        self.assertTrue(wait_until(lambda: self.servo.info()['last']['verdict'] == 'rejected'))
        self.assertFalse(self.ros.published or self.ros.sent_services)
        self.send(seq=1)
        self.assertTrue(wait_until(lambda: self.servo.info()['last']['verdict'] == 'clamped'))
        self.assertEqual(len(self.nonzero()), 1)
        self.assertEqual(self.nonzero()[0][2]['linear']['x'], .05)
        self.assertEqual(sum(self.servo.info()['counters'].values()), 3)

    def test_start_and_resume_join_live_shared_chassis_preparation(self):
        from controlled_spatial import ControlledSpatialPlugin, SpatialStore
        from test_controlled_spatial import Client
        spatial = self.bundle.spatial
        with tempfile.TemporaryDirectory() as folder:
            spatial.store = SpatialStore(folder + '/db')
            spatial.client = client = Client()
            original = client.native
            for resume in (False, True):
                with self.subTest(resume=resume):
                    if resume:
                        self.call('base_servo', 'pause')
                    entered, release = threading.Event(), threading.Event()
                    def prepare(operation, **args):
                        if operation == 'prepare':
                            entered.set()
                            release.wait(2)
                        return original(operation, **args)
                    spatial._startup_key = None
                    with patch.object(client, 'native', side_effect=prepare), \
                            patch.object(spatial, 'start_chassis', side_effect=lambda: ControlledSpatialPlugin.start_chassis(spatial)), \
                            patch.object(spatial, 'startup_status', side_effect=lambda: ControlledSpatialPlugin.startup_status(spatial)):
                        spatial.start_chassis()
                        try:
                            self.assertTrue(entered.wait(1))
                            self.assertEqual(self.bundle._transition['action'], 'prepare_chassis')
                            self.assertTrue(spatial.unresolved())
                            result = self.call('base_servo', 'resume') if resume else self.start()
                            self.assertEqual(result['state'], 'loading' if resume else 'ready')
                            self.assertEqual(self.servo.info()['state'], 'loading')
                            self.assertFalse(self.servo._paused)
                            self.assertIsNone(self.servo._lease)
                            self.assertFalse(self.ros.published)
                            self.assertFalse(self.ros.sent_services)
                        finally:
                            release.set()
                            spatial._startup_thread.join(1)
                        self.assertFalse(spatial._startup_thread.is_alive())
                        self.assertEqual(self.servo.info()['state'], 'running')
            self.assertEqual([op for op, _ in client.calls].count('prepare'), 2)
            spatial.store.close()

    def test_start_cannot_join_orphan_preparation_or_other_control_transition(self):
        spatial = self.bundle.spatial
        spatial._restored = True
        spatial._preparation = {'delivery_uncertain': True}
        started = self.start()
        self.assertEqual(started['state'], 'ready')
        self.assertEqual(started['stream_state'], 'paused')
        self.assertEqual(self.call('base_servo', 'resume')['state'], 'error')
        spatial._preparation = None
        self.call('base_servo', 'stop')
        with self.bundle.tracker.lock:
            token = self.bundle._new_transition('resume')
        try:
            self.assertEqual(self.start()['state'], 'error')
            self.assertIsNone(self.servo._subscription)
        finally:
            self.bundle._end_control(token)
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)

    def test_slow_preparation_never_executes_expired_target(self):
        original=self.bundle.acquire_base_lease
        def delayed(*args,**kwargs):
            time.sleep(.35)
            return original(*args,**kwargs)
        with patch.object(self.bundle,'acquire_base_lease',side_effect=delayed):
            self.start();self.send()
            self.assertTrue(wait_until(lambda:self.servo._last is not None))
        self.assertFalse(self.nonzero())
        self.send()
        self.assertTrue(wait_until(lambda:self.nonzero()))

    def test_initial_partial_send_failure_blocks_and_pauses(self):
        original=self.ros.publish
        failed=[]
        def send(topic,*args):
            original(topic,*args)
            if topic=='/cmd_vel' and not failed:
                failed.append(True)
                raise ConnectionError('partial delivery')
        self.ros.publish=send
        self.start();self.send()
        self.assertTrue(wait_until(lambda:self.bundle.state.motion_send_uncertain))
        self.assertTrue(wait_until(lambda:self.servo.info()['state']=='paused'))
        self.assertTrue(self.bundle.state.motion_blocked)
        self.assertFalse(self.nonzero())

    def test_pending_chassis_check_and_old_topic_callback_cannot_drive(self):
        with patch.object(self.bundle.spatial,'startup_status',return_value={'state':'loading'}):
            result = self.start()
            self.assertEqual(result['state'], 'ready')
            self.assertEqual(result['stream_state'], 'loading')
            self.assertEqual(result['startup']['state'], 'loading')
            self.send();time.sleep(.1)
            self.assertFalse(self.nonzero())
        old = self.servo._subscription
        self.call('base_servo','stop')
        self.start()
        now=int(time.time()*1000)
        old(types.SimpleNamespace(data=json.dumps({'schema':'motus.control/1',
            'mode':'twist','dof':6,'source':'old_topic','seq':1,'stamp_ms':now,
            'obs_stamp_ms':now,'ttl_ms':300,'values':[.1,0,0,0,0,0]})))
        time.sleep(.1)
        self.assertFalse(self.nonzero())

    def test_mode_feedback_loss_stops_stream_and_requires_resume(self):
        self.start();self.send()
        self.assertTrue(wait_until(lambda:self.nonzero()))
        self.ros.emit('/mobile_manipulator/lb_mpc_control_mode',0)
        self.assertTrue(wait_until(lambda:self.servo.info()['state']=='paused'))
        count=len(self.nonzero());self.send();time.sleep(.1)
        self.assertEqual(len(self.nonzero()),count)

    def test_reconnect_invalidates_owned_stream_even_when_startup_becomes_idle(self):
        self.start();self.send()
        self.assertTrue(wait_until(lambda:self.nonzero()))
        with patch.object(self.bundle.spatial,'startup_status',return_value={'state':'idle'}):
            self.ros.connection=(True,2)
            self.assertTrue(wait_until(lambda:self.servo.info()['state']=='paused'))
        count=len(self.nonzero());self.send();time.sleep(.1)
        self.assertEqual(len(self.nonzero()),count)

    def test_zero_send_failure_on_explicit_pause_blocks_new_motion(self):
        self.start();self.send()
        self.assertTrue(wait_until(lambda:self.nonzero()))
        original=self.ros.publish
        def failure(topic,*args):
            if topic=='/cmd_vel':
                raise ConnectionError('failed stop')
            original(topic,*args)
        self.ros.publish=failure
        self.assertEqual(self.call('base_servo','pause')['state'],'error')
        self.assertTrue(self.bundle.state.motion_send_uncertain)
        self.assertTrue(self.bundle.state.motion_blocked)
        self.ros.publish=original

    def test_pause_does_not_confirm_stop_ahead_of_a_late_enable(self):
        self.ros.emit('/enable_control_state',False)
        self.bundle.state.verify_enable()
        self.assertEqual(self.start()['state'], 'error')
        self.assertFalse(self.ros.sent_services)
        self.assertFalse(self.ros.published)
        self.assertEqual(self.start(dry_run=True)['state'], 'ready')
        # The servo never starts an enable. Exercise a real, independent
        # control resume racing the global stop while the servo is attached.
        def pending_enable():
            try:
                self.bundle.resume()
            except InterruptedError:
                pass
        entered, release=threading.Event(),threading.Event()
        original=self.ros.wait_service
        def delayed(pending,timeout,cancelled=None):
            if pending[0]=='/enable_control' and pending[2]['data'] is True:
                entered.set();release.wait(2)
                response=original(pending,timeout,None)
                if cancelled.is_set():
                    raise InterruptedError('late enable resolved after cancellation')
                return response
            return original(pending,timeout,cancelled)
        with patch.object(self.ros,'wait_service',side_effect=delayed):
            worker = threading.Thread(target=pending_enable)
            worker.start()
            self.assertTrue(entered.wait(1))
            try:
                self.assertEqual(self.call('base_servo','pause')['state'], 'paused')
                self.assertTrue(self.bundle.state.remote_resume_unresolved)
                result=self.bundle.pause('stop_while_enable_pending')
                self.assertEqual(result['state'],'error')
                self.assertTrue(self.bundle.state.remote_resume_unresolved)
            finally:
                release.set()
                worker.join(2)
                self.assertFalse(worker.is_alive())
            self.assertTrue(wait_until(lambda:self.ros.latched.get('/enable_control_state') is True))
            self.assertTrue(wait_until(lambda:self.bundle._transition is None))
        self.assertEqual(self.bundle.pause('confirm_stop_after_late_enable')['state'], 'paused')
        self.assertFalse(self.ros.latched['/enable_control_state'])
        self.assertFalse(self.nonzero())
        self.assertEqual(self.servo.info()['state'],'paused')

    def test_removed_absolute_action_and_new_profile_limits(self):
        schema=next(t for t in self.bundle.get_all_tools() if t['name']=='base_drive')['inputSchema']
        self.assertNotIn('move_to',schema['properties']['action']['enum'])
        self.assertEqual(self.call('base_drive','move_to',x=0,y=0,yaw=0)['state'],'error')
        self.assertEqual(driver.SPEED_FRACTIONS,{'low':.3,'medium':.6,'high':1.})
        self.assertAlmostEqual(driver.LINEAR_LIMIT,.8)
        self.assertAlmostEqual(driver.ANGULAR_LIMIT,1.)
        self.assertEqual(self.call('base_drive','move',vx=.8,vy=.8,duration=1)['state'],'error')

    def test_start_stays_running_and_applies_when_upper_route_already_ready(self):
        spatial = self.bundle.spatial
        with patch.object(spatial, 'preserve_upper_route', return_value=True), \
                patch.object(spatial, 'startup_status', return_value={'state': 'idle'}), \
                patch.object(spatial, 'start_chassis', return_value={'state': 'ready', 'preparation_deferred': True}):
            started = self.start()
            self.assertEqual(started['state'], 'ready')
            self.assertEqual(started['stream_state'], 'running')
            self.assertFalse(self.servo._paused)
            self.send(values=(.2, 0., 0., 0., 0., 0.))
            self.assertTrue(wait_until(lambda: self.nonzero()))
            self.assertEqual(self.servo._applied, 1)

    def test_start_recovers_stale_upper_bridge_stop_unconfirmed_via_guarded_prepare(self):
        from controlled_spatial import ControlledSpatialPlugin, SpatialStore
        from test_controlled_spatial import Client
        spatial = self.bundle.spatial
        with tempfile.TemporaryDirectory() as folder:
            spatial.store = SpatialStore(folder + '/db')
            spatial.client = Client()
            spatial._restored = True
            spatial._preparation = {'delivery_uncertain': False, 'stage': 'upper_bridge_stop_unconfirmed'}
            spatial._persist()
            self.assertTrue(spatial.preparation_recoverable())
            with patch.object(spatial, 'start_chassis', side_effect=lambda: ControlledSpatialPlugin.start_chassis(spatial)), \
                    patch.object(spatial, 'startup_status', side_effect=lambda: ControlledSpatialPlugin.startup_status(spatial)):
                started = self.start()
                self.assertEqual(started['state'], 'ready')
                self.assertTrue(self.servo._paused)
                self.assertEqual(self.call('base_servo', 'resume')['state'], 'error')
                self.assertIsNone(spatial._startup_thread)
                self.assertEqual(spatial.client.calls, [])
                self.assertTrue(spatial.unresolved())
                # Only the separate explicit chassis operation may recover it.
                spatial.start_chassis()
                spatial._startup_thread.join(2)
                self.assertEqual(spatial.startup_status()['state'], 'running')
                self.assertIsNone(spatial._preparation)
                self.assertFalse(spatial.unresolved())
                self.assertTrue(self.servo._paused)
                self.assertEqual(self.call('base_servo', 'resume')['state'], 'running')
                self.assertFalse(self.servo._paused)
            spatial.store.close()

    def test_speed_presets_config_schema_and_dry_run(self):
        from base_limits import LINEAR_LIMIT, ANGULAR_LIMIT, SPEED_FRACTIONS
        tool = self.servo.tool()
        cfg_props = tool['configSchema']['properties']
        self.assertEqual(cfg_props['speed_preset']['enum'], list(SPEED_FRACTIONS))
        self.assertEqual(cfg_props['speed_preset']['default'], 'low')
        self.assertIs(cfg_props['dry_run']['default'], False)
        # Never copy form defaults into action inputSchema (PR #790 contract).
        self.assertNotIn('default', tool['inputSchema']['properties']['speed_preset'])
        self.assertNotIn('default', tool['inputSchema']['properties']['dry_run'])
        self.assertNotIn('topic', tool['topic_in'][0])
        # Switch speed preset via config action and verify descriptor limits update.
        for name, frac in SPEED_FRACTIONS.items():
            res = self.call('base_servo', 'config', speed_preset=name)
            self.assertEqual(res['speed_preset'], name)
            upper = res['control_interface']['limits']['upper']
            self.assertAlmostEqual(upper[0], LINEAR_LIMIT * frac, places=5)
            self.assertAlmostEqual(upper[5], ANGULAR_LIMIT * frac, places=5)
        self.assertEqual(self.call('base_servo', 'config', speed_preset='turbo')['state'], 'error')
        self.assertEqual(self.call('base_servo', 'config', dry_run='yes')['state'], 'error')
        # dry_run counts/validates frames without publishing /cmd_vel or calling services.
        with patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}):
            started = self.call('base_servo', 'start', input_topic='/actucore/navi/cmd',
                                dry_run=True, speed_preset='low')
        self.assertEqual(started['state'], 'ready')
        self.assertTrue(started['dry_run'])
        self.assertTrue(started['control_interface']['dry_run'])
        self.send(values=(.2, 0., 0., 0., 0., .2))
        self.assertTrue(wait_until(lambda: self.servo._dry_run_applied == 1))
        self.assertFalse(self.ros.published)
        self.assertFalse(self.ros.sent_services)
        # Idempotent same-topic start can toggle dry_run off in place.
        with patch.dict(sys.modules, {'std_msgs.msg': fixtures.std}):
            live = self.call('base_servo', 'start', input_topic='/actucore/navi/cmd',
                             dry_run=False, speed_preset='medium')
        self.assertEqual(live['state'], 'ready')
        self.assertFalse(live['dry_run'])
        self.assertEqual(live['speed_preset'], 'medium')

    def test_chassis_driver_disabled_is_rejected_before_motion(self):
        from controlled_spatial import ControlledSpatialPlugin
        obs = {'agvState': {'estopButtonEvent': False, 'bumperEvent': False,
                            'driverError': False, 'isEnable': False}}
        with self.assertRaisesRegex(RuntimeError, 'chassis_driver_disabled_press_reset'):
            ControlledSpatialPlugin._check_chassis_faults(obs)
        obs['agvState']['isEnable'] = True
        ControlledSpatialPlugin._check_chassis_faults(obs)

    def test_chassis_coordinator_boot_handoff_and_uncertain_refusal(self):
        from unittest.mock import Mock
        self.assertNotIn('enable_remote', self.servo.tool()['inputSchema']['properties']['action']['enum'])
        self.ros.emit('/enable_control_state', False)
        self.bundle.state.motion_blocked = True
        self.bundle.spatial._preparation = {'delivery_uncertain': False, 'stage': 'observe_chassis_auto'}
        self.assertTrue(self.bundle.spatial.preparation_recoverable())
        self.assertEqual(self.bundle.control_ownership()['remote_block_reason'], 'recoverable_chassis_preparation')

        self.bundle.spatial.prepare_chassis = Mock(
            side_effect=lambda **_: setattr(self.bundle.spatial, '_preparation', None))
        self.bundle.upper_bridge.ensure = Mock()
        self.bundle.upper_bridge.info = Mock(return_value={'state': 'ready', 'remote_state': 'ready'})
        res = self.bundle.chassis.enable_remote_for_boot()
        self.assertEqual(res['state'], 'ready')
        self.bundle.spatial.prepare_chassis.assert_called_once()
        self.assertNotIn('base', self.bundle.tracker._active)
        self.assertIsNone(res['control_ownership']['remote_block_reason'])

        self.bundle.spatial._preparation = {'delivery_uncertain': True, 'stage': 'native_upper_handoff'}
        self.assertFalse(self.bundle.spatial.preparation_recoverable())
        self.assertEqual(self.bundle.control_ownership()['remote_block_reason'],
                         'unresolved_chassis_operation_call_stop_nav')
        with self.assertRaisesRegex(RuntimeError, 'stop_nav'):
            self.bundle.chassis.enable_remote_for_boot()

    def test_control_ownership_remote_block_reason_transitions(self):
        from unittest.mock import Mock
        self.ros.emit('/enable_control_state', False)
        self.assertEqual(self.bundle.control_ownership()['remote_block_reason'], 'control_disabled')
        self.ros.emit('/enable_control_state', True)
        self.bundle.state.motion_blocked = True
        self.assertEqual(self.bundle.control_ownership()['remote_block_reason'], 'motion_blocked')
        self.bundle.state.motion_blocked = False
        self.ros.emit('/enable_vel_control_state', True)
        self.bundle._upper_route_key = (self.bundle._stop_epoch, self.bundle.ros1.connection)
        self.bundle.upper_bridge.info = Mock(return_value={'state': 'ready', 'remote_state': 'ready'})
        self.assertIsNone(self.bundle.control_ownership()['remote_block_reason'])
