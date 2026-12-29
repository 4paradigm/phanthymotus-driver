"""Cruzr Y1, original base_servo entry point. No ROS or hardware required."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import yaml

from base_servo import BaseServoPlugin, ZERO, descriptor
from cards import MotionGate
from common.vendor_runtime import DriverBundle
from external_ros import SnapshotBackend
from native_backend import NativeBackend
from reader_process import ReaderProcess


def command(seq, x=.1, y=0., w=.1, **kwargs):
    now = time.time()*1000
    data = dict(schema='motus.control/1', mode='twist', dof=6,
                source='mcp__actucore__navi', seq=seq, stamp_ms=now,
                obs_stamp_ms=now, ttl_ms=200, priority=50, values=[x,y,0,0,0,w])
    return SimpleNamespace(data=json.dumps({**data, **kwargs}))


def accepted_motion(method, **p):
    result=dict(admitted=True,servo_id=p.get('servo_id'),moving=False,accepted=True)
    if method in ('chassis.stop','chassis.status'):
        result.update(write_seq=p.get('write_seq'),
                      measured=dict(source='/odom',vx=0.,vy=0.,wz=0.))
    if method=='chassis.stop':
        result.update(stop_basis='confirmed_stop',not_driver_owned=False)
    return result


class CanvasTests(unittest.TestCase):
    def test_packaged_legacy_and_explicit_disable(self):
        from main import canvas_plugins
        cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'config.yaml').read_text())
        for settings, visible in ((cfg,True), ({},True),
                                  ({'plugins':{'base_servo':{'dry_run':False}}},True),
                                  ({'plugins':{'base_servo':{'enabled':False}}},False),
                                  ({'plugins':{'base_servo':{'enabled':'false'}}},False),
                                  ({'plugins':{'base_servo':{'enabled':'true'}}},False),
                                  ({'plugins':{'base_servo':{'enabled':1}}},False)):
            bundle = DriverBundle(canvas_plugins(settings,'test',None))
            tools = [item for item in bundle.get_all_tools() if item['name']=='base_servo']
            self.assertEqual(int(visible), len(tools))
            if not visible:
                continue
            self.assertTrue(bundle.dispatch('base_servo',{'action':'info'})['dry_run'])
            actions = tools[0]['inputSchema']['x-action-params']
            for spec in actions.values():
                self.assertFalse({'confirm_motion','dry_run'}.intersection(spec['params']))
            self.assertEqual('control/velocity', tools[0]['topic_in'][0]['format'])
            self.assertEqual(300, tools[0]['control_interface']['rate']['max_command_ttl_ms'])
            self.assertNotIn('unit', tools[0]['control_interface']['groups'][0])
            if settings is not cfg:
                for action in ('start', 'config'):
                    result = bundle.dispatch('base_servo',dict(action=action,dry_run=False))
                    self.assertIn('enabled',result['error'])
                self.assertTrue(bundle.dispatch('base_servo',{'action':'info'})['dry_run'])

    def test_estimated_footprint_roundtrips_in_dry_run_only(self):
        body = dict(half_width=.41, half_length=.52, turn_radius_m=.7, source='estimate')
        self.card = BaseServoPlugin({'footprint':body}, {}, 'test', self.ros, self.worker, MotionGate())
        self.assertEqual(body, self.card.get_tool()['control_interface']['footprint'])
        for action, args in (('config',dict(dry_run=False)),
                             ('start',dict(dry_run=False,confirm_motion=True))):
            result = self.card.dispatch(action, args)
            self.assertIn('estimated_footprint',result['error'])
            self.assertTrue(self.card.dry_run)
        self.node.create_subscription.assert_not_called()
        self.activate()
        self.assertTrue(self.card.dry_run)
        self.card.dispatch('stop', {})
        self.worker.call.assert_not_called()

    def test_bad_footprint_only_disables_servo(self):
        from main import canvas_plugins
        body = dict(half_width=.41, half_length=.52, turn_radius_m=.7, source='measured')
        for bad in (dict(body,source='unknown'), dict(body,half_length=True),
                    dict(body,turn_radius_m=.1),dict(body,source='estimate')):
            cfg = {'plugins':{'base_servo':{'enabled':True,'footprint':bad,'dry_run':False},
                              'base_drive':{'enabled':True},'camera':{'enabled':True}}}
            with self.assertLogs('device',level='WARNING') as log:
                bundle = DriverBundle(canvas_plugins(cfg,'test',self.ros))
            names = [tool['name'] for tool in bundle.get_all_tools()]
            self.assertIn('camera',names)
            self.assertIn('base_drive',names)
            self.assertNotIn('base_servo',names)
            self.assertIn('plugins.base_servo',str(log.output))
            self.assertIn('footprint',str(log.output))

    def test_synthetic_footprint_requires_source_and_consistent_geometry(self):
        self.assertNotIn('footprint', descriptor({},{}))
        body = dict(half_width=.41, half_length=.52, turn_radius_m=.7, source='measured')
        self.assertEqual(body, descriptor({'footprint':body},{})['footprint'])
        for edit in ({'source':'unknown'}, {'half_width':True}, {'half_length':0}, {'turn_radius_m':.3}):
            with self.assertRaises(ValueError):
                descriptor({'footprint':{**body, **edit}}, {})
        for override in (True, 0, float('nan'), 21):
            with self.assertRaises(ValueError):
                descriptor({'expected_hz':override}, {})

    def setUp(self):
        self.node, self.worker = Mock(), Mock()
        self.worker.call.side_effect = accepted_motion
        self.ros = SimpleNamespace(ctx_core=None,executor_core=Mock())
        self.card = BaseServoPlugin({}, {'max_linear_speed_mps':.8},'test',self.ros,self.worker,MotionGate())
        modules = {'rclpy.node':SimpleNamespace(Node=Mock(return_value=self.node)),
                   'rclpy.qos':SimpleNamespace(qos_profile_sensor_data=object()),
                   'std_msgs.msg':SimpleNamespace(String=object())}
        context = patch.dict(sys.modules, modules)
        context.start()
        self.addCleanup(context.stop)

    def activate(self, action='start', **args):
        # Normal fixtures publish in a later millisecond. Test the boundary separately.
        with patch('base_servo.threading.Thread') as thread, patch('time.time',return_value=time.time()-.002):
            thread.return_value.is_alive.return_value=False
            result = self.card.dispatch(action, args)
        self.assertEqual('ready',result['state'],result)
        return self.node.create_subscription.call_args.args[2]

    def _halt_during_admission(self, *actions, shutdown=False, resume=False, fail=False):
        from main import canvas_plugins
        closed = []
        camera = SimpleNamespace(owns_canvas_lifecycle=True, get_tool=lambda: {'name': 'camera'},
                                 stop=lambda: closed.append(self.card.gate.owner))
        with patch('main.build_plugins', return_value=[camera, self.card]):
            bundle = DriverBundle(canvas_plugins({}, 'test', self.ros))
        entering, release = threading.Event(), threading.Event()
        resumable = resume and 'stop' not in actions and not shutdown
        request = dict(action='start', dry_run=False, confirm_motion=True)
        if resume:
            old_callback = self.activate(dry_run=False, confirm_motion=True)
            self.assertEqual('paused', self.card.dispatch('pause', {})['state'])
            self.node.create_subscription.reset_mock()
            self.worker.call.reset_mock()
            request = dict(action='resume', confirm_motion=True)

        def delayed(method, **args):
            if method == 'chassis.servo_admit':
                entering.set()
                if not release.wait(4):
                    raise RuntimeError('admission test timed out')
                if fail:
                    raise TimeoutError('admission_failed')
            return accepted_motion(method, **args)

        self.worker.call.side_effect = delayed
        self.addCleanup(self.card.stop)
        with ThreadPoolExecutor(2) as pool:
            launch = pool.submit(bundle.dispatch, 'base_servo', request)
            try:
                self.assertTrue(entering.wait(2))
                if shutdown:
                    stop = pool.submit(bundle.stop_all)
                    self.assertTrue(self.card.event.wait(1))
                    self.assertFalse(stop.done())
                    self.assertFalse(closed)
                else:
                    for action in actions:
                        stop = pool.submit(bundle.dispatch, 'base_servo', dict(action=action))
                        receipt = stop.result(timeout=.5)  # Cannot wait for release below.
                        self.assertEqual('error', receipt['state'])
                        self.assertFalse(receipt['terminal_confirmed'])
                        self.assertEqual('base_servo_admission_cancelling', receipt['error'])
                    if resume:
                        old_callback(command(1))
                    for action in ('start','resume'):
                        retry = pool.submit(bundle.dispatch, 'base_servo', dict(request, action=action)).result(timeout=.5)
                        self.assertEqual('error', retry['state'])
                        self.assertEqual('base_servo_admission_pending', retry['error'])
                info = self.card.dispatch('info', {})
                self.assertEqual('base_servo_admission_cancelling', info['error'])
                self.assertFalse(info['stop_confirmed'])
                self.assertIsNone(info['stop_basis'])
                self.assertEqual(resumable, info['running'])
                self.assertEqual(resumable, info['paused'])
                self.assertFalse(launch.done())
                self.assertEqual('cruzr_servo', self.card.gate.owner)
                with self.assertRaisesRegex(ValueError, 'base_busy:cruzr_servo'):
                    self.card.gate.claim('other')
                self.assertIsNone(self.card.subscription)
            finally:
                release.set()
            result = launch.result(timeout=2)
            stop.result(timeout=2)
        expected = 'admission_failed' if fail else 'base_servo_activation_cancelled'
        self.assertEqual(expected, result.get('error'), result)
        self.assertFalse(result['terminal_confirmed'])
        self.assertEqual([None] if shutdown else [], closed)
        self.node.create_subscription.assert_not_called()
        self.assertIsNone(self.card.subscription)
        info = self.card.dispatch('info', {})
        self.assertEqual(expected, info['error'])
        self.assertEqual(resumable, info['running'])
        self.assertEqual(resumable, info['paused'])
        self.assertFalse(self.card.gate.owner)
        self.assertEqual(['chassis.servo_admit'], [c.args[0] for c in self.worker.call.call_args_list])
        if resumable:
            self.assertIn('confirm_motion', bundle.dispatch('base_servo', dict(action='resume'))['error'])
            self.worker.call.side_effect = accepted_motion
            self.activate('resume', confirm_motion=True)
            self.node.create_subscription.assert_called_once()
            self.assertIsNone(self.card.dispatch('info', {})['error'])
        elif not shutdown:
            self.assertTrue(bundle.dispatch('base_servo', {'action': 'stop'})['terminal_confirmed'])
            self.assertIsNone(self.card.dispatch('info', {})['error'])
            self.assertEqual('error', bundle.dispatch('base_servo', dict(action='resume', confirm_motion=True))['state'])
            self.worker.call.side_effect = accepted_motion
            self.activate(dry_run=False, confirm_motion=True)
            self.node.create_subscription.assert_called_once()

    def test_canvas_stop_cancels_pending_admission(self):
        self._halt_during_admission('stop','stop')

    def test_canvas_stop_cancels_pending_resume(self):
        self._halt_during_admission('stop','stop', resume=True)

    def test_canvas_stop_preserves_late_admission_failure(self):
        self._halt_during_admission('stop','stop', fail=True)

    def test_canvas_stop_preserves_late_resume_failure(self):
        self._halt_during_admission('stop','stop', resume=True, fail=True)

    def test_pause_while_admitting_cancels_subscription(self):
        self._halt_during_admission('pause','pause')

    def test_canvas_pause_preserves_late_admission_failure(self):
        self._halt_during_admission('pause','pause', fail=True)

    def test_canvas_pause_cancels_pending_resume(self):
        self._halt_during_admission('pause','pause', resume=True)

    def test_canvas_pause_preserves_late_resume_failure(self):
        self._halt_during_admission('pause','pause', resume=True, fail=True)

    def test_canvas_stop_during_pending_resume_wins_over_pause(self):
        self._halt_during_admission('pause','stop','pause', resume=True)

    def test_bundle_shutdown_cancels_pending_admission(self):
        self._halt_during_admission(shutdown=True)

    def test_bundle_shutdown_preserves_late_admission_failure(self):
        self._halt_during_admission(shutdown=True, fail=True)

    def test_canvas_lifecycle_requires_explicit_opt_in(self):
        from canvas_lifecycle import CanvasCard
        from main import canvas_plugins
        managed = SimpleNamespace(owns_canvas_lifecycle=True)
        other = SimpleNamespace(owns_canvas_lifecycle='true')
        with patch('main.build_plugins', return_value=[managed, other]):
            direct, wrapped = canvas_plugins({}, 'test', self.ros)
        self.assertIs(managed, direct)
        self.assertIsInstance(wrapped, CanvasCard)

    def test_shutdown_releases_base_before_camera_teardown(self):
        from main import canvas_plugins
        cfg = {'plugins': {name: {'enabled': True} for name in
                           ('camera', 'vision_capture', 'base_drive', 'base_servo')}}
        bundle = DriverBundle(canvas_plugins(cfg, 'test', self.ros))
        events = []
        servo = next(p for p in bundle.plugins if p.get_tool()['name'] == 'base_servo')
        bundle.start_all()
        self.node.create_subscription.assert_not_called()
        self.assertEqual('error', bundle.dispatch('base_servo', dict(action='resume'))['state'])
        result = bundle.dispatch('base_servo', dict(action='start', dry_run=True))
        self.assertEqual('ready', result['state'], result)
        callback = self.node.create_subscription.call_args.args[2]
        closed = []
        stop_servo = servo.stop

        def observe(plugin):
            name = plugin.get_tool()['name']
            events.append(name)
            if name == 'base_servo':
                return stop_servo()
            if name == 'vision_capture':
                info = bundle.dispatch('base_servo', dict(action='info'))
                closed.append((info['running'], self.node.destroy_subscription.call_count, info['owner']))
                callback(command(1))

        for plugin in bundle.plugins:
            plugin.stop = Mock(side_effect=lambda p=plugin: observe(p))
        bundle.stop_all()
        self.assertEqual(['base_servo', 'base_drive'], events[:2])
        self.assertLess(events.index('vision_capture'), events.index('camera'))
        self.assertEqual([(False, 1, None)], closed)
        self.node.destroy_subscription.assert_called_once()
        self.assertEqual(0, bundle.dispatch('base_servo', dict(action='info'))['received'])

    def test_config_replay_cannot_confirm_or_start_motion(self):
        from canvas_lifecycle import CanvasCard
        bundle = DriverBundle([CanvasCard(self.card)])
        def send(action, **params):
            return bundle.dispatch('base_servo',dict(action=action,**params))
        self.assertEqual('error',send('config',dry_run=False,confirm_motion=True)['state'])
        self.assertEqual('idle',send('config',dry_run=False)['state'])
        for confirm in (None, 1, 'true', False):
            result = send('start',input_topic='/cmd',confirm_motion=confirm)
            self.assertIn('confirm_motion',result['error'])
        self.worker.call.assert_not_called()
        self.node.create_subscription.assert_not_called()
        with patch('base_servo.threading.Thread') as thread:
            thread.return_value.is_alive.return_value=False
            ready = send('start',input_topic=None,input_topics=['/cmd'],confirm_motion=True)
            self.assertEqual('ready',ready['state'],ready)
            self.assertEqual('/cmd',ready['input_topic'])
            self.assertFalse(ready['dry_run'])
            self.assertEqual('ready',send('config',dry_run=False)['state'])
            duplicate = send('start')
            self.assertIn('error',duplicate)
            self.assertEqual(duplicate['error'],send('info')['error'])
            self.assertTrue(send('info')['running'])
            self.assertFalse(send('info')['paused'])
            self.assertEqual('paused',send('pause')['state'])
            self.worker.reset_mock()
            denied = send('resume')
            self.assertIn('confirm_motion',denied['error'])
            self.assertEqual(denied['error'],send('info')['error'])
            self.worker.call.assert_not_called()
            self.worker.call.side_effect = RuntimeError('vendor_admission_failed')
            self.assertEqual('error',send('resume',confirm_motion=True)['state'])
            info = send('info')
            self.assertEqual('vendor_admission_failed',info['error'])
            self.assertTrue(info['paused'])
            self.assertEqual('paused',send('pause')['state'])
            self.assertEqual('vendor_admission_failed',send('info')['error'])
            self.assertEqual('paused',send('config',dry_run=False)['state'])
            self.assertEqual('vendor_admission_failed',send('info')['error'])
            self.assertIsNone(info['owner'])
            self.assertNotIn('validated',info)
            self.assertEqual('idle',send('stop')['state'])

    def test_session_rejects_same_millisecond_and_resume_rejects_sequence_reset(self):
        with patch('time.time',return_value=1700000000.) as clock, patch('base_servo.threading.Thread') as thread:
            thread.return_value.is_alive.return_value=False
            for action in ('start','resume','start'):
                old = command(101)
                self.assertEqual('ready',self.card.dispatch(action,{})['state'])
                callback = self.node.create_subscription.call_args.args[2]
                callback(old)
                self.card._tick()
                self.assertEqual(ZERO,self.card.output)
                self.assertEqual('rejected',self.card.last['verdict'])
                clock.return_value += .01
                callback(command(1))
                self.card._tick()
                if action == 'resume':
                    self.assertEqual(ZERO,self.card.output)
                    self.assertEqual('non_increasing_seq',self.card.last['reason'])
                    self.assertIn('stop',self.card.last['hint'])
                    self.assertIn('start',self.card.last['hint'])
                    self.card.dispatch('stop',{})
                else:
                    self.assertGreater(self.card.output[0],0)
                    self.card.dispatch('pause',{})
                clock.return_value += .01
        self.worker.call.assert_not_called()

    def test_multiple_topics_or_disagreement_denied_before_admission(self):
        for settings in ({'input_topics':['/t','/t2']}, {'input_topics':['/t1'],'input_topic':'/t2'},
                         {'input_topic':'/bad/3a'}, {'input_topics':'/t'}, {'input_topic':'/bad/'},
                         {'input_topic':'/actucore/navi/head_cmd'}):
            out = self.card.dispatch('start',dict(settings,dry_run=False,confirm_motion=True))
            self.assertEqual('error',out['state'])
        self.worker.call.assert_not_called()
        self.node.create_subscription.assert_not_called()
        self.activate(input_topics=['/ok/cmd'])
        self.assertEqual('/ok/cmd',self.card.topic)

    def test_old_callbacks_ignored_across_pause_and_restart(self):
        previous = self.activate()
        for halt, activate in (('pause','resume'), ('stop','start')):
            self.card.dispatch(halt,{})
            current = self.activate(activate)
            previous(command(2))
            self.card._tick()
            self.assertEqual(ZERO,self.card.output)
            current(command(1))
            self.card._tick()
            self.assertGreater(self.card.output[0],0)
            previous = current
        self.worker.call.assert_not_called()

    def test_wrong_units_control_roles_raw_and_combined_limits(self):
        callback = self.activate(dry_run=False, confirm_motion=True)
        self.worker.reset_mock()
        for edit in ({'x':99.}, {'x':.7,'y':.7}, {'w':1.}, {'frame':'map'},
                     {'frame':'base_link','frame_id':'map'}, {'frame_id':None},
                     {'header':{'frame_id':'map'}},
                     {'control_interface':{'frame_id':'map'}}, {'control_interface':{'mode':'position'}},
                     {'mode':'velocity'}, {'units':{'linear':'mm/s','angular':'rad/s'}},
                     {'source':'navi'}, {'units':{'linear':'m/s','angular':'rad/s','time':'ms'}},
                     {'control_interface':{'units':{'linear':'m/s','angular':'deg/s'}}},
                     {'source':'mcp__actucore__navi_head'}, {'source':'other','priority':200},
                     {'values':[0,0,1,0,0,0]}, {'x':True}, {'y':float('nan')}, {'gripper':0}):
            callback(command(1, **edit))
            self.card._tick()
            self.assertEqual('rejected',self.card.last['verdict'])
            self.assertEqual(ZERO,self.card.output)
        self.worker.call.assert_not_called()

    def test_replayed_sequence_does_not_mask_a_contract_error(self):
        callback = self.activate()
        callback(command(17))
        self.card._tick()
        previous = self.card.output, self.card.deadline
        invalid = [{'priority': True}, {'frame_id': 'map'}, {'units': {'linear': 'mm/s'}},
                   {'schema': 'wrong'}, {'values': [0]*5}, {'values': [0,0,1,0,0,0]},
                   {'x': .7, 'y': .7}, {'source': 'mcp__actucore__navi_head'}]
        for edit in invalid:
            callback(command(16, **edit))
            self.assertEqual('rejected', self.card.last['verdict'], edit)
        callback(command(17))
        self.assertEqual('non_increasing_seq', self.card.last['reason'])
        self.assertEqual((len(invalid),1,1,17), (self.card.rejected,self.card.dropped,
                                                  self.card.applied,self.card.last_seq))
        self.assertEqual(previous, (self.card.output, self.card.deadline))
        self.worker.call.assert_not_called()

    def test_expired_and_stale_are_dropped_but_malformed_frames_are_rejected(self):
        callback=self.activate(dry_run=False,confirm_motion=True)
        self.worker.reset_mock()
        msg=command(1)
        stamp=json.loads(msg.data)['stamp_ms']
        with patch.object(self.card.sink,'_wall_clock',return_value=stamp+201):
            callback(msg)
        self.assertEqual('dropped',self.card.last['verdict'])
        self.assertIn('expired',self.card.last['reason'])
        callback(command(2,obs_stamp_ms=time.time()*1000-501))
        self.assertEqual('dropped',self.card.last['verdict'])
        self.assertIn('observation',self.card.last['reason'])
        callback(command(3,units={'linear':'cm/s','angular':'rad/s'}))
        self.assertEqual('rejected',self.card.last['verdict'])
        callback(command(4,x=10.))
        self.assertEqual('rejected',self.card.last['verdict'])
        info=self.card.dispatch('info',{})
        self.assertEqual((4,0,2,2),(info['received'],info['applied'],info['dropped'],info['rejected']))
        self.assertIsNone(self.card.last_seq)
        self.worker.call.assert_not_called()

    def test_early_zero_expiring_between_preview_and_submit_is_counted_once(self):
        callback=self.activate(dry_run=False,confirm_motion=True)
        self.worker.reset_mock()
        msg=command(2,x=0,w=0)
        stamp=json.loads(msg.data)['stamp_ms']
        sink=self.card.sink
        with patch.object(sink,'_wall_clock',side_effect=[stamp,stamp+201]), \
             patch.object(sink,'validate',wraps=sink.validate) as preview, \
             patch.object(sink,'submit',wraps=sink.submit) as submit:
            callback(msg)
        self.assertEqual(1,preview.call_count)
        self.assertEqual(1,submit.call_count)
        info=self.card.dispatch('info',{})
        self.assertEqual((1,0,1,0),(info['received'],info['applied'],info['dropped'],info['rejected']))
        self.assertEqual('dropped',info['last']['verdict'])
        self.assertIsNone(self.card.last_seq)
        self.worker.call.assert_not_called()

    def test_delayed_inbox_and_out_of_order_pending_each_drop_one(self):
        callback=self.activate(dry_run=False,confirm_motion=True)
        self.worker.reset_mock()
        msg=command(9)
        stamp=json.loads(msg.data)['stamp_ms']
        callback(msg)
        callback(command(8))
        self.assertEqual('dropped',self.card.last['verdict'])
        self.assertEqual('out_of_order_pending_seq',self.card.last['reason'])
        with patch.object(self.card.sink,'_wall_clock',return_value=stamp+201):
            self.card._tick()
        info=self.card.dispatch('info',{})
        self.assertEqual((2,0,2,0),(info['received'],info['applied'],info['dropped'],info['rejected']))
        self.assertIn('expired',info['last']['reason'])
        self.worker.call.assert_not_called()

    def test_rejection_identity_comes_only_from_this_frame(self):
        callback = self.activate()
        callback(command(3,x=0,w=0))
        self.assertEqual(3,self.card.dispatch('info',{})['last']['seq'])
        callback(command(4,frame_id='map'))
        last = self.card.dispatch('info',{})['last']
        self.assertEqual(('rejected',4,'mcp__actucore__navi'),
                         (last['verdict'],last.get('seq'),last.get('source')))
        for invalid in (SimpleNamespace(data='{'),command(False),command(-1),
                        command(5,source='mcp__actucore__navi_head')):
            callback(invalid)
            last = self.card.dispatch('info',{})['last']
            self.assertEqual('rejected',last['verdict'])
            self.assertNotIn('seq',last)
            self.assertNotIn('source',last)
        self.assertEqual((1,5,3),(self.card.applied,self.card.rejected,self.card.last_seq))
        self.worker.call.assert_not_called()

    def test_slew_between_valid_vectors_can_exceed_circular_limit(self):
        callback = self.activate(dry_run=False,confirm_motion=True)
        # Both endpoints have norm < .8. Independent .03 steps visit
        # (.63, .499), which lies outside Y1's circular velocity envelope.
        self.card.sink.rebase((.6,.529,0,0,0,0))
        self.worker.reset_mock()
        invalid_step=command(1,x=.63,y=.492,w=0)
        callback(invalid_step)
        self.card._tick()
        self.assertEqual('intermediate_linear_speed_outside_limits',self.card.last['reason'])
        last = self.card.dispatch('info',{})['last']
        self.assertEqual(('rejected',1,'mcp__actucore__navi'),
                         (last['verdict'],last.get('seq'),last.get('source')))
        self.assertEqual(ZERO,self.card.output)
        self.worker.call.assert_not_called()
        self.assertEqual((0,1,1),(self.card.applied,self.card.rejected,self.card.last_seq))
        callback(invalid_step)
        self.assertEqual('non_increasing_seq',self.card.last['reason'])
        self.assertEqual((0,1,1),(self.card.applied,self.card.rejected,self.card.dropped))
        callback(command(2,x=0,w=0))
        self.assertEqual((1,1,1,2),(self.card.applied,self.card.rejected,self.card.dropped,self.card.last_seq))
        self.assertEqual(ZERO,self.card.output)
        self.worker.call.assert_not_called()
        self.card.last_submit=0
        callback(command(3))
        self.card._tick()
        self.assertEqual((2,1,1,3),(self.card.applied,self.card.rejected,self.card.dropped,self.card.last_seq))
        self.assertEqual(['chassis.drive'],[c.args[0] for c in self.worker.call.call_args_list])

    def test_axis_cancel_holds_and_invalidates_pending_even_if_slew_is_rejected(self):
        callback=self.activate(dry_run=False,confirm_motion=True)
        self.card.output=(.6,.529,0,0,0,.1)
        self.card.sink.rebase(self.card.output)
        self.card.hardware_active=True
        self.card.inflight=(self.card.servo_id,1)
        self.card.cancel_worker=Mock()
        self.card.cancel_worker.call.return_value={'cancelled_through':1}
        callback(command(7,x=.63,y=.492,w=.1))
        self.assertIsNotNone(self.card.inbox)
        callback(command(1,x=.63,y=.492,w=0))
        self.assertEqual('intermediate_linear_speed_outside_limits',self.card.last['reason'])
        self.assertEqual(1,self.card.dispatch('info',{})['last'].get('seq'))
        self.assertTrue(self.card.hold_pending)
        self.assertEqual(ZERO,self.card.output)
        self.assertIsNone(self.card.inbox)
        self.card.cancel_worker.call.assert_called_once_with(
            'chassis.cancel_pending',servo_id=self.card.servo_id,write_seq=1)
        self.assertEqual((0,1,1),(self.card.applied,self.card.rejected,self.card.last_seq))

    def test_short_host_lease_identifies_rejection_before_any_reader_request(self):
        callback=self.activate(dry_run=False,confirm_motion=True)
        self.worker.reset_mock()
        with patch('time.monotonic',return_value=250.):
            callback(command(1,ttl_ms=15))
            self.card._tick()
        self.worker.call.assert_not_called()
        self.assertEqual(ZERO,self.card.output)
        drive=self.card.dispatch('info',{})['last_drive']
        self.assertTrue(drive['expired'])
        self.assertFalse(drive['accepted'])
        self.assertEqual('driver',drive['timing']['stage'])
        self.assertLess(drive['timing']['remaining_ms'],20)

    def test_minimum_watchdog_is_not_the_preflight_time_budget(self):
        self.card.watchdog_ms = 20
        callback = self.activate(dry_run=False,confirm_motion=True)
        with patch('time.monotonic',return_value=250.):
            callback(command(1))
            self.card._tick()
            sent = self.worker.call.call_args.kwargs
        self.assertEqual(20,sent['watchdog_ms'])
        self.assertGreater(sent['expires_mono_ms']-250000,20)
        self.assertLessEqual(sent['expires_mono_ms']-250000,100)

    def test_buffered_frame_can_expire_after_commit_before_output_selection(self):
        callback = self.activate()
        submit = self.card._submit
        with patch('time.monotonic', return_value=250.) as clock:
            def delayed(*args):
                submit(*args)
                self.assertNotEqual(ZERO, self.card.output)
                clock.return_value += .201
            with patch.object(self.card, '_submit', side_effect=delayed):
                callback(command(1, ttl_ms=200))
                self.card._tick()
        self.assertEqual(1, self.card.applied)
        self.assertEqual(ZERO, self.card.output)
        self.assertEqual(0, self.card.last_apply)

    def test_cancel_does_not_refresh_previous_velocity_between_samples(self):
        callback = self.activate(dry_run=False, confirm_motion=True)
        callback(command(1))
        self.card._tick()
        self.assertEqual(.03,self.card.output[0])
        self.worker.reset_mock()
        callback(command(2))
        callback(command(3, x=0, w=0))
        callback(command(2))
        self.card.last_apply = 0
        self.card._tick()
        self.assertEqual(ZERO, self.card.output)
        self.assertEqual(['chassis.stop','chassis.status'],[c.args[0] for c in self.worker.call.call_args_list])
        self.card.last_submit = 0
        self.card._tick()
        self.assertEqual('dropped',self.card.last['verdict'])
        self.assertEqual(ZERO,self.card.output)

    def _zero_during_drive(self, *, accepted, brake_failed=False):
        callback = self.activate(dry_run=False,confirm_motion=True)
        self.card.cancel_worker = Mock()
        self.card.cancel_worker.call.return_value = {'cancelled_through':1}
        entered, release = threading.Event(), threading.Event()
        calls = []
        def call(method, **p):
            calls.append((method,p.get('write_seq')))
            if method == 'chassis.drive':
                entered.set()
                release.wait(2)
                return {'accepted':accepted,'cancelled':not accepted}
            if method == 'chassis.stop' and brake_failed:
                raise TimeoutError('zero_brake_unknown')
            result=accepted_motion(method,**p)
            if method == 'chassis.stop' and not accepted:
                result.update(stop_basis='no_write',not_driver_owned=True)
            return result
        self.worker.call.side_effect = call
        callback(command(1))
        # Run exactly one tick, so a brake deferred to a later tick cannot pass.
        with patch.object(self.card.event,'wait',side_effect=[False,True]):
            thread = threading.Thread(target=self.card._run)
            thread.start()
            try:
                self.assertTrue(entered.wait(1))
                callback(command(1,x=0,w=0))
                callback(command(2,x=0,w=0,frame_id='map'))
                self.card.cancel_worker.call.assert_not_called()
                callback(command(2,x=0,w=0))
                self.assertEqual(ZERO,self.card.output)
            finally:
                release.set()
                thread.join(1)
        self.assertFalse(thread.is_alive())
        self.card.cancel_worker.call.assert_called_once_with(
            'chassis.cancel_pending',servo_id=self.card.servo_id,write_seq=1)
        expected = [('chassis.drive',1),('chassis.stop',2)]
        if not brake_failed:
            expected.append(('chassis.status',2))
        self.assertEqual(expected,calls)
        info = self.card.dispatch('info',{})
        self.assertEqual(not brake_failed,info['stop_confirmed'])
        self.assertEqual(accepted,info['last_drive']['accepted'])
        self.assertEqual(2,info['last']['seq'])
        if brake_failed:
            self.assertIn('zero_brake_unknown',info['error'])
            self.assertEqual('cruzr_servo',info['owner'])
            self.card._tick()
            self.assertEqual(expected,calls)
        else:
            self.assertEqual('ready',info['state'])
            if not accepted:
                self.assertTrue(info['last_drive']['cancelled'])

    def test_zero_cancels_pending_preflight_without_pausing(self):
        self._zero_during_drive(accepted=False)

    def test_zero_brakes_inflight_drive_before_first_tick_exits(self):
        self._zero_during_drive(accepted=True)

    def test_zero_during_drive_does_not_retry_failed_first_brake(self):
        self._zero_during_drive(accepted=True,brake_failed=True)

    def test_stop_during_failed_drive_preserves_both_failures(self):
        callback = self.activate(dry_run=False, confirm_motion=True)
        def fail(method, **params):
            if method == 'chassis.drive':
                self.card.event.set()
                raise TimeoutError('drive_outcome_unknown')
            raise TimeoutError('brake_unconfirmed')
        self.worker.call.side_effect = fail
        callback(command(1))
        with patch.object(self.card.event, 'wait', side_effect=[False, True]):
            self.card._run()
        info = self.card.dispatch('info', {})
        self.assertIn('drive_outcome_unknown', info['error'])
        self.assertIn('brake_unconfirmed', info['error'])
        self.assertFalse(info['stop_confirmed'])
        self.assertEqual('cruzr_servo', info['owner'])
        self.assertEqual(['chassis.servo_admit', 'chassis.drive', 'chassis.stop'],
                         [call.args[0] for call in self.worker.call.call_args_list])

    def test_axis_cancellation_does_not_add_steps_or_replay_translation(self):
        callback = self.activate()
        for seq in range(3):
            self.card.last_submit = 0
            callback(command(seq))
            self.card._tick()
        self.assertGreater(self.card.output[0],.03)
        self.card.last_submit = 0
        callback(command(3,x=0))
        self.assertEqual(0,self.card.output[0])
        self.assertGreater(self.card.output[5],0)
        callback(command(4,x=.04,w=0))
        self.assertEqual(ZERO,self.card.output)
        self.assertEqual('ready',self.card.dispatch('config',{'dry_run':True})['state'])
        self.assertEqual('error',self.card.dispatch('config',{'dry_run':False})['state'])

    def test_invalid_high_sequence_cannot_suppress_a_valid_zero(self):
        for bad in ({'stamp_ms':1}, {'schema':'wrong'}, {'obs_stamp_ms':1}):
            with self.subTest(bad=bad):
                callback = self.activate(dry_run=False,confirm_motion=True)
                self.card.last_apply = 0
                callback(command(1))
                self.card._tick()
                self.assertGreater(self.card.output[0],0.)
                self.worker.reset_mock()
                callback(command(100,**bad))
                callback(command(2,x=0,w=0))
                time.sleep(.056)
                self.card._tick()
                self.assertEqual(['chassis.stop','chassis.status'],
                                 [c.args[0] for c in self.worker.call.call_args_list])
                self.assertEqual(ZERO,self.card.output)
                self.assertEqual('idle', self.card.stop()['state'])

    def test_wrong_owner_or_unconfirmed_admission_cannot_activate(self):
        self.worker.call.side_effect = None
        self.worker.call.return_value = {'admitted':True}
        args = {'dry_run':False, 'confirm_motion':True}
        self.assertEqual('error', self.card.dispatch('start',args)['state'])
        self.card.gate.claim('other')
        self.assertEqual('error', self.card.dispatch('start',args)['state'])
        self.assertEqual('other',self.card.gate.owner)
        self.node.create_subscription.assert_not_called()

    def test_failed_drive_and_brake_retain_owner_for_explicit_retry(self):
        callback = self.activate(dry_run=False,confirm_motion=True)
        self.worker.call.side_effect = None
        self.worker.call.return_value = {'accepted':False,'expired':True}
        callback(command(1))
        with patch.object(self.card.event, 'wait', side_effect=[False,True]):
            self.card._run()
        info = self.card.dispatch('info',{})
        self.assertEqual('error',info['state'])
        self.assertEqual(0,info['accepted_drive_calls'])
        self.assertFalse(info['stop_confirmed'])
        self.assertIn('drive_expired', info['error'])
        self.assertEqual((1,0),(info['applied'],info['rejected']))
        self.assertIsNotNone(self.card.gate.owner)
        self.assertEqual('error',self.card.dispatch('resume',{'confirm_motion':True})['state'])
        self.assertIn('drive_expired',self.card.dispatch('info',{})['error'])
        self.worker.call.side_effect = accepted_motion
        self.assertEqual('idle',self.card.stop()['state'])
        self.assertIsNone(self.card.gate.owner)

    def test_direct_shutdown_while_admitting_cancels_subscription(self):
        started, release = threading.Event(), threading.Event()
        def admit(method, **params):
            started.set()
            release.wait(1)
            return {'admitted':True, 'servo_id':params['servo_id']}
        self.worker.call.side_effect = admit
        results = []
        task = threading.Thread(target=lambda: results.append(self.card.dispatch(
            'start', {'confirm_motion':True,'dry_run':False})))
        task.start()
        self.assertTrue(started.wait(1))
        stop = threading.Thread(target=self.card.stop)
        stop.start()
        self.assertTrue(self.card.event.wait(1))
        release.set()
        task.join(1)
        stop.join(1)
        self.assertEqual('error', results[0]['state'])
        self.node.create_subscription.assert_not_called()
        self.assertIsNone(self.card.gate.owner)

    def test_failed_zero_brake_never_retries_without_explicit_stop(self):
        callback = self.activate(dry_run=False, confirm_motion=True)
        callback(command(1))
        self.card._tick()
        self.worker.reset_mock()
        self.worker.call.side_effect = TimeoutError('stop_unknown')
        callback(command(2,x=0,w=0))
        with patch.object(self.card.event, 'wait', side_effect=[False,True]):
            self.card._run()
        self.assertEqual(['chassis.stop'],[c.args[0] for c in self.worker.call.call_args_list])
        self.assertFalse(self.card.stop_confirmed)
        self.assertEqual('cruzr_servo',self.card.gate.owner)
        self.worker.call.side_effect = accepted_motion
        self.assertEqual('idle',self.card.stop()['state'])
        self.assertIsNone(self.card.gate.owner)


class ReaderTests(unittest.TestCase):
    def setUp(self):
        # Keep robot source time advancing deterministically even if the
        # offline host clock is being adjusted during a stop timeout.
        clock = patch('native_backend.time.time_ns', return_value=time.time_ns())
        self.source_clock = clock.start()
        self.addCleanup(clock.stop)
        self.snapshots = SnapshotBackend()
        self.rpc = Mock()
        self.chassis = dict(mode='CHASSIS_MODE_AUTONOMOUS',moving=False,estop=False,fault=False)
        self.battery = dict(level=80,charging=False)
        self.emergency = {'is_active':False}
        self.actions = []
        def call(board, service, method, *args, **kwargs):
            if method in ('Drive','Stop'):
                self.actions.append((method,args))
                return {}
            return {'ObserveStatus':{'current':self.chassis}, 'GetStatus':{'value':self.emergency},
                    'GetBatteryStatus':{'value':self.battery}}[method]
        self.rpc.call.side_effect = call
        # Synthetic session IDs in this fixture start at monotonic ns 15.
        with patch('native_backend.time.monotonic_ns',return_value=10):
            self.backend = NativeBackend(self.snapshots,self.rpc,Mock())
        self.backend.odom_clock_error_bound_ms = 0  # Both ends share the test clock.
        self.backend.spatial.idle = Mock()
        self.admit = dict(servo_id=15, confirm_motion=True,linear_limit=.8,angular_limit=1.)
        self.target = dict(servo_id=15,write_seq=1,vx=.05,vy=0,wz=0,watchdog_ms=100,
                           expires_wall_ms=time.time()*1000+200,expires_mono_ms=time.monotonic()*1000+200)

    def sample(self, x=0., y=0., w=0., age_ms=0, frame='base_link'):
        self.source_clock.return_value += 1000000
        sec,nsec = divmod(time.time_ns() - age_ms*1000000,10**9)
        self.snapshots.receive('odom',dict(header=dict(stamp=dict(sec=sec,nanosec=nsec)),
                 child_frame_id=frame,twist=dict(twist=dict(linear=dict(x=x,y=y),angular=dict(z=w)))))

    def test_session_id_must_be_newer_than_reader_start_and_not_in_the_future(self):
        self.sample()
        with patch('native_backend.time.monotonic_ns',return_value=20):
            with self.assertRaisesRegex(RuntimeError,'reader_session_lost'):
                self.backend.call('chassis.servo_admit',dict(self.admit,servo_id=10))
            with self.assertRaisesRegex(ValueError,'invalid_session'):
                self.backend.call('chassis.servo_admit',dict(self.admit,servo_id=21))
            self.assertTrue(self.backend.call('chassis.servo_admit',self.admit)['admitted'])
        self.assertFalse(self.actions)

    def test_unknown_or_impossible_clock_mapping_prevents_motion(self):
        self.sample(age_ms=10)
        for bound in (None, '0', False, float('nan'), float('inf'), -1, 500):
            self.backend.odom_clock_error_bound_ms = bound
            with self.assertRaisesRegex(RuntimeError,'clock_unverified.*age_ms=unknown.*stamp_ns=.*reader_unix_ns='):
                self.backend.call('chassis.servo_admit',self.admit)
        self.backend.odom_clock_error_bound_ms = 11
        with self.assertRaisesRegex(RuntimeError,'clock_conflict'):
            self.backend.call('chassis.servo_admit',self.admit)
        self.backend.odom_clock_error_bound_ms = 3
        result = self.backend.call('chassis.servo_admit',self.admit)
        self.assertEqual(3,result['measured']['clock_error_bound_ms'])
        self.assertEqual(13,result['measured']['max_sample_age_ms'])
        self.source_clock.return_value += 487_000_000
        with self.assertRaisesRegex(RuntimeError,'stale_speed.*stamp_ns=.*reader_unix_ns='):
            self.backend.call('chassis.drive',self.target)
        self.assertFalse(self.actions)

    def test_stop_needs_source_time_after_brake_including_clock_uncertainty(self):
        self.backend.odom_clock_error_bound_ms = 3
        self.sample(age_ms=10)
        now = self.source_clock.return_value
        for delta in (0,3):
            with self.assertRaisesRegex(RuntimeError,'pre_stop_odometry'):
                self.backend._servo_speed((.8,1),True,(0,now-(10+delta)*1_000_000))
        self.assertEqual(0,self.backend._servo_speed((.8,1),True,(0,now-14_000_000))['vx'])
        self.assertFalse(self.actions)

    def test_reader_receives_only_explicit_clock_error_declaration(self):
        key = 'CRUZR_Y1_ODOM_CLOCK_ERROR_BOUND_MS'
        cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'config.yaml').read_text())
        with patch.dict('os.environ',{key:'0'}):
            for settings in (cfg,{}):
                self.assertIsNone(json.loads(ReaderProcess(settings).env[key]))
            cfg['external_ros']['odom_clock_error_bound_ms'] = 2.5
            self.assertEqual(2.5,json.loads(ReaderProcess(cfg).env[key]))

    def test_same_stamp_conflict_blocks_drive_until_strictly_new_valid_feedback(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        seq = 0
        for x in (2., None, False):
            with self.subTest(x=x):
                self.sample()
                stamp = self.source_clock.return_value
                prior = self.snapshots.samples['odom']
                self.source_clock.return_value = stamp-1_000_000
                self.sample()
                self.assertEqual(prior,self.snapshots.samples['odom'])
                self.assertEqual(0,self.backend._servo_speed((.8,1),True)['vx'])
                if x is None:
                    incomplete = json.loads(json.dumps(prior[2]))
                    del incomplete['twist']['twist']['linear']['x']
                    self.snapshots.receive('odom',incomplete)
                else:
                    self.source_clock.return_value = stamp-1_000_000
                    self.sample(x=x)
                self.assertEqual(prior,self.snapshots.samples['odom'])
                for age in (0,1):
                    self.source_clock.return_value = stamp-1_000_000
                    self.sample(age_ms=age)
                    seq += 1
                    with self.assertRaisesRegex(RuntimeError,'conflicting_odometry'):
                        self.backend.call('chassis.drive',dict(self.target,write_seq=seq))
                self.assertFalse(self.actions)
                self.sample(y=None)
                seq += 1
                with self.assertRaisesRegex(RuntimeError,'missing_speed'):
                    self.backend.call('chassis.drive',dict(self.target,write_seq=seq))
                self.assertFalse(self.actions)
        self.sample()
        self.assertTrue(self.backend.call('chassis.drive',dict(self.target,write_seq=seq+1))['accepted'])
        self.assertEqual(['Drive'],[method for method,_ in self.actions])

    def test_same_stamp_conflict_blocks_admission_and_stop_confirmation(self):
        self.sample()
        self.source_clock.return_value -= 1_000_000
        self.sample(w=.5)
        with self.assertRaisesRegex(RuntimeError,'conflicting_odometry'):
            self.backend.call('chassis.servo_admit',self.admit)
        with self.assertRaisesRegex(RuntimeError,'conflicting_odometry'):
            self.backend._servo_speed((.8,1),True,(0,self.source_clock.return_value-1))
        self.assertFalse(self.actions)

    def test_invalid_missing_conflicting_stale_or_unknown_feedback_never_drives(self):
        for changes, error in ((None,'missing_odometry'), ({'age_ms':700},'stale_speed'),
                               ({'x':None},'missing_speed'), ({'y':True},'invalid_speed'),
                               ({'w':.1},'stationary_feedback_conflict'), ({'frame':'map'},'body_frame')):
            if changes:
                self.sample(**changes)
            with self.assertRaisesRegex(RuntimeError, error):
                self.backend.call('chassis.servo_admit',self.admit)
        self.assertEqual([],self.actions)

    def test_charging_estop_or_unknown_battery_blocks_admission(self):
        self.sample()
        for level,charging,active in ((0,False,False),(101,False,False),(80,True,False),
                                       (None,False,False),(80,False,True),(80,False,None)):
            self.battery.update(level=level,charging=charging)
            self.emergency.update(is_active=active)
            with self.assertRaises(RuntimeError):
                self.backend.call('chassis.servo_admit',self.admit)
        self.assertEqual([],self.actions)

    def test_invalid_clock_declaration_keeps_reader_available_but_servo_blocked(self):
        from external_ros import odom_clock_bound
        self.sample()
        for value in ('not JSON','[','1.0.0'):
            env = {'CRUZR_Y1_ODOM_CLOCK_ERROR_BOUND_MS':value}
            self.backend.odom_clock_error_bound_ms = odom_clock_bound(env)
            self.assertIsNone(self.backend.odom_clock_error_bound_ms)
            with self.assertRaisesRegex(RuntimeError,'clock_unverified'):
                self.backend.call('chassis.servo_admit',self.admit)
        self.assertEqual([],self.actions)

    def test_wire_deadline_rechecked_after_setup_and_during_service_discovery(self):
        from firmware_rpc import FirmwareRpc
        from native_backend import CHASSIS
        with patch('grpc.insecure_channel') as open_channel:
            rpc = FirmwareRpc()
            self.addCleanup(rpc.close)
            invoke = open_channel.return_value.unary_unary.return_value
            drive = rpc.pool.FindServiceByName(CHASSIS).methods_by_name['Drive']
            invoke.return_value = rpc.factory.GetMessageClass(drive.output_type)()
            request = {'velocity':{'linear_x':.05}, 'watchdog_timeout':100_000_000}
            rpc.call('navigation',CHASSIS,'Drive',request,timeout=.100,budget=lambda:.044)
            self.assertEqual(44_000_000,invoke.call_args.args[0].watchdog_timeout)
            self.assertEqual(.044,invoke.call_args.kwargs['timeout'])
            invoke.reset_mock()
            def out_of_time():
                raise RuntimeError('budget_exhausted')
            with self.assertRaisesRegex(RuntimeError,'budget_exhausted'):
                rpc.call('navigation',CHASSIS,'Drive',request,budget=out_of_time)
            invoke.assert_not_called()
            with self.assertRaisesRegex(RuntimeError,'budget_exhausted'):
                rpc.discover('example',budget=out_of_time)
            invoke.assert_not_called()

    def test_wire_watchdog_refuses_subminimum_instead_of_extending_lease(self):
        from firmware_rpc import FirmwareRpc
        from native_backend import CHASSIS
        with patch('grpc.insecure_channel') as open_channel:
            rpc = FirmwareRpc()
            self.addCleanup(rpc.close)
            invoke = open_channel.return_value.unary_unary.return_value
            drive = rpc.pool.FindServiceByName(CHASSIS).methods_by_name['Drive']
            invoke.return_value = rpc.factory.GetMessageClass(drive.output_type)()
            request = {'velocity': {'linear_x': .05}, 'watchdog_timeout': 100_000_000}
            for timeout, remaining in ((.020, .1), (.1, .020), (.1, .020999)):
                rpc.call('navigation', CHASSIS, 'Drive', request, timeout=timeout, budget=lambda: remaining)
                self.assertEqual(20_000_000, invoke.call_args.args[0].watchdog_timeout)
                self.assertEqual(min(timeout, remaining), invoke.call_args.kwargs['timeout'])
            invoke.reset_mock()
            for timeout, remaining in ((.019999, .1), (.1, .019999)):
                with self.subTest(timeout=timeout, remaining=remaining):
                    with self.assertRaisesRegex(RuntimeError, 'expired'):
                        rpc.call('navigation', CHASSIS, 'Drive', request, timeout=timeout, budget=lambda: remaining)
                    invoke.assert_not_called()

    def test_spatial_checks_use_the_same_remaining_lease(self):
        from spatial_backend import SpatialBackend
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        self.backend.spatial = SpatialBackend(self.rpc,self.backend.skills)
        records = []
        with patch('native_backend.time.monotonic',return_value=321.) as clock:
            def delayed(board,service,method,*args,**kwargs):
                records.append((method,kwargs.get('timeout',3)))
                clock.return_value += .05
                if method == 'InFlightWorkflowStatus':
                    return {'current_none':{}}
                if board == 'navigator':
                    return {'value':{'state':'NAVIGATION_STATE_STOPPED'}}
                self.fail('health checks continued after the deadline')
            self.rpc.call.side_effect = delayed
            out = self.backend.call('chassis.drive',dict(self.target,expires_mono_ms=321100))
            self.assertTrue(out['expired'])
        self.assertEqual(['InFlightWorkflowStatus','GetStatus'],[name for name,_ in records])
        self.assertAlmostEqual(.100,records[0][1],places=3)
        self.assertAlmostEqual(.050,records[1][1],places=3)

    def test_checks_share_one_budget_and_expiry_stops_further_rpcs(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        rpc = self.rpc.call.side_effect
        seen=[]
        with patch('native_backend.time.monotonic',return_value=121.) as clock:
            def delayed(board,service,method,*args,**kwargs):
                seen.append((method,kwargs.get('timeout',3)))
                clock.return_value += .041
                return rpc(board,service,method,*args,**kwargs)
            self.rpc.call.side_effect = delayed
            out = self.backend.call('chassis.drive',dict(self.target,expires_mono_ms=121100))
            self.assertFalse(self.actions)
            self.assertTrue(out['expired'])
            self.assertEqual(['ObserveStatus','GetStatus'],[name for name,_ in seen])
            self.assertAlmostEqual(.1,seen[0][1],places=3)
            self.assertAlmostEqual(.059,seen[1][1],places=3)

    def test_waiting_stop_prevents_drive_after_preflight(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        original = self.rpc.call.side_effect
        checking,release = threading.Event(),threading.Event()
        def delayed(board,service,method,*args,**kwargs):
            if method=='GetBatteryStatus':
                checking.set()
                release.wait(1)
            if method=='Stop':
                threading.Timer(.01,self.sample).start()
            return original(board,service,method,*args,**kwargs)
        self.rpc.call.side_effect = delayed
        result = []
        drive = threading.Thread(target=lambda:result.append(self.backend.call('chassis.drive',self.target)))
        drive.start()
        try:
            self.assertTrue(checking.wait(1))
            # Model a stop arriving while the reader's chassis lock is busy.
            threading.Timer(.025,release.set).start()
            self.backend.call('chassis.stop',dict(servo_id=15,write_seq=2))
        finally:
            release.set()
            drive.join(1)
        self.assertFalse(self.actions)
        timing=result[0].pop('drive_timing')
        self.assertEqual([{'accepted':False,'cancelled':True}],result)
        self.assertEqual('drive',timing['stage'])
        self.assertIn('battery',timing['stages_ms'])
        self.assertTrue(self.backend.call('chassis.drive',dict(self.target,write_seq=3))['accepted'])

    def test_legacy_drive_retains_its_existing_idle_check_interval(self):
        params=dict(vx=.05,vy=0,wz=0,watchdog_ms=100)
        with patch('native_backend.time.monotonic',return_value=100.) as clock:
            for offset in (0.,.06,.31):
                clock.return_value=100.+offset
                self.assertTrue(self.backend.call('chassis.drive',params)['accepted'])
        self.assertEqual(2,self.backend.spatial.idle.call_count)
        self.assertEqual(['Drive']*3,[method for method,_ in self.actions])

    def test_each_drive_refreshes_health_with_a_decreasing_timeout(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        self.rpc.reset_mock()
        for seq in (1,2):
            self.backend.call('chassis.drive',dict(self.target,write_seq=seq))
        calls = self.rpc.call.call_args_list
        self.assertEqual(['ObserveStatus','GetStatus','GetBatteryStatus','Drive']*2,
                         [call.args[2] for call in calls])
        for start in (0,4):
            timeouts=[c.kwargs.get('timeout',3) for c in calls[start:start+4]]
            self.assertEqual(sorted(timeouts,reverse=True),timeouts)
            self.assertLessEqual(timeouts[0],.2)
            self.assertGreater(timeouts[-1],0)

    def test_recheck_before_drive_and_watchdog_in_nanoseconds(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        self.chassis.update(estop=True)
        with self.assertRaises(RuntimeError):
            self.backend.call('chassis.drive',self.target)
        self.assertEqual([],self.actions)
        self.chassis.update(estop=False)
        result = self.backend.call('chassis.drive',dict(self.target,write_seq=2))
        self.assertTrue(result['accepted'])
        self.assertEqual(0,result['measured']['vx'])
        self.assertEqual(.05,self.actions[0][1][0]['velocity']['linear_x'])
        self.assertEqual(100_000_000,self.actions[0][1][0]['watchdog_timeout'])
        self.chassis.update(moving=True)
        self.sample(x=.7,y=.7)
        with self.assertRaisesRegex(RuntimeError,'measured_speed_exceeded'):
            self.backend.call('chassis.drive',dict(self.target,write_seq=3))
        self.assertEqual(1,len(self.actions))

    def test_late_drive_or_old_session_after_stop_cannot_retake_base(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        self.backend.call('chassis.stop',dict(servo_id=15,write_seq=2,if_driver_owned=True))
        with self.assertRaisesRegex(RuntimeError,'stale'):
            self.backend.call('chassis.drive',self.target)
        self.backend.call('chassis.servo_admit',dict(self.admit,servo_id=16))
        with self.assertRaisesRegex(RuntimeError,'stale'):
            self.backend.call('chassis.drive',dict(self.target,write_seq=3))
        self.assertEqual([],self.actions)

    @contextmanager
    def delayed_feedback(self, method, params):
        # Hold the first reader after it sees post-barrier odometry. A second
        # request must not be queued behind this wait or reuse its verdict.
        ready, release = threading.Event(), threading.Event()
        read = self.snapshots.servo_snapshot
        def delay(after=None, **kwargs):
            if after is None or ready.is_set():
                return read(after, **kwargs)
            self.sample()
            result = read(after, **kwargs)
            ready.set()
            if not release.wait(2):
                raise TimeoutError('test feedback release')
            return result
        with patch.object(self.snapshots,'servo_snapshot',delay), ThreadPoolExecutor(2) as pool:
            first = pool.submit(self.backend.call,method,params)
            try:
                self.assertTrue(ready.wait(1))
                yield pool
            finally:
                release.set()
            with self.assertRaisesRegex(RuntimeError,'feedback_superseded'):
                first.result(timeout=1)

    def test_stop_supersedes_waiting_handoff_without_sending_an_unowned_brake(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        handoff = dict(self.admit,servo_id=16,handoff_from=15,handoff_seq=0,takeover_servo=True)
        with self.delayed_feedback('chassis.servo_admit',handoff) as pool:
            stop = pool.submit(self.backend.call,'chassis.stop',dict(servo_id=15,write_seq=1))
            self.assertEqual('no_write',stop.result(timeout=.25)['stop_basis'])
        self.assertEqual((15,1),(self.backend._servo_id,self.backend._servo_stop_seq))
        self.assertFalse(self.actions)

    def test_retry_can_confirm_one_brake_while_old_wait_cannot_clear_a_later_drive(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        self.backend.call('chassis.drive',self.target)
        with self.delayed_feedback('chassis.stop',dict(servo_id=15,write_seq=2)) as pool:
            with self.assertRaisesRegex(RuntimeError,'stale_or_unadmitted_write'):
                pool.submit(self.backend.call,'chassis.stop',dict(servo_id=15,write_seq=2)).result(timeout=.25)
            with self.assertRaisesRegex(RuntimeError,'feedback_pending'):
                self.backend.call('chassis.drive',dict(self.target,write_seq=3))
            stop = pool.submit(self.backend.call,'chassis.stop',dict(servo_id=15,write_seq=3))
            self.assertEqual('confirmed_stop',stop.result(timeout=.25)['stop_basis'])
            fresh = dict(self.target,write_seq=4,expires_wall_ms=time.time()*1000+200,
                         expires_mono_ms=time.monotonic()*1000+200)
            self.assertTrue(self.backend.call('chassis.drive',fresh)['accepted'])
        self.assertTrue(self.backend._drive_active)
        self.assertEqual((4,3),(self.backend._servo_seq,self.backend._servo_stop_seq))
        self.assertEqual(['Drive','Stop','Drive'],[verb for verb,_ in self.actions])

    def test_waiting_handoff_blocks_new_drives_and_admissions_without_advancing_sequence(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        handoff = dict(self.admit,servo_id=16,handoff_from=15,handoff_seq=0,takeover_servo=True)
        with self.delayed_feedback('chassis.servo_admit',handoff) as pool:
            for method,params in (('chassis.drive',self.target),
                                  ('chassis.servo_admit',dict(self.admit,servo_id=17))):
                with self.assertRaisesRegex(RuntimeError,'feedback_pending'):
                    pool.submit(self.backend.call,method,params).result(timeout=.25)
            self.assertEqual((15,0),(self.backend._servo_id,self.backend._servo_seq))
            self.backend.call('chassis.stop',dict(servo_id=15,write_seq=1))
        self.assertFalse(self.actions)

    def test_post_brake_receipt_aging_out_during_wait_requires_fresh_feedback(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        self.backend.call('chassis.drive',self.target)
        read,clock = self.snapshots.servo_snapshot,self.snapshots.clock
        def expire(after=None, **kwargs):
            if after is not None and self.snapshots.clock is clock:
                self.sample()
                result = read(after, **kwargs)
                self.snapshots.clock = lambda: clock()+.501
                return result
            return read(after, **kwargs)
        with patch.object(self.snapshots,'servo_snapshot',expire):
            with self.assertRaisesRegex(RuntimeError,'stale_speed.*receive_age_ms='):
                self.backend.call('chassis.stop',dict(servo_id=15,write_seq=2))
        with self.assertRaisesRegex(RuntimeError,'stop_feedback_unconfirmed'):
            self.backend.call('chassis.drive',dict(self.target,write_seq=3))
        self.sample()
        proof = self.backend.call('chassis.stop',dict(servo_id=15,write_seq=4))
        self.assertEqual('confirmed_stop',proof['stop_basis'])
        self.assertEqual(['Drive','Stop'],[verb for verb,_ in self.actions])

    def test_reader_refuses_expired_lease_and_requires_new_post_stop_feedback(self):
        self.sample()
        self.backend.call('chassis.servo_admit',self.admit)
        out = self.backend.call('chassis.drive',dict(self.target,expires_mono_ms=0))
        self.assertFalse(out['accepted'])
        self.assertFalse(self.actions)
        self.backend.call('chassis.drive',dict(self.target,write_seq=2))
        with self.assertRaisesRegex(RuntimeError,'missing_post_stop'):
            self.backend.call('chassis.stop',dict(servo_id=15,write_seq=3))
        with self.assertRaisesRegex(RuntimeError,'stop_feedback_unconfirmed'):
            self.backend.call('chassis.drive',dict(self.target,write_seq=4))
        self.sample()
        self.assertTrue(self.backend.call('chassis.stop',dict(servo_id=15,write_seq=5))['accepted'])
        self.assertEqual(['Drive','Stop'],[verb for verb, _ in self.actions])
