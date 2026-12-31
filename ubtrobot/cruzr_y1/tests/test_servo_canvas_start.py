"""Saved gear, real CanvasCard and NativeBackend, fake hardware and ROS."""
import threading
import unittest
from unittest.mock import patch

import test_base_servo_stream as simulated
from base_servo import OWNER


class CanvasStartTests(unittest.TestCase):
    def setUp(self):
        self.s = simulated.ServoTests()
        self.addCleanup(self.s.doCleanups)
        self.s.setUp()
        self.call = self.s.call
        self.topic = '/actucore/navi/cmd'
        self.start_args = dict(instance_id='card-1', input_topic=self.topic)

    def opt_in(self):
        reply = self.call('config', auto_arm_on_start=True, dry_run=False)
        self.assertTrue(reply['auto_arm_on_start'])
        self.assertFalse(reply['armed'])

    def start(self):
        self.opt_in()
        reply = self.call('start', **self.start_args)
        self.assertTrue(reply['armed'], reply)
        self.assertFalse(reply['awaiting_confirmation'])
        self.assertEqual('running', reply['receiver']['state'])
        return reply

    def test_canvas_start_keeps_saved_preset_and_footprint_in_control_interface(self):
        # Core replays shared gear settings separately, then starts the wired instance.
        saved = dict(dry_run=False, speed_preset='fast', rotate_only=False)
        for auto in (False, True):
            with self.subTest(auto_arm_on_start=auto):
                configured = self.call('config', **saved, auto_arm_on_start=auto)
                started = self.call('start', **self.start_args)
                self.assertEqual('ready', started['state'])
                self.assertIs(auto, started['armed'])
                info = self.call('info')
                tool = self.s.card.get_tool()
                for key, value in dict(saved, auto_arm_on_start=auto).items():
                    self.assertEqual(value, info[key])
                    self.assertEqual(value, tool['configSchema']['properties'][key]['default'])
                for reply in (configured, started, info, tool):
                    self.assertNotIn('footprint_source', reply)
                    interface = reply['control_interface']
                    self.assertEqual([.50, .50], interface['limits']['upper'][:2])
                    self.assertEqual([.03, .03, 1e-6, 1e-6, 1e-6, .06], interface['limits']['max_delta_per_step'])
                    self.assertEqual({'source': 'estimate', 'half_width': .35, 'half_length': .35},
                                     interface['footprint'])
                self.call('stop')
        self.assertFalse(self.s.writes)

    def test_saved_opt_in_switches_once_then_navi_can_drive(self):
        s = self.s
        s.parked_canvas(start=False)
        self.opt_in()
        s.bundle.start_all()
        s.worker.call.assert_not_called()
        started = self.start()
        self.assertEqual('parked_to_autonomous', started['mode_transition'])
        self.assertEqual(0, started['counts']['drive_calls'])
        self.assertEqual(1, len(s.writes))
        self.assertEqual({0.}, set(s.writes[0][2]['velocity'].values()))
        self.assertEqual('error', self.call('start', **self.start_args)['state'])
        self.assertEqual(1, len(s.writes))
        s.ms = 0
        s.send()
        s.card._tick()
        self.assertGreater(s.writes[-1][2]['velocity']['linear_x'], 0.)
        self.assertTrue(self.call('pause')['terminal_confirmed'])
        self.opt_in()  # Core replays saved settings before every action.
        self.assertEqual('paused', self.call('info')['state'])
        self.assertEqual(['Drive', 'Drive', 'Stop'], [w[1] for w in s.writes])
        self.assertTrue(self.call('resume', input_topic=self.topic)['armed'])
        self.assertEqual(3, len(s.writes))
        self.assertTrue(self.call('stop')['terminal_confirmed'])
        self.assertEqual('error', self.call('resume', input_topic=self.topic)['state'])
        self.assertEqual('already_autonomous', self.start()['mode_transition'])

    def test_default_and_legacy_settings_cannot_inherit_another_session(self):
        self.assertIs(False, self.call('info')['auto_arm_on_start'])
        self.start()
        self.call('stop')
        self.call('config', dry_run=False)
        self.assertTrue(self.call('start', instance_id='old', input_topic='/old')['awaiting_confirmation'])
        self.opt_in()
        self.assertTrue(self.call('info')['awaiting_confirmation'])
        self.assertIsNone(self.s.gate.owner)
        self.assertFalse(self.s.writes)

    def test_start_rejects_all_gear_fields_before_configuration_or_admission(self):
        for auto in (False, True):
            self.call('config', dry_run=False, auto_arm_on_start=auto, speed_preset='fast')
            before = self.s.card.get_tool()
            fields = before['configSchema']['properties']
            self.assertEqual({'dry_run', 'auto_arm_on_start', 'rotate_only', 'speed_preset'}, set(fields))
            for key, field in fields.items():
                value = {'speed_preset': 'slow', 'dry_run': True}.get(key, field['default'])
                with self.subTest(auto=auto, key=key):
                    result = self.call('start', **self.start_args, **{key: value})
                    self.assertEqual('error', result['state'])
                    self.assertIn('config', result['error'])
                    self.assertEqual('idle', self.call('info')['state'])
                    self.assertEqual(before, self.s.card.get_tool())
                    self.assertIsNone(self.s.gate.owner)
            self.s.worker.call.assert_not_called()
            self.s.node.create_subscription.assert_not_called()

    def test_removed_settings_cannot_override_saved_gear_or_arm_the_chassis(self):
        removed = dict(max_linear_speed_mps=.8, max_vy=.8, wz_limit=1., linear_acceleration=1.,
                       angular_acceleration=1., footprint_half_length=.35, footprint_half_width=.35,
                       footprint_source='estimate', turn_radius_m=0., min_vx=0., min_vy=0.,
                       min_wz=0., min_wz_moving=0.)
        configured = self.call('config', auto_arm_on_start=True, dry_run=False)
        self.assertTrue(configured['auto_arm_on_start'])
        self.assertTrue(removed.keys().isdisjoint(configured))
        before = self.s.card.get_tool()
        for key, value in removed.items():
            with self.subTest(action='config', key=key):
                bad = self.call('config', speed_preset='fast', **{key: value})
                self.assertEqual('error', bad['state'])
                self.assertEqual(before, self.s.card.get_tool())
                self.assertEqual('error', self.call('start', **self.start_args)['state'])
                self.opt_in()  # Clear the configuration error before testing start itself.
            with self.subTest(action='start', key=key):
                self.assertEqual('error', self.call('start', **self.start_args, **{key: value})['state'])
                self.assertEqual('idle', self.call('info')['state'])
        self.call('config', auto_arm_on_start=False)
        self.assertTrue(self.call('start', **self.start_args)['awaiting_confirmation'])
        for key, value in removed.items():
            with self.subTest(action='resume', key=key):
                result = self.call('resume', input_topic=self.topic, **{key: value})
                self.assertEqual('error', result['state'])
                self.assertFalse(self.call('info')['armed'])
        self.s.worker.call.assert_not_called()
        self.s.node.create_subscription.assert_not_called()
        self.assertIsNone(self.s.gate.owner)

    def test_stop_clears_local_opt_in_until_core_replays_settings(self):
        self.start()
        self.call('stop')
        self.s.worker.call.reset_mock()
        waiting = self.call('start', **self.start_args)
        self.assertFalse(waiting['auto_arm_on_start'])
        self.assertTrue(waiting['awaiting_confirmation'])
        self.assertIn('重新下发', waiting['description'])
        self.s.worker.call.assert_not_called()
        self.call('stop')
        self.opt_in()
        self.assertTrue(self.call('start', **self.start_args)['armed'])

    def test_not_an_inline_start_or_resume_option(self):
        for key in (None, 'true', 1):
            self.assertEqual('error', self.call('config', auto_arm_on_start=key)['state'])
        self.call('config', dry_run=False)
        self.assertEqual('error', self.call('start', **self.start_args, auto_arm_on_start=True)['state'])
        self.assertTrue(self.call('start', **self.start_args)['awaiting_confirmation'])
        self.assertEqual('error', self.call('resume', input_topic=self.topic, auto_arm_on_start=True)['state'])
        self.s.worker.call.assert_not_called()

    def test_no_implicit_control_from_dry_run_incomplete_context_or_explicit_denial(self):
        self.call('config', auto_arm_on_start=True)
        self.assertEqual('error', self.call('start', **self.start_args, dry_run=False)['state'])
        self.assertFalse(self.call('start', **self.start_args)['armed'])
        self.call('stop')
        for extra in ({}, {'instance_id': '  '},
                      *({'instance_id': 'one', 'confirm_motion': bad} for bad in (1, False, 'true', None))):
            self.opt_in()
            waiting = self.call('start', input_topic=self.topic, **extra)
            self.assertTrue(waiting['awaiting_confirmation'])
            self.call('stop')
        self.s.worker.call.assert_not_called()

    def test_auto_admission_respects_hardware_and_ownership_interlocks(self):
        for failure in ({'charging': True}, {'estop': True}, {'mapper': 'MAPPING_STATE_ACTIVE'}):
            self.s.parked_canvas(start=False, **failure)
            self.opt_in()
            self.assertEqual('error', self.call('start', **self.start_args)['state'])
            self.assertIsNone(self.s.gate.owner)
            self.assertFalse(self.call('info')['armed'])
            self.s.worker.call.reset_mock()
        self.s.gate.claim('other')
        self.assertIn('base_busy', self.call('start', **self.start_args)['error'])
        self.assertEqual('other', self.s.gate.owner)
        self.s.node.create_subscription.assert_not_called()
        self.assertFalse(self.s.writes)

    def test_lost_stop_reply_blocks_auto_restart_until_stationary_recheck(self):
        s = self.s
        self.start()
        s.ms = 0
        s.send()
        s.card._tick()
        backend = s.worker.call.side_effect

        def lose_stop_reply(method, **params):
            result = backend(method, **params)
            if method == 'chassis.stop':
                raise TimeoutError('stop_reply_lost')
            return result

        with patch.object(s.worker, 'call', side_effect=lose_stop_reply):
            stopped = self.call('stop')
        self.assertFalse(stopped['terminal_confirmed'])
        self.assertIn('stop_reply_lost', stopped['error'])
        info = self.call('info')
        self.assertFalse(info['stop_confirmed'])
        self.assertFalse(info['armed'])
        self.assertEqual(OWNER, s.gate.owner)
        self.assertEqual('error', self.call('config', dry_run=False, auto_arm_on_start=True)['state'])
        self.assertEqual('error', self.call('start', **self.start_args)['state'])
        self.assertEqual('error', self.call('resume', confirm_motion=True)['state'])
        s.status['moving'] = True
        retry = self.call('stop')
        self.assertFalse(retry['terminal_confirmed'])
        self.assertIn('physical_stop_unconfirmed', retry['error'])
        self.assertEqual(OWNER, s.gate.owner)
        s.status['moving'] = False
        self.assertTrue(self.call('stop')['terminal_confirmed'])
        self.assertIsNone(s.gate.owner)
        self.assertEqual(['Drive', 'Stop'], [op for _, op, _ in s.writes])

    def test_lost_mode_reply_is_reachable_through_stop_even_if_start_failed(self):
        s = self.s
        def timeout():
            raise TimeoutError('reply_lost')
        s.parked_canvas(start=False, on_drive=timeout)
        self.opt_in()
        self.assertIn('reply_lost', self.call('start', **self.start_args)['error'])
        self.assertTrue(self.call('info')['mode_check_required'])
        self.assertEqual(OWNER, s.gate.owner)
        self.assertEqual('error', self.call('stop')['state'])
        s.status['timestamp'] = '1798103713472487935'
        self.assertTrue(self.call('stop')['terminal_confirmed'])
        self.assertIsNone(s.gate.owner)
        self.assertEqual(1, len(s.writes))

    def test_unpark_then_receiver_creation_fails_never_sends_motion(self):
        s = self.s
        s.parked_canvas(start=False)
        self.opt_in()
        s.node.create_subscription.side_effect = RuntimeError('bad subscription')
        reply = self.call('start', **self.start_args)
        self.assertIn('已切换自主模式', reply['error'])
        self.assertFalse(self.call('info')['armed'])
        self.assertEqual(1, len(s.writes))
        self.assertFalse(any(s.writes[0][2]['velocity'].values()))
        self.assertIsNone(s.gate.owner)
        s.node.destroy_node.assert_called_once()

    def test_active_resume_only_after_navigation_stops_and_no_old_callback_replay(self):
        s = self.s
        self.start()
        s.ms = 0
        old_session = s.card.session
        old_callback = s.node.create_subscription.call_args_list[0].args[2]
        message = s.send()
        self.assertEqual('error', self.call('resume', input_topic=self.topic)['state'])
        s.card._tick()
        self.assertEqual('error', self.call('resume', input_topic=self.topic)['state'])
        self.assertEqual(old_session, s.card.session)
        s.ms = 201  # Navi cancels the target and stops sending frames.
        s.card._tick()
        self.assertEqual('ttl_expired', self.call('info')['stop_reason'])
        self.assertTrue(self.call('info')['stop_confirmed'])
        self.assertEqual('error', self.call('resume', input_topic='/other')['state'])
        self.assertEqual(old_session, s.card.session)
        self.assertTrue(self.call('resume', input_topic=self.topic)['armed'])
        self.assertNotEqual(old_session, s.card.session)
        old_callback(message)
        self.assertEqual(0, self.call('info')['counts']['received'])
        s.ms += 100
        s.send(seq=2)
        s.card._tick()
        self.assertEqual(['Drive', 'Stop', 'Drive'], [item[1] for item in s.writes])

    def test_resume_rechecks_parked_and_emergency_states(self):
        s = self.s
        self.start()
        s.worker.call.reset_mock()
        s.parked_canvas(start=False)
        resumed = self.call('resume', input_topic=self.topic)
        self.assertEqual('parked_to_autonomous', resumed['mode_transition'])
        self.assertEqual(1, len(s.writes))
        s.status['estop'] = True
        self.assertEqual('error', self.call('resume', input_topic=self.topic)['state'])
        self.assertFalse(self.call('info')['armed'])
        self.assertIsNone(s.gate.owner)
        self.assertEqual(1, len(s.writes))

    def test_resume_cannot_bypass_an_active_navi_zero_hold(self):
        s = self.s
        self.start()
        for i in range(2):
            s.ms += 100
            s.send(seq=i, x=0)
            s.card._tick()
        self.assertIn('wait_for_navigation_stop', self.call('resume', input_topic=self.topic)['error'])
        self.assertTrue(self.call('info')['armed'])
        s.ms += 100
        s.send(seq=2)
        s.card._tick()
        self.assertFalse(s.writes)
        s.ms += 100
        s.send(seq=3)
        s.card._tick()
        self.assertEqual('Drive', s.writes[-1][1])

    def test_canvas_stop_interrupts_start_in_progress_before_mode_write(self):
        s = self.s
        self.opt_in()
        entered, replies = threading.Event(), []
        def wait_for_cancel(method, **kwargs):
            entered.set()
            self.assertTrue(s.card.cancel.wait(2))
            return dict(parked=True, admitted=False, servo_session=kwargs['servo_session'])
        s.worker.call.side_effect = wait_for_cancel
        t = threading.Thread(target=lambda: replies.append(
            s.bundle.dispatch('base_servo', {'action': 'start', **self.start_args})))
        t.start()
        self.assertTrue(entered.wait(1))
        self.assertTrue(self.call('stop')['terminal_confirmed'])
        t.join(2)
        self.assertIn('cancelled', replies[0]['error'])
        self.assertEqual(1, s.worker.call.call_count)
        self.assertIsNone(s.gate.owner)
        self.assertFalse(s.writes)

    def test_outdated_resume_cannot_take_down_a_newer_idle_session(self):
        s = self.s
        self.start()
        current = s.card.session
        lock = s.card.lifecycle
        class ConfigFirst:
            def __enter__(inner):
                with patch.object(s.card, 'lifecycle', lock):
                    self.call('config', speed_preset='slow')
                lock.acquire()
            def __exit__(inner, *args):
                lock.release()
        with patch.object(s.card, 'lifecycle', ConfigFirst()):
            reply = self.call('resume', input_topic=self.topic)
        self.assertIn('cancelled', reply['error'])
        self.assertEqual(current, s.card.session)
        self.assertTrue(self.call('info')['armed'])
