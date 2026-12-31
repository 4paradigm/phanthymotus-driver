"""Measured pose stream acceptance without CAN or ROS."""
import math
import tempfile
import threading
import time
import unittest

from agilex.piper.device import build_plugins
from common.vendor_runtime import DriverBundle
from test_piper_intent import IntentDriver
from test_piper_monitor import Transport


class EefFeedbackTests(unittest.TestCase):
    def test_sensor_can_start_without_starting_control_or_joints(self):
        with tempfile.TemporaryDirectory() as directory:
            plugins = build_plugins({'data_dir': directory}, 'arm2', None)
            runtime, joints, *_, feedback = plugins
            runtime.factory = IntentDriver
            runtime.stop()
            try:
                feedback.start()
                self.assertIsNone(runtime.driver)
                self.assertEqual(feedback.instances, {})
                feedback.dispatch('start', {})
                feedback.instances['']._connection_thread.join(timeout=2)
                self.assertIsNotNone(runtime.driver)
                self.assertIn('arm_control', runtime.stopped_cards)
                self.assertEqual(joints.info()['state'], 'idle')
                self.assertEqual(feedback.dispatch('info', {})['topic_out'][0]['topic'],
                                 '/arm2/piper/state/eef_feedback')
                self.assertEqual(runtime.driver.arm.calls, [])
            finally:
                feedback.stop()
                runtime.stop()

    def test_sensor_publishes_only_fresh_measured_samples(self):
        with tempfile.TemporaryDirectory() as directory:
            plugins = build_plugins({'data_dir': directory}, 'arm1', None)
            runtime, joints, *_, feedback = plugins
            self.addCleanup(runtime.stop)
            self.addCleanup(joints.stop)
            self.addCleanup(feedback.stop)
            runtime.factory = IntentDriver
            sdk = runtime.connected().arm
            feedback.dispatch('config', {})
            feedback.instances[''].monitor.ros2 = object()
            feedback.instances[''].monitor.publisher_factory = Transport
            bundle = DriverBundle(plugins)
            started = bundle.dispatch('eef_feedback', {'action': 'start'})
            self.assertEqual(started['state'], 'loading')
            transport = feedback.instances[''].monitor.transport
            self.assertEqual(transport.period, .1)
            stamp = time.time()
            original = sdk.GetArmEndPoseMsgs

            def cached():
                msg = original()
                msg.time_stamp = stamp
                return msg

            sdk.GetArmEndPoseMsgs = cached
            with runtime.gate:
                transport.callback()
                transport.callback()
            self.assertEqual(len(transport.messages), 1)
            fmt, sample = transport.messages[0]
            self.assertEqual(fmt, 'data/json')
            self.assertEqual(sample['position_m'], [.2, 0., .25])
            self.assertEqual(sample['timestamp'], stamp)
            self.assertEqual(sample['timestamp_ms'], int(stamp * 1000))
            self.assertTrue(feedback.dispatch('info', {})['read_only'])
            self.assertGreaterEqual(feedback.dispatch('info', {})['data_age_ms'], 0)
            self.assertEqual(sample['frame_id'], 'base_link')
            self.assertEqual(sample['reference'], 'sdk_end_pose')
            for actual, expected in zip(sample['orientation_xyzw'],
                                        [math.sqrt(.5), math.sqrt(.5), 0., 0.]):
                self.assertAlmostEqual(actual, expected)
            stamp = 0
            transport.callback()
            self.assertEqual(len(transport.messages), 1)
            self.assertIn('stale', feedback.dispatch('info', {})['publish_error'])
            self.assertEqual(feedback.dispatch('info', {})['state'], 'error')
            stamp = time.time()
            sdk.pose = (float('nan'), 0, 0, 0, 0, 0)
            transport.callback()
            self.assertEqual(len(transport.messages), 1)
            self.assertIn('invalid', feedback.dispatch('info', {})['publish_error'])
            sdk.pose = (0, 0, 0, 0, 0, 0)
            transport.callback()
            self.assertEqual(len(transport.messages), 2)
            self.assertIsNone(feedback.dispatch('info', {})['publish_error'])
            self.assertEqual(feedback.dispatch('info', {})['state'], 'running')
            sdk.frame_lock = threading.Lock()
            sdk.frame_counts = {}
            sdk._arm_can = None
            sdk.frame_times = {0x2A2: stamp, 0x2A3: stamp}
            transport.callback()
            self.assertEqual(len(transport.messages), 2)
            self.assertIn('stale', feedback.dispatch('info', {})['publish_error'])
            stamp = time.time()
            sdk.frame_times = {frame: stamp for frame in (0x2A2, 0x2A3, 0x2A4)}
            transport.callback()
            self.assertEqual(len(transport.messages), 3)
            self.assertEqual(transport.messages[-1][1]['timestamp'], stamp)
            joints.start()
            bundle.dispatch('eef_feedback', {'action': 'stop'})
            transport.callback()
            self.assertEqual(len(transport.messages), 3)
            self.assertEqual(transport.closed, 1)
            self.assertEqual(joints.info()['state'], 'running')
            self.assertIs(runtime.driver.arm, sdk)
            self.assertEqual(sdk.calls, [])
            with self.assertRaises(ValueError):
                bundle.dispatch('eef_feedback', {'action': 'move'})
            bundle.dispatch('eef_feedback', {'action': 'start'})
            self.assertIsNot(feedback.instances[''].monitor.transport, transport)

    def test_dual_arm_publications_and_failures_are_independent(self):
        with tempfile.TemporaryDirectory() as directory:
            config = {'data_dir': directory, 'can_interface': 'can_a',
                      'eef_feedback_can_interfaces': {'left': 'can_b', 'right': 'can_a'}}
            plugins = build_plugins(config, 'dual', None)
            runtime, *_, feedback = plugins
            self.addCleanup(runtime.stop)
            self.addCleanup(feedback.stop)
            bundle = DriverBundle(plugins)

            def call(action, arm, **args):
                return bundle.dispatch('eef_feedback', {'action': action, 'instance_id': arm + '-card', **args})

            bundle.dispatch('eef_feedback', {'action': 'config', 'instance_id': 'left-card', 'arm': 'left'})
            bundle.dispatch('eef_feedback', {'action': 'config', 'instance_id': 'right-card', 'arm': 'right'})
            left, right = (feedback.instances[side + '-card'] for side in ('left', 'right'))
            self.assertIs(right.runtime, runtime)
            self.assertNotEqual(left.runtime.data_dir, right.runtime.data_dir)
            right.runtime.factory = IntentDriver
            left_can_available = threading.Event()
            failed_to_open = threading.Event()

            def open_left(interface):
                if not left_can_available.is_set():
                    failed_to_open.set()
                    raise RuntimeError('连接失败')
                return IntentDriver(interface)

            left.runtime.factory = open_left
            for arm in (left, right):
                arm.monitor.ros2 = object()
                arm.monitor.publisher_factory = Transport
            definitions = [item for item in bundle.get_all_tools() if item['name'] == 'eef_feedback']
            self.assertEqual(len(definitions), 1)
            self.assertTrue(definitions[0]['multiInstance'])
            self.assertEqual(definitions[0]['topic_out'], [{'format': 'data/json'}])
            self.assertEqual(definitions[0]['configSchema']['properties']['arm']['enum'], ['left', 'right'])
            for side in ('left', 'right'):
                self.assertEqual(call('start', side)['topic_out'], [{
                    'topic': f'/dual/piper/{side}_card/state/eef_feedback', 'format': 'data/json'}])
            with self.assertRaisesRegex(ValueError, 'Stop this card'):
                bundle.dispatch('eef_feedback', {'action': 'config', 'instance_id': 'left-card', 'arm': 'right'})
            with self.assertRaisesRegex(ValueError, 'collides'):
                bundle.dispatch('eef_feedback', {'action': 'info', 'instance_id': 'left_card'})
            self.assertTrue(failed_to_open.wait(2))
            right._connection_thread.join(timeout=2)
            left_transport, right_transport = (arm.monitor.transport for arm in (left, right))
            left_transport.callback()
            right_transport.callback()
            self.assertEqual(left_transport.messages, [])
            self.assertEqual(right_transport.messages[-1][1]['arm'], 'right')
            # The factory signals before the connection worker records the error.
            with left.runtime.connection_lock:
                self.assertEqual(call('info', 'left')['connection_error'],
                                 'The CAN connection is unavailable.')
            self.assertIsNone(call('info', 'right')['publish_error'])
            self.assertEqual(call('info', 'left')['state'], 'error')
            self.assertEqual(call('info', 'right')['state'], 'running')

            left_can_available.set()
            left._connection_thread.join(timeout=4)
            self.assertIsNotNone(left.runtime.driver)
            left_sdk, right_sdk = left.runtime.driver.arm, runtime.driver.arm
            left_sdk.pose = (300000, 0, 250000, 0, 0, 0)
            left_transport.callback()
            self.assertEqual(left_transport.messages[-1][1]['arm'], 'left')
            self.assertEqual(left_transport.messages[-1][1]['position_m'][0], .3)
            left_sdk.pose_frozen = True
            left_transport.callback()
            right_transport.callback()
            self.assertEqual(len(left_transport.messages), 1)
            self.assertEqual(len(right_transport.messages), 2)
            self.assertIn('stale', call('info', 'left')['publish_error'])
            self.assertIsNone(call('info', 'right')['publish_error'])

            left_sdk.pose_frozen = False
            right_sdk.pose_frozen = True
            left_transport.callback()
            right_transport.callback()
            self.assertEqual(len(left_transport.messages), 2)
            self.assertEqual(len(right_transport.messages), 2)
            self.assertIn('stale', call('info', 'right')['publish_error'])
            self.assertIsNone(call('info', 'left')['publish_error'])
            self.assertEqual(left_sdk.calls, [])
            self.assertEqual(right_sdk.calls, [])

            duplicate = {'instance_id': 'second-left-card', 'arm': 'left'}
            bundle.dispatch('eef_feedback', {'action': 'start', **duplicate})
            call('stop', 'left')
            self.assertIs(left.runtime.driver.arm, left_sdk)
            self.assertEqual(call('info', 'right')['state'], 'error')
            bundle.dispatch('eef_feedback', {'action': 'stop', **duplicate})
            self.assertIsNone(left.runtime.driver)
            self.assertIs(runtime.driver.arm, right_sdk)
            call('stop', 'right')
            for transport in (left_transport, right_transport):
                transport.callback()
                self.assertEqual(len(transport.messages), 2)
                self.assertEqual(transport.closed, 1)

            call('start', 'left')
            left._connection_thread.join(timeout=2)
            self.assertIsNotNone(left.runtime.driver)
            self.assertNotIn('arm_control', left.runtime.stopped_cards)

    def test_named_single_arm_card_uses_its_instance_topic(self):
        with tempfile.TemporaryDirectory() as directory:
            plugins = build_plugins({'data_dir': directory}, 'single', None)
            runtime, *_, feedback = plugins
            self.addCleanup(runtime.stop)
            self.addCleanup(feedback.stop)
            bundle = DriverBundle(plugins)
            info = bundle.dispatch('eef_feedback', {'action': 'info', 'instance_id': 'pose-card'})
            self.assertEqual(info['topic_out'], [{
                'topic': '/single/piper/pose_card/state/eef_feedback', 'format': 'data/json'}])
            self.assertEqual(info['state'], 'idle')
            self.assertIsNone(runtime.driver)

    def test_dual_arm_config_rejects_duplicate_and_incomplete_maps(self):
        for mapping in ({'left': 'can_a', 'right': 'can_a'}, {'left': 'can_a'},
                        {'left': 'can_a', 'right': ' can_b'}, ['can_a', 'can_b']):
            with self.subTest(mapping=mapping), self.assertRaisesRegex(
                    ValueError, 'distinct left and right'):
                build_plugins({'eef_feedback_can_interfaces': mapping}, 'dual', None)

    def test_driver_restart_reopens_dispatch_without_starting_an_instance(self):
        with tempfile.TemporaryDirectory() as directory:
            plugins = build_plugins({'data_dir': directory}, 'restart', None)
            runtime, *_, feedback = plugins
            runtime.factory = IntentDriver
            bundle = DriverBundle([feedback])
            self.addCleanup(bundle.stop_all)
            args = {'instance_id': 'pose'}

            bundle.start_all()
            bundle.dispatch('eef_feedback', {**args, 'action': 'start'})
            bundle.stop_all()
            with self.assertRaisesRegex(RuntimeError, 'shutting down'):
                bundle.dispatch('eef_feedback', {**args, 'action': 'info'})
            bundle.start_all()
            self.assertEqual(bundle.dispatch('eef_feedback', {**args, 'action': 'info'})['state'], 'idle')
            self.assertEqual(bundle.dispatch('eef_feedback', {**args, 'action': 'start'})['state'], 'loading')
