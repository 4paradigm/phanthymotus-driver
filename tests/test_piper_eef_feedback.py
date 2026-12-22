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
                feedback.arms[None]._connection_thread.join(timeout=2)
                self.assertIsNotNone(runtime.driver)
                self.assertIn('arm_control', runtime.stopped_cards)
                self.assertEqual(joints.info()['state'], 'idle')
                self.assertEqual(feedback.info()['topic_out'][0]['topic'],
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
            feedback.arms[None].monitor.ros2 = object()
            feedback.arms[None].monitor.publisher_factory = Transport
            bundle = DriverBundle(plugins)
            started = bundle.dispatch('eef_feedback', {'action': 'start'})
            self.assertEqual(started['state'], 'running')
            transport = feedback.arms[None].monitor.transport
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
            self.assertTrue(feedback.info()['read_only'])
            self.assertGreaterEqual(feedback.info()['data_age_ms'], 0)
            self.assertEqual(sample['frame_id'], 'base_link')
            self.assertEqual(sample['reference'], 'sdk_end_pose')
            for actual, expected in zip(sample['orientation_xyzw'],
                                        [math.sqrt(.5), math.sqrt(.5), 0., 0.]):
                self.assertAlmostEqual(actual, expected)
            stamp = 0
            transport.callback()
            self.assertEqual(len(transport.messages), 1)
            self.assertIn('stale', feedback.info()['publish_error'])
            stamp = time.time()
            sdk.pose = (float('nan'), 0, 0, 0, 0, 0)
            transport.callback()
            self.assertEqual(len(transport.messages), 1)
            self.assertIn('invalid', feedback.info()['publish_error'])
            sdk.pose = (0, 0, 0, 0, 0, 0)
            transport.callback()
            self.assertEqual(len(transport.messages), 2)
            self.assertIsNone(feedback.info()['publish_error'])
            sdk.frame_lock = threading.Lock()
            sdk.frame_counts = {}
            sdk._arm_can = None
            sdk.frame_times = {0x2A2: stamp, 0x2A3: stamp}
            transport.callback()
            self.assertEqual(len(transport.messages), 2)
            self.assertIn('stale', feedback.info()['publish_error'])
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
            self.assertIsNot(feedback.arms[None].monitor.transport, transport)

    def test_dual_arm_publications_and_failures_are_independent(self):
        with tempfile.TemporaryDirectory() as directory:
            config = {'data_dir': directory, 'can_interface': 'can_a',
                      'eef_feedback_can_interfaces': {'left': 'can_b', 'right': 'can_a'}}
            plugins = build_plugins(config, 'dual', None)
            runtime, *_, feedback = plugins
            self.addCleanup(runtime.stop)
            self.addCleanup(feedback.stop)
            left, right = (feedback.arms[side] for side in ('left', 'right'))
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
            bundle = DriverBundle(plugins)
            definitions = [item for item in bundle.get_all_tools() if item['name'] == 'eef_feedback']
            self.assertEqual(len(definitions), 1)
            self.assertEqual([item['topic'] for item in definitions[0]['topic_out']], [
                '/dual/piper/state/eef_feedback/left', '/dual/piper/state/eef_feedback/right'])
            bundle.dispatch('eef_feedback', {'action': 'start'})
            self.assertTrue(failed_to_open.wait(2))
            right._connection_thread.join(timeout=2)
            left_transport, right_transport = (arm.monitor.transport for arm in (left, right))
            left_transport.callback()
            right_transport.callback()
            self.assertEqual(left_transport.messages, [])
            self.assertEqual(right_transport.messages[-1][1]['arm'], 'right')
            # The factory signals before the connection worker records the error.
            with left.runtime.connection_lock:
                self.assertEqual(feedback.info()['arms']['left']['connection_error'],
                                 'The CAN connection is unavailable.')
            self.assertIsNone(feedback.info()['arms']['right']['publish_error'])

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
            self.assertIn('stale', feedback.info()['arms']['left']['publish_error'])
            self.assertIsNone(feedback.info()['arms']['right']['publish_error'])

            left_sdk.pose_frozen = False
            right_sdk.pose_frozen = True
            left_transport.callback()
            right_transport.callback()
            self.assertEqual(len(left_transport.messages), 2)
            self.assertEqual(len(right_transport.messages), 2)
            self.assertIn('stale', feedback.info()['arms']['right']['publish_error'])
            self.assertIsNone(feedback.info()['arms']['left']['publish_error'])
            self.assertEqual(left_sdk.calls, [])
            self.assertEqual(right_sdk.calls, [])

            bundle.dispatch('eef_feedback', {'action': 'stop'})
            self.assertIsNone(left.runtime.driver)
            self.assertIs(runtime.driver.arm, right_sdk)
            for transport in (left_transport, right_transport):
                transport.callback()
                self.assertEqual(len(transport.messages), 2)
                self.assertEqual(transport.closed, 1)

            bundle.dispatch('eef_feedback', {'action': 'start'})
            left._connection_thread.join(timeout=2)
            self.assertIsNotNone(left.runtime.driver)
            self.assertNotIn('arm_control', left.runtime.stopped_cards)

    def test_dual_arm_config_rejects_duplicate_and_incomplete_maps(self):
        for mapping in ({'left': 'can_a', 'right': 'can_a'}, {'left': 'can_a'},
                        {'left': 'can_a', 'right': ' can_b'}, ['can_a', 'can_b']):
            with self.subTest(mapping=mapping), self.assertRaisesRegex(
                    ValueError, 'distinct left and right'):
                build_plugins({'eef_feedback_can_interfaces': mapping}, 'dual', None)
