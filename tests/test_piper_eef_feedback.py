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
                feedback._connection_thread.join(timeout=2)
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
            feedback.monitor.ros2 = object()
            feedback.monitor.publisher_factory = Transport
            bundle = DriverBundle(plugins)
            started = bundle.dispatch('eef_feedback', {'action': 'start'})
            self.assertEqual(started['state'], 'running')
            transport = feedback.monitor.transport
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
            self.assertIsNot(feedback.monitor.transport, transport)
