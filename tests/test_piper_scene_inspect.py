"""Colour inspection and canvas lifecycle without ROS hardware."""
from types import SimpleNamespace
import unittest

import cv2
import numpy as np

from agilex.piper.scene_inspect import SceneInspect
from common.vendor_runtime import DriverBundle


class Transport:
    def __init__(self, ros2, source, output, callback):
        self.source = source
        self.callback = callback
        self.messages = []
        self.closed = False

    def publish(self, text):
        self.messages.append(text)

    def close(self):
        self.closed = True


class SceneInspectTests(unittest.TestCase):
    def test_inspect_four_blocks_and_emit_one_text_message(self):
        card = SceneInspect('arm', object(), Transport)
        bundle = DriverBundle([card])
        self.addCleanup(bundle.stop_all)
        definition, = bundle.get_all_tools()
        self.assertEqual(definition['topic_in'], [{'format': 'image/jpeg'}])
        self.assertEqual(definition['topic_out'][0]['format'], 'text/plain')
        source = '/arm/ext_camera/overhead/rgb'
        bundle.dispatch('scene_inspect', {'action': 'start', 'input_topic': source})
        transport = card.transport
        self.assertEqual(transport.source, source)
        with self.assertRaisesRegex(RuntimeError, 'No recent'):
            bundle.dispatch('scene_inspect', {'action': 'inspect'})

        image = np.zeros((240, 320, 3), dtype=np.uint8)
        for x, bgr in zip((20, 90, 160, 230),
                          ((0, 0, 255), (0, 255, 255), (0, 255, 0), (255, 0, 0))):
            cv2.rectangle(image, (x, 50), (x + 35, 85), bgr, -1)
        _, jpeg = cv2.imencode('.jpg', image)
        frame = SimpleNamespace(data=jpeg.tobytes(), header=SimpleNamespace(
            stamp=SimpleNamespace(sec=123, nanosec=456_000_000)))
        transport.callback(frame)
        self.assertEqual(transport.messages, [])
        result = bundle.dispatch('scene_inspect', {'action': 'inspect'})
        self.assertEqual(result['timestamp_ms'], 123456)
        self.assertEqual({entry['color'] for entry in result['objects']},
                         {'red', 'yellow', 'green', 'blue'})
        self.assertEqual(len({entry['object_id'] for entry in result['objects']}), 4)
        self.assertTrue(all(len(entry['rectangle_px']) == 4 for entry in result['objects']))
        self.assertEqual(transport.messages, [result['text']])
        self.assertIn('黄色方块', result['text'])
        red = next(item for item in result['objects'] if item['color'] == 'red')
        args = {'action': 'resolve_object', 'object_id': red['object_id']}
        target = bundle.dispatch('scene_inspect', args)
        self.assertEqual(target['object'], red)
        self.assertEqual(target['input_topic'], source)
        self.assertEqual(transport.messages, [result['text']])
        bundle.dispatch('scene_inspect', {'action': 'inspect'})
        with self.assertRaisesRegex(ValueError, 'Unknown object_id'):
            bundle.dispatch('scene_inspect', args)

        bundle.dispatch('scene_inspect', {'action': 'stop'})
        self.assertTrue(transport.closed)
        transport.callback(frame)
        self.assertIsNone(card.frame)
