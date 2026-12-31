"""Snapshot encoding regressions without ROS or a running robot."""
from array import array
import json
import unittest
from unittest.mock import patch

from external_ros import message_dict
import rpc


class SnapshotEncodingTests(unittest.TestCase):
    def test_scan_preserves_invalid_indices_without_second_recursive_walk(self):
        for code in ('f', 'd'):
            with self.subTest(code=code):
                beams = array(code, [1.25, float('nan'), float('inf'), -float('inf'), -0.0, 0.35])
                snapshot = message_dict({'ranges': beams, 'intensities': array(code, [0., 2.5])})
                expected = {'ranges': [1.25, None, None, None, -0.0, beams[-1]], 'intensities': [0., 2.5]}
                beams[0] = 9.
                self.assertEqual(expected, snapshot)
                with patch.object(rpc, '_jsonable', side_effect=AssertionError('second walk')):
                    body = rpc._encode({'id': 7, 'result': snapshot})
                self.assertEqual({'id': 7, 'result': expected}, json.loads(body))

    def test_nonfinite_backend_metadata_still_uses_json_null(self):
        payload = {'id': 9, 'result': {'轴': (0., float('nan'), [float('inf'), -float('inf')])}}
        for ascii_header in (False, True):
            expected = json.dumps({'id': 9, 'result': {'轴': [0., None, [None, None]]}},
                                  ensure_ascii=ascii_header, separators=(',', ':')).encode()
            self.assertEqual(expected, rpc._encode(payload, ensure_ascii=ascii_header))

    def test_unsupported_objects_still_fail(self):
        with self.assertRaises(TypeError):
            rpc._encode({'result': {'unserializable': object()}})
