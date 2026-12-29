"""Contracts for the simplified face card: show expressions from a dropdown."""
import unittest
from unittest.mock import Mock

from face import EXPRESSION_LABELS, EXPRESSIONS, FacePlugin


def worker(safety=None):
    result, calls = Mock(), []

    def call(method, **params):
        calls.append((method, params))
        if method == 'face.status':
            return {'expressing': 'idle'}
        if method == 'estop.latest':
            if isinstance(safety, Exception):
                raise safety
            return {'screen_clear': True} if safety is None else safety
        return {'accepted': True}
    result.call.side_effect = call
    result.calls = calls
    return result


class FaceCardTests(unittest.TestCase):
    def test_get_tool_offers_a_dropdown_with_every_expression(self):
        card = FacePlugin({}, worker())
        tool = card.get_tool()
        properties = tool['inputSchema']['properties']
        expression = properties['expression']
        # enum for validation, oneOf with labels for display.
        self.assertEqual(set(EXPRESSIONS), set(expression['enum']))
        one_of = {item['const']: item['title'] for item in expression['oneOf']}
        self.assertEqual(EXPRESSION_LABELS, one_of)
        self.assertEqual('face', tool['name'])
        self.assertEqual('face', tool['inputSchema']['x-resource'])
        self.assertFalse(tool['inputSchema']['x-is-dangerous'])

    def test_the_card_only_offers_lifecycle_and_show(self):
        tool = FacePlugin({}, worker()).get_tool()
        self.assertEqual(['start', 'info', 'show', 'stop'],
                         tool['inputSchema']['properties']['action']['enum'])
        self.assertEqual({'action', 'expression'}, set(tool['inputSchema']['properties']))
        self.assertNotIn('configSchema', tool)

    def test_show_accepts_every_expression_name(self):
        card = FacePlugin({}, worker())
        for expression in EXPRESSIONS:
            with self.subTest(expression=expression):
                result = card.dispatch('show', {'expression': expression})
                self.assertEqual('completed', result['state'])
                self.assertEqual(expression, result['expression'])
                self.assertEqual([('face.express', {'expression': expression})],
                                 card.worker.calls[-1:])

    def test_show_rejects_unknown_names(self):
        card = FacePlugin({}, worker())
        for expression in ('zz_unknown', '', None, 3, 'e_stop'):
            with self.subTest(expression=expression):
                result = card.dispatch('show', {'expression': expression})
                self.assertEqual(('error', 'expression_not_allowed:用下拉框选择要显示的表情'),
                                 (result['state'], result['error']))
                self.assertEqual([], card.worker.calls)

    def test_start_info_and_stop_work(self):
        card = FacePlugin({}, worker())
        self.assertEqual({'state': 'ready', 'expressing': 'idle'}, card.dispatch('start', {}))
        self.assertEqual({'state': 'idle', 'expressing': 'idle'}, card.dispatch('info', {}))
        self.assertEqual({'state': 'idle'}, card.dispatch('stop', {}))
        self.assertEqual('unknown_action', card.dispatch('wave', {})['error'])

    def test_show_refuses_while_estop_or_fault(self):
        for safety in ({'screen_clear': False, 'estop': True, 'fault': False},
                       {'screen_clear': False, 'estop': None, 'fault': True}):
            card = FacePlugin({}, worker(safety))
            result = card.dispatch('show', {'expression': 'happy'})
            self.assertEqual(('error', 'face_safety_expression_active'), (result['state'], result['error']))
            self.assertEqual(['estop.latest'], [m for m, _ in card.worker.calls])

    def test_show_refuses_when_safety_verdict_is_not_clear(self):
        for safety in ({'screen_clear': False, 'estop': None, 'fault': None},
                       {'screen_clear': False, 'estop': False, 'fault': False},
                       {'screen_clear': None},
                       {}):
            card = FacePlugin({}, worker(safety))
            result = card.dispatch('show', {'expression': 'happy'})
            self.assertEqual(('error', 'face_safety_status_unknown'), (result['state'], result['error']))
            self.assertEqual(['estop.latest'], [m for m, _ in card.worker.calls])


if __name__ == '__main__':
    unittest.main()
